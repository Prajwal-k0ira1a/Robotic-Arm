'use strict';
/**
 * ArmLink - reliable serial link to the Robotic Arm firmware (v3 protocol).
 *
 *  - Every request is sent as "#<id> <CMD>" and waits for the reply with the SAME id.
 *  - Only ONE normal request is on the wire at a time, so the Arduino input
 *    buffer (64 bytes) can never overflow and lines can never mix.
 *  - Slider moves are coalesced: only the newest angle per joint waits in the queue.
 *  - STOP is urgent: it clears the queue and is sent at once.
 *  - Commands are rejected (not queued) while the Arduino is not ready, so old
 *    clicks are never run later by surprise.
 *  - The arm state (angles, motors on, mode ...) comes only from the Arduino.
 */
const { EventEmitter } = require('events');
const { SerialPort } = require('serialport');
const { ReadlineParser } = require('@serialport/parser-readline');

const JOINT_CODES = ['B', 'S', 'E', 'WP', 'WR', 'G'];
const REQUIRED_FW_MAJOR = 3;

const DEFAULTS = {
    baudRate: 38400,
    bootWaitMs: 2500,        // Uno resets when the port opens
    replyTimeoutMs: 1500,
    slowReplyTimeoutMs: 5000, // EEPROM writes
    maxQueue: 40,
    handshakeTries: 3,
};

const SLOW_COMMANDS = /^(SEQSAVE|SEQAUTO|SEQLOAD|SEQLIST)/;

// Every command the firmware accepts. Anything else is refused before it reaches the Arduino.
const VALID_COMMAND = new RegExp(
    '^(' +
        [
            'VER', 'POS', 'STOP', 'HELP', 'HOME', 'STA', 'SPA',
            'SEQCLR', 'SEQSAVE', 'SEQLOAD', 'SEQLIST',
            'M[1-4]', 'BL', 'BR', 'SU', 'SD', 'EU', 'ED', 'PL', 'PR', 'PS', 'RL', 'RR', 'RS',
            'S[TP][BSEPRG]',
            '(?:B|S|E|WP|WR|G)\\d{1,3}',
            'SPD \\d{1,2}',
            'SEQAUTO [0-2]',
            'SEQPLAY(?: \\d{1,5})?',
            'REC(?: \\d{1,5})?',
            'TEST(?: (?:B|S|E|WP|WR|G))?',
            'SEQADD(?: \\d{1,5}){7}',
        ].join('|') +
        ')$'
);

function normalizeCommand(cmd) {
    if (typeof cmd !== 'string') return null;
    const c = cmd.trim().toUpperCase().replace(/\s+/g, ' ');
    return VALID_COMMAND.test(c) ? c : null;
}

// Key for coalescing: newer request with the same key replaces the waiting one.
function coalesceKey(cmd) {
    const m = cmd.match(/^(B|S|E|WP|WR|G)\d{1,3}$/);
    if (m) return 'angle:' + m[1];
    if (cmd.startsWith('SPD ')) return 'speed';
    return null;
}

function emptyState() {
    return {
        connected: false,
        ready: false,
        path: null,
        firmware: null,
        angles: [90, 90, 90, 90, 90, 90],
        enabled: [false, false, false, false, false, false],
        speed: 1,
        mode: 'IDLE',
        seqLen: 0,
        autoMode: 0,
    };
}

class ArmLink extends EventEmitter {
    constructor(options = {}) {
        super();
        this.opt = { ...DEFAULTS, ...options };
        this.port = null;
        this.queue = [];
        this.inflight = new Map(); // id -> { cmd, resolve, timer }
        this.normalInflight = false;
        this.nextId = 1;
        this.timeouts = 0;
        this.session = 0; // increases on every open/close, old callbacks are ignored
        this.state = emptyState();
        this.status = { text: 'Disconnected', level: 'off' };
    }

    /* ---------------- public API ---------------- */

    static listPorts() {
        return SerialPort.list();
    }

    async open(path) {
        await this.close();
        const session = ++this.session;
        this._setStatus(`Connecting to ${path}...`, 'busy');

        const port = new SerialPort({ path, baudRate: this.opt.baudRate, autoOpen: false });
        this.port = port;

        const parser = port.pipe(new ReadlineParser({ delimiter: '\n' }));
        parser.on('data', (raw) => {
            if (session !== this.session) return;
            const line = raw.replace(/\r/g, '').trim();
            if (line) this._onLine(line);
        });
        port.on('error', (e) => this.emit('log', 'error', `Serial error: ${e.message}`));
        port.on('close', () => {
            if (session !== this.session) return;
            this._resetLink('Disconnected (port closed or cable removed)', 'off');
        });

        try {
            await new Promise((res, rej) => port.open((e) => (e ? rej(e) : res())));
        } catch (e) {
            if (session === this.session) {
                this.port = null;
                let text = `Error: ${e.message}`;
                if (/access denied|busy|locked|permission/i.test(e.message)) {
                    text += ' - close the Arduino IDE Serial Monitor or any other app that uses this port.';
                }
                this._setStatus(text, 'error');
            }
            return;
        }

        this._patchState({ connected: true, path, ready: false });
        this._setStatus(`Connected to ${path} - waiting for the Arduino...`, 'busy');

        // Wait for "EVT READY" (or the boot time), then check the firmware version.
        await new Promise((res) => {
            const onReady = () => {
                clearTimeout(t);
                res();
            };
            const t = setTimeout(() => {
                this.removeListener('_ready', onReady);
                res();
            }, this.opt.bootWaitMs);
            this.once('_ready', onReady);
        });
        if (session !== this.session) return;

        for (let i = 0; i < this.opt.handshakeTries; i++) {
            const r = await this._send('VER', { allowNotReady: true });
            if (session !== this.session) return;
            if (r.ok) {
                const version = (r.data || '').replace(/^VER\s*/, '');
                const major = parseInt(version, 10);
                this._patchState({ firmware: version });
                if (major !== REQUIRED_FW_MAJOR) {
                    this._setStatus(
                        `Firmware ${version} found, version ${REQUIRED_FW_MAJOR}.x is needed. Upload firmware/RoboticArm/RoboticArm.ino.`,
                        'error'
                    );
                    return;
                }
                await this._send('POS', { allowNotReady: true });
                if (session !== this.session) return;
                this.timeouts = 0;
                this._patchState({ ready: true });
                this._setStatus(`Ready on ${path} (firmware ${version})`, 'ok');
                return;
            }
        }
        this._setStatus(
            'The Arduino does not answer. Check the baud rate (38400) and upload firmware/RoboticArm/RoboticArm.ino.',
            'error'
        );
    }

    async close() {
        this.session++;
        const port = this.port;
        this.port = null;
        this._resetLink('Disconnected', 'off');
        if (port && port.isOpen) await new Promise((res) => port.close(() => res()));
    }

    /**
     * Send one command. Resolves (never rejects) with
     * { ok, data?, error?, superseded? }.
     */
    request(cmd) {
        const c = normalizeCommand(cmd);
        if (!c) return Promise.resolve({ ok: false, error: 'INVALID_COMMAND' });
        return this._send(c, {});
    }

    /** Send commands in order; stop at the first error. */
    async batch(cmds) {
        if (this._batchRunning) return { ok: false, error: 'ANOTHER_UPLOAD_RUNNING' };
        const list = (Array.isArray(cmds) ? cmds : []).map(normalizeCommand);
        const bad = list.findIndex((c) => !c);
        if (bad >= 0) return { ok: false, error: `INVALID_COMMAND: ${cmds[bad]}` };
        this._batchRunning = true;
        try {
            for (const c of list) {
                const r = await this._send(c, { noCoalesce: true });
                if (!r.ok) return { ok: false, error: `${c}: ${r.error}` };
            }
            return { ok: true };
        } finally {
            this._batchRunning = false;
        }
    }

    /* ---------------- internals ---------------- */

    _send(cmd, { allowNotReady = false, noCoalesce = false } = {}) {
        return new Promise((resolve) => {
            if (!this.port || !this.port.isOpen) return resolve({ ok: false, error: 'NOT_CONNECTED' });
            if (!this.state.ready && !allowNotReady) return resolve({ ok: false, error: 'NOT_READY' });

            if (cmd === 'STOP') {
                // Urgent: cancel everything that waits, send now.
                this._cancelQueue('CANCELLED_BY_STOP');
                this._write(cmd, resolve, false);
                return;
            }

            const key = noCoalesce ? null : coalesceKey(cmd);
            if (key) {
                const waiting = this.queue.find((q) => q.key === key);
                if (waiting) {
                    waiting.resolve({ ok: true, superseded: true });
                    waiting.cmd = cmd;
                    waiting.resolve = resolve;
                    return;
                }
            }
            if (this.queue.length >= this.opt.maxQueue) return resolve({ ok: false, error: 'QUEUE_FULL' });
            this.queue.push({ cmd, key, resolve });
            this._pump();
        });
    }

    _pump() {
        if (this.normalInflight || !this.queue.length || !this.port) return;
        const item = this.queue.shift();
        this._write(item.cmd, item.resolve, true);
    }

    _write(cmd, resolve, normal) {
        const id = this.nextId;
        this.nextId = this.nextId >= 65535 ? 1 : this.nextId + 1;
        const timeoutMs = SLOW_COMMANDS.test(cmd) ? this.opt.slowReplyTimeoutMs : this.opt.replyTimeoutMs;

        const timer = setTimeout(() => {
            this.inflight.delete(id);
            if (normal) this.normalInflight = false;
            this.timeouts++;
            this.emit('log', 'error', `No reply for #${id} ${cmd}`);
            if (this.timeouts >= 3 && this.state.ready) {
                this._setStatus('The Arduino stopped answering. Check the cable and power, then reconnect.', 'error');
            }
            resolve({ ok: false, error: 'TIMEOUT' });
            this._pump();
        }, timeoutMs);

        this.inflight.set(id, { cmd, resolve, timer, normal });
        if (normal) this.normalInflight = true;
        this.emit('log', 'out', `#${id} ${cmd}`);
        this.port.write(`#${id} ${cmd}\n`, (e) => {
            if (e) this.emit('log', 'error', `Write error: ${e.message}`);
        });
    }

    _onLine(line) {
        this.emit('log', line.startsWith('EVT') ? 'event' : line.includes('ERR') ? 'error' : 'in', line);

        if (line.startsWith('EVT ')) return this._onEvent(line.slice(4));

        const m = line.match(/^#(\d+) (OK|ERR)(?: (.*))?$/);
        if (!m) {
            // reply without id: from a manual tool or a rejected (bad) frame
            if (line.startsWith('ERR BAD_FRAME')) this.emit('log', 'error', 'The Arduino received a damaged line.');
            return;
        }
        const id = Number(m[1]);
        const pending = this.inflight.get(id);
        if (!pending) return; // late reply after a timeout: ignore
        clearTimeout(pending.timer);
        this.inflight.delete(id);
        if (pending.normal) this.normalInflight = false;
        this.timeouts = 0;

        const ok = m[2] === 'OK';
        const data = m[3] || '';
        if (ok) this._applyReply(data);
        pending.resolve(ok ? { ok: true, data } : { ok: false, error: data || 'ERR' });
        this._pump();
    }

    // "OK B90" -> angle of the base is now 90 (value after the firmware limits)
    _applyReply(data) {
        const m = data.match(/^(WP|WR|B|S|E|G)(\d{1,3})$/);
        if (!m) return;
        const j = JOINT_CODES.indexOf(m[1]);
        const angles = this.state.angles.slice();
        angles[j] = Number(m[2]);
        this._patchState({ angles });
    }

    _onEvent(evt) {
        if (evt.startsWith('READY')) {
            this.emit('_ready');
            if (this.state.ready) {
                // The Arduino restarted while connected (power drop?)
                this.emit('log', 'error', 'The Arduino restarted. Check the servo power supply.');
                this._send('POS', {});
            }
        }
        const pos = evt.match(
            /^POS ([\d,]+) EN ([01,]+) SPD (\d+) MODE (\w+) SEQ (\d+) AUTO (\d)$/
        );
        if (pos) {
            this._patchState({
                angles: pos[1].split(',').map(Number),
                enabled: pos[2].split(',').map((x) => x === '1'),
                speed: Number(pos[3]),
                mode: pos[4],
                seqLen: Number(pos[5]),
                autoMode: Number(pos[6]),
            });
            return;
        }
        if (/^PLAY START/.test(evt)) this._patchState({ mode: 'PLAYING' });
        if (/^TEST START/.test(evt)) this._patchState({ mode: 'TESTING' });
        this.emit('event', evt);
    }

    _cancelQueue(reason) {
        for (const q of this.queue) q.resolve({ ok: false, error: reason });
        this.queue = [];
    }

    _resetLink(text, level) {
        this._cancelQueue('DISCONNECTED');
        for (const [, p] of this.inflight) {
            clearTimeout(p.timer);
            p.resolve({ ok: false, error: 'DISCONNECTED' });
        }
        this.inflight.clear();
        this.normalInflight = false;
        this.state = emptyState();
        this.emit('state', this.state);
        this._setStatus(text, level);
    }

    _patchState(patch) {
        this.state = { ...this.state, ...patch };
        this.emit('state', this.state);
    }

    _setStatus(text, level) {
        this.status = { text, level };
        this.emit('status', this.status);
    }
}

module.exports = { ArmLink, normalizeCommand, coalesceKey };
