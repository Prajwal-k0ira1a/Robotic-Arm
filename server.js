'use strict';
/**
 * Robotic Arm web server.
 * Browser <-> Socket.io <-> ArmLink (serial, v3 protocol) <-> Arduino
 *
 * Socket.io API (browser -> server)
 *   'request'        (cmd, cb)       one command      -> cb({ ok, data?, error?, superseded? })
 *   'batch'          (cmds[], cb)    commands in order -> cb({ ok, error? })
 *   'connect-port'   (path)
 *   'disconnect-port'
 *   'refresh-ports'
 *
 * Server -> browser
 *   'status'  { text, level }       level: off | busy | ok | error
 *   'state'   { connected, ready, firmware, angles[6], enabled[6], speed, mode, seqLen, autoMode }
 *   'event'   'PLAY STEP 1 3' ...   firmware events
 *   'log'     { kind, text, t }     kind: out | in | event | error
 *   'ports-list' [ ... ]
 */
const path = require('path');
const http = require('http');
const express = require('express');
const { Server } = require('socket.io');
const { ArmLink } = require('./arm-link');

const PORT = Number(process.env.PORT) || 3000;

const app = express();
const server = http.createServer(app);
const io = new Server(server);
const arm = new ArmLink();

app.use(express.static(path.join(__dirname, 'public')));

/* ---------- forward arm changes to every browser ---------- */
let stateTimer = null;
arm.on('state', () => {
    // max 20 updates per second
    if (stateTimer) return;
    stateTimer = setTimeout(() => {
        stateTimer = null;
        io.emit('state', arm.state);
    }, 50);
});
arm.on('status', (s) => {
    console.log(`[status] ${s.text}`);
    io.emit('status', s);
});
arm.on('event', (e) => io.emit('event', e));
arm.on('log', (kind, text) => {
    if (kind === 'error') console.log(`[arm] ${text}`);
    io.emit('log', { kind, text, t: Date.now() });
});

function sendPorts(target) {
    ArmLink.listPorts()
        .then((ports) => target.emit('ports-list', ports.map((p) => ({ path: p.path, manufacturer: p.manufacturer || '' }))))
        .catch((e) => console.error('List ports error:', e.message));
}

/* ---------- browser connections ---------- */
io.on('connection', (socket) => {
    socket.emit('status', arm.status);
    socket.emit('state', arm.state);
    sendPorts(socket);

    const reply = (cb, value) => {
        if (typeof cb === 'function') cb(value);
    };

    socket.on('refresh-ports', () => sendPorts(socket));

    socket.on('connect-port', (p) => {
        if (typeof p === 'string' && p.length > 0 && p.length < 200) arm.open(p);
    });

    socket.on('disconnect-port', () => arm.close());

    socket.on('request', async (cmd, cb) => reply(cb, await arm.request(cmd)));

    socket.on('batch', async (cmds, cb) => reply(cb, await arm.batch(cmds)));
});

/* ---------- start / stop ---------- */
server.listen(PORT, () => {
    console.log(`Robotic Arm server: http://localhost:${PORT}`);
});

function shutdown() {
    console.log('Closing serial port...');
    arm.close().finally(() => process.exit(0));
    setTimeout(() => process.exit(0), 1000).unref();
}
process.on('SIGINT', shutdown);
process.on('SIGTERM', shutdown);
