// Servo test page: npm run servo-test, then open http://localhost:3001
// The Arduino must run ServoTest.ino. Stop the main server first: only one
// program can use the USB port.
const path = require('path');
const http = require('http');
const express = require('express');
const { Server } = require('socket.io');
const { SerialPort } = require('serialport');
const { ReadlineParser } = require('@serialport/parser-readline');
const calibration = require('../../usb-panel/calibration');

const WEB_PORT = process.env.PORT || 3001;
const BOOT_MS = 2500; // opening the port restarts the Uno
const POLL_MS = 250;
const SILENT_MS = 1500;
const BASE_SPEED = 15;
const BASE_RUN_MS = 500;

const cal = calibration.load();
const app = express();
const server = http.createServer(app);
const io = new Server(server);
app.use(express.static(path.join(__dirname, 'public')));

let port = null;
let opening = false;
let openedAt = 0;
let lastReply = 0;
let state = { ready: false, message: 'Looking for the Arduino...', on: false, angle: 90, busy: false };

function setState(change) {
    const next = { ...state, ...change };
    if (JSON.stringify(next) === JSON.stringify(state)) return;
    state = next;
    io.emit('state', state);
}

function offline(message) {
    setState({ ready: false, on: false, busy: false, message });
}

function write(cmd) {
    if (port && port.isOpen) port.write(cmd + '\n');
}

async function connect() {
    if (port || opening) return;
    opening = true;
    try {
        const found = (await SerialPort.list()).find((p) => /^(2341|2a03|1a86)$/i.test(p.vendorId || ''));
        if (!found) return offline('Arduino not found. Check the USB cable');
        const name = found.path.replace('/dev/tty.', '/dev/cu.');
        const p = new SerialPort({ path: name, baudRate: 38400, autoOpen: false });
        await new Promise((resolve, reject) => p.open((err) => (err ? reject(err) : resolve())));
        port = p;
        openedAt = Date.now();
        lastReply = 0;
        offline('Arduino is starting...');
        p.on('error', (err) => console.log('Port error:', err.message));
        p.on('close', () => {
            port = null;
            offline('Arduino unplugged');
        });
        p.pipe(new ReadlineParser({ delimiter: '\r\n' })).on('data', (text) => {
            const m = /SERVO_TEST on=(\d) angle=(\d+) busy=(\d)/.exec(text);
            if (!m) return;
            lastReply = Date.now();
            setState({ ready: true, message: `Connected: ${name}`, on: m[1] === '1', angle: Number(m[2]), busy: m[3] === '1' });
        });
    } catch (err) {
        offline(`Could not open the port: ${err.message}`);
    } finally {
        opening = false;
    }
}

setInterval(connect, 1500);
// Polling also gets macOS to deliver earlier answers
setInterval(() => {
    if (!port || Date.now() - openedAt < BOOT_MS) return;
    write('?');
    if (Date.now() - Math.max(lastReply, openedAt + BOOT_MS) > SILENT_MS) {
        offline('The Arduino did not answer. Upload ServoTest.ino');
    }
}, POLL_MS);

io.on('connection', (socket) => {
    socket.emit('setup', cal);
    socket.emit('state', state);
    socket.on('off', () => write('X'));
    socket.on('move', (joint, angle) => {
        const c = Object.hasOwn(cal, joint) && joint !== 'base' && cal[joint];
        if (!c || !state.ready || !Number.isInteger(angle)) return;
        write(`T${Math.min(c.max, Math.max(c.min, angle))}`);
    });
    socket.on('turn', (direction) => {
        if (state.ready) write(`R${direction > 0 ? BASE_SPEED : -BASE_SPEED},${BASE_RUN_MS}`);
    });
});

// Leave the servo off when the server stops
process.on('SIGINT', shutdown);
process.on('SIGTERM', shutdown);
function shutdown() {
    if (!port || !port.isOpen) process.exit();
    port.write('X\n', () => port.drain(() => process.exit()));
    setTimeout(() => process.exit(), 500);
}

server.listen(WEB_PORT, '127.0.0.1', () => console.log(`Servo test: http://localhost:${WEB_PORT}`));
connect();
