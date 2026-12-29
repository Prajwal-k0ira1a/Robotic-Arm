const express = require('express');
const http = require('http');
const path = require('path');
const { Server } = require('socket.io');
const { SerialPort } = require('serialport');
const { ReadlineParser } = require('@serialport/parser-readline');
const calibration = require('./calibration');

const app = express();
const server = http.createServer(app);
const io = new Server(server);

// Serve static files from 'public' directory
app.use(express.static(path.join(__dirname, 'public')));

// Printed by the arm sketch (ESP32 or Arduino) once it is ready for commands
const FIRMWARE_BANNER = 'USB Robotic Arm - HOME360';
const BOOT_MS = 2500;
const ASK_MS = 300;
const BANNER_TIMEOUT_MS = 5000;
// Shorter base moves are lost: a servo only gets a signal every 20 ms
const BASE_MIN_DEGREES = 3;

// npm run usb-panel -- --calibrate: connecting leaves every joint off, because the
// saved initial positions may not be right yet
const CALIBRATE = process.argv.includes('--calibrate');

// Joints go to the initial position one at a time, to limit the current drawn
const HOME_STEP_MS = 1000;
const HOME_ORDER = [
    { joint: 'shoulder', on: 'STS', move: 'S' },
    { joint: 'elbow', on: 'STE', move: 'E' },
    { joint: 'pitch', on: 'STP', move: 'WP' },
    { joint: 'roll', on: 'STR', move: 'WR' },
    { joint: 'gripper', move: 'G' },
    { joint: 'base', on: 'STB', move: 'B' },
];

let port;
let cal = calibration.load();

// The base can't report its angle, so it is tracked from the moves sent to it
// and assumed to be at its initial position when the server starts
let baseAngle = cal.base.home;
let firmwareOk = false; // whether the Arduino runs the matching sketch
let homeRun = 0; // changes whenever a run to the initial position must stop
let baseOn = false;

function setBaseAngle(angle) {
    baseAngle = Math.min(180, Math.max(0, Math.round(angle)));
    io.emit('base-position', baseAngle);
}

function moveBase(socket, angle) {
    const degrees = angle - baseAngle;
    if (!baseOn || Math.abs(degrees) < BASE_MIN_DEGREES) return;
    send(socket, `BT${calibration.baseRunMs(degrees, cal)}`);
    setBaseAngle(angle);
}

// Switches every joint on and takes it to its initial position
async function goHome(socket) {
    const run = ++homeRun;
    for (const { joint, on, move } of HOME_ORDER) {
        if (run !== homeRun) return;
        const angle = cal[joint].home;
        if (joint === 'base') baseOn = true;
        // The start angle only counts the first time; after that the joint is
        // already being driven and moves there smoothly
        if (on) send(socket, joint === 'base' ? on : on + angle);
        if (joint === 'base') moveBase(socket, angle);
        else send(socket, move + angle);
        io.emit('joint-on', joint, angle);
        await new Promise((resolve) => setTimeout(resolve, HOME_STEP_MS));
    }
}

function send(socket, cmd) {
    if (port && port.isOpen) {
        console.log(`Sending: ${cmd}`);
        port.write(cmd + '\n', (err) => {
            if (err) console.log('Error on write: ', err.message);
        });
    } else {
        console.log('Port not open, cannot send:', cmd);
        socket.emit('status', 'Error: Port not open');
    }
}

function openPort(socket, path) {
    firmwareOk = false;
    baseOn = false;
    homeRun++;
    const newPort = new SerialPort({ path: path, baudRate: 38400 }, (err) => {
        if (err) {
            console.error('Error opening port:', err.message);
            let msg = `Error: ${err.message}`;
            if (err.message.includes('Access denied') || err.message.includes('lock')) {
                msg += '. Check if Arduino IDE Serial Monitor is open.';
            }
            socket.emit('status', msg);
            return;
        }

        // Opening the port usually restarts the board, which ignores commands until it has
        // booted, so wait for its banner before reporting the connection.
        let ready = false;
        const onReady = (msg) => {
            if (ready || !newPort.isOpen) return;
            ready = true;
            clearTimeout(timer);
            console.log(msg);
            socket.emit('status', msg);
        };
        const timer = setTimeout(
            () => onReady(`Connected to ${path}, but the arm sketch did not respond. Upload it first`),
            BANNER_TIMEOUT_MS
        );
        // A blank line makes an ESP32 that didn't restart identify itself. macOS
        // only delivers the answer on the next write, so keep asking. Wait for
        // the bootloader first.
        setTimeout(function ask() {
            if (ready || !newPort.isOpen) return;
            newPort.write('\n');
            setTimeout(ask, ASK_MS);
        }, BOOT_MS);

        newPort.pipe(new ReadlineParser({ delimiter: '\r\n' })).on('data', (data) => {
            console.log('Arm:', data);
            // The ESP32 also answers the blank line above; once is enough
            const repeated = firmwareOk && data.includes('already running');
            if (data.includes(FIRMWARE_BANNER) && !repeated) {
                const restarted = firmwareOk;
                ready = true;
                clearTimeout(timer);
                firmwareOk = true;
                baseOn = false;
                homeRun++;
                io.emit('status', `Connected to ${path}`);
                // If the board restarted by itself (often weak servo power), leave
                // the joints off rather than set it off again
                if (!restarted && !CALIBRATE) goHome(socket);
            }
            // Switched off part-way through a move
            const stopped = /^BASE STOPPED (-?\d+)/.exec(data);
            if (stopped && Number(stopped[1]) !== 0) {
                const ms = Number(stopped[1]);
                setBaseAngle(baseAngle - (ms * 90) / (ms > 0 ? cal.base.plusMs : cal.base.minusMs));
            }
        });
    });

    newPort.on('close', (err) => {
        homeRun++;
        if (err && err.disconnected) io.emit('status', 'Error: Arm unplugged');
    });
    port = newPort;
}

// Handle Socket.io connections
io.on('connection', (socket) => {
    console.log('A user connected');

    // Send list of available ports to the client
    SerialPort.list().then((ports) => {
        socket.emit('ports-list', ports);
    });

    // Handle 'connect-port' event
    socket.on('connect-port', (path) => {
        if (port && port.isOpen) {
            port.close(() => openPort(socket, path));
        } else {
            openPort(socket, path);
        }
    });

    // Handle 'command' event (e.g., "B90"), kept within the calibrated limits
    // startAngle: where a joint starts while calibrating, instead of its home
    socket.on('command', (cmd, startAngle) => {
        if (/^ST[BSEPR]$/.test(cmd)) {
            // Older sketches would jump to 90° or spin the base
            if (!firmwareOk) return socket.emit('firmware-mismatch');
            if (cmd === 'STB') baseOn = true;
            const step = HOME_ORDER.find(({ on }) => on === cmd);
            const start = Number.isInteger(startAngle) && startAngle >= 0 && startAngle <= 180
                ? startAngle : cal[step.joint].home;
            return send(socket, cmd === 'STB' ? cmd : cmd + start);
        }
        if (cmd.startsWith('SP')) homeRun++; // switching a joint off stops the run
        if (cmd === 'SPB') baseOn = false;

        const limited = calibration.applyLimits(cmd, cal);
        const move = calibration.parseMove(limited);
        if (move && move.joint === 'base') return moveBase(socket, move.angle);
        send(socket, limited);
        if (cmd === 'SPB') {
            // Get macOS to deliver the "BASE STOPPED" answer straight away
            setTimeout(() => port && port.isOpen && port.write('\n'), 100);
        }
        if (cmd === 'M1' || cmd === 'M2') {
            socket.emit('gripper-position', calibration.parseMove(limited).angle);
        }
    });

    // Calibration moves skip the saved limits so that new ones can be found
    socket.on('calibrate-move', (cmd) => {
        const move = calibration.parseMove(cmd);
        if (!move || move.angle > 180) return;
        if (move.joint === 'base') moveBase(socket, move.angle);
        else send(socket, cmd);
    });

    socket.on('go-home', () => {
        if (!firmwareOk) return socket.emit('firmware-mismatch');
        goHome(socket);
    });

    // The base has drifted and was moved back to its home by eye
    socket.on('base-at-home', (reply) => {
        if (cal.base.points?.home === undefined) return reply('Save the base home first');
        setBaseAngle(cal.base.home);
        reply(null);
    });

    socket.on('get-calibration', (reply) => reply(cal, calibration.DEFAULTS, baseAngle));

    socket.on('save-calibration', saveCalibration);

    // Save where a joint is now as its min, home, max...
    socket.on('set-point', (joint, key, angle, reply) => {
        if (!Object.hasOwn(calibration.DEFAULTS, joint) || !calibration.pointKeys(joint).includes(key)) {
            return reply('Unknown position');
        }
        const { min, max } = calibration.DEFAULTS[joint];
        if (!Number.isInteger(angle) || angle < min || angle > max) return reply('Angle is out of range');
        // The slider can be slightly ahead of the base
        const next = calibration.setPoint(cal, joint, key, joint === 'base' ? baseAngle : angle);
        const homeLost = cal[joint].points?.home !== undefined && next[joint].points.home === undefined;
        if (key === 'home' && next[joint].points.home === undefined) {
            return reply('Home must be between the two ends');
        }
        saveCalibration(next, (error) => reply(error, homeLost));
    });

    // The base is now in its middle. Its saved positions were measured from the
    // old middle, so they no longer apply.
    socket.on('base-zero', (reply) => {
        setBaseAngle(90);
        const cleared = calibration.clearPoints(cal, 'base');
        cleared.base.home = 90;
        saveCalibration(cleared, reply);
    });

    function saveCalibration(newCal, reply) {
        const error = calibration.validate(newCal);
        if (error) return reply(error);
        try {
            calibration.save(newCal);
        } catch (err) {
            return reply(`Could not save: ${err.message}`);
        }
        cal = newCal;
        reply(null);
        io.emit('calibration', cal);
    }

    socket.on('disconnect', () => {
        console.log('User disconnected');
    });
});

const PORT = process.env.PORT || 3002;
server.listen(PORT, () => {
    console.log(`Server running on http://localhost:${PORT}`);
});
