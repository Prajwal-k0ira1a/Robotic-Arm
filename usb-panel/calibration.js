// Per-joint calibration: stores safe limits and clamps commands to them.
const fs = require('fs');
const path = require('path');

const FILE = path.join(__dirname, 'calibration.json');

const PREFIXES = { B: 'base', S: 'shoulder', E: 'elbow', WP: 'pitch', WR: 'roll', G: 'gripper' };

// The base is a 360° servo that can only be run for a time, so it also has
// plusMs/minusMs: how long it takes to turn 90° in each direction.
const TIMES = ['plusMs', 'minusMs'];

// Same ranges the firmware enforces, i.e. "not calibrated yet".
// home is the initial position each joint takes when the arm connects.
const DEFAULTS = {
    base: { min: 0, home: 90, max: 180, plusMs: 750, minusMs: 750 },
    shoulder: { min: 0, home: 90, max: 180 },
    elbow: { min: 0, home: 90, max: 180 },
    pitch: { min: 5, home: 90, max: 175 },
    roll: { min: 0, home: 90, max: 180 },
    gripper: { min: 0, home: 40, open: 150, close: 40, max: 180 },
};

// Returns an error message, or null if the calibration is usable.
function validate(cal) {
    for (const [joint, defaults] of Object.entries(DEFAULTS)) {
        const c = cal && cal[joint];
        if (!c) return `${joint}: missing`;
        for (const key of Object.keys(defaults)) {
            if (TIMES.includes(key)) {
                if (!Number.isInteger(c[key]) || c[key] < 50 || c[key] > 4500) {
                    return `${joint}: ${key} must be from 50 to 4500`;
                }
                continue;
            }
            if (!Number.isInteger(c[key]) || c[key] < 0 || c[key] > 180) {
                return `${joint}: ${key} must be a whole number from 0 to 180`;
            }
            if (c[key] < c.min || c[key] > c.max) {
                return `${joint}: ${key} (${c[key]}°) is outside ${c.min}°-${c.max}°`;
            }
        }
    }
    return null;
}

function load() {
    if (!fs.existsSync(FILE)) return structuredClone(DEFAULTS);
    // Fail loudly: silently falling back to the full range could damage the arm.
    const cal = JSON.parse(fs.readFileSync(FILE, 'utf8'));
    // Files saved by an older version can lack newer values
    for (const joint of Object.keys(DEFAULTS)) cal[joint] = { ...DEFAULTS[joint], ...cal[joint] };
    const error = validate(cal);
    if (error) throw new Error(`calibration.json: ${error}`);
    return cal;
}

function save(cal) {
    fs.writeFileSync(FILE, JSON.stringify(cal, null, 2) + '\n');
}

// Positions the user saves, per joint. The gripper's limits are its two ends.
const pointKeys = (joint) => (joint === 'gripper' ? ['open', 'home', 'close'] : ['min', 'home', 'max']);

// Returns a new calibration with one saved position. Saving works in any order:
// the limits apply once both ends are saved, and the ends may be swapped.
function setPoint(cal, joint, key, angle) {
    const next = structuredClone(cal);
    const c = next[joint];
    c.points = { ...c.points, [key]: angle };
    const [a, , b] = pointKeys(joint).map((k) => c.points[k]);
    c.min = DEFAULTS[joint].min;
    c.max = DEFAULTS[joint].max;
    if (a !== undefined && b !== undefined) {
        c.min = Math.min(a, b);
        c.max = Math.max(a, b);
    }
    // A home outside the limits has to be saved again
    if (c.points.home < c.min || c.points.home > c.max) delete c.points.home;
    for (const k of joint === 'gripper' ? ['home', 'open', 'close'] : ['home']) {
        c[k] = Math.min(c.max, Math.max(c.min, c.points[k] ?? c[k]));
    }
    return next;
}

function clearPoints(cal, joint) {
    const next = structuredClone(cal);
    next[joint] = { ...next[joint], min: DEFAULTS[joint].min, max: DEFAULTS[joint].max, points: {} };
    return next;
}

function parseMove(cmd) {
    const match = /^(WP|WR|B|S|E|G)(\d{1,3})$/.exec(cmd);
    return match && { prefix: match[1], joint: PREFIXES[match[1]], angle: Number(match[2]) };
}

// Turns a UI command into the one to send, kept within the calibrated limits.
function applyLimits(cmd, cal) {
    if (cmd === 'M1') return `G${cal.gripper.open}`;
    if (cmd === 'M2') return `G${cal.gripper.close}`;
    const move = parseMove(cmd);
    if (!move) return cmd;
    const { min, max } = cal[move.joint];
    return `${move.prefix}${Math.min(max, Math.max(min, move.angle))}`;
}

// Signed run time that turns the base by this many degrees
function baseRunMs(degrees, cal) {
    return Math.round((degrees * (degrees > 0 ? cal.base.plusMs : cal.base.minusMs)) / 90);
}

module.exports = { DEFAULTS, pointKeys, setPoint, clearPoints, validate, load, save, parseMove, applyLimits, baseRunMs };
