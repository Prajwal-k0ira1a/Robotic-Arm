// Copies calibration.json into the ESP32 sketch. Run after each calibration,
// then upload ArmHotspot.ino again: npm run calibration:export
const fs = require('fs');
const path = require('path');
const calibration = require('../usb-panel/calibration');

const cal = calibration.load();
const rows = [
    ['base', 'Base', 'STB', 'SPB', 'BT'],
    ['shoulder', 'Shoulder', 'STS', 'SPS', 'S'],
    ['elbow', 'Elbow', 'STE', 'SPE', 'E'],
    ['pitch', 'Wrist pitch', 'STP', 'SPP', 'WP'],
    ['roll', 'Wrist roll', 'STR', 'SPR', 'WR'],
    ['gripper', 'Gripper', '', '', 'G'],
].map(([key, label, on, off, move]) => {
    const { min, home, max } = cal[key];
    return `  {"${label}", "${on}", "${off}", "${move}", ${min}, ${home}, ${max}},`;
});
fs.writeFileSync(path.join(__dirname, '../firmware/ArmHotspot/calibration_data.h'), `// Made by make_calibration.js from calibration.json. Do not edit.
#pragma once
#include "ArmLink.h"

// label, on, off, move, min, home, max
const JointConfig JOINT_CONFIG[JOINTS] = {
${rows.join('\n')}
};
const int GRIPPER_OPEN = ${cal.gripper.open};
const int GRIPPER_CLOSE = ${cal.gripper.close};
const int BASE_PLUS_MS = ${cal.base.plusMs};    // Time to turn 90 degrees
const int BASE_MINUS_MS = ${cal.base.minusMs};
`);
console.log('Wrote calibration_data.h');
