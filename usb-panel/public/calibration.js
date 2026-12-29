// Calibration mode. Uses `socket`, `sliders` and `toggles` from client.js.
const calibrateBtn = document.getElementById("calibrate-btn");
const calibrationMsg = document.getElementById("calibration-msg");
const CALIBRATION_HELP =
  "Switch on one joint at a time. Drag the slider slowly to turn the motor, then save that position with the Set buttons.";

let cal = null;
let calDefaults = null;
let calibrating = false;
let connected = false;
let baseAngle = 90; // tracked by the server

const jointOf = (slider) => slider.id.replace("slider-", "");
const toggleOf = (slider) =>
  document.getElementById(slider.id.replace("slider-", "toggle-"));

function showPosition(slider, angle) {
  slider.value = angle;
  document.getElementById(slider.id.replace("slider-", "val-")).textContent =
    slider.value;
}

function sendSlider(slider) {
  socket.emit(
    calibrating ? "calibrate-move" : "command",
    slider.getAttribute("data-cmd-prefix") + slider.value
  );
}

// While calibrating, a joint's slider can be placed before it is switched on, to
// choose where it starts. The base can't: it would turn when switched on.
const canPreset = (slider) =>
  jointOf(slider) === "gripper" || (calibrating && jointOf(slider) !== "base");

function updateDisabled(slider) {
  const toggle = toggleOf(slider);
  slider.disabled = !(toggle && toggle.checked) && !canPreset(slider);
}

// Limit the sliders to the calibrated range, or open them up while calibrating
function applyRanges() {
  sliders.forEach((slider) => {
    const { min, max } = cal[jointOf(slider)];
    const firmware = calDefaults[jointOf(slider)];
    slider.min = calibrating ? firmware.min : min;
    slider.max = calibrating ? firmware.max : max;
    showPosition(slider, slider.value);
  });
}

function showSavedValues() {
  document.querySelectorAll(".cal-set").forEach((btn) => {
    const { joint, key } = btn.dataset;
    const saved = cal[joint].points?.[key] !== undefined;
    btn.textContent = `${saved ? "✓ " : ""}Set ${key}`;
    btn.classList.toggle("saved", saved);
  });
}

// The firmware has just restarted, so every joint is off
function resetControls() {
  toggles.forEach((toggle) => (toggle.checked = false));
  sliders.forEach((slider) => {
    const joint = jointOf(slider);
    updateDisabled(slider);
    if (joint === "base") showPosition(slider, baseAngle);
    else showPosition(slider, cal[joint].home);
  });
}

// Positions only mean something if the arm is really being driven
function isLive(slider) {
  const toggle = toggleOf(slider);
  if (!connected) {
    calibrationMsg.textContent = "Connect to the arm first.";
  } else if (toggle && !toggle.checked) {
    calibrationMsg.textContent = `Switch on ${jointOf(slider)} first.`;
  } else {
    return true;
  }
  return false;
}

function saveValue(slider, key) {
  const joint = jointOf(slider);
  if (!isLive(slider)) return;
  socket.emit("set-point", joint, key, Number(slider.value), (error, homeLost) => {
    calibrationMsg.textContent = error
      ? `Not saved. ${error}`
      : `✓ Saved ${joint} ${key}.` +
        (homeLost ? " Home is now outside the limits: set home again." : "");
  });
}

function zeroBase(slider) {
  if (!isLive(slider)) return;
  socket.emit("base-zero", (error) => {
    calibrationMsg.textContent = error
      ? `Not saved. ${error}`
      : "✓ This is now the middle of the base. Next, save its min, home and max.";
  });
}

function fixBaseHome(slider) {
  if (!isLive(slider)) return;
  socket.emit("base-at-home", (error) => {
    calibrationMsg.textContent = error || "✓ Base position corrected: it is at home now.";
  });
}

function addButton(parent, text, className, onClick) {
  const btn = document.createElement("button");
  btn.type = "button";
  btn.className = className;
  btn.textContent = text;
  btn.addEventListener("click", onClick);
  parent.appendChild(btn);
  return btn;
}

function buildPanels() {
  sliders.forEach((slider) => {
    const joint = jointOf(slider);
    const panel = document.createElement("div");
    panel.className = "cal-panel";
    const setRow = document.createElement("div");
    setRow.className = "cal-row";
    const keys =
      joint === "gripper" ? ["open", "home", "close"] : ["min", "home", "max"];
    keys.forEach((key) => {
      const btn = addButton(setRow, "", "cal-set", () => saveValue(slider, key));
      btn.dataset.joint = joint;
      btn.dataset.key = key;
    });
    panel.append(setRow);
    if (joint === "base") {
      const baseRow = document.createElement("div");
      baseRow.className = "cal-row";
      addButton(baseRow, "Set 0", "", () => zeroBase(slider));
      addButton(baseRow, "Fix home", "", () => fixBaseHome(slider));
      panel.append(baseRow);
    }
    slider.closest(".control-card").appendChild(panel);
  });
}

calibrateBtn.addEventListener("click", () => {
  calibrating = !calibrating;
  document.body.classList.toggle("calibrating", calibrating);
  calibrateBtn.textContent = calibrating ? "Done" : "Calibrate";
  calibrationMsg.textContent = CALIBRATION_HELP;
  sliders.forEach(updateDisabled);
  const before = [...sliders].map((slider) => slider.value);
  applyRanges();
  // Bring any joint left outside its new limits back inside them
  sliders.forEach((slider, i) => {
    if (connected && !slider.disabled && slider.value !== before[i]) {
      sendSlider(slider);
    }
  });
});

// Joints switch on at their last angle, then move to what the slider shows
sliders.forEach((slider) => {
  const toggle = toggleOf(slider);
  if (toggle) {
    toggle.addEventListener("change", () => {
      if (!toggle.checked) return;
      const prefix = slider.getAttribute("data-cmd-prefix");
      socket.emit(
        calibrating ? "calibrate-move" : "command",
        prefix + slider.value
      );
    });
  }
  // The throttle in client.js can drop the last value of a drag
  slider.addEventListener("change", () => sendSlider(slider));
});

socket.on("gripper-position", (angle) =>
  showPosition(document.getElementById("slider-gripper"), angle)
);

socket.on("base-position", (angle) => {
  baseAngle = angle;
  // Don't pull the slider back while it is being dragged
  const slider = document.getElementById("slider-base");
  if (!slider.matches(":active")) showPosition(slider, angle);
});

socket.on("firmware-mismatch", () => {
  resetControls();
  alert("Connect to the arm first, with the arm sketch uploaded to it.");
});

// The server has switched this joint on and sent it to its initial position
socket.on("joint-on", (joint, angle) => {
  const slider = document.getElementById(`slider-${joint}`);
  const toggle = toggleOf(slider);
  if (toggle) toggle.checked = true;
  slider.disabled = false;
  showPosition(slider, angle);
});

document
  .getElementById("home-btn")
  .addEventListener("click", () => socket.emit("go-home"));

socket.on("status", (msg) => {
  connected = msg.includes("Connected");
  if (cal && connected) resetControls();
});

socket.on("calibration", (newCal) => {
  cal = newCal;
  applyRanges();
  showSavedValues();
});

socket.emit("get-calibration", (savedCal, defaults, savedBaseAngle) => {
  baseAngle = savedBaseAngle;
  cal = savedCal;
  calDefaults = defaults;
  buildPanels();
  applyRanges();
  showSavedValues();
  resetControls();
  calibrateBtn.disabled = false;
});
