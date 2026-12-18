/* Robotic Arm web client (v3)
 *
 * Rules that keep the UI predictable:
 *  1. The page shows the ARDUINO state (server 'state' event), not what was clicked.
 *  2. Every button runs exactly one action, on 'click' only (no touchstart).
 *  3. A button is locked while its own request runs, so a double click cannot run it twice.
 *  4. Manual controls are locked while a sequence or motor test runs. STOP (and Esc) always work.
 */
(() => {
  "use strict";

  const socket = io();
  const $ = (id) => document.getElementById(id);

  /* ---------- Joints (same order as the firmware) ---------- */
  const JOINTS = [
    { key: "base", name: "Base", code: "B", fw: "BASE", on: "STB", off: "SPB", min: 0, max: 180 },
    { key: "shoulder", name: "Shoulder", code: "S", fw: "SHOULDER", on: "STS", off: "SPS", min: 0, max: 180 },
    { key: "elbow", name: "Elbow", code: "E", fw: "ELBOW", on: "STE", off: "SPE", min: 0, max: 180 },
    { key: "pitch", name: "Wrist pitch", code: "WP", fw: "PITCH", on: "STP", off: "SPP", min: 5, max: 175 },
    { key: "roll", name: "Wrist roll", code: "WR", fw: "ROLL", on: "STR", off: "SPR", min: 0, max: 180 },
    { key: "gripper", name: "Gripper", code: "G", fw: "GRIP", on: "STG", off: "SPG", min: 0, max: 180 },
  ];
  const NO_MOVE = 255;
  const MAX_STEPS = 30;
  const MAX_WAIT = 60000;

  /* ---------- App state ---------- */
  let arm = {
    connected: false, ready: false, angles: [90, 90, 90, 90, 90, 90],
    enabled: [false, false, false, false, false, false], speed: 1, mode: "IDLE", seqLen: 0, autoMode: 0,
  };
  let dragging = -1; // index of the slider the user is dragging (its value is not overwritten)
  let speedDragging = false;
  let currentStep = -1;

  const isBusy = () => arm.mode !== "IDLE";
  const canControl = () => arm.ready && !isBusy();

  /* ---------- Server calls ---------- */
  function request(cmd) {
    return new Promise((resolve) => {
      if (!socket.connected) return resolve({ ok: false, error: "NO_SERVER" });
      socket.timeout(8000).emit("request", cmd, (err, res) => resolve(err ? { ok: false, error: "NO_SERVER_REPLY" } : res));
    });
  }

  function batch(cmds) {
    return new Promise((resolve) => {
      if (!socket.connected) return resolve({ ok: false, error: "NO_SERVER" });
      socket.timeout(60000).emit("batch", cmds, (err, res) => resolve(err ? { ok: false, error: "NO_SERVER_REPLY" } : res));
    });
  }

  const ERROR_TEXT = {
    NOT_READY: "The Arduino is not ready yet.",
    NOT_CONNECTED: "Connect to the Arduino first.",
    BUSY: "A sequence or test is running. Press STOP first.",
    TIMEOUT: "The Arduino did not answer.",
    QUEUE_FULL: "Too many commands. Wait a moment.",
    NO_SERVER: "The page lost the server. Is 'npm start' still running?",
    NO_SERVER_REPLY: "The server did not answer.",
    SEQ_EMPTY: "The sequence is empty.",
    EEPROM_EMPTY: "No saved sequence in the Arduino memory.",
    INVALID_COMMAND: "Unknown command.",
    ANOTHER_UPLOAD_RUNNING: "Another upload is running. Wait.",
  };

  function explain(error) {
    if (!error) return "Unknown error";
    for (const [code, text] of Object.entries(ERROR_TEXT)) if (String(error).includes(code)) return text;
    if (String(error).includes("NOT_ENABLED")) return "Turn on this motor first.";
    return String(error);
  }

  // Send one command and show an error if it fails. Superseded slider moves are not errors.
  async function run(cmd, { quiet = false } = {}) {
    const res = await request(cmd);
    if (!res.ok && !res.superseded && !quiet && !String(res.error).startsWith("CANCELLED")) toast(explain(res.error), "error");
    return res;
  }

  // Lock a button while its async action runs (no double run).
  function action(el, fn) {
    el.addEventListener("click", async (e) => {
      e.preventDefault();
      if (el.dataset.running) return;
      el.dataset.running = "1";
      el.classList.add("running");
      try {
        await fn(e);
      } finally {
        delete el.dataset.running;
        el.classList.remove("running");
        render();
      }
    });
  }

  /* ---------- Toasts and log ---------- */
  function toast(text, kind = "info") {
    const t = document.createElement("div");
    t.className = `toast ${kind}`;
    t.textContent = text;
    $("toasts").appendChild(t);
    setTimeout(() => t.classList.add("hide"), 3500);
    setTimeout(() => t.remove(), 4000);
  }

  const logBox = $("log");
  const SLIDER_TRAFFIC = /^(#\d+ )?((B|S|E|WP|WR|G)\d{1,3}|OK (B|S|E|WP|WR|G)\d{1,3}|OK|SPD \d+|OK SPD \d+)$/;

  socket.on("log", ({ kind, text }) => {
    if (!$("log-all").checked && SLIDER_TRAFFIC.test(text)) return;
    const line = document.createElement("div");
    line.className = kind;
    line.textContent = (kind === "out" ? "> " : "") + text;
    logBox.appendChild(line);
    while (logBox.childNodes.length > 300) logBox.removeChild(logBox.firstChild);
    logBox.scrollTop = logBox.scrollHeight;
  });
  $("btn-clear-log").addEventListener("click", () => (logBox.innerHTML = ""));
  $("cmd-form").addEventListener("submit", async (e) => {
    e.preventDefault();
    const input = $("cmd-input");
    const cmd = input.value.trim();
    if (!cmd) return;
    input.value = "";
    await run(cmd);
  });

  /* ---------- Connection ---------- */
  const portSelect = $("port-select");
  const connectBtn = $("connect-btn");

  socket.on("ports-list", (ports) => {
    const old = portSelect.value;
    portSelect.innerHTML = '<option value="" disabled selected>Select COM Port</option>';
    for (const p of ports) {
      const o = document.createElement("option");
      o.value = p.path;
      o.textContent = `${p.path} ${p.manufacturer}`.trim();
      portSelect.appendChild(o);
    }
    if ([...portSelect.options].some((o) => o.value === old)) portSelect.value = old;
  });

  $("refresh-btn").addEventListener("click", () => socket.emit("refresh-ports"));

  socket.on("status", (s) => {
    const el = $("status");
    el.textContent = s.text;
    el.className = `status ${s.level}`;
    if (s.level === "error") toast(s.text, "error");
  });

  connectBtn.addEventListener("click", () => {
    if (arm.connected) return socket.emit("disconnect-port");
    if (!portSelect.value) return toast("Select a COM port first.", "error");
    socket.emit("connect-port", portSelect.value);
  });

  socket.on("disconnect", () => {
    $("status").textContent = "Server connection lost";
    $("status").className = "status error";
    arm = { ...arm, connected: false, ready: false };
    render();
  });
  socket.on("connect", () => socket.emit("refresh-ports"));

  /* ---------- Arm state from the server ---------- */
  socket.on("state", (s) => {
    const wasBusy = isBusy();
    arm = s;
    if (wasBusy && !isBusy()) currentStep = -1;
    render();
  });

  socket.on("event", (evt) => {
    let m = evt.match(/^PLAY STEP (\d+) (\d+)/);
    if (m) {
      currentStep = Number(m[1]) - 1;
      renderStepHighlight();
    }
    if (/^PLAY (DONE|STOPPED)/.test(evt)) {
      currentStep = -1;
      renderStepHighlight();
      toast(evt.includes("DONE") ? "Sequence finished." : "Sequence stopped.");
    }
    m = evt.match(/^TEST (START|DONE) (\w+)/);
    if (m) setTestRow(m[2], m[1] === "START" ? "moving" : "ask");
    if (evt === "TEST STOPPED") stopTestRows();
    if (evt.startsWith("STEP ") && loadingSteps) {
      const n = evt.split(" ").slice(2).map(Number); // STEP i b s e p r g w
      if (n.length === 7) loadingSteps.push({ a: n.slice(0, 6), w: n[6] });
    }
    if (evt.startsWith("WARN")) toast(evt.slice(5), "error");
  });

  /* ---------- Joint cards ---------- */
  const jointEls = [];
  const cards = $("joint-cards");

  JOINTS.forEach((j, i) => {
    const card = document.createElement("section");
    card.className = "control-card";
    card.innerHTML = `
      <div class="card-header">
        <h2>${j.name}</h2>
        <div class="toggle-switch">
          <input type="checkbox" id="toggle-${j.key}" aria-label="${j.name} motor on" />
          <label for="toggle-${j.key}"></label>
        </div>
      </div>
      <div class="slider-container">
        <input type="range" min="${j.min}" max="${j.max}" value="90" class="slider" id="slider-${j.key}" aria-label="${j.name} angle" />
        <div class="value-display"><span id="val-${j.key}">90</span>°</div>
      </div>`;
    if (j.key === "gripper") {
      const g = document.createElement("div");
      g.className = "btn-group";
      g.innerHTML = `
        <button type="button" class="control-btn needs-idle" id="btn-grip-open">Open</button>
        <button type="button" class="control-btn needs-idle" id="btn-grip-close">Close</button>`;
      card.appendChild(g);
    }
    cards.appendChild(card);

    const toggle = card.querySelector(`#toggle-${j.key}`);
    const slider = card.querySelector(`#slider-${j.key}`);
    const value = card.querySelector(`#val-${j.key}`);
    jointEls.push({ toggle, slider, value });

    toggle.addEventListener("change", async () => {
      const want = toggle.checked;
      toggle.disabled = true;
      await run(want ? j.on : j.off);
      toggle.disabled = false;
      render(); // shows the real state from the Arduino
    });

    // Send while dragging; the server keeps only the newest value per joint.
    const startDrag = () => (dragging = i);
    const endDrag = () => {
      if (dragging === i) dragging = -1;
      render();
    };
    slider.addEventListener("pointerdown", startDrag);
    slider.addEventListener("pointerup", endDrag);
    slider.addEventListener("pointercancel", endDrag);
    slider.addEventListener("blur", endDrag);
    slider.addEventListener("input", () => {
      value.textContent = slider.value;
      if (canControl() && arm.enabled[i]) run(`${j.code}${slider.value}`);
    });
    slider.addEventListener("change", () => {
      if (canControl() && arm.enabled[i]) run(`${j.code}${slider.value}`);
      endDrag();
    });
  });

  action($("btn-grip-open"), () => run("M1"));
  action($("btn-grip-close"), () => run("M2"));

  /* ---------- Top bar ---------- */
  action($("btn-all-on"), () => run("STA"));
  action($("btn-all-off"), async () => {
    if (!confirm("Turn off all motors? The arm can fall down when the motors have no power.")) return;
    await run("SPA");
  });
  action($("btn-home"), () => run("HOME"));
  $("btn-stop").addEventListener("click", stop);
  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape") {
      e.preventDefault();
      stop();
    }
  });
  function stop() {
    run("STOP", { quiet: !arm.ready });
  }

  const speedSlider = $("speed-slider");
  speedSlider.addEventListener("pointerdown", () => (speedDragging = true));
  speedSlider.addEventListener("input", () => ($("speed-val").textContent = speedSlider.value));
  speedSlider.addEventListener("change", async () => {
    speedDragging = false;
    await run(`SPD ${speedSlider.value}`);
    render();
  });

  /* ---------- Sequence ---------- */
  let sequence = loadLocal();
  let loadingSteps = null;
  const seqList = $("sequence-list");

  function loadLocal() {
    try {
      const s = JSON.parse(localStorage.getItem("arm-sequence") || "[]");
      return Array.isArray(s) ? s.filter(validStep).slice(0, MAX_STEPS) : [];
    } catch (e) {
      return [];
    }
  }
  function saveLocal() {
    try {
      localStorage.setItem("arm-sequence", JSON.stringify(sequence));
    } catch (e) {
      /* storage blocked: the list still works for this page */
    }
  }
  function validStep(s) {
    return (
      s && Array.isArray(s.a) && s.a.length === 6 &&
      s.a.every((v) => Number.isInteger(v) && ((v >= 0 && v <= 180) || v === NO_MOVE)) &&
      s.a.some((v) => v !== NO_MOVE) &&
      Number.isInteger(s.w) && s.w >= 0 && s.w <= MAX_WAIT
    );
  }
  const clampWait = (v) => Math.max(0, Math.min(MAX_WAIT, parseInt(v, 10) || 0));

  function stepText(step) {
    return step.a.map((v, i) => (v === NO_MOVE ? null : `${JOINTS[i].code}${v}`)).filter(Boolean).join("  ");
  }

  function renderSequence() {
    saveLocal();
    $("seq-count").textContent = `${sequence.length} / ${MAX_STEPS} steps`;
    seqList.innerHTML = "";
    if (!sequence.length) {
      seqList.innerHTML = '<div class="empty-state">No steps. Move the arm, then click "+ Save position".</div>';
      return;
    }
    sequence.forEach((step, index) => {
      const row = document.createElement("div");
      row.className = "sequence-item";
      row.dataset.index = index;

      const num = document.createElement("span");
      num.className = "step-num";
      num.textContent = index + 1;

      const txt = document.createElement("span");
      txt.className = "step-text";
      txt.textContent = stepText(step);

      const wait = document.createElement("input");
      wait.type = "number";
      wait.min = 0;
      wait.max = MAX_WAIT;
      wait.step = 100;
      wait.value = step.w;
      wait.className = "step-wait";
      wait.title = "Wait after this step (ms)";
      wait.addEventListener("change", () => {
        step.w = clampWait(wait.value);
        wait.value = step.w;
        saveLocal();
      });

      const mk = (label, title, cls, fn) => {
        const b = document.createElement("button");
        b.type = "button";
        b.className = `mini-btn ${cls}`;
        b.textContent = label;
        b.title = title;
        b.addEventListener("click", fn);
        return b;
      };
      const go = mk("Go", "Move the arm to this step", "needs-idle", () => goToStep(step));
      const up = mk("↑", "Move up", "", () => moveStep(index, -1));
      const down = mk("↓", "Move down", "", () => moveStep(index, 1));
      const del = mk("✕", "Delete step", "", () => {
        sequence.splice(index, 1);
        renderSequence();
        render();
      });
      up.disabled = index === 0;
      down.disabled = index === sequence.length - 1;

      row.append(num, txt, wait, document.createTextNode("ms"), go, up, down, del);
      seqList.appendChild(row);
    });
    renderStepHighlight();
  }

  function renderStepHighlight() {
    seqList.querySelectorAll(".sequence-item").forEach((el) => el.classList.toggle("active", Number(el.dataset.index) === currentStep));
  }

  function moveStep(i, d) {
    const j = i + d;
    if (j < 0 || j >= sequence.length) return;
    [sequence[i], sequence[j]] = [sequence[j], sequence[i]];
    renderSequence();
    render();
  }

  async function goToStep(step) {
    if (!canControl()) return;
    const cmds = [];
    step.a.forEach((v, i) => {
      if (v === NO_MOVE) return;
      if (!arm.enabled[i]) cmds.push(JOINTS[i].on);
      cmds.push(`${JOINTS[i].code}${v}`);
    });
    const res = await batch(cmds);
    if (!res.ok) toast(explain(res.error), "error");
  }

  action($("btn-save-pos"), () => {
    if (sequence.length >= MAX_STEPS) return toast(`The Arduino can keep ${MAX_STEPS} steps at most.`, "error");
    const a = JOINTS.map((_, i) => (arm.enabled[i] ? arm.angles[i] : NO_MOVE));
    if (a.every((v) => v === NO_MOVE)) return toast("Turn on at least one motor first.", "error");
    sequence.push({ a, w: clampWait($("step-wait").value) });
    renderSequence();
    toast(`Step ${sequence.length} saved.`);
  });

  $("btn-clear-seq").addEventListener("click", () => {
    if (!sequence.length || !confirm("Delete all steps in the list?")) return;
    sequence = [];
    renderSequence();
    render();
  });

  const seqCommands = () => ["SEQCLR", ...sequence.map((s) => `SEQADD ${s.a.join(" ")} ${s.w}`)];

  action($("btn-play-seq"), async () => {
    if (!sequence.length) return toast("Save some steps first.", "error");
    const times = Math.max(0, Math.min(60000, parseInt($("repeat-count").value, 10) || 0));
    const res = await batch([...seqCommands(), `SEQPLAY ${times}`]);
    if (!res.ok) toast("Play failed: " + explain(res.error), "error");
  });

  action($("btn-save-arduino"), async () => {
    const auto = $("auto-mode").value;
    if (!sequence.length && auto !== "0") return toast("Save some steps first.", "error");
    const res = await batch([...seqCommands(), "SEQSAVE", `SEQAUTO ${auto}`]);
    if (res.ok) toast(`Saved ${sequence.length} steps in the Arduino memory.`, "ok");
    else toast("Save failed: " + explain(res.error), "error");
  });

  action($("btn-load-arduino"), async () => {
    if (sequence.length && !confirm("Replace the list with the sequence from the Arduino memory?")) return;
    loadingSteps = [];
    const res = await batch(["SEQLOAD", "SEQLIST"]);
    const steps = loadingSteps.filter(validStep);
    loadingSteps = null;
    if (!res.ok) return toast("Load failed: " + explain(res.error), "error");
    sequence = steps;
    $("auto-mode").value = String(arm.autoMode);
    renderSequence();
    toast(`Loaded ${steps.length} steps from the Arduino.`, "ok");
  });

  /* ---------- Motor test ---------- */
  const testRows = {};
  JOINTS.forEach((j) => {
    const row = document.createElement("div");
    row.className = "test-row";
    row.innerHTML = `
      <span class="test-name">${j.name}</span>
      <span class="test-state">Not tested</span>
      <button type="button" class="mini-btn ok" title="It moved" hidden>✓</button>
      <button type="button" class="mini-btn bad" title="It did not move" hidden>✕</button>
      <button type="button" class="mini-btn test-btn needs-idle">Test</button>`;
    const [state, yes, no, btn] = [row.querySelector(".test-state"), ...row.querySelectorAll("button")];
    const mark = (good) => {
      state.textContent = good ? "Working" : "Not moving: check wire and power";
      state.className = `test-state ${good ? "good" : "bad"}`;
      yes.hidden = no.hidden = true;
    };
    yes.addEventListener("click", () => mark(true));
    no.addEventListener("click", () => mark(false));
    action(btn, () => run(`TEST ${j.code}`));
    $("test-list").appendChild(row);
    testRows[j.fw] = { state, yes, no };
  });

  function setTestRow(fw, phase) {
    const r = testRows[fw];
    if (!r) return;
    r.state.textContent = phase === "moving" ? "Moving..." : "Moved?";
    r.state.className = `test-state ${phase}`;
    r.yes.hidden = r.no.hidden = phase === "moving";
  }
  function stopTestRows() {
    Object.values(testRows).forEach((r) => {
      if (r.state.classList.contains("moving")) {
        r.state.textContent = "Stopped";
        r.state.className = "test-state";
      }
    });
  }
  action($("btn-test-all"), () => run("TEST"));

  /* ---------- Render: page = Arduino state ---------- */
  function render() {
    const control = canControl();

    JOINTS.forEach((j, i) => {
      const { toggle, slider, value } = jointEls[i];
      toggle.checked = !!arm.enabled[i];
      toggle.disabled = !control;
      slider.disabled = !control || !arm.enabled[i];
      if (dragging !== i) {
        slider.value = arm.angles[i];
        value.textContent = arm.angles[i];
      }
    });

    document.querySelectorAll(".needs-idle").forEach((el) => {
      if (!el.dataset.running) el.disabled = !control;
    });
    $("btn-save-pos").disabled = !control || sequence.length >= MAX_STEPS;
    $("btn-play-seq").disabled = !control || !sequence.length;

    if (!speedDragging) {
      speedSlider.value = arm.speed;
      $("speed-val").textContent = arm.speed;
    }
    speedSlider.disabled = !arm.ready;
    $("btn-stop").disabled = !arm.ready;

    connectBtn.textContent = arm.connected ? "Disconnect" : "Connect";
    portSelect.disabled = arm.connected;

    const badge = $("mode-badge");
    badge.hidden = !isBusy();
    badge.textContent = arm.mode === "PLAYING" ? "Playing sequence" : arm.mode === "TESTING" ? "Testing motors" : "";

    const autoText = ["do nothing", "play once", "loop forever"][arm.autoMode] || "-";
    $("arduino-memory").textContent = arm.ready
      ? `Arduino memory: ${arm.seqLen} steps in RAM, at power-up: ${autoText}. Firmware ${arm.firmware || "?"}.`
      : "Arduino memory: not connected";
  }

  /* ---------- Start ---------- */
  renderSequence();
  render();
})();
