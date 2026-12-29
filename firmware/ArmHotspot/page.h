// The control page. It uses no outside files: the hotspot has no internet.
#pragma once
const char PAGE[] = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robotic Arm</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#000;color:#fff;font:16px/1.4 system-ui,sans-serif}
main{max-width:1000px;margin:auto;padding:16px}
header{position:sticky;top:0;z-index:1;background:#000;border-bottom:1px solid #333;padding:12px 16px}
header div{max-width:968px;margin:auto;display:flex;flex-wrap:wrap;gap:10px;align-items:center}
h1{font-size:20px;margin:0;flex:1 1 130px}
#status{flex:1 0 100%;font-size:14px;color:#ff8a80}
#status.ok{color:#69f08b}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:14px}
.card{background:#101010;border:1px solid #333;padding:16px}
.top,.row{display:flex;align-items:center;gap:12px}
h2{margin:0;font-size:17px;flex:1}
.angle{font:bold 18px ui-monospace,monospace;min-width:52px;text-align:right}
button{font:inherit;font-weight:600;background:#000;color:#fff;border:1px solid #666;padding:12px 16px;min-height:46px;cursor:pointer}
button[aria-pressed=true]{background:#fff;color:#000}
button:disabled,input:disabled{opacity:.35}
button:focus-visible,input:focus-visible{outline:3px solid #6aa9ff;outline-offset:2px}
.stop{background:#a3201a;border-color:#a3201a}
.row{margin-top:10px}.row button{flex:1}
input{width:100%;height:44px;margin:14px 0 0;accent-color:#fff;touch-action:pan-y}
</style>
</head>
<body>
<header><div>
  <h1>Robotic Arm</h1>
  <button id="home">Home</button>
  <button id="glove" aria-pressed="false">Glove: off</button>
  <button id="off" class="stop">All off</button>
  <span id="status" role="status">Connecting...</span>
</div></header>
<main><div class="grid" id="grid"></div></main>
<script>
const $ = (id) => document.getElementById(id);
const BASE = 0, GRIPPER = 5;
const MODES = [' (shoulder + elbow)', ' (wrist pitch + base)'];
let ui = [], queue = new Map(), lastTouch = [];

function button(parent, text, onClick) {
  const b = document.createElement('button');
  b.textContent = text;
  b.onclick = onClick;
  parent.append(b);
  return b;
}

function build(config) {
  ui = config.joints.map((c, j) => {
    const card = document.createElement('section'), top = document.createElement('div');
    card.className = 'card'; top.className = 'top';
    const title = document.createElement('h2'), angle = document.createElement('span');
    title.textContent = c.label; angle.className = 'angle';
    top.append(title, angle);
    const slider = document.createElement('input');
    Object.assign(slider, { type: 'range', min: c.min, max: c.max, value: c.home });
    slider.setAttribute('aria-label', c.label);
    slider.oninput = () => move(j, Number(slider.value));
    let toggle = null;
    if (j !== GRIPPER) toggle = button(top, 'Off', () => send('on' + j, `cmd=on&j=${j}&v=${toggle.getAttribute('aria-pressed') === 'true' ? 0 : 1}`));
    card.append(top, slider);
    const row = document.createElement('div');
    row.className = 'row';
    if (j === GRIPPER) {
      button(row, 'Open', () => move(j, config.open));
      button(row, 'Close', () => move(j, config.close));
    }
    if (j === BASE) button(row, 'Fix home', () => {
      if (confirm('Is the base at its real home position now?')) send('basehome', 'cmd=basehome');
    });
    if (row.children.length) card.append(row);
    if (!c.disabled) $('grid').append(card);
    return { slider, angle, toggle };
  });
}

function move(j, value) {
  lastTouch[j] = Date.now();
  ui[j].slider.value = value;
  ui[j].angle.textContent = value + '\u00b0';
  send('move' + j, `cmd=move&j=${j}&v=${value}`);
}

function show(state) {
  state.joints.forEach((s, j) => {
    const { slider, angle, toggle } = ui[j];
    if (toggle) {
      toggle.textContent = s.on ? 'On' : 'Off';
      toggle.setAttribute('aria-pressed', s.on);
      slider.disabled = !s.on;
    }
    // Don't pull a slider back while it is being used
    if (Date.now() - (lastTouch[j] || 0) > 1000) {
      slider.value = s.angle;
      angle.textContent = s.angle + '\u00b0';
    }
  });
  $('glove').setAttribute('aria-pressed', state.glove);
  $('glove').textContent = 'Glove: ' + (state.glove ? 'on' : 'off');
  const glove = ['Glove: no signal', 'Glove ready: push its BOOT button', 'Glove is moving the arm', 'Glove connected, but its MPU sensor is not'][state.gloveState]
    + (state.gloveState === 1 || state.gloveState === 2 ? MODES[state.mode] || '' : '');
  setStatus(true, state.homing ? 'Going home...' : state.glove ? glove : 'Connected');
}

function setStatus(ok, text) {
  $('status').className = ok ? 'ok' : '';
  $('status').textContent = text;
}

let ws = null, ready = false, lastSeen = 0, lastUp = 0, retry = 0, notice = '', noticeEnd = 0;
// esp_reset_reason()
const RESET = { 1: 'its power was cut', 4: 'its program crashed', 5: 'its program hung', 6: 'its program hung', 7: 'its program hung', 9: 'its supply voltage was too low' };

function connect() {
  if (ws) { ws.onopen = ws.onmessage = ws.onclose = null; ws.close(); }
  clearTimeout(retry);
  ready = false;
  lastSeen = Date.now();
  ws = new WebSocket('ws://' + location.host + '/ws');
  ws.onopen = () => ws.send('config');
  ws.onmessage = (e) => {
    const data = JSON.parse(e.data);
    if ('open' in data) { if (!ui.length) build(data); return; }
    if (!ui.length) return;
    lastSeen = Date.now();
    ready = true;
    if (data.up < lastUp) {
      notice = 'The arm board restarted: ' + (RESET[data.reset] || 'reason ' + data.reset);
      noticeEnd = Date.now() + 20000;
    }
    lastUp = data.up;
    show(data);
    if (Date.now() < noticeEnd) setStatus(false, notice);
  };
  ws.onclose = () => { lost(); retry = setTimeout(connect, 300); };
}

function lost() {
  ready = false;
  queue.clear();
  setStatus(false, 'Connection lost. Reconnecting...');
}

// Only the newest angle for each joint. Other commands go out at once.
function send(key, query) {
  if (!ready) return lost();
  if (key === 'off') queue.clear();
  if (key.startsWith('move')) queue.set(key, query);
  else { flush(); ws.send(query); }
}
function flush() {
  if (ready) queue.forEach((query) => ws.send(query));
  queue.clear();
}
setInterval(flush, 50);
setInterval(() => { if (ready) ws.send('alive'); }, 1000);
// The arm reports twice each second. Silence means that the connection is dead.
setInterval(() => { if (Date.now() - lastSeen > 3000) { lost(); connect(); } }, 500);

$('home').onclick = () => { if (confirm('Move all joints to home? Keep hands away.')) send('home', 'cmd=home'); };
$('glove').onclick = () => send('glove', 'cmd=glove&v=' + ($('glove').getAttribute('aria-pressed') === 'true' ? 0 : 1));
$('off').onclick = () => send('off', 'cmd=off');
connect();
</script>
</body>
</html>
)HTML";
