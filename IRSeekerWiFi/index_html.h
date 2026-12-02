// Web page served by IRSeekerWiFi (kept out of the .ino so the Arduino
// prototype generator does not parse the JavaScript).
#pragma once
#include <Arduino.h>

const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>IR Seeker</title>
<style>
  * { box-sizing:border-box; }
  body { font-family:sans-serif; background:#1e1f24; color:#eee; margin:0; padding:12px;
         user-select:none; -webkit-user-select:none; }
  h1 { font-size:1.3em; margin:4px 0 12px; text-align:center; }
  .wrap { display:flex; flex-wrap:wrap; gap:16px; justify-content:center; }
  .col { display:flex; flex-direction:column; align-items:center; gap:10px; }
  .modes { display:flex; gap:8px; }
  .modes button { width:110px; height:44px; background:#3a3d46; }
  .modes button.sel { background:#3b6fd8; }
  .modes #seek.sel { background:#1f9d55; }
  .pad { display:grid; grid-template-columns:repeat(3, 76px); grid-template-rows:repeat(3, 76px);
         gap:8px; touch-action:none; }
  button { font-size:1em; border:none; border-radius:12px; background:#3b6fd8; color:#fff; }
  .pad button:active, .pad button.on { background:#6c9cff; }
  #stop { background:#c0392b; grid-column:2; grid-row:2; }
  #f { grid-column:2; grid-row:1; } #l { grid-column:1; grid-row:2; }
  #r { grid-column:3; grid-row:2; } #b { grid-column:2; grid-row:3; }
  input[type=range] { width:240px; }
  .sliders { display:flex; flex-direction:column; align-items:center; gap:2px; }
  .sliders label { margin-top:6px; }
  #info { font-family:monospace; font-size:0.9em; color:#bbb; text-align:center; line-height:1.5; }
  .term { width:min(720px, 100%); display:flex; flex-direction:column; gap:6px; }
  #log { background:#0d0e11; color:#cfe8cf; font:12px/1.35 Menlo, Consolas, monospace; height:340px;
         overflow:auto; padding:8px; margin:0; border-radius:8px; white-space:pre-wrap;
         user-select:text; -webkit-user-select:text; touch-action:auto; }
  .row { display:flex; gap:6px; flex-wrap:wrap; }
  .row button { padding:6px 10px; background:#3a3d46; font:12px monospace; }
  #cmd { flex:1; min-width:120px; background:#0d0e11; color:#eee; border:1px solid #444;
         border-radius:6px; padding:6px; font:13px monospace; }
  label { font-size:0.85em; color:#aaa; }
</style>
</head>
<body>
<h1>IR Seeker</h1>
<div class="wrap">
  <div class="col">
    <div class="modes">
      <button id="manual" class="sel">Manual</button>
      <button id="seek">Seek IR</button>
    </div>
    <svg id="compass" width="200" height="200" viewBox="-100 -100 200 200">
      <circle r="92" fill="#15161a" stroke="#444" stroke-width="2"/>
      <g id="ticks"></g>
      <rect x="-14" y="-20" width="28" height="40" rx="6" fill="#3a3d46"/>
      <polygon points="0,-30 -8,-18 8,-18" fill="#888"/>
      <g id="needle" visibility="hidden">
        <line x1="0" y1="0" x2="0" y2="-80" stroke="#f5a623" stroke-width="5" stroke-linecap="round"/>
        <circle cy="-80" r="8" fill="#f5a623"/>
      </g>
    </svg>
    <div id="info">waiting...</div>
    <div class="pad">
      <button id="f" data-d="f">&#9650;<br>Fwd</button>
      <button id="l" data-d="l">&#10226;<br>Left</button>
      <button id="stop" data-d="s">STOP</button>
      <button id="r" data-d="r">&#10227;<br>Right</button>
      <button id="b" data-d="b">&#9660;<br>Back</button>
    </div>
    <div class="sliders">
      <label>Drive speed <span id="drvV">185</span></label>
      <input id="drv" type="range" min="40" max="255" value="185">
      <label>Turn speed <span id="trnV">170</span></label>
      <input id="trn" type="range" min="40" max="255" value="170">
      <label>Dead zone &plusmn;<span id="dzV">5</span>&deg; <small>(0 = always steering)</small></label>
      <input id="dz" type="range" min="0" max="25" value="5">
    </div>
  </div>
  <div class="term">
    <pre id="log"></pre>
    <div class="row">
      <input id="cmd" placeholder="command (Enter alone = Enter)" autocomplete="off" autocapitalize="off">
      <button id="send">Send</button>
    </div>
    <div class="row" id="quick"></div>
    <label><input type="checkbox" id="autoscroll" checked> autoscroll</label>
  </div>
</div>
<script>
const $ = id => document.getElementById(id);
const logEl = $('log'), cmdEl = $('cmd');
let dir = 's', timer = null, next = 0, boot = null;

// Compass ticks: 8 receivers, R5 at the front
const ticks = $('ticks');
['R5','R6','R7','R8','R1','R2','R3','R4'].forEach((n, i) => {
  const a = i * 45 * Math.PI / 180, x = Math.sin(a), y = -Math.cos(a);
  ticks.insertAdjacentHTML('beforeend',
    `<line x1="${x*84}" y1="${y*84}" x2="${x*92}" y2="${y*92}" stroke="#666" stroke-width="2"/>` +
    `<text x="${x*70}" y="${y*70+4}" fill="#777" font-size="11" text-anchor="middle">${n}</text>`);
});

// ---- sliders (values live on the robot; the first poll loads them) ----
const sliders = { drv:'drive', trn:'turn', dz:'dz' };
let slidersLoaded = false;
Object.entries(sliders).forEach(([id, param]) => {
  $(id).oninput = () => { $(id + 'V').textContent = $(id).value; fetch(`/set?${param}=${$(id).value}`); };
});
function loadSliders(s) {
  if (slidersLoaded) return;
  slidersLoaded = true;
  [['drv', s.drv], ['trn', s.trn], ['dz', s.dz]].forEach(([id, v]) => { $(id).value = v; $(id + 'V').textContent = v; });
}

// ---- manual driving ----
function send(d) {
  const sp = (d === 'l' || d === 'r') ? $('trn').value : $('drv').value;
  fetch('/cmd?d=' + d + '&s=' + sp).catch(() => {});
}
function start(d) {
  if (dir === d) return;
  dir = d; send(d);
  clearInterval(timer);
  if (d !== 's') timer = setInterval(() => send(dir), 200);
}
function stop() { clearInterval(timer); timer = null; dir = 's'; send('s'); }

document.querySelectorAll('.pad button').forEach(btn => {
  const d = btn.dataset.d;
  btn.addEventListener('pointerdown', e => { e.preventDefault(); btn.classList.add('on'); d === 's' ? stop() : start(d); });
  ['pointerup', 'pointerleave', 'pointercancel'].forEach(ev =>
    btn.addEventListener(ev, () => { if (btn.classList.contains('on')) { btn.classList.remove('on'); stop(); } }));
});

const keys = { ArrowUp:'f', w:'f', ArrowDown:'b', s:'b', ArrowLeft:'l', a:'l', ArrowRight:'r', d:'r' };
document.addEventListener('keydown', e => {
  if (e.target === cmdEl) return;
  if (e.key === ' ') { e.preventDefault(); stop(); return; }
  const d = keys[e.key]; if (d) { e.preventDefault(); start(d); }
});
document.addEventListener('keyup', e => { if (e.target !== cmdEl && keys[e.key]) stop(); });
window.addEventListener('blur', () => { if (dir !== 's') stop(); });

// ---- mode ----
$('manual').onclick = () => fetch('/mode?m=manual');
$('seek').onclick   = () => fetch('/mode?m=seek');

// ---- terminal ----
function term(text) { fetch('/term?c=' + encodeURIComponent(text)); }
function sendCmd() { term(cmdEl.value); cmdEl.value = ''; }
$('send').onclick = sendCmd;
cmdEl.addEventListener('keydown', e => { if (e.key === 'Enter') { e.preventDefault(); sendCmd(); } });
[['h','heading'],['b','bars'],['x','pause'],['t','guided test'],['c','calibrate'],
 ['i','idle check'],['g','gains'],['?','help'],['','Enter'],['s','skip'],['q','quit']].forEach(([c, label]) => {
  const b = document.createElement('button');
  b.textContent = (c ? c + ' ' : '') + label;
  b.onclick = () => term(c);
  $('quick').appendChild(b);
});

const MAX_LOG = 60000;
function appendLog(t) {
  if (!t) return;
  logEl.textContent += t;
  if (logEl.textContent.length > MAX_LOG) logEl.textContent = logEl.textContent.slice(-MAX_LOG / 2);
  if ($('autoscroll').checked) logEl.scrollTop = logEl.scrollHeight;
}

// ---- polling: state + new log text ----
function showState(s) {
  $('manual').classList.toggle('sel', !s.seek);
  $('seek').classList.toggle('sel', s.seek);
  const needle = $('needle');
  const motors = `motors L ${s.L} R ${s.R}` + (s.seek ? `<br>seek: ${s.act}` : '');
  if (s.sig) {
    needle.setAttribute('visibility', 'visible');
    needle.setAttribute('transform', `rotate(${s.h})`);
    needle.setAttribute('opacity', s.good ? 1 : 0.35);
    $('info').innerHTML = `heading ${s.h.toFixed(0)}&deg; &plusmn;${s.u.toFixed(0)} &nbsp;conf ${s.cf.toFixed(2)}<br>` +
      `strongest ${s.st} &nbsp;level ${s.lv} of 3 (1 = brightest)<br>` +
      `receivers active per level: ${s.cn.join(' / ')}<br>` +
      (s.good ? 'steady - OK to steer' : '<span style="color:#f5a623">too uncertain to steer</span>') +
      `<br>${motors}`;
  } else {
    needle.setAttribute('visibility', 'hidden');
    const seen = s.age < 0 ? 'never seen' : `last seen ${(s.age / 1000).toFixed(1)} s ago`;
    $('info').innerHTML = `no IR signal (${seen})<br>${motors}`;
  }
}

async function poll() {
  try {
    const r = await fetch('/poll?from=' + next);
    const s = await r.json();
    if (boot !== null && s.boot !== boot) { logEl.textContent = '--- robot restarted ---\n'; }
    boot = s.boot;
    appendLog(s.log);
    next = s.next;
    loadSliders(s);
    showState(s);
    setTimeout(poll, s.more ? 0 : 150);
  } catch (e) {
    $('info').textContent = 'connection lost';
    setTimeout(poll, 500);
  }
}
poll();
</script>
</body>
</html>
)HTML";
