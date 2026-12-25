/* BR Control web app (WB1): Ready, Status, Launch, web STOP. Drive, Match, Simulation and Replay are in their own files. */
'use strict';

const $ = (sel) => document.querySelector(sel);
const host = location.hostname;

const S = {
  pin: (() => { try { return localStorage.getItem('br_pin') || ''; } catch (e) { return ''; } })(),
  cfg: null,
  status: null,
  tab: 'status',
  estop: false,
  ws: null,
  wsOk: false,
  openLogs: new Set(),
  restarting: new Set(),
  restartMsg: new Map(),
};

/* ---------- JSON API (needs PIN) ---------- */
async function api(path, opts = {}) {
  const res = await fetch('/api/' + path, {
    method: opts.method || 'GET',
    headers: { 'X-Pin': S.pin, 'Content-Type': 'application/json' },
    body: opts.body ? JSON.stringify(opts.body) : undefined,
  });
  if (res.status === 401) {
    const j = await res.json().catch(() => ({}));
    askPin(j.error === 'locked' ? 'Too many wrong PINs, wait 30 s.' : (S.pin ? 'Wrong PIN.' : ''));
    throw new Error('pin');
  }
  if (!res.ok) {
    const j = await res.json().catch(() => ({}));
    throw new Error(`http ${res.status}` + (j.error ? `: ${j.error}` : ''));
  }
  return res.json();
}

function askPin(msg) {
  const d = $('#pin-dialog');
  $('#pin-error').textContent = msg || '';
  if (!d.open) d.showModal();
  $('#pin-input').focus();
}

$('#pin-form').addEventListener('submit', async (e) => {
  e.preventDefault();
  S.pin = $('#pin-input').value.trim();
  try { localStorage.setItem('br_pin', S.pin); } catch (err) { /* private mode */ }
  try {
    await api('config');
    $('#pin-dialog').close();
    $('#pin-input').value = '';
    start();
  } catch (err) { /* askPin already shown */ }
});

/* ---------- WebSocket (replaces rosbridge) ---------- */
const WANT = new Set(['status']);   // streams of the open page, later: world, pose, path

function sendWs(obj) {
  if (S.ws && S.wsOk) S.ws.send(JSON.stringify(obj));
}

function subscribe() {
  sendWs({ op: 'sub', streams: [...WANT] });
}

const handlers = {
  status: (m) => { S.status = m; S.estop = m.estop; render(); },
  world: (m) => { if (typeof BrMatch !== 'undefined') BrMatch.onWorld(m); },
  pose: (m) => { if (typeof BrMatch !== 'undefined') BrMatch.onPose(m); },
  path: (m) => { if (typeof BrMatch !== 'undefined') BrMatch.onPath(m); },
  drive: (m) => { driveRefused(m.refused); },
};

function connectWs() {
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  const ws = new WebSocket(`${proto}://${location.host}/ws?pin=${encodeURIComponent(S.pin)}`);
  S.ws = ws;
  ws.onopen = () => { S.wsOk = true; subscribe(); renderChips(); };
  ws.onmessage = (ev) => {
    let m;
    try { m = JSON.parse(ev.data); } catch (e) { return; }
    if (handlers[m.t]) handlers[m.t](m);
  };
  ws.onclose = () => {
    if (S.ws !== ws) return;
    S.wsOk = false;
    renderChips();
    setTimeout(connectWs, 3000);
  };
  ws.onerror = () => {};
}

/* ---------- status (WebSocket push, HTTP when the socket is down) ---------- */
let appOk = false;
async function poll() {
  if (!S.wsOk || S.tab === 'status') {
    try {
      S.status = await api(S.tab === 'status' ? 'status?topics=1' : 'status');   // topic rates only cost CPU while shown
      S.estop = S.status.estop;
      appOk = true;
      render();
    } catch (e) {
      appOk = e.message === 'pin';
    }
  } else {
    appOk = true;
  }
  renderChips();
  setTimeout(poll, S.wsOk ? 2000 : 1000);
}

function renderChips() {
  $('#chip-app').className = 'chip ' + (appOk ? 'ok' : 'bad');
  $('#chip-ws').className = 'chip ' + (S.wsOk ? 'ok' : 'bad');
}

function fmtUptime(s) {
  s = Math.max(0, Math.round(s));
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60);
  return h ? `${h} h ${m} min` : `${m} min ${s % 60} s`;
}

function el(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
}

function card(k, v, s, level) {
  const c = el('div', 'card ' + (level || ''));
  c.append(el('div', 'k', k), el('div', 'v', v), el('div', 's', s || ''));
  return c;
}

function render() {
  const st = S.status;
  if (!st) return;

  // web STOP
  $('#estop').textContent = S.estop ? 'RELEASE' : 'STOP';
  $('#estop').classList.toggle('active', S.estop);
  $('#estop-banner').hidden = !S.estop;

  if (S.tab === 'status') renderStatus(st);
  if (S.tab === 'launch') renderProfiles();
}

function renderStatus(st) {
  const temp = st.temp_c;
  $('#sys-cards').replaceChildren(
    card('CPU', `${Math.round(st.cpu_percent)}%`, `load ${st.load.map((x) => x.toFixed(2)).join(' ')}`, st.cpu_percent > 85 ? 'warn' : ''),
    card('Temperature', temp === null ? '-' : `${Math.round(temp)}°C`, temp === null ? 'no sensor' : temp >= 80 ? 'throttling soon' : '',
      temp === null ? '' : temp >= 80 ? 'bad' : temp >= 70 ? 'warn' : ''),
    card('Memory', `${Math.round(st.mem_percent)}%`, '', st.mem_percent > 85 ? 'warn' : ''),
    card('Web server', `${st.web_cpu_percent.toFixed(1)}%`, 'CPU of br_web_server', st.web_cpu_percent > 5 ? 'warn' : ''),
  );

  const rows = Object.entries(st.topics || {});
  const tb = $('#topic-table tbody');
  if (!rows.length) {
    const tr = el('tr'); const td = el('td', 'muted small', 'Topic rates come with the next update.');
    tr.append(td); tb.replaceChildren(tr);
  } else {
    tb.replaceChildren(...rows.map(([t, hz]) => {
      const tr = el('tr'); const a = el('td'); const b = el('td', '', hz ? hz.toFixed(1) + ' Hz' : '-');
      const dot = el('span', 'dot ' + (hz > 0 ? 'ok' : 'bad')); a.append(dot, t);
      tr.append(a, b); return tr;
    }));
  }

  const running = Object.entries(st.profiles).filter(([, p]) => p.state === 'running' || p.state === 'starting');
  $('#node-count').textContent = `(${running.length})`;
  $('#node-list').replaceChildren(...running.map(([n]) => el('span', '', n)));
}

/* ---------- launch page ---------- */
function profileMeta(name) {
  return (S.cfg ? S.cfg.profiles : []).find((p) => p.name === name) || { name, title: name, description: '', requires: [] };
}

/* Max tier: L1 = ground and L1 only, L2 = full game. Used at the next start of a mode. */
function renderTier() {
  const t = S.cfg && S.cfg.max_tier ? S.cfg.max_tier : '';
  for (const b of document.querySelectorAll('.tier-card [data-tier]')) b.classList.toggle('primary', b.dataset.tier === t);
  $('#tier-note').textContent = t === 'L2' ? 'full game: climb and Mustika' : t === 'L1' ? 'ground and L1 only: no climb, no Mustika' : '';
  const m = $('#m-tier');
  if (m) m.textContent = t || '-';
}
for (const b of document.querySelectorAll('.tier-card [data-tier]')) {
  b.onclick = async () => {
    try {
      const r = await api('config/max_tier', { method: 'POST', body: { max_tier: b.dataset.tier } });
      S.cfg.max_tier = r.max_tier;
      renderTier();
      $('#tier-note').textContent += ' (applies at the next start of the Fake, Robot or Gazebo mode)';
    } catch (e) { /* a wrong PIN asks again */ }
  };
}

/* Gazebo environment: field only or the field in the Diamond Hall (position), used at the next start of the sim modes.
   The map follows from the pair, a mode that needs the map shows the server message when the file is missing. */
const ENV_NAMES = { field: 'Field only', diamond_hall: 'Diamond Hall (ceiling 7 m, map not usable yet)', diamond_hall_noceil: 'Diamond Hall (no ceiling)' };
const POS_NAMES = { centre: 'Centre', near_stage: 'Near stage', near_wall: 'Near wall', corner: 'Corner' };
function envSeg(box, items, names, current, onPick) {
  box.replaceChildren(...items.map((k) => {
    const b = el('button', 'btn' + (k === current ? ' primary' : ''), names[k] || k);
    b.onclick = () => onPick(k);
    return b;
  }));
}
function renderEnv() {
  const e = S.cfg && S.cfg.sim_env;
  const used = S.cfg && S.cfg.profiles.some((p) => p.sim_env);
  $('#env-card').hidden = !(e && used);
  if (!e || !used) return;
  const hall = e.env !== 'field';
  envSeg($('#env-env'), e.envs, ENV_NAMES, e.env, (v) => setEnv({ env: v }));
  envSeg($('#env-pos'), e.field_positions, POS_NAMES, e.field_pos, (v) => setEnv({ field_pos: v }));
  $('#env-pos-row').hidden = !hall;
  $('#env-note').textContent = '(applies at the next start of a Gazebo mode)';
  // One line per mode that needs a map
  $('#env-map').replaceChildren(...e.maps.map((m) => {
    const file = m.map.split('/').pop();
    return el('div', 'small ' + (m.exists ? 'muted' : 'env-missing'), m.exists ? `${m.title}: map ${file}` : `${m.title}: map ${file} not found, make it first with Map the field for this environment`);
  }));
}
async function setEnv(body) {
  try {
    const r = await api('config/sim_env', { method: 'POST', body });
    S.cfg.sim_env = r;
    renderEnv();
  } catch (e) { /* a wrong PIN asks again */ }
}

function renderProfiles() {
  renderTier();
  renderEnv();
  const box = $('#profile-cards');
  const visible = (S.cfg ? S.cfg.profiles : []).filter((p) => !p.hidden);
  if (box.children.length !== visible.length) {
    box.replaceChildren(...visible.map((p) => {
      const d = el('div', 'profile'); d.dataset.name = p.name;
      const head = el('div', 'head'); head.append(el('span', 'title', p.title), el('span', 'badge'));
      const desc = el('div', 'muted small', p.description + (p.requires.length ? ` · needs ${p.requires.join(', ')}` : ''));
      const up = el('div', 'muted small uptime');
      const act = el('div', 'actions');
      const bStart = el('button', 'btn primary start', 'Start');
      const bStop = el('button', 'btn danger stop', 'Stop');
      const bRestart = el('button', 'btn restart', 'Restart');
      const bLog = el('button', 'btn log-btn', 'Log');
      act.append(bStart, bStop, bRestart, bLog);
      const pre = el('pre', 'log'); pre.hidden = true;
      d.append(head, desc, up, act, pre);
      bStart.onclick = () => startProfile(p.name);
      bStop.onclick = () => api(`profiles/${p.name}/stop`, { method: 'POST' }).then(poll1).catch(() => {});
      bRestart.onclick = () => restartProfile(p.name, p.title);
      bLog.onclick = () => {
        if (S.openLogs.has(p.name)) S.openLogs.delete(p.name); else S.openLogs.add(p.name);
        pre.hidden = !S.openLogs.has(p.name);
        refreshLog(p.name);
      };
      return d;
    }));
  }
  for (const p of visible) {
    const d = box.querySelector(`[data-name="${p.name}"]`);
    const info = (S.status && S.status.profiles[p.name]) || { state: 'stopped' };
    const b = d.querySelector('.badge');
    b.textContent = info.state + (info.state === 'exited' && info.exit_code !== null ? ` (${info.exit_code})` : '');
    b.className = 'badge ' + (info.state === 'exited' && info.exit_code !== 0 ? 'failed' : info.state);
    const up = info.state === 'running' && info.since ? Date.now() / 1000 - info.since : 0;
    d.querySelector('.uptime').textContent = S.restartMsg.get(p.name) || (up ? `running ${fmtUptime(up)}` : '');
    const busy = info.state === 'starting' || info.state === 'stopping';
    d.querySelector('.start').disabled = busy || info.state === 'running';
    d.querySelector('.stop').disabled = busy || info.state === 'stopped' || info.state === 'exited';
    d.querySelector('.restart').disabled = S.restarting.has(p.name) || busy || info.state !== 'running';
  }
}

function poll1() { return api('status').then((s) => { S.status = s; S.estop = s.estop; render(); }); }

// Start a mode, a refusal of the server (for example a missing map) is shown on the card
async function startProfile(name) {
  S.restartMsg.delete(name);
  try {
    await api(`profiles/${name}/start`, { method: 'POST' });
    await poll1();
  } catch (e) {
    if (e.message !== 'pin') { S.restartMsg.set(name, 'Not started: ' + e.message.replace(/^http \d+: /, '')); render(); }
  }
}

// Stop, wait until the server says stopped, then start again (a sim mode starts from a new world)
const RESTART_TIMEOUT_MS = 30000;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function restartProfile(name, title) {
  if (S.restarting.has(name)) return;
  S.restarting.add(name);
  S.restartMsg.delete(name);
  render();
  const note = (msg) => { S.restartMsg.set(name, msg); render(); };
  try {
    await api(`profiles/${name}/stop`, { method: 'POST' });
    const t0 = Date.now();
    for (;;) {
      await poll1();
      const st = S.status.profiles[name].state;
      if (st === 'stopped' || st === 'exited') break;
      if (Date.now() - t0 > RESTART_TIMEOUT_MS) {
        note(`Restart failed: ${title} did not stop in 30 s`);
        return;
      }
      note('Restarting, waiting for stop...');
      await sleep(500);
    }
    await api(`profiles/${name}/start`, { method: 'POST' });
    S.restartMsg.delete(name);
    await poll1();
  } catch (e) { note('Restart failed: ' + e.message); } finally {
    S.restarting.delete(name);
    render();
  }
}

async function refreshLog(name) {
  if (!S.openLogs.has(name)) return;
  try {
    const { log } = await api(`profiles/${name}/log?lines=120`);
    const pre = document.querySelector(`[data-name="${name}"] .log`);
    const atBottom = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 10;
    pre.textContent = log || '(empty)';
    if (atBottom) pre.scrollTop = pre.scrollHeight;
  } catch (e) { /* ignore */ }
  setTimeout(() => refreshLog(name), 2000);
}

$('#stop-all').onclick = () => {
  if (confirm('Stop every running mode?')) api('stop_all', { method: 'POST' }).then(poll1).catch(() => {});
};

// true when a running or starting mode is a Gazebo mode (sim: true in web.yaml)
function simRunning() {
  const st = S.status ? S.status.profiles : {};
  return (S.cfg ? S.cfg.profiles : []).some((p) => p.sim && st[p.name] && (st[p.name].state === 'running' || st[p.name].state === 'starting'));
}

/* ---------- web STOP (not the hardware E-STOP) ---------- */
$('#estop').onclick = async () => {
  if (!S.estop) {
    S.estop = true;
    render();
    api('estop', { method: 'POST', body: { active: true } }).catch(() => {});
  } else if (confirm('Release the web STOP? The robot can move again.')) {
    api('estop', { method: 'POST', body: { active: false } }).then(poll1).catch(() => {});
  }
};
document.addEventListener('keydown', (e) => {
  // a stray Space must not freeze a Gazebo run, the STOP button still works
  if (e.code === 'Space' && !S.estop && !simRunning() && document.activeElement.tagName !== 'INPUT') {
    e.preventDefault();
    $('#estop').click();
  }
});

/* ---------- ready page ---------- */
const READY_TEXT = { ok: 'OK', warn: 'Check', bad: 'Fix' };
async function pollReady() {
  if (S.tab !== 'ready' || !S.cfg) return;
  try {
    const checks = await api('preflight');
    const bad = checks.filter((c) => c.state === 'bad').length, warn = checks.filter((c) => c.state === 'warn').length;
    const overall = bad ? 'bad' : warn ? 'warn' : 'ok';
    const banner = $('#ready-banner');
    banner.className = 'ready-banner ' + overall;
    banner.textContent = overall === 'ok' ? 'Ready: every check is green' :
      `${bad ? bad + ' to fix' : ''}${bad && warn ? ', ' : ''}${warn ? warn + ' to check' : ''}`;
    $('#ready-time').textContent = '· ' + new Date().toLocaleTimeString();
    $('#ready-list').replaceChildren(...checks.map((c) => {
      const li = el('li', 'ready-item ' + c.state);
      const body = el('div');
      body.append(el('div', 'ready-label', c.title), el('div', 'small', c.detail));
      if (c.hint) body.append(el('div', 'small muted', '→ ' + c.hint));
      li.append(el('span', 'ready-dot', READY_TEXT[c.state] || c.state), body);
      return li;
    }));
  } catch (e) { /* offline or PIN dialog: next round */ }
}
setInterval(pollReady, 1000);

/* ---------- tabs ---------- */
document.querySelectorAll('.tabs button').forEach((b) => {
  b.onclick = () => {
    S.tab = b.dataset.tab;
    if (S.tab === 'launch') api('config').then((c) => { S.cfg = c; render(); }).catch(() => {});  // the map file may have been made meanwhile
    document.querySelectorAll('.tabs button').forEach((x) => x.classList.toggle('active', x === b));
    document.querySelectorAll('.page').forEach((p) => { p.hidden = p.id !== 'page-' + S.tab; });
    updateStreams();
    if (S.tab !== 'drive') driveRelease();
    if (typeof BrMatch !== 'undefined') BrMatch.show(S.tab === 'match');
    if (typeof BrReplay !== 'undefined') BrReplay.show(S.tab === 'replay');
    if (S.tab === 'ready') pollReady();
    if (S.status) render();
  };
});

/* ---------- boot ---------- */
let started = false;
async function start() {
  if (started) return;
  try {
    S.cfg = await api('config');
  } catch (e) { return; }
  started = true;
  renderTier();
  connectWs();
  poll();
}

$('#host').textContent = host;
renderChips();
if (S.pin) start(); else askPin('');

/* ---------- streams of the open page (the server only builds what somebody subscribed to) ---------- */
function updateStreams() {
  const want = new Set(['status']);
  if (S.tab === 'match') ['world', 'pose', 'path'].forEach((s) => want.add(s));
  const drop = [...WANT].filter((s) => !want.has(s));
  const add = [...want].filter((s) => !WANT.has(s));
  WANT.clear();
  want.forEach((s) => WANT.add(s));
  if (drop.length) sendWs({ op: 'unsub', streams: drop });
  if (add.length) sendWs({ op: 'sub', streams: add });
}

/* ---------- drive page: two touch pads + keyboard, repeats every 100 ms while held ---------- */
const DRIVE = { vx: 0, vy: 0, wz: 0, pad: { move: [0, 0], turn: 0 }, keys: new Set(), timer: null, active: false };

function driveScale() { return Number($('#drive-scale').value) / 100; }

function driveVector() {
  const lim = (S.cfg && S.cfg.drive) || { max_v: 0.5, max_w: 1.5 };
  const k = DRIVE.keys, sc = driveScale();
  const axis = (pos, neg) => (k.has(pos) ? 1 : 0) - (k.has(neg) ? 1 : 0);
  const vx = Math.max(-1, Math.min(1, DRIVE.pad.move[1] + axis('w', 's')));
  const vy = Math.max(-1, Math.min(1, DRIVE.pad.move[0] + axis('a', 'd')));
  const wz = Math.max(-1, Math.min(1, DRIVE.pad.turn + axis('q', 'e')));
  return { vx: vx * lim.max_v * sc, vy: vy * lim.max_v * sc, wz: wz * lim.max_w * sc };
}

function driveSend() {
  const v = driveVector();
  const idle = v.vx === 0 && v.vy === 0 && v.wz === 0;
  if (idle) {
    if (DRIVE.active) { sendWs({ op: 'drive_stop' }); DRIVE.active = false; }
    clearInterval(DRIVE.timer);
    DRIVE.timer = null;
  } else {
    DRIVE.active = true;
    sendWs({ op: 'drive', vx: v.vx, vy: v.vy, wz: v.wz });
    if (!DRIVE.timer) DRIVE.timer = setInterval(driveSend, 100);
  }
  $('#drive-cmd').textContent = `vx ${v.vx.toFixed(2)} vy ${v.vy.toFixed(2)} wz ${v.wz.toFixed(2)}`;
}

function driveRelease() {
  DRIVE.pad.move = [0, 0];
  DRIVE.pad.turn = 0;
  DRIVE.keys.clear();
  $('#knob-move').style.transform = '';
  $('#knob-turn').style.transform = '';
  if (DRIVE.active) driveSend();
}

function driveRefused(why) {
  const st = $('#drive-state');
  st.textContent = why ? `refused: ${why}` : '';
  st.className = 'small ' + (why ? 'error' : 'muted');
  document.querySelectorAll('.pad').forEach((p) => p.classList.toggle('refused', !!why));
  clearTimeout(DRIVE.refTimer);
  if (why) DRIVE.refTimer = setTimeout(() => driveRefused(''), 1500);
}

function bindPad(id, knobId, onMove) {
  const pad = $(id), knob = $(knobId);
  let pid = null;
  const move = (e) => {
    const r = pad.getBoundingClientRect();
    const nx = Math.max(-1, Math.min(1, ((e.clientX - r.left) / r.width - 0.5) * 2));
    const ny = Math.max(-1, Math.min(1, ((e.clientY - r.top) / r.height - 0.5) * 2));
    onMove(nx, ny);
    knob.style.transform = `translate(${nx * r.width * 0.33}px, ${ny * r.height * 0.33}px)`;
    driveSend();
  };
  pad.addEventListener('pointerdown', (e) => { pid = e.pointerId; pad.setPointerCapture(pid); move(e); e.preventDefault(); });
  pad.addEventListener('pointermove', (e) => { if (e.pointerId === pid) move(e); });
  const up = (e) => {
    if (e.pointerId !== pid) return;
    pid = null;
    onMove(0, 0);
    knob.style.transform = '';
    driveSend();
  };
  pad.addEventListener('pointerup', up);
  pad.addEventListener('pointercancel', up);
}
bindPad('#pad-move', '#knob-move', (x, y) => { DRIVE.pad.move = [-x, -y]; });   // up = forward, left = +vy
bindPad('#pad-turn', '#knob-turn', (x) => { DRIVE.pad.turn = -x; });            // left = counter clockwise

$('#drive-scale').oninput = () => { $('#drive-scale-val').textContent = `${$('#drive-scale').value}%`; if (DRIVE.active) driveSend(); };

document.addEventListener('keydown', (e) => {
  if (S.tab !== 'drive' || e.repeat || document.activeElement.tagName === 'INPUT') return;
  const k = e.key.toLowerCase();
  if ('wasdqe'.includes(k) && k.length === 1) { DRIVE.keys.add(k); driveSend(); e.preventDefault(); }
});
document.addEventListener('keyup', (e) => {
  const k = e.key.toLowerCase();
  if (DRIVE.keys.delete(k)) driveSend();
});
window.addEventListener('blur', driveRelease);
document.addEventListener('visibilitychange', () => { if (document.hidden) driveRelease(); });

/* ---------- first page: Launch, or the one in the address (for example #match) ---------- */
(() => {
  const want = (location.hash || '#launch').slice(1);
  const b = document.querySelector(`.tabs button[data-tab="${want}"]`) || document.querySelector('.tabs button[data-tab="launch"]');
  if (b) b.click();
})();
