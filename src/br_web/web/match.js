/* BR Control: Match page. Three tier grids on one canvas, redrawn only when new data arrives. */
'use strict';

const BrMatch = (() => {
  const CELL = { S: '#d9b44a', T: '#3aa6a0', R: '#8e6bbf', C: '#e0873a', '#': '#3b4650', x: '#10161a', P: '#9ec9e8', '.': '#eef2f2' };
  const TYPE = ['#00000000', '#8a5a2b', '#4aa3df'];          // layer_type: none, earth, sky
  const TEAM = ['#d94b4b', '#2f6fdb'];                       // layer_team: red, blue
  const MUSTIKA = ['on pillar', 'at transfer', 'carried', 'enshrined', 'invalid'];
  const BLOCK = ['-', 'E', 'S'];
  const M = { field: null, world: null, pose: null, path: null, visible: false, dirty: false, raf: 0, base: null, layout: null, frozen: false };
  const cv = $('#match-canvas');

  /* ---------- data in ---------- */
  function onWorld(m) { M.world = m; texts(); invalidate(); }
  function onPose(m) { M.pose = m; invalidate(); }
  function onPath(m) { M.path = m.poses; invalidate(); }

  function invalidate() {
    M.dirty = true;
    if (!M.visible || M.raf) return;
    M.raf = requestAnimationFrame(() => { M.raf = 0; if (M.dirty) { M.dirty = false; draw(); } });
  }

  /* ---------- texts ---------- */
  function clock(t) { const m = Math.floor(t / 60); return `${m}:${(t - m * 60).toFixed(1).padStart(4, '0')}`; }
  function texts() {
    const w = M.world;
    if (!w) return;
    $('#m-clock').textContent = clock(w.match_time);
    $('#m-score').textContent = w.score_estimate;
    $('#m-mandate').textContent = w.mandate_met ? 'met' : 'not yet';
    $('#m-mustika').textContent = MUSTIKA[w.mustika_state] || w.mustika_state;
    $('#m-carry').textContent = (w.carry.map((c) => BLOCK[c] || c).join(' ') || 'empty') + (w.carrying_mustika ? ' + mustika' : '');
    $('#m-transfer').textContent = `earth ${w.transfer_earth}, sky ${w.transfer_sky}`;
    $('#m-task').textContent = w.current_task || '-';
    $('#m-why').textContent = w.decision_why || '';
  }

  /* ---------- layout: one row when wide, ground on top when narrow ---------- */
  function computeLayout() {
    const f = M.field, w = cv.clientWidth, gap = 12;
    const size = f.tiers.map((t) => [t.nx * t.res, t.ny * t.res]);
    let s, boxes;
    if (w >= 700) {
      s = (w - gap * 4) / (size[0][0] + size[1][0] + size[2][0]);
      let x = gap;
      boxes = size.map((d) => { const b = { x, y: gap, w: d[0] * s, h: d[1] * s }; x += d[0] * s + gap; return b; });
    } else {
      s = Math.min((w - gap * 2) / size[0][0], (w - gap * 3) / (size[1][0] + size[2][0]));
      boxes = [{ x: gap, y: gap, w: size[0][0] * s, h: size[0][1] * s }];
      const y2 = gap * 2 + size[0][1] * s;
      boxes.push({ x: gap, y: y2, w: size[1][0] * s, h: size[1][1] * s });
      boxes.push({ x: gap * 2 + size[1][0] * s, y: y2, w: size[2][0] * s, h: size[2][1] * s });
    }
    const height = Math.max(...boxes.map((b) => b.y + b.h)) + gap;
    return { s, boxes, w, height };
  }

  function sizeCanvas() {
    const L = computeLayout(), r = window.devicePixelRatio || 1;
    cv.style.height = `${L.height}px`;
    cv.width = Math.round(L.w * r);
    cv.height = Math.round(L.height * r);
    M.layout = L; M.r = r; M.base = null;
  }

  /* world (x, y) of a tier -> canvas px */
  function toPx(t, x, y) {
    const tr = M.field.tiers[t], b = M.layout.boxes[t], s = M.layout.s;
    return [b.x + (x - tr.ox) * s, b.y + (tr.oy + tr.ny * tr.res - y) * s];
  }

  /* grids and labels do not change: drawn once into an offscreen canvas */
  function drawBase() {
    const L = M.layout, base = document.createElement('canvas');
    base.width = cv.width; base.height = cv.height;
    const g = base.getContext('2d');
    g.scale(M.r, M.r);
    g.font = '12px system-ui, sans-serif';
    M.field.tiers.forEach((tr, t) => {
      const b = L.boxes[t], cs = tr.res * L.s;
      for (let j = 0; j < tr.ny; j++) {
        for (let i = 0; i < tr.nx; i++) {
          g.fillStyle = CELL[tr.cells[j * tr.nx + i]] || '#f0f';
          g.fillRect(b.x + i * cs, b.y + (tr.ny - 1 - j) * cs, cs + 0.5, cs + 0.5);
        }
      }
      g.strokeStyle = '#16222a'; g.lineWidth = 1; g.strokeRect(b.x, b.y, b.w, b.h);
      g.fillStyle = '#16222a'; g.fillText(`${tr.name}  z ${tr.z.toFixed(2)} m`, b.x + 4, b.y + b.h - 4);
    });
    M.base = base;
  }

  /* ---------- drawing ---------- */
  function draw() {
    if (!M.field) return;
    // page hidden or not laid out yet: canvas is 0 wide, draw later
    if (cv.clientWidth === 0 || cv.clientHeight === 0) { M.dirty = true; return; }
    if (!M.layout || M.layout.w !== cv.clientWidth) sizeCanvas();
    if (!M.base) drawBase();
    const g = cv.getContext('2d'), L = M.layout;
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.drawImage(M.base, 0, 0);
    g.scale(M.r, M.r);

    // spots: size square, height number, layer colours, contested outline
    const sz = M.field.spot_size * L.s, ws = {};
    if (M.world) M.world.spots.forEach((s) => { ws[s.id] = s; });
    M.field.spots.forEach((fs) => {
      const [px, py] = toPx(fs.tier, fs.x, fs.y), s = ws[fs.id];
      g.save();
      g.translate(px, py);
      if (s && s.height > 0) {
        const lh = sz / 3;
        for (let k = 0; k < 3; k++) {
          if (!s.layer_type[k]) continue;
          g.fillStyle = TYPE[s.layer_type[k]];
          g.fillRect(-sz / 2, sz / 2 - (k + 1) * lh, sz, lh - 1);
          g.fillStyle = TEAM[s.layer_team[k]];
          g.fillRect(-sz / 2, sz / 2 - (k + 1) * lh, 3, lh - 1);
        }
      }
      g.strokeStyle = s && s.contested ? '#e5383b' : '#16222a';
      g.lineWidth = s && s.contested ? 2.5 : 1;
      g.strokeRect(-sz / 2, -sz / 2, sz, sz);
      if (s) { g.fillStyle = '#16222a'; g.font = 'bold 11px system-ui'; g.fillText(String(s.height), -sz / 2 + 3, -sz / 2 + 11); }
      g.restore();
    });

    // robot tier: pose stream if it is fresh, else the world pose
    const w = M.world, p = M.pose;
    let tier = null, x = 0, y = 0, yaw = 0;
    if (p && p.tier >= 0) { tier = p.tier; x = p.x; y = p.y; yaw = p.yaw; }
    else if (w) { tier = w.br_tier; x = w.pose.x; y = w.pose.y; yaw = w.pose.yaw; }

    if (tier !== null && M.path && M.path.length > 1) {
      g.strokeStyle = '#e0287a'; g.lineWidth = 2; g.beginPath();
      M.path.forEach((q, i) => { const [qx, qy] = toPx(tier, q[0], q[1]); if (i) g.lineTo(qx, qy); else g.moveTo(qx, qy); });
      g.stroke();
    }
    if (tier !== null) {
      const [rx, ry] = toPx(tier, x, y), r = Math.max(6, 0.3 * L.s);
      g.save();
      g.translate(rx, ry);
      g.rotate(-yaw);                                         // canvas y points down
      g.fillStyle = '#087e9c'; g.strokeStyle = '#fff'; g.lineWidth = 1.5;
      g.beginPath(); g.moveTo(r, 0); g.lineTo(-r * 0.7, r * 0.7); g.lineTo(-r * 0.7, -r * 0.7); g.closePath();
      g.fill(); g.stroke();
      g.restore();
    }
  }

  /* ---------- page ---------- */
  async function loadField() {
    if (M.field) return;
    try { M.field = await api('field'); } catch (e) { $('#m-msg').textContent = `Field: ${e.message}`; return; }
    M.base = null; M.layout = null;
    invalidate();
  }

  function show(on) {
    M.visible = on;
    camUpdate();
    if (!on) return;
    loadField();
    api('world').then((w) => { if (!M.world) onWorld(w); }).catch(() => {});
    M.layout = null; M.base = null;
    invalidate();
  }

  function say(text) { $('#m-msg').textContent = text; }
  async function post(path, body, ok) {
    try { await api(path, { method: 'POST', body }); say(ok); } catch (e) { say(e.message); }
  }

  function initControls() {
    if (S.cfg) {
      $('#m-team').value = S.cfg.team;
      $('#m-fact-form').hidden = !!S.cfg.match_mode;
    } else { setTimeout(initControls, 500); }
  }
  $('#m-start').onclick = () => {
    if (confirm('Send the start command?')) post('match/start', { team: $('#m-team').value, zone: $('#m-zone').value, is_retry: false }, 'Start sent');
  };
  $('#m-retry').onclick = () => {
    if (confirm('Send the retry start (zone L1_retry)?')) post('match/start', { team: $('#m-team').value, zone: 'L1_retry', is_retry: true }, 'Retry sent');
  };
  $('#m-freeze').onclick = async () => {
    const next = !M.frozen;
    try { await api('match/freeze', { method: 'POST', body: { active: next } }); M.frozen = next; $('#m-freeze').textContent = next ? 'Unfreeze' : 'Freeze'; say(next ? 'Frozen' : 'Unfrozen'); }
    catch (e) { say(e.message); }
  };
  $('#m-fact-form').onsubmit = (e) => {
    e.preventDefault();
    post('world/fact', { fact_yaml: $('#m-fact').value }, 'Fact sent');
  };

  /* ---------- camera box: web_video_server MJPEG, the src is only set while the page is visible and Show is on ---------- */
  const cam = { on: false, live: false };
  function camUpdate() {
    const img = $('#m-cam-img');
    const want = M.visible && cam.on && S.cfg && S.cfg.video_port;
    if (want && !cam.live) {
      const topic = encodeURIComponent($('#m-cam-topic').value.trim() || '/image_raw').replace(/%2F/g, '/');
      $('#m-cam-msg').textContent = '';
      img.hidden = false;
      img.src = `http://${host}:${S.cfg.video_port}/stream?topic=${topic}&type=mjpeg&quality=60&width=640&height=360`;
      cam.live = true;
    } else if (!want && cam.live) {
      img.removeAttribute('src');   // stop the stream when not looking at it, saves CPU
      img.hidden = true;
      cam.live = false;
    }
  }
  $('#m-cam-img').onerror = () => {
    if (!cam.live) return;
    $('#m-cam-img').removeAttribute('src');
    $('#m-cam-img').hidden = true;
    cam.live = false;
    $('#m-cam-msg').textContent = 'No camera stream: start the Camera stream mode (needs ros-jazzy-web-video-server) and a Gazebo mode.';
  };
  $('#m-cam-toggle').onclick = () => {
    cam.on = !cam.on;
    $('#m-cam-toggle').textContent = cam.on ? 'Hide' : 'Show';
    if (!cam.on) $('#m-cam-msg').textContent = '';
    camUpdate();
  };
  $('#m-cam-topic').onchange = () => { if (cam.live) { cam.live = false; } camUpdate(); };
  window.addEventListener('resize', () => { M.layout = null; M.base = null; invalidate(); });
  initControls();
  // page opened as #match: app.js clicked the tab before this file was loaded
  if (S.tab === 'match') show(true);

  return { show, onWorld, onPose, onPath };
})();
