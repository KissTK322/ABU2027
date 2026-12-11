/* BR Control: Replay page. Pick a recorded bag, convert it on the robot, watch it in 3D (three.js r128 from vendor/).
   Nothing is drawn while the page is hidden or the stage has no size. */
'use strict';

const BrReplay = (() => {
  const CELL = { S: '#d9b44a', T: '#3aa6a0', R: '#8e6bbf', C: '#e0873a', '#': '#3b4650', P: '#9ec9e8', '.': '#d7dedf' };
  const TYPE = [0, 0x8a5a2b, 0x4aa3df];            // layer_type: none, earth, sky
  const TEAM = [0xd94b4b, 0x2f6fdb];               // layer_team: red, blue
  const MUSTIKA = ['on pillar', 'at transfer', 'carried', 'enshrined', 'invalid'];
  const BLOCK = ['-', 'E', 'S'];
  const ROBOT = 0.70;                              // robot box side, m
  const LAYER = 0.2;                               // block height in the view, m
  const MAX_LINE = 600;
  const R = {
    visible: false, loading: false, vendor: 0, field: null, data: null, bags: [], bag: '',
    three: null, t: 0, playing: false, speed: 2, view: 'tilt', raf: 0, last: 0, poll: 0, idx: {},
  };

  const mp = (x, y, z) => new THREE.Vector3(x, z, -y);   // map (x, y, z up) -> three (y up)
  const clock = (t) => { t = Math.max(0, t); const m = Math.floor(t / 60); return `${m}:${String(Math.floor(t % 60)).padStart(2, '0')}`; };
  const say = (text) => { $('#rp-msg').textContent = text || ''; };

  /* ---------- bag list ---------- */
  function bagLabel(b) {
    const st = { new: 'not converted', converting: 'converting...', ready: 'ready', error: 'failed' }[b.state] || b.state;
    return `${b.name} - ${b.size_mb} MB, ${clock(b.duration)} - ${st}`;
  }

  async function refreshBags() {
    clearTimeout(R.poll);
    let j;
    try { j = await api('replay/bags'); } catch (e) { if (e.message !== 'pin') say(e.message); return; }
    R.bags = j.bags;
    const sel = $('#rp-bag'), old = sel.value || R.bag;
    sel.replaceChildren(...j.bags.map((b) => { const o = el('option', '', bagLabel(b)); o.value = b.name; return o; }));
    if (j.bags.some((b) => b.name === old)) sel.value = old;
    bagButton(j);
    // converting: ask again until it is done, only while the tab is open
    if (R.visible && j.bags.some((b) => b.state === 'converting')) R.poll = setTimeout(refreshBags, 2000);
  }

  function bagButton(j) {
    const b = R.bags.find((x) => x.name === $('#rp-bag').value), btn = $('#rp-open');
    j = j || {};
    btn.textContent = b && b.state === 'ready' ? 'Open' : 'Convert';
    btn.disabled = !b || b.state === 'converting' || (b.state !== 'ready' && !!j.blocked);
    let text = '';
    if (!R.bags.length) text = 'No bags yet. Start the Record mode on the Launch page.';
    else if (b && b.state === 'converting') text = 'Converting on the robot, a few seconds...';
    else if (b && b.state === 'error') text = `Conversion failed: ${b.error || 'unknown'}`;
    else if (b && b.state !== 'ready' && j.blocked) text = `Convert is not possible now: ${j.blocked}`;
    else if (b && !b.valid) text = 'This bag has no readable metadata, convert will tell why.';
    if (!R.loading) say(text);
  }

  $('#rp-bag').onchange = () => { R.bag = $('#rp-bag').value; bagButton(); };

  $('#rp-open').onclick = async () => {
    const b = R.bags.find((x) => x.name === $('#rp-bag').value);
    if (!b) return;
    R.bag = b.name;
    try {
      if (b.state !== 'ready') {
        await api('replay/convert', { method: 'POST', body: { bag: b.name } });
        say('Converting on the robot, a few seconds...');
        await refreshBags();
        return;
      }
      R.loading = true;
      say('Loading...');
      const d = await api(`replay/data?bag=${encodeURIComponent(b.name)}`);
      R.loading = false;
      say('');
      load(d);
    } catch (e) { R.loading = false; say(e.message); refreshBags(); }
  };

  /* ---------- vendor scripts, loaded when the tab is first opened ---------- */
  function loadScript(src) {
    return new Promise((ok, no) => {
      const s = document.createElement('script');
      s.src = src; s.onload = ok; s.onerror = () => no(new Error(`cannot load ${src}`));
      document.head.append(s);
    });
  }

  async function ensureField() {
    if (R.field) return true;
    try { R.field = await api('field'); return true; } catch (e) { say(`Field: ${e.message}`); return false; }
  }

  async function ensureThree() {
    if (R.three) return true;
    if (!R.field) return false;
    try {
      if (!window.THREE) await loadScript('vendor/gl3d.min.js');
      if (!THREE.OrbitControls) await loadScript('vendor/OrbitControls.js');
      initScene();
      return true;
    } catch (e) {
      $('#rp-fail').hidden = false;
      $('#rp-fail').textContent = `3D is not available: ${e.message}`;
      return false;
    }
  }

  /* ---------- scene ---------- */
  function initScene() {
    const stage = $('#rp-stage');
    let rd;
    try { rd = new THREE.WebGLRenderer({ antialias: true }); } catch (e) { rd = null; }
    if (!rd) { $('#rp-fail').hidden = false; $('#rp-fail').textContent = 'This browser cannot show 3D (WebGL).'; throw new Error('no WebGL'); }
    rd.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    rd.setClearColor(0x0b1216);
    stage.prepend(rd.domElement);
    const scene = new THREE.Scene(), cam = new THREE.PerspectiveCamera(42, 1, 0.05, 80);
    scene.add(new THREE.HemisphereLight(0xdff4f7, 0x1a262a, 1.0));
    const sun = new THREE.DirectionalLight(0xffffff, 0.6);
    sun.position.set(3, 9, 5);
    scene.add(sun);
    const ctl = new THREE.OrbitControls(cam, rd.domElement);
    ctl.maxPolarAngle = 1.55;
    ctl.addEventListener('change', () => invalidate());

    const robot = new THREE.Group();
    const body = new THREE.Mesh(new THREE.BoxGeometry(ROBOT, ROBOT, ROBOT), new THREE.MeshLambertMaterial({ color: 0x5f7f8a }));
    const nose = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.16, 0.3), new THREE.MeshLambertMaterial({ color: 0x22b3d6 }));
    nose.position.set(ROBOT / 2, 0.1, 0);
    nose.rotation.y = Math.PI / 2;
    robot.add(body, nose);
    scene.add(robot);

    const line = (color) => {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_LINE * 3), 3));
      g.setDrawRange(0, 0);
      const l = new THREE.Line(g, new THREE.LineBasicMaterial({ color }));
      l.frustumCulled = false;
      scene.add(l);
      return l;
    };
    R.three = { rd, scene, cam, ctl, robot, stage, trail: line(0x22b3d6), plan: line(0xe0287a), poses: line(0xf2c14e), field: new THREE.Group(), blocks: [] };
    scene.add(R.three.field);
    new ResizeObserver(resize).observe(stage);
    resize();
  }

  function resize() {
    const T = R.three;
    R.tlKey = '';
    if (!T) return;
    const w = T.stage.clientWidth, h = T.stage.clientHeight;
    if (w < 2 || h < 2) return;              // hidden tab: 0 size, nothing to draw
    T.rd.setSize(w, h, false);
    T.cam.aspect = w / h;
    T.cam.updateProjectionMatrix();
    drawTimeline();
    invalidate();
  }

  /* one geometry per tier: a coloured top quad per cell, side walls where the tier ends */
  function tierMesh(tr) {
    const pos = [], col = [], c = new THREE.Color();
    const quad = (a, b, d, e, rgb) => {
      pos.push(...a, ...b, ...d, ...a, ...d, ...e);
      for (let i = 0; i < 6; i++) col.push(rgb.r, rgb.g, rgb.b);
    };
    const cell = (i, j) => (i < 0 || j < 0 || i >= tr.nx || j >= tr.ny) ? 'x' : tr.cells[j * tr.nx + i];
    for (let j = 0; j < tr.ny; j++) {
      for (let i = 0; i < tr.nx; i++) {
        if (cell(i, j) === 'x') continue;
        const x0 = tr.ox + i * tr.res, x1 = x0 + tr.res, y0 = tr.oy + j * tr.res, y1 = y0 + tr.res, z = tr.z;
        c.set(CELL[cell(i, j)] || '#ff00ff');
        quad([x0, z, -y0], [x1, z, -y0], [x1, z, -y1], [x0, z, -y1], c);
        if (z <= 0) continue;
        c.set('#5c6a72');
        if (cell(i, j - 1) === 'x') quad([x0, 0, -y0], [x1, 0, -y0], [x1, z, -y0], [x0, z, -y0], c);
        if (cell(i, j + 1) === 'x') quad([x0, 0, -y1], [x1, 0, -y1], [x1, z, -y1], [x0, z, -y1], c);
        if (cell(i - 1, j) === 'x') quad([x0, 0, -y0], [x0, 0, -y1], [x0, z, -y1], [x0, z, -y0], c);
        if (cell(i + 1, j) === 'x') quad([x1, 0, -y0], [x1, 0, -y1], [x1, z, -y1], [x1, z, -y0], c);
      }
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(pos), 3));
    g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(col), 3));
    return new THREE.Mesh(g, new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.DoubleSide }));
  }

  function buildField() {
    const T = R.three, F = R.field;
    if (!T || !F || T.fieldDone === F) return;
    T.fieldDone = F;
    T.field.clear();
    F.tiers.forEach((tr) => T.field.add(tierMesh(tr)));
    T.blocks = [];
    const sz = F.spot_size, edge = new THREE.EdgesGeometry(new THREE.BoxGeometry(sz, 3 * LAYER, sz));
    F.spots.forEach((s) => {
      const z = F.tiers[s.tier].z, g = new THREE.Group(), layers = [];
      g.position.copy(mp(s.x, s.y, z));
      const base = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.PlaneGeometry(sz, sz)), new THREE.LineBasicMaterial({ color: 0x16222a }));
      base.rotation.x = -Math.PI / 2;
      base.position.y = 0.01;
      g.add(base);
      for (let k = 0; k < 3; k++) {
        const b = new THREE.Mesh(new THREE.BoxGeometry(sz * 0.8, LAYER * 0.96, sz * 0.8), new THREE.MeshLambertMaterial({ color: 0x888888 }));
        const cap = new THREE.Mesh(new THREE.BoxGeometry(sz * 0.3, 0.02, sz * 0.3), new THREE.MeshBasicMaterial({ color: 0xffffff }));
        b.position.y = (k + 0.5) * LAYER;
        cap.position.y = (k + 1) * LAYER + 0.005;
        b.visible = cap.visible = false;
        g.add(b, cap);
        layers.push({ b, cap });
      }
      const ring = new THREE.LineSegments(edge, new THREE.LineBasicMaterial({ color: 0xe5383b }));
      ring.position.y = 1.5 * LAYER;
      ring.visible = false;
      g.add(ring);
      T.field.add(g);
      T.blocks.push({ id: s.id, layers, ring });
    });
    invalidate();
  }

  /* ---------- data ---------- */
  function load(d) {
    R.data = d;
    R.t = 0;
    R.tlKey = '';
    R.idx = { pose: 0, world: -1, path: -1, poses: -1, ev: -1 };
    $('#rp-view').hidden = false;
    $('#rp-empty').hidden = true;
    $('#rp-scrub').max = 1000;
    const evs = d.events.slice(0, 500);
    $('#rp-events').replaceChildren(...evs.map((e, i) => {
      const li = el('li');
      const b = el('button', 'rp-ev');
      b.dataset.i = i;
      b.append(el('time', '', clock(e[0])), el('span', '', e[1] || '(idle)'), el('b', '', String(e[3])));
      b.onclick = () => { R.t = e[0]; sync(); };
      li.append(b);
      return li;
    }));
    ensureField().then(ensureThree).then((ok) => {
      if (!ok) return;
      const T = R.three;
      buildField();
      // robot trail: the whole pose list once (at most MAX_LINE points), drawn up to the playhead
      T.trailPts = [];
      for (let i = 0; i < d.pose.length; i += Math.ceil(d.pose.length / MAX_LINE)) T.trailPts.push(i);
      const a = T.trail.geometry.attributes.position;
      T.trailPts.forEach((pi, i) => { const p = poseVec(d.pose[pi]); a.setXYZ(i, p.x, p.y + 0.02, p.z); });
      a.needsUpdate = true;
      setView(R.view);
      setPlay(true);
      resize();
      drawTimeline();
      sync();
    });
  }

  function tierOf(z) {                 // nearest tier surface below base_link
    const h = R.data ? R.data.base_link_height : 0.5;
    let best = 0, bd = 1e9;
    R.field.tiers.forEach((tr, i) => { const dd = Math.abs(z - h - tr.z); if (dd < bd) { bd = dd; best = i; } });
    return best;
  }

  // pose row [t, x, y, z|null, yaw, tier?] -> three position of the robot bottom
  function poseVec(p) {
    const h = R.data.base_link_height;
    const z = p[3] === null ? (R.field ? R.field.tiers[p[5] || 0].z : 0) : p[3] - h;
    return mp(p[1], p[2], z);
  }

  // last index with time <= t (rows sorted by time; a row is [t, ...] or the world object with .t), -1 when none
  function findLast(rows, t) {
    const at = (r) => (Array.isArray(r) ? r[0] : r.t);
    let lo = 0, hi = rows.length - 1, r = -1;
    while (lo <= hi) { const m = (lo + hi) >> 1; if (at(rows[m]) <= t) { r = m; lo = m + 1; } else hi = m - 1; }
    return r;
  }

  function poseAt(t) {
    const P = R.data.pose;
    if (!P.length) return null;
    const i = Math.max(0, findLast(P, t)), a = P[i], b = P[Math.min(i + 1, P.length - 1)];
    const f = b[0] > a[0] ? Math.min(1, Math.max(0, (t - a[0]) / (b[0] - a[0]))) : 0;
    let dy = b[4] - a[4];
    dy = Math.atan2(Math.sin(dy), Math.cos(dy));
    const z = a[3] === null ? null : a[3] + ((b[3] === null ? a[3] : b[3]) - a[3]) * f;
    return { x: a[1] + (b[1] - a[1]) * f, y: a[2] + (b[2] - a[2]) * f, z, yaw: a[4] + dy * f, i, tier: a[5] || 0 };
  }

  function setLine(L, pts, z) {
    const a = L.geometry.attributes.position, n = Math.min(pts.length, MAX_LINE);
    for (let i = 0; i < n; i++) a.setXYZ(i, pts[i][0], z + 0.03, -pts[i][1]);
    a.needsUpdate = true;
    L.geometry.setDrawRange(0, n);
  }

  /* ---------- one moment: robot, lines, blocks, texts ---------- */
  function sync() {
    const d = R.data, T = R.three;
    if (!d) return;
    const t = Math.min(R.t, d.duration);
    $('#rp-clock').textContent = `${clock(t)} / ${clock(d.duration)}`;
    $('#rp-scrub').value = d.duration > 0 ? Math.round(t / d.duration * 1000) : 0;
    const wi = findLast(d.world, t), w = wi >= 0 ? d.world[wi] : null;
    texts(w);
    const ei = findLast(d.events, t);
    if (ei !== R.idx.ev) {
      R.idx.ev = ei;
      document.querySelectorAll('#rp-events button').forEach((b) => b.classList.toggle('now', +b.dataset.i === ei));
      const now = document.querySelector('#rp-events button.now');
      if (now) now.scrollIntoView({ block: 'nearest' });
    }
    drawTimeline();
    if (!T || !R.field) return;
    const p = poseAt(t);
    let tier = 0;
    if (p) {
      tier = p.z === null ? p.tier : tierOf(p.z);
      const v = poseVec([0, p.x, p.y, p.z, 0, p.tier]);
      T.robot.position.set(v.x, v.y + ROBOT / 2, v.z);
      T.robot.rotation.y = p.yaw;
      T.robot.visible = true;
      const n = T.trailPts.findIndex((pi) => pi > p.i);
      T.trail.geometry.setDrawRange(0, n < 0 ? T.trailPts.length : n);
    } else T.robot.visible = false;
    // planned path and /br/poses: the last one before t, drawn on the tier of the robot
    const tz = R.field.tiers[tier].z;
    const pa = findLast(d.path, t), po = findLast(d.poses, t);
    if (pa !== R.idx.path || tz !== R.idx.tz) setLine(T.plan, pa >= 0 ? d.path[pa][1] : [], tz);
    if (po !== R.idx.poses || tz !== R.idx.tz) setLine(T.poses, po >= 0 ? d.poses[po][1] : [], tz);
    R.idx.path = pa; R.idx.poses = po; R.idx.tz = tz;
    if (wi !== R.idx.world) { R.idx.world = wi; spots(w); }
    if (R.view === 'follow' && p) follow(p);
    invalidate();
  }

  function texts(w) {
    $('#rp-match').textContent = w ? clock(w.mt) : '-';
    $('#rp-score').textContent = w ? w.score : '0';
    $('#rp-task').textContent = w && w.task ? w.task : '-';
    $('#rp-why').textContent = w ? w.why : '';
    $('#rp-carry').textContent = w ? (w.carry.map((c) => BLOCK[c] || c).join(' ') || 'empty') + (w.mustika_carried ? ' + mustika' : '') : '-';
    $('#rp-transfer').textContent = w ? `earth ${w.earth}, sky ${w.sky}` : '-';
    $('#rp-mustika').textContent = w ? (MUSTIKA[w.mustika] || w.mustika) + (w.mandate ? ', mandate met' : '') : '-';
  }

  // blocks on the building spots; spot row = [id, tier, height, types, teams, contested]
  function spots(w) {
    const by = {};
    if (w) w.spots.forEach((s) => { by[s[0]] = s; });
    R.three.blocks.forEach((bl) => {
      const s = by[bl.id];
      for (let k = 0; k < 3; k++) {
        const L = bl.layers[k], ty = s ? s[3][k] : 0;
        L.b.visible = L.cap.visible = ty > 0;
        if (ty > 0) { L.b.material.color.setHex(TYPE[ty]); L.cap.material.color.setHex(TEAM[s[4][k]]); }
      }
      bl.ring.visible = !!(s && s[5]);
    });
  }

  /* ---------- camera ---------- */
  function setView(v) {
    R.view = v;
    document.querySelectorAll('#rp-views button').forEach((b) => b.setAttribute('aria-pressed', b.dataset.v === v));
    const T = R.three;
    if (!T) return;
    T.ctl.enabled = v !== 'follow';
    if (v === 'top') { T.cam.position.copy(mp(0, -0.01, 16)); T.ctl.target.set(0, 0, 0); }
    else if (v === 'tilt') { T.cam.position.copy(mp(0, -11, 9)); T.ctl.target.set(0, 0, 0); }
    T.ctl.update();
    const p = R.data && poseAt(R.t);
    if (v === 'follow' && p) follow(p);
    invalidate();
  }

  function follow(p) {
    const T = R.three, c = Math.cos(p.yaw), s = Math.sin(p.yaw), v = poseVec([0, p.x, p.y, p.z, 0, p.tier]);
    T.cam.position.copy(mp(p.x - c * 3.2, p.y - s * 3.2, v.y + 2.6));
    T.cam.lookAt(mp(p.x + c * 1.5, p.y + s * 1.5, v.y + 0.2));
  }

  /* ---------- timeline: score over time, task changes, playhead ---------- */
  function drawTimeline() {
    const cv = $('#rp-timeline'), d = R.data;
    if (!d || !R.visible || cv.clientWidth === 0 || cv.clientHeight === 0) return;     // 0 size canvas: skip
    const r = window.devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight;
    const key = `${Math.round(R.t / d.duration * w)}/${w}/${h}`;       // same pixel as last time: nothing to redraw
    if (key === R.tlKey) return;
    R.tlKey = key;
    if (cv.width !== Math.round(w * r) || cv.height !== Math.round(h * r)) { cv.width = Math.round(w * r); cv.height = Math.round(h * r); }
    const g = cv.getContext('2d'), css = getComputedStyle(document.documentElement);
    const col = (n, f) => css.getPropertyValue(n).trim() || f;
    g.setTransform(r, 0, 0, r, 0, 0);
    g.clearRect(0, 0, w, h);
    const dur = Math.max(d.duration, 0.1), top = 4, bot = h - 14;
    const mx = Math.max(10, ...d.world.map((x) => x.score));
    const X = (t) => (t / dur) * (w - 2) + 1, Y = (s) => bot - (s / mx) * (bot - top);
    g.strokeStyle = col('--line', '#888'); g.lineWidth = 1;
    g.beginPath(); g.moveTo(0, bot + 0.5); g.lineTo(w, bot + 0.5); g.stroke();
    g.strokeStyle = col('--muted', '#888'); g.globalAlpha = 0.35;
    d.events.forEach((e) => { g.beginPath(); g.moveTo(X(e[0]) + 0.5, top); g.lineTo(X(e[0]) + 0.5, bot); g.stroke(); });
    g.globalAlpha = 1;
    g.strokeStyle = col('--accent', '#08c'); g.lineWidth = 2; g.beginPath();
    let sc = 0;
    g.moveTo(X(0), Y(0));
    d.world.forEach((x) => { g.lineTo(X(x.t), Y(sc)); sc = x.score; g.lineTo(X(x.t), Y(sc)); });
    g.lineTo(X(dur), Y(sc));
    g.stroke();
    g.fillStyle = col('--muted', '#888'); g.font = '11px system-ui, sans-serif';
    g.fillText(`score ${mx}`, 4, 12);
    g.fillText('0:00', 2, h - 2);
    g.textAlign = 'right'; g.fillText(clock(dur), w - 2, h - 2); g.textAlign = 'left';
    g.strokeStyle = col('--bad', '#c00'); g.lineWidth = 2;
    const px = X(Math.min(R.t, dur));
    g.beginPath(); g.moveTo(px, 0); g.lineTo(px, bot); g.stroke();
  }

  /* ---------- play loop: runs only while visible, one frame at a time ---------- */
  function invalidate() {
    if (!R.visible || document.hidden || R.raf || !R.three) return;
    R.raf = requestAnimationFrame(frame);
  }

  function frame(now) {
    R.raf = 0;
    const T = R.three, d = R.data;
    const dt = Math.min(0.1, (now - R.last) / 1000);
    R.last = now;
    if (d && R.playing) {
      R.t += dt * R.speed;
      if (R.t >= d.duration) { R.t = d.duration; setPlay(false); }
      sync();                                     // sync asks for the next frame
    }
    if (!T || T.stage.clientWidth < 2 || T.stage.clientHeight < 2) return;      // no size: draw later, on resize
    T.rd.render(T.scene, T.cam);
  }

  function setPlay(p) {
    R.playing = p;
    R.last = performance.now();
    $('#rp-play').textContent = p ? 'Pause' : 'Play';
    invalidate();
  }

  $('#rp-play').onclick = () => {
    if (!R.data) return;
    if (!R.playing && R.t >= R.data.duration) R.t = 0;
    setPlay(!R.playing);
  };
  $('#rp-scrub').oninput = (e) => { if (R.data) { R.t = e.target.value / 1000 * R.data.duration; sync(); } };
  $('#rp-timeline').addEventListener('pointerdown', (e) => {
    const cv = e.currentTarget, move = (ev) => {
      if (!R.data) return;
      const b = cv.getBoundingClientRect();
      R.t = Math.max(0, Math.min(1, (ev.clientX - b.left) / b.width)) * R.data.duration;
      sync();
    };
    cv.setPointerCapture(e.pointerId);
    move(e);
    cv.onpointermove = move;
    cv.onpointerup = cv.onpointercancel = () => { cv.onpointermove = null; };
  });
  [1, 2, 4, 8].forEach((s) => {
    const b = el('button', 'btn', `${s}x`);
    b.setAttribute('aria-pressed', s === R.speed);
    b.onclick = () => { R.speed = s; [...$('#rp-speeds').children].forEach((x) => x.setAttribute('aria-pressed', x === b)); };
    $('#rp-speeds').append(b);
  });
  [['top', 'Top'], ['tilt', 'Tilt'], ['follow', 'Follow']].forEach(([v, label]) => {
    const b = el('button', 'btn', label);
    b.dataset.v = v;
    b.setAttribute('aria-pressed', v === R.view);
    b.onclick = () => setView(v);
    $('#rp-views').append(b);
  });
  document.addEventListener('visibilitychange', () => { if (!document.hidden) { R.last = performance.now(); resize(); invalidate(); } });
  window.addEventListener('resize', () => { resize(); drawTimeline(); });

  /* ---------- tab ---------- */
  async function show(on) {
    R.visible = on;
    if (!on) {
      clearTimeout(R.poll);
      if (R.raf) { cancelAnimationFrame(R.raf); R.raf = 0; }
      if (R.playing) setPlay(false);              // nothing runs in the background
      return;
    }
    refreshBags();
    await ensureField();
    if (R.data && await ensureThree()) { buildField(); resize(); drawTimeline(); sync(); }
  }

  // the first page click of app.js runs before this file is loaded (address #replay)
  if (S.tab === 'replay') show(true);

  return { show };
})();
