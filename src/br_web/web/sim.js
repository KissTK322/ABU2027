/* BR Control Simulation page (WB3): br_sim jobs, result table, histogram and sweep chart on plain canvas. */
'use strict';

const SIM = { meta: null, jobs: [], sel: [], results: {}, timer: null, busy: false };

/* ---------- small helpers ---------- */
function simF(v, d) { return typeof v === 'number' && isFinite(v) ? v.toFixed(d === undefined ? 1 : d) : '-'; }
function simCi(s) { return s.runs > 1 ? 1.96 * s.score.std / Math.sqrt(s.runs) : 0; }
function simTd(text, cls) { return el('td', cls || '', text); }
function simColor(name) { return getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888'; }
function simSetMsg(text) { $('#sim-msg').textContent = text || ''; }

/* ---------- form ---------- */
function simFill(sel, items, keep) {
  const old = sel.value;
  sel.replaceChildren(...items.map((x) => { const o = el('option', '', x.label || x); o.value = x.value !== undefined ? x.value : x; return o; }));
  if (keep && items.some((x) => (x.value !== undefined ? x.value : x) === old)) sel.value = old;
}

async function simLoadMeta() {
  try {
    SIM.meta = await api('sim/scenarios');
  } catch (e) { simSetMsg('Simulation is not available: ' + e.message); return; }
  const m = SIM.meta;
  simFill($('#sim-scenario'), m.scenarios, true);
  simFill($('#sim-strategy'), m.strategies, true);
  $('#sim-strategy').value = m.strategies.includes('lookahead') ? 'lookahead' : m.strategies[0];
  simFill($('#sim-engine'), m.engines, true);
  simFill($('#sim-key'), [{ value: '', label: '(no sweep)' }, ...m.sweep_keys], true);
  $('#sim-runs').max = m.max_runs;
}

$('#sim-form').addEventListener('submit', async (e) => {
  e.preventDefault();
  simSetMsg('');
  const body = {
    scenario: $('#sim-scenario').value,
    strategy: $('#sim-strategy').value,
    engine: $('#sim-engine').value,
    runs: parseInt($('#sim-runs').value, 10),
    seed: parseInt($('#sim-seed').value || '1', 10),
  };
  const depth = $('#sim-depth').value;
  if (depth !== '') body.depth = parseInt(depth, 10);
  const key = $('#sim-key').value;
  if (key) {
    const a = $('#sim-from').value, b = $('#sim-to').value, s = $('#sim-step').value;
    if (a === '' || b === '' || s === '') { simSetMsg('Sweep needs From, To and Step.'); return; }
    body.sweep = `${key}=${a}:${b}:${s}`;
  }
  try {
    await api('sim/run', { method: 'POST', body });
    simRefresh();
  } catch (err) { simSetMsg(err.message); }
});

$('#sim-stop').onclick = () => {
  api('sim/stop', { method: 'POST' }).then(simRefresh).catch((err) => simSetMsg(err.message));
};

/* ---------- job list ---------- */
async function simRefresh() {
  if (SIM.busy) return;
  SIM.busy = true;
  try {
    SIM.jobs = (await api('sim/jobs')).jobs;
    simRenderJobs();
  } catch (e) { /* offline or PIN dialog */ }
  SIM.busy = false;
}

function simRenderJobs() {
  const head = el('tr');
  ['#', 'Scenario', 'Strategy', 'Engine', 'Runs', 'State', 'Time', ''].forEach((h) => head.append(el('th', h === 'Runs' || h === 'Time' ? 'num' : '', h)));
  const rows = SIM.jobs.map((j) => {
    const tr = el('tr', SIM.sel.includes(j.id) ? 'sel' : '');
    const strat = j.strategy + (j.depth !== null ? ` d${j.depth}` : '');
    const runs = j.sweep ? `${j.runs} x ${j.points}` : String(j.runs);
    const badge = el('span', 'badge ' + (j.state === 'failed' ? 'failed' : j.state), j.state);
    const st = el('td'); st.append(badge);
    if (j.error) st.append(el('span', 'muted small', ' ' + j.error));
    const act = el('td');
    if (j.state === 'done') {
      const cb = el('input'); cb.type = 'checkbox'; cb.checked = SIM.sel.includes(j.id);
      cb.onchange = () => simToggle(j.id, cb.checked);
      const lab = el('label', 'small'); lab.append(cb, ' Compare');
      act.append(lab);
    } else if (j.state === 'queued' || j.state === 'running') {
      const b = el('button', 'btn danger', j.state === 'queued' ? 'Cancel' : 'Stop');
      b.onclick = () => api('sim/stop', { method: 'POST', body: { id: j.id } }).then(simRefresh).catch(() => {});
      act.append(b);
    }
    tr.append(simTd(String(j.id)), simTd(j.scenario + (j.sweep ? '  [' + j.sweep + ']' : '')), simTd(strat), simTd(j.engine),
      simTd(runs, 'num'), st, simTd(j.state === 'queued' ? '-' : simF(j.elapsed) + ' s', 'num'), act);
    return tr;
  });
  if (!rows.length) {
    const tr = el('tr'); tr.append(el('td', 'muted small', 'No jobs yet.')); rows.push(tr);
  }
  $('#sim-jobs').replaceChildren(head, ...rows);
}

async function simToggle(id, on) {
  SIM.sel = SIM.sel.filter((x) => x !== id);
  if (on) {
    SIM.sel.push(id);
    if (SIM.sel.length > 3) SIM.sel.shift();
  }
  simRenderJobs();
  for (const sid of SIM.sel) {
    if (!SIM.results[sid]) {
      try { SIM.results[sid] = await api('sim/result/' + sid); } catch (e) { simSetMsg(e.message); SIM.sel = SIM.sel.filter((x) => x !== sid); }
    }
  }
  simRenderResult();
}

/* ---------- result table, side by side ---------- */
function simLabel(r) {
  const j = r.job;
  return `#${j.id} ${j.scenario} ${j.strategy}${j.depth !== null ? ' d' + j.depth : ''} ${j.engine}`;
}

function simRenderResult() {
  const picked = SIM.sel.map((id) => SIM.results[id]).filter(Boolean);
  $('#sim-result').hidden = !picked.length;
  if (!picked.length) return;
  const singles = picked.filter((r) => !r.job.sweep);

  // one column per single-run result
  const rowsDef = [
    ['Runs', (s) => String(s.runs)],
    ['Mean score +/- 95% CI', (s) => `${simF(s.score.mean)} +/- ${simF(simCi(s))}`],
    ['Std', (s) => simF(s.score.std)],
    ['p10', (s) => simF(s.score.p10, 0)],
    ['p50', (s) => simF(s.score.p50, 0)],
    ['p90', (s) => simF(s.score.p90, 0)],
    ['P(mandate)', (s) => simF(100 * s.p_mandate) + ' %'],
    ['P(mustika)', (s) => simF(100 * s.p_mustika) + ' %'],
    ['Violations', (s) => String(s.violations)],
    ['Wall time', (s, r) => simF(r.job.elapsed) + ' s'],
  ];
  const t = $('#sim-cmp');
  if (singles.length) {
    const head = el('tr'); head.append(el('th', '', ''));
    singles.forEach((r) => head.append(el('th', 'num', simLabel(r))));
    const body = rowsDef.map(([name, fn]) => {
      const tr = el('tr'); tr.append(simTd(name));
      singles.forEach((r) => tr.append(simTd(fn(r.summary, r), 'num')));
      return tr;
    });
    t.replaceChildren(head, ...body);
  } else {
    t.replaceChildren();
  }

  // one chart card per result
  const box = $('#sim-charts');
  box.replaceChildren();
  for (const r of picked) {
    const card = el('div', 'sim-chart');
    card.append(el('div', 'small', simLabel(r) + (r.job.sweep ? '  sweep ' + r.job.sweep : '  score histogram')));
    const cv = el('canvas');
    card.append(cv);
    box.append(card);
    if (r.job.sweep) { simDrawSweep(cv, r); card.append(simSweepTable(r)); } else simDrawHist(cv, r.hist, r.summary);
  }

  // timeline of the last picked single run
  const tl = singles.length ? singles[singles.length - 1] : null;
  $('#sim-tl-title').textContent = tl ? simLabel(tl) : '(sweeps have no timeline)';
  const tt = $('#sim-tl');
  if (!tl || !tl.timeline.length) { tt.replaceChildren(); return; }
  const th = el('tr');
  ['t (s)', 'Actor', 'Action', 'POI', 'Dur (s)', 'OK', 'Score'].forEach((h) => th.append(el('th', h === 'Actor' || h === 'Action' || h === 'POI' ? '' : 'num', h)));
  tt.replaceChildren(th, ...tl.timeline.map((e) => {
    const tr = el('tr');
    tr.append(simTd(simF(e.t), 'num'), simTd(e.actor), simTd(e.action), simTd(e.poi), simTd(simF(e.duration), 'num'),
      simTd(e.success ? 'yes' : 'no', 'num'), simTd(String(e.score_after), 'num'));
    return tr;
  }));
}

function simSweepTable(r) {
  const wrap = el('div', 'sim-scroll');
  const t = el('table', 'table sim-table');
  const head = el('tr');
  ['Point', 'Mean +/- CI', 'p10', 'p50', 'p90', 'P(mand)', 'P(must)', 'Viol'].forEach((h) => head.append(el('th', h === 'Point' ? '' : 'num', h)));
  const rows = r.summary.sweep.map((p) => {
    const s = p.summary, tr = el('tr');
    tr.append(simTd(Object.entries(p.params).map(([k, v]) => `${k}=${v}`).join(' ')),
      simTd(`${simF(s.score.mean)} +/- ${simF(simCi(s))}`, 'num'), simTd(simF(s.score.p10, 0), 'num'), simTd(simF(s.score.p50, 0), 'num'),
      simTd(simF(s.score.p90, 0), 'num'), simTd(simF(100 * s.p_mandate) + ' %', 'num'), simTd(simF(100 * s.p_mustika) + ' %', 'num'),
      simTd(String(s.violations), 'num'));
    return tr;
  });
  t.append(head, ...rows);
  wrap.append(t);
  return wrap;
}

/* ---------- canvas charts ---------- */
function simPrep(cv) {
  const dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth || 320, h = cv.clientHeight || 220;
  cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
  const g = cv.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.font = '11px system-ui, sans-serif';
  return { g, w, h };
}

function simNiceMax(v) {
  if (v <= 0) return 1;
  const p = Math.pow(10, Math.floor(Math.log10(v)));
  const f = v / p;
  return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 5 ? 5 : 10) * p;
}

function simDrawHist(cv, hist, s) {
  const { g, w, h } = simPrep(cv);
  const L = 36, R = 8, T = 8, B = 24;
  const text = simColor('--muted'), line = simColor('--line'), bar = simColor('--accent');
  const counts = hist.counts, n = counts.length;
  const top = simNiceMax(Math.max(1, ...counts));
  g.strokeStyle = line; g.fillStyle = text;
  for (let i = 0; i <= 4; i++) {
    const y = T + (h - T - B) * (1 - i / 4);
    g.beginPath(); g.moveTo(L, y); g.lineTo(w - R, y); g.stroke();
    g.textAlign = 'right'; g.fillText(String(Math.round(top * i / 4)), L - 4, y + 4);
  }
  const bw = (w - L - R) / n;
  g.fillStyle = bar;
  counts.forEach((c, i) => {
    const bh = (h - T - B) * c / top;
    g.fillRect(L + i * bw + 1, h - B - bh, Math.max(1, bw - 2), bh);
  });
  g.fillStyle = text; g.textAlign = 'center';
  const span = hist.max - hist.min;
  for (let i = 0; i <= 4; i++) g.fillText(simF(hist.min + span * i / 4, 0), L + (w - L - R) * i / 4, h - 8);
  if (s && span > 0) {   // mean marker
    const x = L + (w - L - R) * (s.score.mean - hist.min) / span;
    g.strokeStyle = simColor('--warn'); g.lineWidth = 2;
    g.beginPath(); g.moveTo(x, T); g.lineTo(x, h - B); g.stroke(); g.lineWidth = 1;
  }
}

function simDrawSweep(cv, r) {
  const { g, w, h } = simPrep(cv);
  const L = 40, R = 36, T = 10, B = 26;
  const pts = r.summary.sweep;
  const keys = Object.keys(pts[0].params);
  const xs = pts.map((p, i) => (keys.length === 1 ? p.params[keys[0]] : i));
  const lo = Math.min(...xs), hi = Math.max(...xs);
  const ys = pts.map((p) => p.summary.score);
  const ymin = Math.min(...ys.map((s) => s.p10)), ymax = Math.max(...ys.map((s) => s.p90));
  const pad = (ymax - ymin) * 0.08 || 1;
  const y0 = ymin - pad, y1 = ymax + pad;
  const X = (x) => L + (hi > lo ? (x - lo) / (hi - lo) : 0.5) * (w - L - R);
  const Y = (y) => T + (1 - (y - y0) / (y1 - y0)) * (h - T - B);
  const P = (p) => T + (1 - p) * (h - T - B);
  const text = simColor('--muted'), line = simColor('--line'), c1 = simColor('--accent'), c2 = simColor('--warn');
  g.strokeStyle = line; g.fillStyle = text;
  for (let i = 0; i <= 4; i++) {
    const y = T + (h - T - B) * i / 4;
    g.beginPath(); g.moveTo(L, y); g.lineTo(w - R, y); g.stroke();
    g.textAlign = 'right'; g.fillText(simF(y1 - (y1 - y0) * i / 4, 0), L - 4, y + 4);
    g.textAlign = 'left'; g.fillText(simF(100 * (1 - i / 4), 0) + '%', w - R + 4, y + 4);
  }
  // p10..p90 band, mean line, P(mandate) dashed on the right axis
  g.fillStyle = c1 + '33';
  g.beginPath();
  pts.forEach((p, i) => { const f = i ? g.lineTo : g.moveTo; f.call(g, X(xs[i]), Y(p.summary.score.p90)); });
  for (let i = pts.length - 1; i >= 0; i--) g.lineTo(X(xs[i]), Y(pts[i].summary.score.p10));
  g.closePath(); g.fill();
  g.strokeStyle = c1; g.lineWidth = 2; g.beginPath();
  pts.forEach((p, i) => { const f = i ? g.lineTo : g.moveTo; f.call(g, X(xs[i]), Y(p.summary.score.mean)); });
  g.stroke();
  g.fillStyle = c1;
  pts.forEach((p, i) => { g.beginPath(); g.arc(X(xs[i]), Y(p.summary.score.mean), 3, 0, 6.3); g.fill(); });
  g.strokeStyle = c2; g.lineWidth = 1.5; g.setLineDash([5, 4]); g.beginPath();
  pts.forEach((p, i) => { const f = i ? g.lineTo : g.moveTo; f.call(g, X(xs[i]), P(p.summary.p_mandate)); });
  g.stroke(); g.setLineDash([]); g.lineWidth = 1;
  g.fillStyle = text; g.textAlign = 'center';
  const ticks = Math.min(5, pts.length);
  for (let i = 0; i < ticks; i++) {
    const k = ticks > 1 ? Math.round(i * (pts.length - 1) / (ticks - 1)) : 0;
    g.fillText(keys.length === 1 ? String(+xs[k].toFixed(4)) : '#' + k, X(xs[k]), h - 10);
  }
  g.textAlign = 'left'; g.fillStyle = c1; g.fillText('mean, p10-p90', L + 4, T + 10);
  g.fillStyle = c2; g.fillText('P(mandate)', L + 100, T + 10);
}

/* ---------- tab ---------- */
function simLoop() {
  if (S.tab !== 'sim') { SIM.timer = null; return; }
  simRefresh();
  SIM.timer = setTimeout(simLoop, 2000);
}

document.querySelector('.tabs button[data-tab="sim"]').addEventListener('click', () => {
  if (!SIM.meta) simLoadMeta();
  if (!SIM.timer) setTimeout(simLoop, 0);
});
window.addEventListener('resize', () => { if (S.tab === 'sim') simRenderResult(); });
