import { act, byId, poll, showMessage } from './workbench.js';
import { updateTelemetry } from './telemetry.js';

const canvas = byId('map');
const ctx = canvas.getContext('2d');
const layers = {};
const route = [];
let state;
let pose;
let ros;
let requested = false;
let center = [0, 0];
let ppm = 48;
let drag;
let previousSegments = '';
let previousCurves = '';
let previousMatrix = '';
let selectedKey = '';
let activeTab = 'cal';

const joyStatus = {
  disconnected: '无手柄',
  released: '运控放行',
  awaiting_start: 'Xbox',
};

const kindLabels = {
  forward: '直行',
  reverse: '倒车',
  spin_ccw: '左旋',
  spin_cw: '右旋',
  composite_fwd_left: '前左弯',
  composite_fwd_right: '前右弯',
  composite_rev_left: '后左弯',
  composite_rev_right: '后右弯',
  composite: '复合转弯',
};

const matrixRows = [
  { kind: 'forward', label: '直行' },
  { kind: 'reverse', label: '倒车' },
  { kind: 'spin_ccw', label: '左旋' },
  { kind: 'spin_cw', label: '右旋' },
  { kind: 'composite_fwd_left', label: '前左弯' },
  { kind: 'composite_fwd_right', label: '前右弯' },
  { kind: 'composite_rev_left', label: '后左弯' },
  { kind: 'composite_rev_right', label: '后右弯' },
];

function setInspectorTab(tab) {
  activeTab = tab;
  document.querySelectorAll('.insp-tab').forEach(btn => {
    btn.classList.toggle('active', btn.dataset.tab === tab);
  });
  byId('pane-cal').hidden = tab !== 'cal';
  byId('pane-curves').hidden = tab !== 'curves';
  byId('pane-telemetry').hidden = tab !== 'telemetry';
  byId('ndt-latency-pill')?.classList.toggle('active', tab === 'telemetry');
  if (tab === 'telemetry' && state) updateTelemetry(state);
}

function setMobileView(view) {
  const wb = byId('workbench');
  if (wb) wb.dataset.mobileView = view;
  document.querySelectorAll('.m-seg-btn').forEach(btn => {
    btn.classList.toggle('active', btn.dataset.mview === view);
  });
  if (view === 'telemetry') setInspectorTab('telemetry');
  else if (view === 'main') setInspectorTab('cal');
}

document.querySelectorAll('.insp-tab').forEach(btn => {
  btn.addEventListener('click', () => setInspectorTab(btn.dataset.tab));
});
document.querySelectorAll('.m-seg-btn').forEach(btn => {
  btn.addEventListener('click', () => setMobileView(btn.dataset.mview));
});
byId('ndt-latency-pill')?.addEventListener('click', () => {
  setInspectorTab(activeTab === 'telemetry' ? 'cal' : 'telemetry');
});

function connect(port) {
  if (ros) return;
  const url = new URL(location.href);
  url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:';
  url.port = port;
  url.pathname = '/';
  ros = new ROSLIB.Ros({ url: url.origin });
  new ROSLIB.Topic({ ros, name: '/web/cloud', messageType: 'std_msgs/String', queue_length: 1 }).subscribe(msg => {
    const data = JSON.parse(msg.data);
    const ts = performance.now();
    if (data.map) layers.cloud = [ts, data.map];
    if (data.source && data.scan2d) layers[data.source] = [ts, data.scan2d];
    if (data.source && data.base) layers[data.source + '_base'] = [ts, data.base];
  });
  new ROSLIB.Topic({ ros, name: '/web/ndt_map', messageType: 'std_msgs/String', queue_length: 1 }).subscribe(msg => {
    const data = JSON.parse(msg.data);
    layers.ndt_map = [performance.now(), data.points || []];
  });
}

function resolveKind(seg) {
  if (seg.kind !== 'composite') return seg.kind;
  const l = seg.target_left ?? seg.left_duty;
  const r = seg.target_right ?? seg.right_duty;
  if (l > 0 && r > 0) return l < r ? 'composite_fwd_left' : 'composite_fwd_right';
  if (l < 0 && r < 0) return l > r ? 'composite_rev_left' : 'composite_rev_right';
  return 'composite';
}

function update(next) {
  state = next;
  if (!state.session_open) {
    location.replace('/setup.html');
    return;
  }
  connect(state.environment.links.hardware[1]);
  const rawPose = state.fused_pose || state.drive_calibration?.pose;
  const valid = Boolean(rawPose && (state.pose_fresh || state.drive_calibration?.pose));
  if (valid) {
    pose = rawPose;
    const last = route.at(-1);
    if (!last || Math.hypot(pose[0] - last[0], pose[1] - last[1]) >= .035) route.push(pose);
  }
  byId('pose-x').textContent = pose ? pose[0].toFixed(2) : '—';
  byId('pose-y').textContent = pose ? pose[1].toFixed(2) : '—';
  byId('pose-yaw').textContent = pose ? `${(pose[2] * 180 / Math.PI) >= 0 ? '+' : ''}${(pose[2] * 180 / Math.PI).toFixed(1)}°` : '—';
  byId('phase-kf').textContent = String(state.keyframes ?? 0);
  byId('finish').disabled = state.busy || requested;
  updateTelemetry(state);
  if (state.drive_calibration) updateDrive();
  if (state.error) showMessage(state.error, true);
  else if (state.busy) showMessage('处理中…');
  else showMessage('');
}

function showSegments(segments) {
  const sig = JSON.stringify(segments || []);
  if (sig === previousSegments) return;
  previousSegments = sig;
  const list = segments || [];
  if (!list.length) {
    byId('segment-table').replaceChildren();
    return;
  }
  const table = document.createElement('table');
  table.className = 'data-table';
  table.createCaption().textContent = `平直段 (${list.length})`;
  const head = table.createTHead().insertRow();
  for (const label of ['动作', '档位', '时长', 'v', 'ω', 'L/R']) {
    const th = document.createElement('th');
    th.textContent = label;
    head.append(th);
  }
  const body = table.createTBody();
  for (const seg of list.slice().reverse()) {
    const tr = body.insertRow();
    const kind = resolveKind(seg);
    tr.insertCell().textContent = kindLabels[kind] || kind;
    tr.insertCell().textContent = Math.round(seg.gear_duty * 100) + '%';
    tr.insertCell().textContent = seg.duration_s.toFixed(1) + 's';
    tr.insertCell().textContent = seg.speed_mps.toFixed(2);
    tr.insertCell().textContent = (seg.angular_speed_radps * 180 / Math.PI).toFixed(1);
    tr.insertCell().textContent = `${seg.left_speed_mps.toFixed(2)}/${seg.right_speed_mps.toFixed(2)}`;
  }
  byId('segment-table').replaceChildren(table);
}

function renderFitPlot(linearRows, angularRows, linearMeasured, angularMeasured) {
  const svg = byId('cal-fit-svg');
  if (!svg) return;
  if (!linearRows.length && !angularRows.length) {
    svg.innerHTML = '<text x="180" y="74" text-anchor="middle" fill="#64748B" font-size="11">采集至少 1 段后自动生成拟合曲线</text>';
    return;
  }
  const W = 360, H = 144, padL = 32, padR = 32, padT = 10, padB = 22;
  const cw = W - padL - padR, ch = H - padT - padB;
  const maxV = Math.max(1.0, ...linearRows.map(p => Math.abs(p.speed_mps || 0)), ...linearMeasured.map(p => Math.abs(p.speed_mps || 0)));
  const maxW = Math.max(2.0, ...angularRows.map(p => Math.abs(p.angular_speed_radps || 0)), ...angularMeasured.map(p => Math.abs(p.angular_speed_radps || 0)));
  const px = u => padL + u * cw;
  const pyV = v => padT + ch - (v / maxV) * ch;
  const pyW = w => padT + ch - (w / maxW) * ch;
  const pathOf = (pts, getY) => pts.map((p, i) => `${i ? 'L' : 'M'}${px(p.duty).toFixed(1)},${getY(p).toFixed(1)}`).join('');
  const grid = [0, 0.25, 0.5, 0.75, 1].map(u => `<line x1="${px(u).toFixed(1)}" y1="${padT}" x2="${px(u).toFixed(1)}" y2="${padT + ch}" stroke="rgba(255,255,255,0.06)"/>`).join('')
    + [0, 0.5, 1].map(f => `<line x1="${padL}" y1="${(padT + ch * (1 - f)).toFixed(1)}" x2="${W - padR}" y2="${(padT + ch * (1 - f)).toFixed(1)}" stroke="rgba(255,255,255,0.06)"/>`).join('');
  const xLabels = [0, 0.25, 0.5, 0.75, 1].map(u => `<text x="${px(u).toFixed(1)}" y="${H - 6}" text-anchor="middle" fill="#64748B" font-size="9">${Math.round(u * 100)}%</text>`).join('');
  const yLabels = `<text x="${padL - 4}" y="${padT + 8}" text-anchor="end" fill="#38BDF8" font-size="9">${maxV.toFixed(1)}</text>`
    + `<text x="${padL - 4}" y="${padT + ch}" text-anchor="end" fill="#64748B" font-size="9">0</text>`
    + `<text x="${W - padR + 4}" y="${padT + 8}" text-anchor="start" fill="#A78BFA" font-size="9">${maxW.toFixed(1)}</text>`;
  const linPath = linearRows.length ? `<path d="${pathOf(linearRows, p => pyV(p.speed_mps))}" fill="none" stroke="#38BDF8" stroke-width="2" stroke-linecap="round"/>` : '';
  const angPath = angularRows.length ? `<path d="${pathOf(angularRows, p => pyW(p.angular_speed_radps))}" fill="none" stroke="#A78BFA" stroke-width="1.8" stroke-dasharray="4 3" stroke-linecap="round"/>` : '';
  const linDots = linearMeasured.map(p => `<circle cx="${px(p.duty).toFixed(1)}" cy="${pyV(p.speed_mps).toFixed(1)}" r="3.4" fill="#0F172A" stroke="#38BDF8" stroke-width="1.8"/>`).join('');
  const angDots = angularMeasured.map(p => `<circle cx="${px(p.duty).toFixed(1)}" cy="${pyW(p.angular_speed_radps).toFixed(1)}" r="3.4" fill="#0F172A" stroke="#A78BFA" stroke-width="1.8"/>`).join('');
  svg.innerHTML = grid + xLabels + yLabels + linPath + angPath + linDots + angDots;
}

function showCurves(drive) {
  const linearRows = (drive.linear_curve || []).filter(row => row.duty > 0);
  const angularRows = (drive.angular_curve || []).filter(row => row.duty > 0);
  const linearMeasured = drive.linear_measured || drive.analysis?.measured_linear || [];
  const angularMeasured = drive.angular_measured || drive.analysis?.measured_angular || [];
  const analysis = drive.analysis || {};
  const signature = JSON.stringify([linearRows, angularRows, linearMeasured, angularMeasured, analysis]);
  if (signature === previousCurves) return;
  previousCurves = signature;
  renderFitPlot(drive.linear_curve || [], drive.angular_curve || [], linearMeasured, angularMeasured);
  const nodes = [];
  const sections = [
    ['直线曲线 · m/s', linearRows, 'speed_mps'],
    ['旋转曲线 · °/s', angularRows, 'angular_speed_radps'],
  ];
  for (const [title, rows, measure] of sections) {
    if (!rows.length) continue;
    const table = document.createElement('table');
    table.className = 'data-table';
    table.createCaption().textContent = title;
    const head = table.createTHead().insertRow();
    for (const label of ['油门', '速度']) {
      const th = document.createElement('th');
      th.textContent = label;
      head.append(th);
    }
    const body = table.createTBody();
    for (const row of rows) {
      const line = body.insertRow();
      line.insertCell().textContent = (row.duty * 100).toFixed(1) + '%';
      const val = Math.abs(row[measure]);
      line.insertCell().textContent = val === 0 ? '0.000'
        : measure === 'speed_mps' ? val.toFixed(3) : (val * 180 / Math.PI).toFixed(1);
    }
    nodes.push(table);
  }
  byId('curve-tables').replaceChildren(...nodes);
}

function renderCellDetail(lookup, latestSeg) {
  const box = byId('cell-detail');
  let item = null;
  let label = '';
  let pct = 0;
  if (selectedKey && lookup.has(selectedKey)) {
    const [k, p] = selectedKey.split(':');
    item = lookup.get(selectedKey).at(-1);
    label = kindLabels[k] || k;
    pct = Number(p);
  } else if (latestSeg) {
    const k = resolveKind(latestSeg);
    item = latestSeg;
    label = kindLabels[k] || k;
    pct = Math.round(latestSeg.gear_duty * 100);
  }
  if (!item) {
    box.hidden = true;
    return;
  }
  box.hidden = false;
  byId('cell-detail-title').textContent = `${label} ${pct}%`;
  byId('cell-detail-val').textContent =
    `${item.duration_s.toFixed(1)}s · L ${item.left_speed_mps.toFixed(2)} / R ${item.right_speed_mps.toFixed(2)} m/s`;
}

function showMatrix(gears, activeGear, isRaw, segments) {
  const list = gears?.length ? gears : [0.2, 0.4, 0.6, 0.8, 1.0];
  const segList = segments || [];
  const activePct = Math.round((activeGear || 0.2) * 100);
  const latestSeg = segList.length ? segList[segList.length - 1] : null;
  const sig = JSON.stringify([list, activePct, isRaw, segList, selectedKey]);
  if (sig === previousMatrix) return;
  previousMatrix = sig;

  const lookup = new Map();
  for (const seg of segList) {
    const pct = Math.round(seg.gear_duty * 100);
    const key = `${resolveKind(seg)}:${pct}`;
    const prev = lookup.get(key) || [];
    prev.push(seg);
    lookup.set(key, prev);
  }

  const totalCells = matrixRows.length * list.length;
  const doneCount = lookup.size;
  byId('matrix-count').textContent = `${doneCount} / ${totalCells}`;
  byId('tab-matrix-count').textContent = `${doneCount}/${totalCells}`;
  byId('m-matrix-count').textContent = `${doneCount}/${totalCells}`;
  byId('matrix-prog').style.width = `${(doneCount / totalCells) * 100}%`;

  const table = byId('cal-matrix');
  const thead = document.createElement('thead');
  const headRow = thead.insertRow();
  headRow.append(document.createElement('th'));
  for (const g of list) {
    const pct = Math.round(g * 100);
    const th = document.createElement('th');
    th.textContent = `${pct}%`;
    if (isRaw && pct === activePct) th.classList.add('col-act');
    headRow.append(th);
  }

  const tbody = document.createElement('tbody');
  for (const rowDef of matrixRows) {
    const tr = tbody.insertRow();
    const lbl = tr.insertCell();
    lbl.className = 'row-lbl';
    lbl.textContent = rowDef.label;

    for (const g of list) {
      const pct = Math.round(g * 100);
      const key = `${rowDef.kind}:${pct}`;
      const cell = tr.insertCell();
      if (isRaw && pct === activePct) cell.classList.add('col-act');
      const items = lookup.get(key) || [];
      if (!items.length) {
        cell.textContent = '·';
        continue;
      }
      cell.classList.add('done');
      if (selectedKey === key || (!selectedKey && latestSeg && items.some(it => it.index === latestSeg.index))) {
        cell.classList.add('selected');
      }
      const lastItem = items[items.length - 1];
      if (rowDef.kind === 'forward' || rowDef.kind === 'reverse') {
        cell.textContent = Math.abs(lastItem.speed_mps).toFixed(2);
      } else if (rowDef.kind === 'spin_ccw' || rowDef.kind === 'spin_cw') {
        cell.textContent = `${Math.round(Math.abs(lastItem.angular_speed_radps) * 180 / Math.PI)}°`;
      } else {
        cell.classList.add('dot-only');
      }
      cell.addEventListener('click', () => {
        selectedKey = key;
        previousMatrix = '';
        showMatrix(gears, activeGear, isRaw, segments);
      });
    }
  }
  table.replaceChildren(thead, tbody);
  renderCellDetail(lookup, latestSeg);
}

function updateDrive() {
  const drive = state.drive_calibration;
  const current = state.calibration_state || {};
  const joy = state.environment.joy_state;
  const joyCal = drive.joy_cal || {};
  const locked = state.busy || requested;
  const tracking = Boolean(drive.pose);
  const mapLocked = Boolean(drive.map_locked);
  const allowed = !drive.blocker;

  const isRaw = joyCal.mode === 'calibration_raw';
  const gearPct = Math.round((joyCal.gear_duty || 0.2) * 100);

  // Topbar status pills
  byId('joy-status').textContent = joyStatus[joy] ?? '手柄';
  byId('joy-dot').className = 'dot ' + (joy === 'released' ? 'ok' : joy === 'awaiting_start' ? 'cyan' : '');

  const stagePill = byId('stage-pill');
  stagePill.textContent = !mapLocked ? '局部建图' : drive.applied ? '已应用' : '实车标定';
  stagePill.className = 'tag-pill ' + (drive.applied ? 'green' : '');

  // Stepper
  byId('step-map').textContent = mapLocked ? '✓ 局部建图' : '局部建图';
  byId('step-map').className = mapLocked ? 'step-done' : 'step-curr';
  byId('step-cal').className = mapLocked ? 'step-curr' : 'step-dim';
  byId('unlock-map').hidden = !mapLocked;
  byId('unlock-map').disabled = locked || isRaw;

  // Phase 1 vs Phase 2 map HUD
  byId('phase-lock-pill').hidden = mapLocked;
  byId('lock-map').disabled = locked || !tracking;
  byId('lock-map-mobile').hidden = mapLocked;
  byId('lock-map-mobile').disabled = locked || !tracking;
  byId('apply-drive').hidden = !mapLocked;

  // Gear strip
  document.querySelectorAll('#gear-strip .gear-cell').forEach(el => {
    el.classList.toggle('active', isRaw && Number(el.dataset.gear) === gearPct);
  });

  // Live HUD state (zero meta-descriptions!)
  let stateText = isRaw ? '待命' : '普通驾驶';
  let stateCls = isRaw ? 'raw' : '';
  if (!mapLocked) {
    stateText = tracking ? '局部建图中' : '等待定位';
    stateCls = '';
  } else if (drive.blocker) {
    stateText = drive.blocker;
    stateCls = 'danger';
  } else if (joyCal.braking) {
    stateText = 'LB 刹车';
    stateCls = 'danger';
  } else if (joyCal.wait_neutral) {
    stateText = '摇杆回中';
    stateCls = 'warn';
  } else if (drive.manual_status === 'recording') {
    stateText = `记录中 ${(drive.active_duration_s || 0).toFixed(1)}s`;
    stateCls = 'recording';
  } else if (drive.manual_status === 'ramping') {
    stateText = '爬坡中';
    stateCls = 'warn';
  }

  const liveSpeed = Math.abs(current.speed_mps || 0);
  const liveYaw = (current.yaw_rate_radps || 0) * 180 / Math.PI;
  const yawText = `${liveYaw >= 0 ? '+' : ''}${liveYaw.toFixed(1)}`;
  const modeLabel = !mapLocked ? '局部建图' : isRaw ? 'A · 裸占空比' : 'B · 普通驾驶';
  const gearLabel = !mapLocked ? `${state.keyframes ?? 0} KF` : isRaw ? `${gearPct}%` : '速度';

  // Desktop Floating Instrument HUD
  const hud = byId('cal-hud');
  hud.hidden = !mapLocked;
  hud.className = `cal-instrument glass ${stateCls}`.trim();
  byId('hud-mode').textContent = modeLabel;
  byId('hud-state').textContent = stateText;
  byId('hud-gear').textContent = gearLabel;
  byId('live-speed').innerHTML = `${liveSpeed.toFixed(2)}<span>m/s</span>`;
  byId('live-yaw').innerHTML = `${yawText}<span>°/s</span>`;

  // Mobile Field Hero
  const mHero = byId('m-hero');
  mHero.className = `m-hero ${stateCls}`.trim();
  byId('m-mode').textContent = modeLabel;
  byId('m-rec').textContent = stateText;
  byId('m-gear').textContent = gearLabel;
  byId('m-speed').innerHTML = `${liveSpeed.toFixed(2)}<span>m/s</span>`;
  byId('m-yaw').innerHTML = `${yawText}<span>°/s</span>`;

  showMatrix(joyCal.gears, joyCal.gear_duty, isRaw, drive.segments);

  // Trim card
  const trim = drive.trim || {};
  const analysis = drive.analysis || {};
  const deltaEl = byId('trim-delta');
  if (analysis.segment_count) {
    deltaEl.hidden = false;
    deltaEl.textContent = `${analysis.diff_pct >= 0 ? '+' : ''}${analysis.diff_pct.toFixed(2)}%`;
    deltaEl.className = 'trim-delta mono ' + (Math.abs(analysis.diff_pct) < 1.0 ? 'ok' : '');
    byId('trim-rec').textContent = `L ${analysis.left_trim_pm}‰ / R ${analysis.right_trim_pm}‰`;
  } else {
    deltaEl.hidden = true;
    byId('trim-rec').textContent = trim.queried ? `L ${trim.left_pm}‰ / R ${trim.right_pm}‰` : '—';
  }
  byId('trim-now').textContent = trim.queried ? `当前 ${trim.left_pm}/${trim.right_pm}` : '读取中';

  // Footer Actions
  const segCount = (drive.segments || []).length;
  byId('undo-drive').disabled = !mapLocked || segCount === 0 || locked || drive.manual_status === 'recording';
  byId('clear-drive').disabled = !mapLocked || segCount === 0 || locked || drive.manual_status === 'recording';
  byId('apply-drive').disabled = !mapLocked || locked || !allowed || !drive.straight_ready || drive.applied;
  byId('apply-drive').textContent = drive.applied ? '已应用' : '应用标定';

  showSegments(drive.segments);
  showCurves(drive);
}

function drawWheelchair(x, y, px, py, yaw) {
  ctx.save();
  ctx.translate(x(px), y(py));
  ctx.rotate(-yaw);
  ctx.fillStyle = '#0F172A';
  ctx.strokeStyle = '#38BDF8';
  ctx.lineWidth = 1.8;
  ctx.fillRect(-0.28 * ppm, -0.30 * ppm, 1.06 * ppm, 0.60 * ppm);
  ctx.strokeRect(-0.28 * ppm, -0.30 * ppm, 1.06 * ppm, 0.60 * ppm);
  ctx.strokeStyle = '#38BDF8';
  ctx.lineWidth = 2;
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  const tip = Math.max(10, 0.18 * ppm);
  const back = Math.max(5, 0.08 * ppm);
  const halfH = Math.max(5.5, 0.10 * ppm);
  ctx.beginPath();
  ctx.moveTo(-back, -halfH);
  ctx.lineTo(tip, 0);
  ctx.lineTo(-back, halfH);
  ctx.stroke();
  ctx.restore();
}

function draw(now) {
  const { clientWidth: width, clientHeight: height } = canvas;
  if (width && height) {
    const dpr = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(width * dpr) || canvas.height !== Math.round(height * dpr)) {
      canvas.width = Math.round(width * dpr);
      canvas.height = Math.round(height * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);
    const x = m => width / 2 + (m - center[0]) * ppm;
    const y = m => height / 2 - (m - center[1]) * ppm;

    ctx.strokeStyle = 'rgba(255, 255, 255, 0.032)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    const step = ppm < 20 ? 2 : 1;
    for (let m = Math.floor((center[0] - width / (2 * ppm)) / step) * step; x(m) <= width; m += step) {
      ctx.moveTo(x(m), 0); ctx.lineTo(x(m), height);
    }
    for (let m = Math.floor((center[1] - height / (2 * ppm)) / step) * step; y(m) >= 0; m += step) {
      ctx.moveTo(0, y(m)); ctx.lineTo(width, y(m));
    }
    ctx.stroke();

    function points(key, color, size, persist = false) {
      const stream = layers[key];
      if (!stream || (!persist && now - stream[0] > 1800)) return;
      ctx.fillStyle = color;
      const pts = stream[1];
      for (let i = 0; i < pts.length; i += 2) ctx.fillRect(x(pts[i]) - size / 2, y(pts[i + 1]) - size / 2, size, size);
    }
    if (byId('show-ndt-map')?.checked) points('ndt_map', 'rgba(148, 163, 184, 0.55)', 1.6, true);
    if (byId('show-cloud')?.checked) points('cloud', 'rgba(56, 189, 248, 0.85)', 2.0);
    if (byId('show-scans').checked) {
      points('scan_left', '#F59E0B', 2.2);
      points('scan_right', '#A78BFA', 2.2);
    }
    if (byId('show-nav-scan').checked) points('scan_nav', '#F472B6', 2.4);
    if (byId('show-path').checked && route.length) {
      ctx.strokeStyle = '#34D399';
      ctx.lineWidth = 2.2;
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      ctx.beginPath();
      ctx.moveTo(x(route[0][0]), y(route[0][1]));
      for (const [px, py] of route.slice(1)) ctx.lineTo(x(px), y(py));
      ctx.stroke();
    }
    if (pose) drawWheelchair(x, y, pose[0], pose[1], pose[2]);
    byId('scale-bar').style.width = Math.min(84, Math.max(24, step * ppm)) + 'px';
    byId('scale-text').textContent = step + ' m';
  }
  requestAnimationFrame(draw);
}

canvas.addEventListener('pointerdown', event => {
  drag = [event.clientX, event.clientY, ...center];
  canvas.setPointerCapture(event.pointerId);
});
canvas.addEventListener('pointermove', event => {
  if (drag) center = [drag[2] - (event.clientX - drag[0]) / ppm, drag[3] + (event.clientY - drag[1]) / ppm];
});
canvas.addEventListener('lostpointercapture', () => { drag = null; });
canvas.addEventListener('wheel', event => {
  event.preventDefault();
  ppm = Math.max(13, Math.min(170, ppm * Math.exp(-event.deltaY * .001)));
}, { passive: false });
byId('center').onclick = () => { center = pose ? pose.slice(0, 2) : [0, 0]; };

async function submit(action, options = {}) {
  if (requested) return;
  requested = true;
  showMessage('正在执行…');
  try {
    await act(action, options);
  } catch (error) {
    showMessage(error.message, true);
  } finally {
    requested = false;
  }
}

byId('finish').onclick = () => submit('stop');
byId('lock-map').onclick = () => submit('drive_lock_map');
byId('lock-map-mobile').onclick = () => submit('drive_lock_map');
byId('unlock-map').onclick = () => submit('drive_unlock_map');
byId('undo-drive').onclick = () => submit('drive_undo');
byId('clear-drive').onclick = () => submit('drive_clear');
byId('apply-drive').onclick = () => submit('drive_apply');
poll(update);
requestAnimationFrame(draw);
