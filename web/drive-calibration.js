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
const joyStatus = {
  disconnected: '手柄未连接',
  released: '手柄已连接 · 运控放行',
  awaiting_start: '手柄已连接 · 手柄接管中 (Start 释放)',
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
  byId('tracking').textContent = valid ? '定位正常' : state.ndt_health === 'lost' ? '定位丢失' : '等待定位';
  byId('tracking').classList.toggle('online', Boolean(valid));
  byId('pose-x').textContent = pose ? pose[0].toFixed(2) + ' m' : '—';
  byId('pose-y').textContent = pose ? pose[1].toFixed(2) + ' m' : '—';
  byId('pose-yaw').textContent = pose ? (pose[2] * 180 / Math.PI).toFixed(1) + '°' : '—';
  byId('keyframes').textContent = state.keyframes;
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
  byId('seg-count').textContent = String(list.length);
  byId('drive-segments').hidden = list.length === 0;
  if (!list.length) {
    byId('segment-table').replaceChildren();
    return;
  }
  const table = document.createElement('table');
  const head = table.createTHead().insertRow();
  for (const label of ['#', '动作', '档位', '时长', 'v (m/s)', 'ω (°/s)', 'L/R (m/s)']) {
    const th = document.createElement('th');
    th.scope = 'col';
    th.textContent = label;
    head.append(th);
  }
  const body = table.createTBody();
  for (const seg of list.slice().reverse()) {
    const tr = body.insertRow();
    const kind = resolveKind(seg);
    tr.insertCell().textContent = String(seg.index);
    tr.insertCell().textContent = kindLabels[kind] || kind;
    tr.insertCell().textContent = Math.round(seg.gear_duty * 100) + '%';
    tr.insertCell().textContent = seg.duration_s.toFixed(1) + 's';
    tr.insertCell().textContent = seg.speed_mps.toFixed(2);
    tr.insertCell().textContent = (seg.angular_speed_radps * 180 / Math.PI).toFixed(1);
    tr.insertCell().textContent = `${seg.left_speed_mps.toFixed(2)} / ${seg.right_speed_mps.toFixed(2)}`;
  }
  byId('segment-table').replaceChildren(table);
}

function showCurves(drive) {
  const linearRows = (drive.linear_curve || []).filter(row => row.duty > 0);
  const angularRows = (drive.angular_curve || []).filter(row => row.duty > 0);
  const analysis = drive.analysis || {};
  const signature = JSON.stringify([linearRows, angularRows, analysis]);
  if (signature === previousCurves) return;
  previousCurves = signature;
  const nodes = [];
  if (analysis.segment_count) {
    const summary = document.createElement('p');
    summary.className = 'muted';
    summary.textContent =
      `左右轮速度差 ${analysis.diff_pct >= 0 ? '+' : ''}${analysis.diff_pct.toFixed(2)}%` +
      ` · 建议写入 ESP32 NVS 配平：左 ${analysis.left_trim_pm}‰ / 右 ${analysis.right_trim_pm}‰（${analysis.trim_method}）`;
    nodes.push(summary);
  }
  const sections = [
    ['平衡后直线曲线 · m/s', linearRows, 'speed_mps'],
    [analysis.rotation_source === 'measured' ? '实测旋转曲线 · °/s' : '估算旋转曲线 · °/s', angularRows, 'angular_speed_radps'],
  ];
  for (const [title, rows, measure] of sections) {
    if (!rows.length) continue;
    const table = document.createElement('table');
    table.createCaption().textContent = title;
    const head = table.createTHead().insertRow();
    for (const label of ['逻辑油门', '速度']) {
      const header = document.createElement('th');
      header.scope = 'col';
      header.textContent = label;
      head.append(header);
    }
    const body = table.createTBody();
    for (const row of rows) {
      const line = body.insertRow();
      line.insertCell().textContent = (row.duty * 100).toFixed(1) + '%';
      const val = Math.abs(row[measure]);
      line.insertCell().textContent = val === 0 ? '0.000 (死区)'
        : measure === 'speed_mps' ? val.toFixed(3) : (val * 180 / Math.PI).toFixed(1);
    }
    nodes.push(table);
  }
  byId('curve-tables').replaceChildren(...nodes);
}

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
let previousMatrix = '';

function resolveKind(seg) {
  if (seg.kind !== 'composite') return seg.kind;
  const l = seg.target_left ?? seg.left_duty;
  const r = seg.target_right ?? seg.right_duty;
  if (l > 0 && r > 0) return l < r ? 'composite_fwd_left' : 'composite_fwd_right';
  if (l < 0 && r < 0) return l > r ? 'composite_rev_left' : 'composite_rev_right';
  return 'composite';
}

function showMatrix(gears, activeGear, isRaw, segments) {
  const list = gears?.length ? gears : [0.2, 0.4, 0.6, 0.8, 1.0];
  const segList = segments || [];
  const activePct = Math.round((activeGear || 0.2) * 100);
  const latestSeg = segList.length ? segList[segList.length - 1] : null;
  const sig = JSON.stringify([list, activePct, isRaw, segList]);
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
  byId('matrix-count').textContent = `${lookup.size}/${totalCells} 已测 · 乱序可覆盖`;

  const table = byId('cal-matrix');
  const thead = document.createElement('thead');
  const headRow = thead.insertRow();
  const corner = document.createElement('th');
  corner.textContent = '项目 \\ 档';
  headRow.append(corner);
  for (const g of list) {
    const pct = Math.round(g * 100);
    const th = document.createElement('th');
    th.textContent = `${pct}%`;
    if (isRaw && pct === activePct) th.classList.add('active-col');
    headRow.append(th);
  }

  const tbody = document.createElement('tbody');
  for (const rowDef of matrixRows) {
    const tr = tbody.insertRow();
    const rowHead = document.createElement('th');
    rowHead.scope = 'row';
    rowHead.textContent = rowDef.label;
    tr.append(rowHead);

    for (const g of list) {
      const pct = Math.round(g * 100);
      const cell = tr.insertCell();
      cell.className = 'cell';
      if (isRaw && pct === activePct) cell.classList.add('active-col');
      const items = lookup.get(`${rowDef.kind}:${pct}`) || [];
      if (!items.length) {
        cell.textContent = '—';
        continue;
      }
      cell.classList.add('done');
      const lastItem = items[items.length - 1];
      if (latestSeg && items.some(item => item.index === latestSeg.index)) {
        cell.classList.add('latest');
      }
      if (rowDef.kind === 'forward' || rowDef.kind === 'reverse') {
        cell.textContent = Math.abs(lastItem.speed_mps).toFixed(2);
      } else if (rowDef.kind === 'spin_ccw' || rowDef.kind === 'spin_cw') {
        cell.textContent = `${Math.round(Math.abs(lastItem.angular_speed_radps) * 180 / Math.PI)}°`;
      } else {
        cell.textContent = items.length > 1 ? `✓${items.length}` : '✓';
      }
      cell.title = items.map(item =>
        `${rowDef.label} ${pct}% (${item.duration_s.toFixed(1)}s): v=${item.speed_mps.toFixed(2)} m/s, ω=${(item.angular_speed_radps * 180 / Math.PI).toFixed(1)}°/s`
      ).join('\n');
    }
  }
  table.replaceChildren(thead, tbody);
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

  byId('joy-status').hidden = false;
  byId('joy-status').textContent = joyStatus[joy] ?? '等待手柄状态';
  byId('joy-status').classList.toggle('online', joy === 'released' || joy === 'awaiting_start');
  byId('drive-panel').hidden = false;
  byId('pose-panel').hidden = true;
  byId('tracking').textContent = mapLocked ? '定位模式已就绪' : tracking ? '局部建图中' : '等待首帧定位';
  byId('tracking').classList.toggle('online', mapLocked);

  const isRaw = joyCal.mode === 'calibration_raw';
  const gearPct = Math.round((joyCal.gear_duty || 0.2) * 100);
  byId('drive-title').textContent = !mapLocked
    ? '第一步 · 局部建图'
    : drive.applied
      ? '标定已应用到 ESP32 与底盘'
      : isRaw ? `第二步 · A 裸占空比标定 (${gearPct}%)` : '第二步 · 准备标定 / 普通驾驶 (B)';

  let hint = current.hint || '先用手柄 B（普通驾驶 · 速度模式）或手推建立临时局部地图，地图够用后点击「确认局部地图」。';
  if (drive.blocker) hint = drive.blocker;
  else if (!mapLocked && !tracking) hint = '等待雷达建立首帧局部图…';
  else if (mapLocked && !(drive.segments || []).length && drive.manual_status !== 'recording') {
    hint = isRaw
      ? `十字键调档 (20%–100%)，推杆保持 ≥ 0.6s 松手即记；可乱序执行，同动作同档位最新覆盖旧值。`
      : '局部图已锁定！按手柄 A 进入裸占空比标定，或保持 B 普通驾驶移动车体。';
  }
  byId('drive-instruction').textContent = hint;

  byId('map-stage-bar').hidden = false;
  byId('lock-map').hidden = mapLocked;
  byId('unlock-map').hidden = !mapLocked;
  byId('lock-map').disabled = locked || !tracking;
  byId('unlock-map').disabled = locked || isRaw;

  byId('manual-cal-box').hidden = !mapLocked;
  byId('cal-hero').classList.toggle('raw', isRaw);
  byId('joy-mode-badge').textContent = isRaw ? 'A · 裸占空比' : 'B · 普通驾驶';
  byId('gear-badge').textContent = isRaw ? `${gearPct}%` : '速度';

  const banner = byId('manual-live');
  banner.classList.remove('recording', 'ramping', 'danger');
  let liveText = '等待推杆…';
  let hudState = isRaw ? '等待推杆' : '按 A 进入标定';
  let hudClass = isRaw ? 'raw' : '';
  if (drive.blocker) {
    liveText = drive.blocker;
    hudState = drive.blocker;
    hudClass = 'danger';
    banner.classList.add('danger');
  } else if (joyCal.braking) {
    liveText = 'LB 刹车保持中（本段不记录）';
    hudState = 'LB 刹车';
    hudClass = 'danger';
    banner.classList.add('danger');
  } else if (joyCal.wait_neutral) {
    liveText = '请先将摇杆回中再推杆';
    hudState = '摇杆回中后可用';
    hudClass = 'warn';
    banner.classList.add('ramping');
  } else if (drive.manual_status === 'recording') {
    const sec = (drive.active_duration_s || 0).toFixed(1);
    liveText = `正在记录平直段：${sec} s（松手即保存）`;
    hudState = `记录中 ${sec}s`;
    hudClass = 'recording';
    banner.classList.add('recording');
  } else if (drive.manual_status === 'ramping') {
    liveText = `正在爬坡到 ${gearPct}%…`;
    hudState = '爬坡中…';
    hudClass = 'warn';
    banner.classList.add('ramping');
  } else if (isRaw) {
    liveText = `就绪 · 十字键换挡（当前 ${gearPct}%），推杆保持 ≥ 0.6s`;
    hudState = '推杆开跑';
  } else {
    liveText = '当前 B 普通驾驶（巡航 0.5 · 疾跑 1.0 m/s），按 A 开始标定';
  }
  banner.textContent = liveText;

  const liveSpeed = Math.abs(current.speed_mps || 0);
  const liveYaw = Math.abs((current.yaw_rate_radps || 0) * 180 / Math.PI);
  byId('live-speed').textContent = `${liveSpeed.toFixed(2)} m/s`;
  byId('live-yaw').textContent = `${liveYaw.toFixed(1)} °/s`;

  const hud = byId('cal-hud');
  hud.hidden = !mapLocked;
  hud.className = `cal-hud ${hudClass}`.trim();
  byId('hud-mode').textContent = isRaw ? 'A 裸占空比' : 'B 普通驾驶';
  byId('hud-gear').textContent = isRaw ? `${gearPct}%` : `${liveSpeed.toFixed(2)} m/s`;
  byId('hud-state').textContent = `${hudState} · v=${liveSpeed.toFixed(2)} m/s · ω=${liveYaw.toFixed(1)} °/s`;

  showMatrix(joyCal.gears, joyCal.gear_duty, isRaw, drive.segments);

  const trim = drive.trim || {};
  const analysis = drive.analysis || {};
  const trimNow = trim.queried ? `ESP32 NVS：左 ${trim.left_pm}‰ / 右 ${trim.right_pm}‰` : 'ESP32 NVS：读取中…';
  const trimRec = analysis.segment_count
    ? `  →  实测偏差 ${analysis.diff_pct >= 0 ? '+' : ''}${analysis.diff_pct.toFixed(2)}%（建议 左 ${analysis.left_trim_pm}‰ / 右 ${analysis.right_trim_pm}‰）`
    : '';
  byId('trim-summary').textContent = trimNow + trimRec;

  const segCount = (drive.segments || []).length;
  byId('undo-drive').hidden = !mapLocked || segCount === 0;
  byId('clear-drive').hidden = !mapLocked || segCount === 0;
  byId('apply-drive').hidden = !mapLocked || !drive.straight_ready || drive.applied;
  byId('undo-drive').disabled = locked || drive.manual_status === 'recording';
  byId('clear-drive').disabled = locked || drive.manual_status === 'recording';
  byId('apply-drive').disabled = locked || !allowed || !drive.straight_ready;
  byId('drive-actions').hidden = !mapLocked;

  showSegments(drive.segments);
  const hasRows = (drive.linear_curve?.some(r => r.duty > 0) || drive.angular_curve?.some(r => r.duty > 0));
  byId('drive-results').hidden = !hasRows;
  showCurves(drive);
}

function drawWheelchair(x, y, px, py, yaw) {
  ctx.save();
  ctx.translate(x(px), y(py));
  ctx.rotate(-yaw);
  ctx.fillStyle = '#13283c88';
  ctx.strokeStyle = '#9fe6d3';
  ctx.lineWidth = 1.6;
  ctx.fillRect(-0.28 * ppm, -0.30 * ppm, 1.06 * ppm, 0.60 * ppm);
  ctx.strokeRect(-0.28 * ppm, -0.30 * ppm, 1.06 * ppm, 0.60 * ppm);
  ctx.fillStyle = '#c5f7e7';
  const tip = Math.max(12, 0.20 * ppm);
  const back = Math.max(7, 0.12 * ppm);
  const halfH = Math.max(6.5, 0.11 * ppm);
  ctx.beginPath();
  ctx.moveTo(tip, 0);
  ctx.lineTo(-back, halfH);
  ctx.lineTo(-back * 0.45, 0);
  ctx.lineTo(-back, -halfH);
  ctx.closePath();
  ctx.fill();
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
    ctx.strokeStyle = '#253638';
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
    function points(key, color, size) {
      const stream = layers[key];
      if (!stream || now - stream[0] > 1800) return;
      ctx.fillStyle = color;
      const points = stream[1];
      for (let i = 0; i < points.length; i += 2) ctx.fillRect(x(points[i]) - size / 2, y(points[i + 1]) - size / 2, size, size);
    }
    if (byId('show-cloud').checked) points('cloud', '#7ebee899', 1.6);
    if (byId('show-scans').checked) {
      points('scan_left', '#f6b370', 2.2);
      points('scan_right', '#b99aea', 2.2);
    }
    if (byId('show-nav-scan').checked) points('scan_nav', '#ff9eb5', 2.6);
    if (byId('show-path').checked && route.length) {
      ctx.strokeStyle = '#9fe6d3';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(x(route[0][0]), y(route[0][1]));
      for (const [px, py] of route.slice(1)) ctx.lineTo(x(px), y(py));
      ctx.stroke();
    }
    if (pose) drawWheelchair(x, y, pose[0], pose[1], pose[2]);
    byId('scale').style.width = (step * ppm) + 'px';
    byId('scale').textContent = step + ' m';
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
byId('unlock-map').onclick = () => submit('drive_unlock_map');
byId('undo-drive').onclick = () => submit('drive_undo');
byId('clear-drive').onclick = () => submit('drive_clear');
byId('apply-drive').onclick = () => submit('drive_apply');
poll(update);
requestAnimationFrame(draw);
