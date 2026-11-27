import { byId } from './workbench.js';

const baseStateMap = {
  READY: { text: 'ESP32', level: 'ok', detail: '就绪' },
  RUNNING: { text: 'ESP32', level: 'ok', detail: '运行中' },
  BRAKE: { text: 'ESP32', level: 'ok', detail: '驻车' },
  DRIVE: { text: 'ESP32', level: 'ok', detail: '驾驶' },
  COAST: { text: 'ESP32', level: 'cyan', detail: '滑行' },
  MIXED: { text: 'ESP32', level: 'ok', detail: '混合' },
  ESTOP_OPEN: { text: '急停断开', level: 'error', detail: '急停断开' },
  ESTOP_LATCHED: { text: '急停锁存', level: 'error', detail: '急停锁存' },
  DISCONNECTED: { text: 'ESP32 离线', level: 'error', detail: '离线' },
};

export function joyStatusInfo(joy) {
  if (joy === 'awaiting_start') return { text: '手柄接管', dot: 'cyan' };
  if (joy === 'released') return { text: '已放行', dot: 'ok' };
  if (joy === 'disconnected') return { text: '手柄离线', dot: 'error' };
  return { text: '手柄', dot: '' };
}

export function baseStatusInfo(state) {
  const base = state?.telemetry?.base || {};
  const env = state?.environment || {};
  const name = env.kind === 'hardware' ? 'ESP32' : '仿真底盘';
  const rawState = base.state || env.base_state || '';
  const connected = base.connected ?? env.base_connected;
  if (rawState === 'ESTOP_OPEN') return { text: '急停断开', level: 'error', detail: '急停断开', rawState };
  if (rawState === 'ESTOP_LATCHED' || base.stop_latched) return { text: '急停锁存', level: 'error', detail: '急停锁存', rawState };
  if (connected === false || rawState === 'DISCONNECTED') return { text: `${name} 离线`, level: 'error', detail: '离线', rawState };
  if (baseStateMap[rawState]) return { ...baseStateMap[rawState], text: name, rawState };
  return { text: connected ? name : `${name} 等待`, level: connected ? 'ok' : 'warn', detail: connected ? '就绪' : '等待', rawState };
}

function fmtCount(n) {
  if (!Number.isFinite(n)) return '—';
  if (n >= 1000) return `${(n / 1000).toFixed(1)}k`;
  return String(Math.round(n));
}

function buildPanel(panel) {
  if (!panel || panel.dataset.built) return;
  panel.dataset.built = '1';
  panel.innerHTML = `
    <div class="chart-card">
      <div class="sec-head">
        <span class="sec-title">NDT 延迟</span>
        <span id="tel-ndt-meta" class="sec-meta mono">—</span>
      </div>
      <div class="chart-kpi-row">
        <div class="ckpi-group">
          <div class="ckpi">
            <span class="ckpi-lbl"><span class="dot ok"></span>配准</span>
            <span id="tel-exec" class="ckpi-val mono">—</span>
          </div>
          <div class="ckpi">
            <span class="ckpi-lbl"><span class="dot cyan"></span>总延迟</span>
            <span id="tel-latency" class="ckpi-val mono">—</span>
          </div>
        </div>
        <div class="ckpi-sub mono">
          <div>峰值 <b id="tel-peak">—</b></div>
          <div>位姿龄 <b id="tel-age">—</b></div>
        </div>
      </div>
      <canvas id="tel-ndt-canvas" height="112" aria-label="NDT 延迟曲线"></canvas>
    </div>

    <div class="kpi-grid">
      <div class="kpi-tile">
        <span class="kpi-tile-lbl">TP / NVTL</span>
        <span id="tel-quality" class="kpi-tile-val mono">—</span>
        <span id="tel-quality-sub" class="kpi-tile-sub mono">—</span>
      </div>
      <div class="kpi-tile">
        <span class="kpi-tile-lbl">EKF 采纳</span>
        <span id="tel-ekf" class="kpi-tile-val mono">—</span>
        <span id="tel-ekf-sub" class="kpi-tile-sub mono">—</span>
      </div>
      <div class="kpi-tile">
        <span id="tel-base-lbl" class="kpi-tile-lbl">底盘</span>
        <span id="tel-base" class="kpi-tile-val">—</span>
        <span id="tel-base-sub" class="kpi-tile-sub mono">—</span>
      </div>
      <div class="kpi-tile">
        <span class="kpi-tile-lbl">点云</span>
        <span id="tel-map-stats" class="kpi-tile-val mono">—</span>
        <span id="tel-map-sub" class="kpi-tile-sub mono">—</span>
      </div>
    </div>

    <div>
      <div class="sec-head"><span class="sec-title">传感器</span></div>
      <div id="tel-sensors" class="sensor-list"></div>
    </div>
  `;
}

function updateMiniSpark(history) {
  const poly = byId('ndt-mini-spark');
  if (!poly) return;
  const vals = (history || []).slice(-12).map(r => r?.[0]).filter(v => Number.isFinite(v));
  if (vals.length < 2) {
    poly.setAttribute('points', '');
    return;
  }
  const max = Math.max(...vals, 60);
  const pts = vals.map((v, i) => {
    const x = 1 + (i / (vals.length - 1)) * 32;
    const y = 12 - Math.min(1, Math.max(0, v / max)) * 10;
    return `${x.toFixed(1)},${y.toFixed(1)}`;
  }).join(' ');
  poly.setAttribute('points', pts);
  const last = vals.at(-1);
  poly.setAttribute('stroke', last >= 100 ? '#EF4444' : last >= 55 ? '#F59E0B' : '#34D399');
}

function drawLatencyChart(canvas, history) {
  if (!canvas) return;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight || 112;
  if (!width || !height) return;
  const dpr = window.devicePixelRatio || 1;
  const pw = Math.round(width * dpr);
  const ph = Math.round(height * dpr);
  if (canvas.width !== pw || canvas.height !== ph) {
    canvas.width = pw;
    canvas.height = ph;
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);

  const padL = 2;
  const padR = 38;
  const padT = 10;
  const padB = 10;
  const plotW = Math.max(40, width - padL - padR);
  const plotH = Math.max(30, height - padT - padB);

  const execVals = history.map(r => (Array.isArray(r) && Number.isFinite(r[0]) ? r[0] : null));
  const latVals = history.map(r => (Array.isArray(r) && Number.isFinite(r[1]) ? r[1] : null));
  const allVals = [...execVals, ...latVals].filter(v => v !== null && v >= 0);
  const rawMax = allVals.length ? Math.max(...allVals, 108) : 120;
  const yMax = Math.ceil(rawMax / 50) * 50;
  const yOf = val => padT + plotH - (Math.max(0, Math.min(yMax, val)) / yMax) * plotH;

  ctx.font = '500 9.5px "JetBrains Mono", Consolas, monospace';
  ctx.textBaseline = 'middle';
  ctx.textAlign = 'right';
  const ticks = yMax <= 150 ? [50, 100] : [Math.round(yMax / 2), 100];
  for (const ms of ticks) {
    const y = yOf(ms);
    const isBudget = ms === 100;
    ctx.save();
    ctx.strokeStyle = isBudget ? 'rgba(245, 158, 11, 0.5)' : 'rgba(255, 255, 255, 0.06)';
    ctx.lineWidth = 1;
    if (isBudget) ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(padL, y);
    ctx.lineTo(padL + plotW, y);
    ctx.stroke();
    ctx.restore();
    ctx.fillStyle = isBudget ? '#F59E0B' : '#556175';
    ctx.fillText(`${ms}ms`, width - 2, y);
  }

  if (!allVals.length) return;

  const count = history.length;
  const xOf = idx => (count <= 1 ? padL + plotW : padL + (idx / (count - 1)) * plotW);

  const plotSeries = (values, stroke, fillGradient, dotFn) => {
    const pts = [];
    values.forEach((v, idx) => {
      if (v !== null && v >= 0) pts.push([xOf(idx), yOf(v), v]);
    });
    if (!pts.length) return;
    if (fillGradient && pts.length > 1) {
      const grad = ctx.createLinearGradient(0, padT, 0, padT + plotH);
      grad.addColorStop(0, fillGradient[0]);
      grad.addColorStop(1, fillGradient[1]);
      ctx.fillStyle = grad;
      ctx.beginPath();
      ctx.moveTo(pts[0][0], padT + plotH);
      for (const [px, py] of pts) ctx.lineTo(px, py);
      ctx.lineTo(pts.at(-1)[0], padT + plotH);
      ctx.closePath();
      ctx.fill();
    }
    ctx.strokeStyle = stroke;
    ctx.lineWidth = 1.8;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.beginPath();
    pts.forEach(([px, py], i) => (i === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py)));
    ctx.stroke();

    if (dotFn) {
      pts.forEach(([px, py, v], i) => {
        const color = dotFn(v, i === pts.length - 1);
        if (!color) return;
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(px, py, i === pts.length - 1 ? 3 : 2.4, 0, Math.PI * 2);
        ctx.fill();
      });
    }
  };

  plotSeries(latVals, '#38BDF8', ['rgba(56,189,248,0.2)', 'rgba(56,189,248,0)'], (v, last) => {
    if (v >= 120) return '#EF4444';
    return last ? '#38BDF8' : null;
  });
  plotSeries(execVals, '#34D399', null, (v, last) => {
    if (v >= 100) return '#EF4444';
    if (v >= 55) return '#F59E0B';
    return last ? '#34D399' : null;
  });
}

export function updateTelemetry(state, ids = {}) {
  const tel = state?.telemetry || {};
  const ndt = tel.ndt || {};
  const ekf = tel.ekf || {};
  const sensors = tel.sensors || {};
  const base = tel.base || {};
  const env = state?.environment || {};

  const execMs = Number.isFinite(ndt.execution_ms) ? ndt.execution_ms : null;
  const latMs = Number.isFinite(ndt.latency_ms) && ndt.latency_ms >= 0 ? ndt.latency_ms : null;
  const ageMs = Number.isFinite(ndt.pose_age_ms) ? ndt.pose_age_ms : null;
  const history = Array.isArray(ndt.history) ? ndt.history : [];

  let ndtLevel = 'warn';
  if (ndt.health === 'lost' || (execMs !== null && execMs >= 95) || (latMs !== null && latMs >= 160) || (ageMs !== null && ageMs > 1500)) {
    ndtLevel = 'error';
  } else if (execMs !== null && execMs < 55 && (latMs === null || latMs < 110)) {
    ndtLevel = 'ok';
  }

  // 1. Topbar NDT pill + mobile NDT readout
  const ndtVal = byId(ids.latencyValId || 'ndt-latency-val');
  if (ndtVal) ndtVal.textContent = execMs !== null ? `${execMs.toFixed(0)}ms` : '—';
  const ndtDot = byId('ndt-latency-dot');
  if (ndtDot) ndtDot.className = `dot ${ndtLevel}`;
  const mNdt = byId('m-ndt-val');
  if (mNdt) mNdt.textContent = execMs !== null ? `${execMs.toFixed(0)}ms` : '—';
  const mDot = byId('m-ndt-dot');
  if (mDot) mDot.className = `dot m-inline ${ndtLevel}`;
  updateMiniSpark(history);

  // 2. Topbar ESP32 + Gamepad + Session Sensors (single source of truth)
  const bInfo = baseStatusInfo(state);
  const baseText = byId(ids.baseTextId || 'base-status-text');
  if (baseText) baseText.textContent = bInfo.text;
  const baseDot = byId('base-status-dot');
  if (baseDot) baseDot.className = `dot ${bInfo.level}`;

  const jInfo = joyStatusInfo(env.joy_state);
  const joyDot = byId('joy-dot');
  const joyStatusEl = byId('joy-status');
  const joyChip = joyStatusEl?.closest('.health-chip');
  if (joyChip) {
    const showJoy = Boolean(env.joy_state);
    joyChip.hidden = !showJoy;
    if (joyChip.previousElementSibling?.classList.contains('health-div')) joyChip.previousElementSibling.hidden = !showJoy;
  }
  if (joyDot) joyDot.className = `dot ${jInfo.dot}`;
  if (joyStatusEl) joyStatusEl.textContent = jInfo.text;

  const activeSet = Array.isArray(state?.active_sensors) ? new Set(state.active_sensors) : null;
  const isSim = env.kind === 'simulation';
  const sensorDefs = [
    ['c16', isSim ? '3D 雷达' : 'C16'],
    ['imu', isSim ? 'IMU' : 'H30'],
    ['n10', '左 N10'],
    ['n10_right', '右 N10'],
    ['gnss', isSim ? 'GNSS' : 'G60'],
  ];
  const topSensors = byId('topbar-sensors');
  if (topSensors) {
    const chips = [];
    for (const [key, label] of sensorDefs) {
      if (activeSet && !activeSet.has(key)) continue;
      const info = sensors[key];
      if (!info && env.kind === 'hardware') continue;
      let dotCls = 'ok';
      if (info) {
        if (info.online === true || (info.online === null && Number.isFinite(info.hz) && info.hz > 0)) dotCls = 'ok';
        else if (info.online === false) dotCls = (info.age_s === null && info.hz === null) ? 'warn' : 'error';
        else dotCls = 'warn';
      }
      chips.push(`<div class="health-div"></div><div class="health-chip"><span class="dot ${dotCls}"></span><span>${label}</span></div>`);
    }
    const html = chips.join('');
    if (topSensors.dataset.sig !== html) {
      topSensors.dataset.sig = html;
      topSensors.innerHTML = html;
    }
  }

  // 3. Dedicated telemetry panel
  const panel = byId(ids.panelId || 'telemetry-panel');
  if (!panel) return;
  buildPanel(panel);

  const execHist = history.map(r => r?.[0]).filter(v => Number.isFinite(v));
  const peakExec = execHist.length ? Math.max(...execHist) : execMs;

  const metaParts = [];
  if (Number.isFinite(ndt.scan_hz)) metaParts.push(`${ndt.scan_hz.toFixed(1)} Hz`);
  if (Number.isFinite(ndt.iterations)) metaParts.push(`${ndt.iterations} iter`);
  if (ndt.converged === false) metaParts.push('未收敛');
  byId('tel-ndt-meta').textContent = metaParts.length ? metaParts.join(' · ') : '—';

  byId('tel-exec').innerHTML = execMs !== null ? `${execMs.toFixed(1)}<span>ms</span>` : '—';
  byId('tel-latency').innerHTML = latMs !== null ? `${latMs.toFixed(1)}<span>ms</span>` : '—';
  byId('tel-peak').textContent = Number.isFinite(peakExec) ? `${peakExec.toFixed(0)}ms` : '—';
  byId('tel-age').textContent = ageMs !== null ? (ageMs >= 1000 ? `${(ageMs / 1000).toFixed(1)}s` : `${ageMs.toFixed(0)}ms`) : '—';

  drawLatencyChart(byId('tel-ndt-canvas'), history);

  // TP / NVTL
  const tp = Number.isFinite(ndt.score) ? ndt.score.toFixed(2) : '—';
  const nvtl = Number.isFinite(ndt.nvtl) ? ndt.nvtl.toFixed(2) : '—';
  byId('tel-quality').textContent = `${tp} / ${nvtl}`;
  byId('tel-quality-sub').textContent = Number.isFinite(ndt.correction_m) ? `Δ ${ndt.correction_m.toFixed(2)} m` : '—';

  // EKF Accept ratio
  const acc = Number.isFinite(ekf.ndt_accepted) ? ekf.ndt_accepted : null;
  const rej = Number.isFinite(ekf.ndt_rejected) ? ekf.ndt_rejected : 0;
  const ekfEl = byId('tel-ekf');
  if (acc !== null && acc + rej > 0) {
    const pct = (acc / (acc + rej)) * 100;
    ekfEl.textContent = `${pct.toFixed(1)}%`;
    ekfEl.className = 'kpi-tile-val mono ' + (pct >= 90 ? 'ok' : '');
    byId('tel-ekf-sub').textContent = `${acc} / ${rej}`;
  } else {
    ekfEl.textContent = '—';
    ekfEl.className = 'kpi-tile-val mono';
    byId('tel-ekf-sub').textContent = `拒帧 ${ndt.rejects ?? 0}`;
  }

  // Chassis KPI tile
  const baseLbl = byId('tel-base-lbl');
  if (baseLbl) baseLbl.textContent = env.kind === 'hardware' ? 'ESP32' : '仿真底盘';
  const baseEl = byId('tel-base');
  baseEl.textContent = bInfo.detail;
  baseEl.className = 'kpi-tile-val ' + (bInfo.level === 'ok' ? 'ok' : bInfo.level === 'error' ? 'err' : '');
  const trim = base.trim;
  byId('tel-base-sub').textContent = (env.kind === 'hardware' && trim?.queried)
    ? `${trim.left_pm} / ${trim.right_pm}‰`
    : (bInfo.rawState || (env.kind === 'simulation' ? 'Gazebo' : '—'));

  // Point Cloud
  byId('tel-map-stats').textContent = `${fmtCount(ndt.input_points)} → ${fmtCount(ndt.target_points)}`;
  const rejText = `${ndt.rejects ?? 0} 拒`;
  byId('tel-map-sub').textContent = state?.module === 'navigation'
    ? `静态地图 · ${rejText}`
    : `${state?.keyframes ?? 0} KF · ${rejText}`;

  // Sensors (filtered strictly to active session sensors)
  const rows = [];
  for (const [key, label] of sensorDefs) {
    if (activeSet && !activeSet.has(key)) continue;
    const info = sensors[key];
    if (!info) continue;
    let dotCls = '';
    if (info.online === true || (info.online === null && Number.isFinite(info.hz) && info.hz > 0)) dotCls = 'ok';
    else if (info.online === false) dotCls = (info.age_s === null && info.hz === null) ? 'warn' : 'error';
    const hz = Number.isFinite(info.hz) ? `${info.hz.toFixed(info.hz >= 20 ? 0 : 1)} Hz` : (info.online ? '在线' : '离线');
    rows.push(`<div class="sensor-pill"><span class="sensor-name"><span class="dot ${dotCls}"></span>${label}</span><span class="sensor-hz mono">${hz}</span></div>`);
  }
  byId('tel-sensors').innerHTML = rows.join('') || '<div class="sensor-pill"><span class="sensor-name"><span class="dot ok"></span>SIM</span><span class="sensor-hz mono">—</span></div>';
}
