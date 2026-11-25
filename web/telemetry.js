import { byId } from './workbench.js';

const baseStateMap = {
  READY: { text: '底盘就绪', level: 'online' },
  RUNNING: { text: '底盘就绪', level: 'online' },
  ESTOP_OPEN: { text: '物理急停断开', level: 'error' },
  ESTOP_LATCHED: { text: '急停锁存', level: 'error' },
  DISCONNECTED: { text: '底盘未连接', level: 'error' },
};

const joyStateMap = {
  disconnected: '手柄未连接',
  released: '运控可接管',
  awaiting_start: '手柄占用中',
};

const mapStateMap = {
  empty: '空地图',
  session: '临时局部图',
  dirty: '建图中 (未保存)',
  frozen: '已锁定参考图',
  saved: '已保存',
};

function fmtCount(n) {
  return Number.isFinite(n) ? Math.round(n).toLocaleString('en-US') : '—';
}

function buildPanel(panel) {
  if (!panel || panel.dataset.built) return;
  panel.dataset.built = '1';
  panel.innerHTML = `
    <div class="panel-heading telemetry-head">
      <h2>系统遥测与 NDT 延迟</h2>
      <span id="tel-ndt-meta" class="muted">等待匹配</span>
    </div>
    <div class="tel-chart-box">
      <div class="tel-legend">
        <span class="tel-legend-item"><i class="tel-swatch exec"></i>配准耗时 <strong id="tel-exec">—</strong></span>
        <span class="tel-legend-item"><i class="tel-swatch latency"></i>总延迟 <strong id="tel-latency">—</strong></span>
        <span class="tel-legend-right">峰值 <strong id="tel-peak">—</strong> · 位姿龄 <strong id="tel-age">—</strong></span>
      </div>
      <canvas id="tel-ndt-canvas" height="104" aria-label="NDT 耗时与端到端延迟实时曲线"></canvas>
    </div>
    <div class="tel-grid">
      <div class="tel-card">
        <div class="tel-label">匹配质量 · EKF</div>
        <div id="tel-quality" class="tel-value">—</div>
        <div id="tel-quality-sub" class="tel-sub">等待诊断流…</div>
      </div>
      <div class="tel-card">
        <div class="tel-label">底盘与急停</div>
        <div id="tel-base" class="tel-value">—</div>
        <div id="tel-base-sub" class="tel-sub">—</div>
      </div>
      <div class="tel-card tel-wide">
        <div class="tel-label">传感器帧率与在线</div>
        <div id="tel-sensors" class="tel-chips"></div>
      </div>
      <div class="tel-card tel-wide">
        <div class="tel-label">点云规模与地图状态</div>
        <div id="tel-map-stats" class="tel-value">—</div>
        <div id="tel-map-sub" class="tel-sub">—</div>
      </div>
    </div>
  `;
}

function drawLatencyChart(canvas, history) {
  if (!canvas) return;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight || 104;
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

  const padL = 6;
  const padR = 40;
  const padT = 10;
  const padB = 14;
  const plotW = Math.max(40, width - padL - padR);
  const plotH = Math.max(30, height - padT - padB);

  const execVals = history.map(r => (Array.isArray(r) && Number.isFinite(r[0]) ? r[0] : null));
  const latVals = history.map(r => (Array.isArray(r) && Number.isFinite(r[1]) ? r[1] : null));
  const allVals = [...execVals, ...latVals].filter(v => v !== null && v >= 0);
  const rawMax = allVals.length ? Math.max(...allVals, 105) : 120;
  const yMax = Math.ceil(rawMax / 50) * 50;
  const yOf = val => padT + plotH - (Math.max(0, Math.min(yMax, val)) / yMax) * plotH;

  // Horizontal grid + 100ms 10Hz budget line
  ctx.font = '600 10px "Inter", system-ui, sans-serif';
  ctx.textBaseline = 'middle';
  ctx.textAlign = 'right';
  const ticks = yMax <= 150 ? [50, 100, yMax] : [Math.round(yMax / 2), 100, yMax];
  const seen = new Set();
  for (const ms of ticks) {
    if (seen.has(ms) || ms <= 0) continue;
    seen.add(ms);
    const y = yOf(ms);
    const isBudget = ms === 100;
    ctx.save();
    ctx.strokeStyle = isBudget ? '#f4b67d70' : '#243436';
    ctx.lineWidth = 1;
    if (isBudget) ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(padL, y);
    ctx.lineTo(padL + plotW, y);
    ctx.stroke();
    ctx.restore();
    ctx.fillStyle = isBudget ? '#f4b67d' : '#6c8284';
    ctx.fillText(`${ms}ms`, width - 4, y);
  }

  if (!allVals.length) {
    ctx.fillStyle = '#73898b';
    ctx.font = '600 12px "Inter", "Noto Sans CJK SC", sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('等待 NDT 配准帧数据…', padL + plotW / 2, padT + plotH / 2);
    return;
  }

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
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    pts.forEach(([px, py], i) => (i === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py)));
    ctx.stroke();

    if (dotFn) {
      pts.forEach(([px, py, v], i) => {
        const color = dotFn(v, i === pts.length - 1);
        if (!color) return;
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(px, py, i === pts.length - 1 ? 3.4 : 2.3, 0, Math.PI * 2);
        ctx.fill();
      });
    }
  };

  plotSeries(latVals, '#7ebee8', null, (_v, last) => (last ? '#7ebee8' : null));
  plotSeries(execVals, '#9fe6d3', ['#9fe6d333', '#9fe6d303'], (v, last) => {
    if (v >= 100) return '#ff8e7a';
    if (v >= 55) return '#f4b67d';
    return last ? '#9fe6d3' : null;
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

  // 1. Top latency pill
  const pill = byId(ids.latencyPillId || 'ndt-latency-pill');
  if (pill) {
    let text = 'NDT 延迟 —';
    if (execMs !== null && latMs !== null) text = `NDT ${execMs.toFixed(0)}ms · 总延迟 ${latMs.toFixed(0)}ms`;
    else if (execMs !== null) text = `NDT 耗时 ${execMs.toFixed(0)}ms`;
    else if (ndt.health === 'initializing') text = 'NDT 初始匹配中';
    pill.textContent = text;
    let level = 'warn';
    if (ndt.health === 'lost' || (execMs !== null && execMs >= 95) || (latMs !== null && latMs >= 160) || (ageMs !== null && ageMs > 1500)) {
      level = 'error';
    } else if (execMs !== null && execMs < 55 && (latMs === null || latMs < 110)) {
      level = 'online';
    }
    pill.className = `status ${level}`;
  }

  // 2. Top chassis / E-stop pill
  const basePill = byId(ids.basePillId || 'base-status');
  if (basePill) {
    const rawState = base.state || env.base_state || '';
    const connected = base.connected ?? env.base_connected;
    let info;
    if (rawState === 'ESTOP_OPEN') info = baseStateMap.ESTOP_OPEN;
    else if (rawState === 'ESTOP_LATCHED' || base.stop_latched) info = baseStateMap.ESTOP_LATCHED;
    else if (connected === false || rawState === 'DISCONNECTED') info = baseStateMap.DISCONNECTED;
    else if (baseStateMap[rawState]) info = baseStateMap[rawState];
    else info = { text: connected ? '底盘就绪' : '底盘待命', level: connected ? 'online' : 'warn' };
    basePill.textContent = info.text;
    basePill.className = `status ${info.level}`;
  }

  // 3. Dedicated telemetry card + canvas chart
  const panel = byId(ids.panelId || 'telemetry-panel');
  if (!panel) return;
  buildPanel(panel);

  const history = Array.isArray(ndt.history) ? ndt.history : [];
  const execHist = history.map(r => r?.[0]).filter(v => Number.isFinite(v));
  const peakExec = execHist.length ? Math.max(...execHist) : execMs;

  const metaParts = [];
  if (Number.isFinite(ndt.scan_hz)) metaParts.push(`${ndt.scan_hz.toFixed(1)} Hz`);
  if (Number.isFinite(ndt.iterations)) metaParts.push(`${ndt.iterations} 步迭代`);
  if (ndt.converged === false) metaParts.push('未收敛');
  byId('tel-ndt-meta').textContent = metaParts.length ? metaParts.join(' · ') : '等待匹配';

  byId('tel-exec').textContent = execMs !== null ? `${execMs.toFixed(1)} ms` : '—';
  byId('tel-latency').textContent = latMs !== null ? `${latMs.toFixed(1)} ms` : '—';
  byId('tel-peak').textContent = Number.isFinite(peakExec) ? `${peakExec.toFixed(0)} ms` : '—';
  byId('tel-age').textContent = ageMs !== null ? (ageMs >= 1000 ? `${(ageMs / 1000).toFixed(1)} s` : `${ageMs.toFixed(0)} ms`) : '—';

  drawLatencyChart(byId('tel-ndt-canvas'), history);

  // Quality & EKF
  const score = Number.isFinite(ndt.score) ? `TP ${ndt.score.toFixed(2)}` : 'TP —';
  const corr = Number.isFinite(ndt.correction_m) ? `修正 ${ndt.correction_m.toFixed(2)} m` : '修正 —';
  byId('tel-quality').textContent = `${score} · ${corr}`;
  const nvtlText = Number.isFinite(ndt.nvtl) ? `NVTL ${ndt.nvtl.toFixed(2)}` : 'NVTL —';
  const ekfText = Number.isFinite(ekf.ndt_accepted)
    ? `EKF 采纳 ${ekf.ndt_accepted} / 拒 ${ekf.ndt_rejected ?? 0}`
    : `连续拒帧 ${ndt.rejects ?? 0}`;
  byId('tel-quality-sub').textContent = `${nvtlText} · ${ekfText}`;

  // Base & control
  const bState = base.state || env.base_state || 'UNKNOWN';
  const bConn = base.connected ?? env.base_connected;
  const baseLabel = bState === 'ESTOP_OPEN' ? '物理急停已拔 (ESTOP)'
    : (bState === 'ESTOP_LATCHED' || base.stop_latched) ? '急停锁存'
    : !bConn || bState === 'DISCONNECTED' ? '未连接'
    : `正常 (${bState})`;
  const baseEl = byId('tel-base');
  baseEl.textContent = baseLabel;
  baseEl.className = 'tel-value ' + (baseLabel.startsWith('正常') ? 'ok' : 'err');
  const joyLabel = joyStateMap[env.joy_state] || (env.kind === 'simulation' ? '仿真环境' : '手柄待读取');
  const trim = base.trim;
  const trimLabel = trim?.queried ? `配平 L${trim.left_pm}/R${trim.right_pm}‰` : '';
  byId('tel-base-sub').textContent = trimLabel ? `${joyLabel} · ${trimLabel}` : joyLabel;

  // Sensors
  const sensorDefs = [
    ['c16', 'C16'],
    ['n10', '左N10'],
    ['n10_right', '右N10'],
    ['imu', 'IMU'],
    ['gnss', 'GNSS'],
  ];
  const sensorBox = byId('tel-sensors');
  const chips = [];
  for (const [key, label] of sensorDefs) {
    const info = sensors[key];
    if (!info) continue;
    if (key === 'gnss' && info.online === false && info.age_s === null && info.hz === null) continue;
    if (key === 'n10_right' && info.online === false && info.age_s === null && info.hz === null) continue;
    let cls = 'muted';
    if (info.online === true || (info.online === null && Number.isFinite(info.hz) && info.hz > 0)) cls = 'ok';
    else if (info.online === false && (info.age_s !== null || key !== 'gnss')) cls = 'err';
    const hz = Number.isFinite(info.hz) ? `${info.hz.toFixed(info.hz >= 20 ? 0 : 1)}Hz` : (info.online ? '在线' : '离线');
    chips.push(`<span class="tel-chip ${cls}">${label} ${hz}</span>`);
  }
  sensorBox.innerHTML = chips.join('') || '<span class="tel-chip muted">仿真传感器流</span>';

  // Cloud & map scale
  const inPts = fmtCount(ndt.input_points);
  const tgtPts = fmtCount(ndt.target_points);
  byId('tel-map-stats').textContent = `输入 ${inPts} 点 · 目标 ${tgtPts} 点`;
  const mState = mapStateMap[ndt.map_state] || ndt.map_state || '—';
  byId('tel-map-sub').textContent = `地图：${mState} · 关键帧 ${fmtCount(state?.keyframes)} · 连续拒帧 ${ndt.rejects ?? 0}`;
}
