import { act, byId, poll, showMessage } from './workbench.js';
import { updateTelemetry } from './telemetry.js';

const steps = {
  setup: ['step-stationary', '保持轮椅静止', '采集静止数据', 'imu_stationary'],
  stationary: ['step-stationary', '正在采集零偏', '采集中'],
  ready: ['step-turn', '准备采集平面磁场', '开始转圈', 'imu_start_turn'],
  turning: ['step-turn', '缓慢转一整圈', '查看结果', 'imu_preview'],
  preview: ['step-apply', '检查标定结果', '应用到 H30', 'imu_apply'],
  applied: ['step-apply', '标定已写入 H30'],
};
let state;
let requested = false;
let plotData;

function drawPlot() {
  if (!plotData) return;
  const canvas = byId('plot');
  const { clientWidth: width, clientHeight: height } = canvas;
  if (!width || !height) return;
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext('2d');
  ctx.scale(dpr, dpr);
  const points = [...plotData.raw_uT, ...plotData.corrected_uT];
  const span = Math.max(10, ...points.flatMap(point => point.map(Math.abs)));
  const gridStep = 10 ** Math.floor(Math.log10(span));
  const bound = Math.ceil(span / gridStep) * gridStep;
  const scale = (Math.min(width, height) - 42) / (2 * bound);
  const cx = width / 2;
  const cy = height / 2;
  const grid = Math.floor(bound / gridStep);
  ctx.font = '11px system-ui';
  for (let tick = -grid; tick <= grid; tick++) {
    const value = tick * gridStep;
    const x = cx + value * scale;
    const y = cy - value * scale;
    ctx.strokeStyle = tick ? '#26383c' : '#617679';
    ctx.beginPath();
    ctx.moveTo(x, cy - bound * scale);
    ctx.lineTo(x, cy + bound * scale);
    ctx.moveTo(cx - bound * scale, y);
    ctx.lineTo(cx + bound * scale, y);
    ctx.stroke();
    if (tick) {
      ctx.fillStyle = '#9aacad';
      ctx.fillText(String(value), x - 6, cy + bound * scale + 15);
    }
  }
  ctx.fillStyle = '#9aacad';
  ctx.fillText('X', cx + bound * scale + 7, cy + 4);
  ctx.fillText('Y', cx + 6, cy - bound * scale - 5);
  for (const [series, color] of [[plotData.raw_uT, '#7ebee8'], [plotData.corrected_uT, '#9fe6d3']]) {
    ctx.fillStyle = color;
    for (const [x, y] of series) {
      ctx.beginPath();
      ctx.arc(cx + x * scale, cy - y * scale, 1.6, 0, 2 * Math.PI);
      ctx.fill();
    }
  }
}

function instruction(calibration) {
  switch (calibration.phase) {
    case 'setup':
      return byId('north').checked ? '先将车头对准真北，然后保持静止。' : '在平地停稳后开始采样。';
    case 'stationary':
      return '请保持轮椅静止。';
    case 'ready':
      return '点击开始后，在平地沿同一方向旋转约 360°。';
    case 'turning':
      return '转完后停稳，查看拟合结果。';
    case 'preview':
      return calibration.north ? '将车头重新对准真北并停稳，然后应用标定。' : '轮椅停稳后应用，将零偏和磁参数写入 H30。';
    case 'applied':
      if (!calibration.north) return '设备已确认写入，参数回读一致。';
      return '设备已确认写入，真北参考已保存到定位配置。';
  }
}

function update(next) {
  state = next;
  const calibration = state.imu_calibration;
  if (!state.session_open || !calibration) {
    location.replace('/setup.html');
    return;
  }
  const phase = calibration.phase;
  const busy = state.busy || requested;
  const [step, title, button, action] = steps[phase];
  for (const id of ['step-stationary', 'step-turn', 'step-apply']) {
    if (id === step) byId(id).setAttribute('aria-current', 'step');
    else byId(id).removeAttribute('aria-current');
  }
  byId('step-title').textContent = title;
  byId('north-option').hidden = phase !== 'setup';
  byId('north').disabled = busy;
  if (phase !== 'setup') byId('north').checked = calibration.north;
  byId('instruction').textContent = instruction(calibration);
  byId('connection').textContent = calibration.online ? 'H30 在线' : '等待 H30';
  byId('connection').classList.toggle('online', calibration.online);
  const topDot = byId('imu-top-dot');
  const topText = byId('imu-top-text');
  if (topDot) topDot.className = 'dot ' + (calibration.online ? 'online' : 'warn');
  if (topText) topText.textContent = calibration.online ? 'H30 在线' : '等待 H30';
  updateTelemetry(state);
  byId('finish').disabled = busy;
  byId('turn-meter').hidden = phase !== 'turning';
  byId('coverage').value = calibration.coverage_deg;
  byId('angle').textContent = `${calibration.coverage_deg}° / 360°`;
  const gyro = calibration.applied?.gyro_after_dps ?? calibration.gyro_dps;
  byId('gyro').hidden = !gyro;
  byId('gyro-label').textContent = phase === 'applied' ? '写入后静止角速度 X / Y / Z' : '静止角速度 X / Y / Z';
  if (gyro) byId('gyro-value').textContent = gyro.map(value => value.toFixed(3)).join(' / ') + ' °/s';
  byId('action').hidden = !button;
  byId('action').textContent = button ?? '';
  byId('action').disabled = busy || !action || !calibration.online || (phase === 'turning' && calibration.coverage_deg < 345);
  byId('action').onclick = () => submit(action, phase === 'setup' ? { north: byId('north').checked } : {});
  byId('reset').hidden = !['ready', 'turning', 'preview'].includes(phase);
  byId('reset').disabled = busy;
  byId('plot-panel').hidden = !calibration.preview;
  plotData = calibration.preview;
  if (plotData) {
    byId('fit').textContent = `${plotData.samples} 个样本 · 修正后模值 P95–P05 ${plotData.magnitude_spread_pct.toFixed(1)}%`;
    drawPlot();
  }
  showMessage(state.error || (state.action === 'imu_apply' ? '正在写入并检查回读…' : ''), Boolean(state.error));
}

async function submit(action, options) {
  if (!state || requested) return;
  requested = true;
  update(state);
  try {
    await act(action, options);
  } catch (error) {
    showMessage(error.message, true);
  } finally {
    requested = false;
  }
}

byId('north').onchange = () => { byId('instruction').textContent = instruction(state.imu_calibration); };
byId('reset').onclick = () => submit('imu_reset');
byId('finish').onclick = () => submit('stop');
new ResizeObserver(drawPlot).observe(byId('plot-panel'));
poll(update);
