import { act, byId, hardware, poll, showMessage } from './workbench.js';
import { baseStatusInfo, joyStatusInfo } from './telemetry.js';

const keys = ['imu', 'n10', 'n10_right', 'gnss'];
let current;
let portsLoaded = false;
let portsLoading = false;
let requested = false;

function label(port) {
  const tail = port.split('/').at(-1);
  const serial = tail.match(/_([A-Z\d]{8,})-if\d+/);
  return serial ? serial[1] : tail.replace(/^usb-/, '');
}

async function loadPorts() {
  if (portsLoading) return;
  portsLoading = true;
  try {
    const inventory = await hardware();
    if (inventory.error) throw new Error(inventory.error);
    byId('right-port').hidden = !inventory.native;
    for (const key of keys) {
      const select = byId(key);
      const preferred = current?.environment.hardware?.sensor_ports?.[key] ??
        (select.value || (!portsLoaded && inventory.defaults?.sensor_ports?.[key]));
      select.replaceChildren(new Option(key === 'imu' ? '选择端口' : '未接入', ''));
      for (const port of inventory.ports) select.add(new Option(label(port), port));
      select.value = inventory.ports.includes(preferred) ? preferred : '';
    }
    showMessage(inventory.ports.length ? '' : '未检测到串口');
  } catch (error) {
    showMessage(error.message, true);
  } finally {
    portsLoaded = true;
    portsLoading = false;
  }
}

function syncSelect(select, items, emptyLabel, getValue, getLabel) {
  const rows = items.length ? items.map(item => [getValue(item), getLabel(item)]) : [['', emptyLabel]];
  const sig = JSON.stringify(rows);
  if (select.dataset.sig === sig) return;
  select.dataset.sig = sig;
  const prev = select.value;
  select.replaceChildren();
  for (const [val, lbl] of rows) select.add(new Option(lbl, val));
  select.value = rows.some(([val]) => val === prev) ? prev : rows[0][0];
}

function renderCalibCurve(cal) {
  const svg = byId('calib-curve-svg');
  const tag = byId('calib-curve-name');
  if (!svg) return;
  if (!cal) {
    if (tag) tag.textContent = '无曲线';
    svg.innerHTML = '<text x="180" y="70" text-anchor="middle" fill="#64748B" font-size="11">暂无标定曲线</text>';
    return;
  }
  if (tag) tag.textContent = cal.path === 'calibration/real_drive.json' ? '默认曲线' : cal.path.split('/').slice(-2).join('/');
  const lin = (cal.curve || []).filter(p => p.duty >= 0).sort((a, b) => a.duty - b.duty);
  const ang = (cal.angular_curve || []).filter(p => p.duty >= 0).sort((a, b) => a.duty - b.duty);
  const W = 360, H = 132, padL = 32, padR = 32, padT = 10, padB = 22;
  const cw = W - padL - padR, ch = H - padT - padB;
  const maxV = Math.max(1.0, ...lin.map(p => Math.abs(p.speed_mps || 0)));
  const maxW = Math.max(2.0, ...ang.map(p => Math.abs(p.angular_speed_radps || 0)));
  const px = u => padL + u * cw;
  const pyV = v => padT + ch - (v / maxV) * ch;
  const pyW = w => padT + ch - (w / maxW) * ch;
  const pathOf = (pts, getY) => pts.map((p, i) => `${i ? 'L' : 'M'}${px(p.duty).toFixed(1)},${getY(p).toFixed(1)}`).join('');
  const grid = [0, 0.25, 0.5, 0.75, 1].map(u => `<line x1="${px(u).toFixed(1)}" y1="${padT}" x2="${px(u).toFixed(1)}" y2="${padT + ch}" stroke="rgba(255,255,255,0.06)"/>`).join('')
    + [0, 0.5, 1].map(f => `<line x1="${padL}" y1="${(padT + ch * (1 - f)).toFixed(1)}" x2="${W - padR}" y2="${(padT + ch * (1 - f)).toFixed(1)}" stroke="rgba(255,255,255,0.06)"/>`).join('');
  const xLabels = [0, 0.5, 1].map(u => `<text x="${px(u).toFixed(1)}" y="${H - 6}" text-anchor="middle" fill="#64748B" font-size="9">${Math.round(u * 100)}%</text>`).join('');
  const yLabels = `<text x="${padL - 4}" y="${padT + 8}" text-anchor="end" fill="#38BDF8" font-size="9">${maxV.toFixed(1)}</text>`
    + `<text x="${padL - 4}" y="${padT + ch}" text-anchor="end" fill="#64748B" font-size="9">0</text>`
    + `<text x="${W - padR + 4}" y="${padT + 8}" text-anchor="start" fill="#A78BFA" font-size="9">${maxW.toFixed(1)}</text>`;
  const linPath = lin.length ? `<path d="${pathOf(lin, p => pyV(p.speed_mps))}" fill="none" stroke="#38BDF8" stroke-width="2" stroke-linecap="round"/>` : '';
  const angPath = ang.length ? `<path d="${pathOf(ang, p => pyW(p.angular_speed_radps))}" fill="none" stroke="#A78BFA" stroke-width="1.8" stroke-dasharray="4 3" stroke-linecap="round"/>` : '';
  svg.innerHTML = grid + xLabels + yLabels + linPath + angPath;
}

function update(state) {
  current = state;
  if (state.session_open) {
    const target = state.module === 'imu_calibration' ? '/imu-calibration.html'
      : (state.module === 'mapping' || state.module === 'navigation') ? '/navigation.html' : '/index.html';
    location.replace(target);
    return;
  }
  const world = state.environment;
  const isHardware = world.kind === 'hardware';
  const connected = world.status === 'running';
  const locked = connected || state.busy || requested;
  const calibrations = (state.artifacts?.calibrations || []).filter(c => c.environment === world.kind);
  const maps = (state.artifacts?.maps || []).filter(m => m.environment === world.kind);

  byId('env-card-title').textContent = isHardware ? '传感器' : '仿真环境';
  byId('refresh-ports').hidden = !isHardware;
  byId('real-form').hidden = !isHardware;
  byId('sim-form').hidden = isHardware;
  byId('imu-mission-card').hidden = !isHardware;
  document.querySelectorAll('.imu-fw-row, .hw-fw-row').forEach(el => { el.hidden = !isHardware; });
  const fwList = document.querySelector('.fw-list');
  if (fwList) fwList.hidden = !isHardware;

  byId('env-dot').className = 'dot ' + (connected ? 'ok' : state.action === 'start_environment' ? 'warn' : '');
  byId('env-text').textContent = isHardware
    ? (connected ? '端口已连接' : state.action === 'start_environment' ? '连接中…' : '待连接端口')
    : (connected ? '仿真运行中' : state.action === 'start_environment' ? '启动仿真中…' : '仿真待启动');

  const bInfo = baseStatusInfo(state);
  byId('esp-dot').className = 'dot ' + (connected || world.base_connected ? bInfo.level : state.action === 'start_environment' ? 'warn' : '');
  const espStatus = byId('esp-status');
  if (espStatus) espStatus.textContent = (connected || world.base_connected) ? bInfo.text : (isHardware ? 'ESP32' : '仿真底盘');

  const jInfo = joyStatusInfo(world.joy_state);
  const joyDot = byId('joy-dot');
  const joyText = byId('joy-status');
  const joyChip = joyText?.closest('.health-chip');
  if (joyChip) {
    const showJoy = Boolean(world.joy_state);
    joyChip.hidden = !showJoy;
    if (joyChip.previousElementSibling?.classList.contains('health-div')) joyChip.previousElementSibling.hidden = !showJoy;
  }
  if (joyDot) joyDot.className = `dot ${jInfo.dot}`;
  if (joyText) joyText.textContent = jInfo.text;

  const c16Dot = byId('c16-dot');
  if (c16Dot) {
    const c16Info = state.telemetry?.sensors?.c16;
    if (connected) {
      c16Dot.className = 'dot ' + (c16Info?.online === true ? 'ok' : c16Info?.online === false ? 'error' : 'warn');
    } else {
      c16Dot.className = 'dot ' + (state.action === 'start_environment' ? 'warn' : '');
    }
  }

  const trim = state.telemetry?.base?.trim;
  byId('trim-preview').textContent = trim?.queried ? `L${trim.left_pm} / R${trim.right_pm}‰` : '—';
  const trimBar = byId('trim-bar');
  if (trimBar) {
    if (trim?.queried) {
      const diff = Math.max(-50, Math.min(50, (trim.right_pm - trim.left_pm) * 0.5));
      trimBar.style.left = (diff >= 0 ? 50 : 50 + diff) + '%';
      trimBar.style.width = Math.max(4, Math.abs(diff)) + '%';
    } else {
      trimBar.style.left = '50%';
      trimBar.style.width = '0';
    }
  }
  const fw = state.imu_firmware;
  const gDot = byId('imu-gyro-dot');
  const gState = byId('imu-gyro-state');
  const gVal = byId('imu-gyro-val');
  if (gDot && gState && gVal) {
    gDot.className = 'dot ' + (fw ? (fw.gyro_calibrated ? 'ok' : 'warn') : '');
    gState.textContent = fw ? (fw.gyro_calibrated ? '已写入' : '默认值') : '未读取';
    gVal.textContent = fw ? fw.gyro_bias_dps.map(v => v.toFixed(3)).join(', ') + ' °/s' : '连接端口后自动从 H30 读取';
  }
  const mDot = byId('imu-mag-dot');
  const mState = byId('imu-mag-state');
  const mVal = byId('imu-mag-val');
  if (mDot && mState && mVal) {
    mDot.className = 'dot ' + (fw ? (fw.mag_calibrated ? 'ok' : 'warn') : '');
    mState.textContent = fw ? (fw.mag_calibrated ? '已写入' : '未校准') : '未读取';
    mVal.textContent = fw ? `中心 (${fw.mag_center_uT[0].toFixed(1)}, ${fw.mag_center_uT[1].toFixed(1)}) µT` : '连接端口后自动从 H30 读取';
  }

  const calBadge = byId('drive-cal-badge');
  if (calBadge) {
    calBadge.textContent = calibrations.length ? '已标定' : '待标定';
    calBadge.className = 'tag-pill ' + (calibrations.length ? 'green' : 'amber');
  }

  syncSelect(byId('calib-select'), calibrations, '需先标定', c => c.path, c => {
    if (c.path === 'calibration/real_drive.json' || c.path === 'calibration/drive.json') return '出厂默认标定';
    const dir = c.path.split('/').at(-2) || '';
    const m = dir.match(/^\d{4}(\d{2})(\d{2})-(\d{2})(\d{2})/);
    return m ? `${m[1]}-${m[2]} ${m[3]}:${m[4]} 实测` : dir;
  });
  syncSelect(byId('map-select'), maps, '暂无地图', m => m.path, m => m.label);
  const activeCal = calibrations.find(c => c.path === byId('calib-select').value) || calibrations[0];
  renderCalibCurve(activeCal);

  if (!isHardware) {
    const scenarios = Object.entries(world.scenarios || {}).map(([id, row]) => ({ id, label: row.label || id }));
    syncSelect(byId('scenario'), scenarios, '校园广场', s => s.id, s => s.label);
    byId('scenario').disabled = locked;
    byId('sim-gui').disabled = locked;
    const simBtn = byId('sim-toggle');
    simBtn.disabled = state.busy || requested;
    simBtn.className = (connected ? 'btn-secondary' : 'btn-primary') + ' btn-lg';
    simBtn.textContent = connected
      ? (state.action === 'stop_environment' ? '停止中…' : '停止仿真')
      : (state.action === 'start_environment' ? '启动中…' : '启动仿真');
    const guiBtn = byId('open-gz-gui');
    guiBtn.hidden = !connected || Boolean(world.gui_open);
    guiBtn.disabled = state.busy || requested;
  }

  const ports = world.hardware?.sensor_ports || {};
  const hasN10 = isHardware ? Boolean(ports.n10 || ports.n10_right) : true;
  const hasGnss = isHardware ? Boolean(ports.gnss) : true;
  for (const id of ['map-n10', 'nav-n10']) {
    const el = byId(id);
    if (!el) continue;
    el.disabled = !connected || !hasN10 || state.busy || requested;
    if (!hasN10) el.checked = false;
  }
  for (const id of ['map-gnss', 'nav-gnss']) {
    const el = byId(id);
    if (!el) continue;
    el.disabled = !connected || !hasGnss || state.busy || requested;
    if (!hasGnss) el.checked = false;
  }

  byId('next').classList.toggle('locked', !connected);
  byId('enter').disabled = !isHardware || !connected || !world.imu_calibration_ready || state.busy || requested;
  byId('enter-drive').disabled = !connected || !world.ready || state.busy || requested;
  byId('calib-select').disabled = !calibrations.length || state.busy || requested;
  byId('enter-mapping').disabled = !connected || !world.ready || !calibrations.length || state.busy || requested;
  byId('map-select').disabled = !connected || !maps.length || state.busy || requested;
  byId('enter-navigation').disabled = !connected || !world.ready || !maps.length || state.busy || requested;

  for (const id of [...keys, 'refresh-ports']) {
    byId(id).disabled = locked;
  }
  if (isHardware && !portsLoaded && !state.busy) {
    loadPorts();
  }
  const connect = byId('connect');
  connect.disabled = state.busy || requested;
  connect.className = (connected ? 'btn-secondary' : 'btn-primary') + ' btn-lg';
  connect.textContent = connected
    ? (state.action === 'stop_environment' ? '断开中…' : '断开端口')
    : (state.action === 'start_environment' ? '连接中…' : '连接端口');
  const ACTION_LABELS = {
    start_environment: isHardware ? '正在连接端口…' : '正在启动 Gazebo 仿真环境…',
    stop_environment: isHardware ? '正在断开端口…' : '正在关闭仿真环境…',
    open_gazebo: '正在打开 Gazebo 窗口…',
    start_imu_calibration: '正在启动 H30 IMU 与标定会话…',
    start_drive_calibration: isHardware ? '正在启动 C16 / IMU 与标定会话…' : '正在启动仿真油门标定会话…',
    start_mapping: '正在启动传感器与建图会话…',
    start_navigation: '正在启动传感器与导航会话…',
    stop: '正在停止当前会话…',
  };
  if (state.error) showMessage(state.error, true);
  else if (state.busy || requested) showMessage(ACTION_LABELS[state.action] || '正在处理请求，请稍候…');
  else if (connected) showMessage('');
}

async function submit(action, options) {
  if (requested) return;
  requested = true;
  showMessage('正在提交请求…');
  if (current) update(current);
  try {
    await act(action, options);
  } catch (error) {
    showMessage(error.message, true);
  } finally {
    requested = false;
  }
}

byId('refresh-ports').onclick = loadPorts;
byId('calib-select').addEventListener('change', () => current && update(current));
byId('real-form').onsubmit = event => {
  event.preventDefault();
  if (current?.environment?.status === 'running') {
    submit('stop_environment');
    return;
  }
  const sensor_ports = Object.fromEntries(keys
    .filter(key => byId(key).value)
    .map(key => [key, byId(key).value]));
  submit('start_environment', { hardware: { source: 'sensors', sensor_ports } });
};
byId('sim-form').onsubmit = event => {
  event.preventDefault();
  if (current?.environment?.status === 'running') {
    submit('stop_environment');
    return;
  }
  submit('start_environment', {
    scenario: byId('scenario').value || 'campus',
    gui: Boolean(byId('sim-gui').checked),
  });
};
byId('open-gz-gui').onclick = () => submit('open_gazebo');
byId('enter').onclick = () => submit('start_imu_calibration');
byId('enter-drive').onclick = () => submit('start_drive_calibration');
byId('enter-mapping').onclick = () => submit('start_mapping', {
  artifact: byId('calib-select').value,
  sensors: {
    n10: Boolean(byId('map-n10')?.checked),
    gnss: Boolean(byId('map-gnss')?.checked),
  },
});
byId('enter-navigation').onclick = () => submit('start_navigation', {
  artifact: byId('map-select').value,
  sensors: {
    n10: Boolean(byId('nav-n10')?.checked),
    gnss: Boolean(byId('nav-gnss')?.checked),
  },
});
poll(update);
