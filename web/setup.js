import { act, byId, hardware, poll, showMessage } from './workbench.js';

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
  const prev = select.value;
  select.replaceChildren();
  if (!items.length) {
    select.add(new Option(emptyLabel, ''));
    select.value = '';
    return;
  }
  for (const item of items) {
    select.add(new Option(getLabel(item), getValue(item)));
  }
  select.value = items.some(item => getValue(item) === prev) ? prev : getValue(items[0]);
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
  const connected = world.status === 'running';
  const locked = connected || state.busy || requested;
  const calibrations = (state.artifacts?.calibrations || []).filter(c => c.environment === world.kind);
  const maps = (state.artifacts?.maps || []).filter(m => m.environment === world.kind);

  byId('env-dot').className = 'dot ' + (connected ? 'ok' : state.action === 'start_environment' ? 'warn' : '');
  byId('env-text').textContent = connected ? '端口已连接' : state.action === 'start_environment' ? '连接中…' : '待连接端口';
  byId('esp-dot').className = 'dot ' + (world.base_connected ? 'ok' : '');

  const trim = state.telemetry?.base?.trim;
  byId('trim-preview').textContent = trim?.queried ? `L${trim.left_pm} / R${trim.right_pm}‰` : '—';
  const imuOv = byId('imu-cal-overview');
  if (imuOv) imuOv.textContent = state.imu_calibration?.ready ? '已校准' : '待校准';
  const driveOv = byId('drive-cal-overview');
  if (driveOv) {
    const custom = calibrations.filter(c => c.path !== 'calibration/real_drive.json').length;
    driveOv.textContent = custom ? `已标定 ${custom} 组` : calibrations.length ? '默认曲线' : '未标定';
  }
  const mapOv = byId('map-cal-overview');
  if (mapOv) mapOv.textContent = maps.length ? `${maps.length} 张` : '暂无';

  const calBadge = byId('drive-cal-badge');
  if (calBadge) {
    calBadge.textContent = calibrations.length ? '已标定' : '未标定';
    calBadge.className = 'tag-pill ' + (calibrations.length ? 'green' : '');
  }

  syncSelect(byId('calib-select'), calibrations, '需先标定', c => c.path,
    c => c.path === 'calibration/real_drive.json' ? '默认标定' : c.path.split('/').slice(-2).join('/'));
  syncSelect(byId('map-select'), maps, '暂无地图', m => m.path, m => m.label);

  const ports = world.hardware?.sensor_ports || {};
  const hasN10 = Boolean(ports.n10 || ports.n10_right);
  const hasGnss = Boolean(ports.gnss);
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
  byId('enter').disabled = !connected || !world.imu_calibration_ready || state.busy || requested;
  byId('enter-drive').disabled = !connected || !world.ready || state.busy || requested;
  byId('calib-select').disabled = !connected || !calibrations.length || state.busy || requested;
  byId('enter-mapping').disabled = !connected || !world.ready || !calibrations.length || state.busy || requested;
  byId('map-select').disabled = !connected || !maps.length || state.busy || requested;
  byId('enter-navigation').disabled = !connected || !world.ready || !maps.length || state.busy || requested;

  for (const id of [...keys, 'refresh-ports']) {
    byId(id).disabled = locked;
  }
  if (!portsLoaded && !state.busy) {
    loadPorts();
  }
  const connect = byId('connect');
  connect.disabled = state.busy || requested;
  connect.className = (connected ? 'btn-secondary' : 'btn-primary') + ' btn-lg';
  connect.textContent = connected
    ? (state.action === 'stop_environment' ? '断开中…' : '断开端口')
    : (state.action === 'start_environment' ? '连接中…' : '连接端口');
  const ACTION_LABELS = {
    start_environment: '正在连接端口…',
    stop_environment: '正在断开端口…',
    start_imu_calibration: '正在启动 H30 IMU 与标定会话…',
    start_drive_calibration: '正在启动 C16 / IMU 与标定会话…',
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
