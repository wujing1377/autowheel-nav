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
    showMessage(inventory.ports.length ? '' : '未检测到串口。连接传感器后刷新端口。');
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
  syncSelect(byId('calib-select'), calibrations, '需先完成油门标定', c => c.path,
    c => c.path === 'calibration/real_drive.json' ? '当前已应用标定 (real_drive)' : c.path.split('/').slice(-2).join('/'));
  syncSelect(byId('map-select'), maps, '暂无已保存地图', m => m.path, m => m.label);

  byId('next').hidden = !connected;
  byId('enter').disabled = !world.imu_calibration_ready || state.busy || requested;
  byId('enter-drive').disabled = !world.ready || state.busy || requested;
  byId('calib-select').disabled = !calibrations.length || state.busy || requested;
  byId('mapping-speed').disabled = !calibrations.length || state.busy || requested;
  byId('enter-mapping').disabled = !world.ready || !calibrations.length || state.busy || requested;
  byId('map-select').disabled = !maps.length || state.busy || requested;
  byId('nav-speed').disabled = !maps.length || state.busy || requested;
  byId('enter-navigation').disabled = !world.ready || !maps.length || state.busy || requested;
  byId('disconnect').hidden = !connected;
  byId('disconnect').disabled = state.busy || requested;
  for (const id of [...keys, 'gnss-enabled', 'connect', 'refresh-ports']) {
    byId(id).disabled = locked;
  }
  if (!portsLoaded && !state.busy) {
    if (connected) setGnss(Boolean(world.hardware?.sensor_ports?.gnss));
    loadPorts();
  }
  const connect = byId('connect');
  connect.textContent = connected ? '传感器已连接'
    : state.action === 'start_environment' ? '正在连接…' : '连接实车传感器';
  if (state.error) showMessage(state.error, true);
  else if (connected) showMessage('');
}

async function submit(action, options) {
  if (requested) return;
  requested = true;
  showMessage('');
  if (current) update(current);
  try {
    await act(action, options);
  } catch (error) {
    showMessage(error.message, true);
  } finally {
    requested = false;
  }
}

function setGnss(enabled) {
  byId('gnss-enabled').checked = enabled;
  byId('gnss-port').hidden = !enabled;
  byId('gnss').required = enabled;
}
byId('gnss-enabled').addEventListener('change', event => setGnss(event.target.checked));
byId('refresh-ports').onclick = loadPorts;
byId('real-form').onsubmit = event => {
  event.preventDefault();
  const sensor_ports = Object.fromEntries(keys
    .filter(key => (key !== 'gnss' || byId('gnss-enabled').checked) && byId(key).value)
    .map(key => [key, byId(key).value]));
  submit('start_environment', { hardware: { source: 'sensors', sensor_ports } });
};
byId('enter').onclick = () => submit('start_imu_calibration');
byId('enter-drive').onclick = () => submit('start_drive_calibration');
byId('enter-mapping').onclick = () => submit('start_mapping', {
  artifact: byId('calib-select').value,
  settings: { nav_speed_mps: byId('mapping-speed').valueAsNumber || 0.45 },
});
byId('enter-navigation').onclick = () => submit('start_navigation', {
  artifact: byId('map-select').value,
  settings: { nav_speed_mps: byId('nav-speed').valueAsNumber || 0.45 },
});
byId('disconnect').onclick = () => submit('stop_environment');
poll(update);
