'use strict';
const el = id => document.getElementById(id);
const canvas = el('sensor-canvas');
const ctx = canvas.getContext('2d');
const ros = new ROSLIB.Ros();
let view = null;
let lastReceived = 0;
let scale = 65;
let centerX = 0;
let centerY = 0;
let drag = null;
let fitted = false;
let subscribed = false;

function connection(text, level) {
  el('connection').textContent = text;
  el('connection').className = `badge ${level}`;
}

function format(values, digits = 2) {
  return values.map(value => Number(value).toFixed(digits)).join(' / ');
}

function update(data) {
  view = data;
  lastReceived = Date.now();
  const names = { c16: '雷神 C16', n10: 'N10 左', n10_right: 'N10 右', imu: 'Wheeltec H30', gnss: 'Wheeltec G60' };
  el('sensor-status').replaceChildren();
  for (const [key, name] of Object.entries(names)) {
    if (key === 'n10_right' && !data.status?.[key]) continue;
    const status = data.status[key];
    const row = document.createElement('div');
    row.className = 'sensor-row';
    const title = document.createElement('strong');
    title.textContent = name;
    row.append(title);
    const details = document.createElement('span');
    const fresh = status && status.age_s !== null && status.age_s < (key === 'gnss' ? 3 : 2);
    details.className = fresh ? 'good' : 'bad';
    const errors = status && status.errors !== null ? `校验/格式异常 ${status.errors}` : '官方驱动 · 异常计数未提供';
    const adapter = status && status.adapter_errors !== undefined ? ` · 转发检查异常 ${status.adapter_errors}` : '';
    details.textContent = status ? `${fresh ? '在线' : '断流 / 等待'} · ${status.hz.toFixed(1)} Hz · ${status.count} 帧 · ${errors}${adapter}` : '等待数据';
    row.append(details);
    el('sensor-status').append(row);
  }
  if (data.imu) {
    el('imu-rpy').textContent = `Roll / Pitch / Yaw：${format(data.imu.rpy_deg)} °`;
    el('imu-gyro').textContent = `角速度 XYZ：${format(data.imu.gyro, 4)} rad/s`;
    el('imu-acc').textContent = `加速度 XYZ：${format(data.imu.acceleration, 3)} m/s²`;
  } else {
    el('imu-rpy').textContent = '姿态：等待 / 断流';
    el('imu-gyro').textContent = '角速度 --';
    el('imu-acc').textContent = '加速度 --';
  }
  const fix = data.gnss;
  el('gnss-status').textContent = !fix ? '等待数据' : (!fix.fresh ? '数据过期' : (fix.fixed ? `已定位 · ROS status ${fix.status}` : 'NO_FIX：已接收数据，尚无卫星定位'));
  el('gnss-position').textContent = fix && fix.fixed && fix.fresh ? `纬度 ${fix.latitude.toFixed(7)} / 经度 ${fix.longitude.toFixed(7)}` : '经纬度 --';
  el('gnss-altitude').textContent = fix && fix.fresh && fix.altitude !== null ? `椭球高度 ${fix.altitude.toFixed(2)} m` : '椭球高度 --';
  el('tf-error').textContent = data.tf_errors.length ? `TF：${data.tf_errors.join('; ')}` : '';
  el('render-info').textContent = `base_link · XY 俯视 · C16 抽样 ${data.c16.length} 点 / N10 ${(data.n10.length + (data.n10_right?.length || 0))} 点`;
  if (!fitted && (data.c16.length || (data.n10.length + (data.n10_right?.length || 0)))) { fit(); fitted = true; }
  draw();
}

function connect() {
  const port = new URLSearchParams(location.search).get('rosbridge_port') || '9091';
  ros.connect(`ws://${location.hostname}:${port}`);
}
ros.on('connection', () => {
  connection('ROS 已连接', 'ok');
  if (!subscribed) {
    subscribed = true;
    new ROSLIB.Topic({ ros, name: '/sensors/view', messageType: 'std_msgs/String', throttle_rate: 250, queue_length: 1 }).subscribe(msg => {
      try { update(JSON.parse(msg.data)); }
      catch (error) { connection(`数据错误：${error.message}`, 'error'); }
    });
  }
});
ros.on('error', () => connection('ROS 连接错误', 'error'));
ros.on('close', () => { connection('ROS 已断开', 'error'); setTimeout(connect, 2000); });

function screen(x, y) {
  const rect = canvas.getBoundingClientRect();
  return [rect.width / 2 + (x - centerX) * scale, rect.height / 2 - (y - centerY) * scale];
}

function fit() {
  centerX = centerY = 0;
  const points = view ? [...view.c16, ...view.n10, ...(view.n10_right || [])] : [];
  const distances = points.map(p => Math.hypot(p[0], p[1])).filter(Number.isFinite).sort((a, b) => a - b);
  const radius = Math.max(1.5, Math.min(30, distances[Math.floor(distances.length * 0.95)] || 3));
  const rect = canvas.getBoundingClientRect();
  scale = Math.min(rect.width, rect.height) / (2.4 * radius);
  draw();
}

function draw() {
  const rect = canvas.getBoundingClientRect();
  ctx.fillStyle = '#0b1117';
  ctx.fillRect(0, 0, rect.width, rect.height);
  ctx.strokeStyle = '#24303b';
  ctx.lineWidth = 1;
  const left = centerX - rect.width / (2 * scale);
  const right = centerX + rect.width / (2 * scale);
  const bottom = centerY - rect.height / (2 * scale);
  const top = centerY + rect.height / (2 * scale);
  const step = scale < 12 ? 5 : 1;
  ctx.beginPath();
  for (let x = Math.ceil(left / step) * step; x < right; x += step) { const p = screen(x, 0); ctx.moveTo(p[0], 0); ctx.lineTo(p[0], rect.height); }
  for (let y = Math.ceil(bottom / step) * step; y < top; y += step) { const p = screen(0, y); ctx.moveTo(0, p[1]); ctx.lineTo(rect.width, p[1]); }
  ctx.stroke();
  if (view && Date.now() - lastReceived < 2000) {
    for (const [name, color, size] of [['c16', '#61c8ef', 2], ['n10', '#ffad55', 3], ['n10_right', '#ff7c64', 3]]) {
      if (!el(`show-${name === "n10_right" ? "n10" : name}`).checked) continue;
      ctx.fillStyle = color;
      for (const point of (view[name] || [])) { const p = screen(point[0], point[1]); ctx.fillRect(p[0] - size / 2, p[1] - size / 2, size, size); }
    }
    if (view.imu) {
      const origin = screen(0, 0);
      const angle = view.imu.rpy_deg[2] * Math.PI / 180;
      ctx.strokeStyle = '#58d6c7';
      ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(origin[0], origin[1]); ctx.lineTo(origin[0] + 35 * Math.cos(angle), origin[1] - 35 * Math.sin(angle)); ctx.stroke();
    }
  }
  const origin = screen(0, 0);
  ctx.fillStyle = '#e7edf3';
  ctx.fillRect(origin[0] - 3, origin[1] - 3, 6, 6);
  ctx.font = '12px sans-serif';
  ctx.fillText('base_link', origin[0] + 8, origin[1] + 15);
  const fresh = Date.now() - lastReceived < 2000;
  el('empty').style.display = fresh && view && (view.c16.length || view.n10.length || view.n10_right?.length) ? 'none' : 'grid';
  el('empty').textContent = lastReceived ? '点云 / 扫描数据过期或等待接入' : '等待实机传感器数据…';
  el('freshness').textContent = lastReceived ? `显示更新距今 ${((Date.now() - lastReceived) / 1000).toFixed(1)} s` : '等待更新';
  if (lastReceived && !fresh) {
    connection('数据过期 / 断流', 'error');
    for (const detail of document.querySelectorAll('.sensor-row span')) {
      detail.className = 'bad';
      detail.textContent = '数据过期，等待重连';
    }
    el('imu-rpy').textContent = '姿态：数据过期';
    el('imu-gyro').textContent = '角速度 --';
    el('imu-acc').textContent = '加速度 --';
    el('gnss-status').textContent = '数据过期，等待重连';
    el('gnss-position').textContent = '经纬度 --';
    el('gnss-altitude').textContent = '椭球高度 --';
  } else if (fresh) connection('ROS 已连接', 'ok');
}

function resize() {
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(rect.width * dpr);
  canvas.height = Math.round(rect.height * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  draw();
}
canvas.addEventListener('pointerdown', event => { canvas.setPointerCapture(event.pointerId); drag = [event.clientX, event.clientY]; });
canvas.addEventListener('pointermove', event => {
  if (!drag) return;
  centerX -= (event.clientX - drag[0]) / scale;
  centerY += (event.clientY - drag[1]) / scale;
  drag = [event.clientX, event.clientY]; draw();
});
for (const type of ['pointerup', 'pointercancel']) canvas.addEventListener(type, () => { drag = null; });
canvas.addEventListener('wheel', event => { event.preventDefault(); scale = Math.max(3, Math.min(500, scale * (event.deltaY < 0 ? 1.15 : 1 / 1.15))); draw(); }, { passive: false });
el('reset-view').addEventListener('click', fit);
for (const id of ['show-c16', 'show-n10']) el(id).addEventListener('change', draw);
window.addEventListener('resize', resize);
window.addEventListener('error', event => { el('empty').textContent = `界面错误：${event.message}`; });
resize();
setInterval(draw, 250);
connect();
