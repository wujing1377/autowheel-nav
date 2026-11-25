import { act, byId, poll, showMessage } from './workbench.js';
import { updateTelemetry } from './telemetry.js';

const canvas = byId('map');
const ctx = canvas.getContext('2d');
const layers = {};
const waypoints = [];
let state;
let pose;
let ros;
let requested = false;
let speedLoaded = false;
let center = [0, 0];
let centeredOnce = false;
let ppm = 32;
let tool = 'view';
let drag = null;
let dragPose = null;
let lastGoal = null;
let globalPlan = [];
let localPlan = [];
let trajectory = [];
let mapLayer = { etag: '', info: null, img: null };
let costmapLayer = { info: null, img: null };
let navStatusText = '待命';
let collisionStop = false;

let goalPub, waypointsPub, initialPosePub, cancelNavPub, joyReleasePub, stopService;

const joyStatus = {
  disconnected: '手柄未连接 · 自动驾驶可用',
  released: '手柄已放行 · Nav2 可控制',
  awaiting_start: '手柄占用中 · 按 START 放行',
};

const healthLabels = {
  waiting: '等待定位',
  initializing: '初始匹配中',
  healthy: '定位正常',
  degraded: '定位降级',
  lost: '定位丢失',
  relocalizing: '重定位中',
};

function yawOf(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

function quatOf(yaw) {
  return { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) };
}

function stampNow() {
  const now = Date.now();
  return { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1000000 };
}

function connect(port) {
  if (ros) return;
  const url = new URL(location.href);
  url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:';
  url.port = port;
  url.pathname = '/';
  ros = new ROSLIB.Ros({ url: url.origin });

  goalPub = new ROSLIB.Topic({ ros, name: '/web/goal_pose', messageType: 'geometry_msgs/PoseStamped' });
  waypointsPub = new ROSLIB.Topic({ ros, name: '/web/waypoints', messageType: 'nav_msgs/Path' });
  initialPosePub = new ROSLIB.Topic({ ros, name: '/initialpose', messageType: 'geometry_msgs/PoseWithCovarianceStamped' });
  cancelNavPub = new ROSLIB.Topic({ ros, name: '/web/cancel_navigation', messageType: 'std_msgs/Empty' });
  joyReleasePub = new ROSLIB.Topic({ ros, name: '/joy/release', messageType: 'std_msgs/Empty' });
  stopService = new ROSLIB.Service({ ros, name: '/vehicle/stop', serviceType: 'std_srvs/srv/SetBool' });

  for (const pub of [goalPub, waypointsPub, initialPosePub, cancelNavPub, joyReleasePub]) pub.advertise();

  new ROSLIB.Topic({ ros, name: '/web/cloud', messageType: 'std_msgs/String', queue_length: 1 }).subscribe(msg => {
    const data = JSON.parse(msg.data);
    const ts = performance.now();
    if (data.source && data.scan2d) layers[data.source] = [ts, data.scan2d];
    if (data.obstacle3d) layers.obstacle3d = [ts, data.obstacle3d];
  });
  new ROSLIB.Topic({ ros, name: '/ndt/trajectory', messageType: 'nav_msgs/Path', throttle_rate: 200 }).subscribe(msg => {
    trajectory = (msg.poses || []).map(p => [p.pose.position.x, p.pose.position.y]);
  });
  new ROSLIB.Topic({ ros, name: '/plan', messageType: 'nav_msgs/Path', throttle_rate: 150 }).subscribe(msg => {
    globalPlan = (msg.poses || []).map(p => [p.pose.position.x, p.pose.position.y]);
  });
  new ROSLIB.Topic({ ros, name: '/local_plan', messageType: 'nav_msgs/Path', throttle_rate: 100 }).subscribe(msg => {
    localPlan = (msg.poses || []).map(p => [p.pose.position.x, p.pose.position.y]);
  });
  new ROSLIB.Topic({ ros, name: '/web/navigation_status', messageType: 'std_msgs/String' }).subscribe(msg => {
    navStatusText = msg.data || '待命';
    byId('nav-status').textContent = collisionStop ? `${navStatusText}（近障停障触发）` : navStatusText;
  });
  new ROSLIB.Topic({ ros, name: '/collision_monitor_state', messageType: 'nav2_msgs/CollisionMonitorState' }).subscribe(msg => {
    collisionStop = msg.action_type === 1;
    const badge = byId('collision-status');
    badge.hidden = false;
    badge.textContent = collisionStop ? '近障停障中' : '避障守护正常';
    badge.className = 'status ' + (collisionStop ? 'error' : 'online');
    byId('nav-status').textContent = collisionStop ? `${navStatusText}（近障停障触发）` : navStatusText;
  });
  new ROSLIB.Topic({ ros, name: '/vehicle/stop_latched', messageType: 'std_msgs/Bool' }).subscribe(msg => {
    byId('release-estop').hidden = !msg.data;
  });
}

async function fetchGridLayer() {
  try {
    const headers = mapLayer.etag ? { 'If-None-Match': mapLayer.etag } : {};
    const res = await fetch('/map_frame.png', { headers });
    if (res.status !== 200) return;
    const info = JSON.parse(res.headers.get('X-Map-Info'));
    const blobUrl = URL.createObjectURL(await res.blob());
    const img = new Image();
    img.onload = () => {
      URL.revokeObjectURL(blobUrl);
      mapLayer = { etag: res.headers.get('ETag') || '', info, img };
    };
    img.src = blobUrl;
  } catch (_err) {}
}

async function fetchCostmapLayer() {
  if (!byId('show-costmap').checked) return;
  try {
    const res = await fetch('/map_layer/local.png');
    if (res.status !== 200) return;
    const info = JSON.parse(res.headers.get('X-Map-Info'));
    const blobUrl = URL.createObjectURL(await res.blob());
    const img = new Image();
    img.onload = () => {
      URL.revokeObjectURL(blobUrl);
      costmapLayer = { info, img };
    };
    img.src = blobUrl;
  } catch (_err) {}
}

function setTool(next) {
  tool = next;
  for (const name of ['view', 'initial', 'goal', 'waypoints']) {
    byId('mode-' + name).classList.toggle('active', tool === name);
  }
  canvas.style.cursor = tool === 'view' ? 'grab' : 'crosshair';
  byId('waypoint-actions').hidden = tool !== 'waypoints' && !waypoints.length;
}

function updateWaypointUi() {
  byId('wp-count').textContent = waypoints.length;
  byId('send-waypoints').disabled = !waypoints.length || !state?.navigation_ready;
  byId('undo-waypoint').disabled = !waypoints.length;
  byId('clear-waypoints').disabled = !waypoints.length;
  byId('waypoint-actions').hidden = tool !== 'waypoints' && !waypoints.length;
}

function update(next) {
  state = next;
  if (!state.session_open) {
    location.replace('/setup.html');
    return;
  }
  if (state.module !== 'mapping' && state.module !== 'navigation') {
    location.replace(state.module === 'imu_calibration' ? '/imu-calibration.html' : '/index.html');
    return;
  }
  connect(state.environment.links[state.environment.kind][1]);

  const mapping = state.module === 'mapping';
  byId('session-title').textContent = mapping ? '点云建图' : '自主导航';
  byId('mode-initial').hidden = mapping;
  if (mapping && tool === 'initial') setTool('view');
  byId('mapping-panel').hidden = !mapping;
  byId('nav-help-panel').hidden = mapping;

  const joy = state.environment.joy_state;
  const joyEl = byId('joy-status');
  joyEl.hidden = false;
  joyEl.textContent = joyStatus[joy] ?? '等待手柄状态';
  joyEl.className = 'status ' + (joy === 'released' || joy === 'disconnected' ? 'online' : 'warn');
  byId('release-joy').hidden = joy !== 'awaiting_start';

  if (state.pose && state.pose_fresh) {
    pose = state.pose;
    if (!centeredOnce) {
      center = pose.slice(0, 2);
      centeredOnce = true;
    }
  }
  byId('pose-x').textContent = pose ? pose[0].toFixed(2) + ' m' : '—';
  byId('pose-y').textContent = pose ? pose[1].toFixed(2) + ' m' : '—';
  byId('pose-yaw').textContent = pose ? (pose[2] * 180 / Math.PI).toFixed(1) + '°' : '—';
  byId('keyframes').textContent = state.keyframes ?? '—';

  const trackEl = byId('tracking');
  trackEl.textContent = healthLabels[state.ndt_health] || state.ndt_health;
  trackEl.className = 'status ' + (state.ndt_health === 'healthy' ? 'online' : state.ndt_health === 'lost' ? 'error' : 'warn');

  const navEl = byId('nav-ready');
  navEl.textContent = state.navigation_ready ? 'Nav2 就绪' : '等待 Nav2 激活';
  navEl.className = 'status ' + (state.navigation_ready ? 'online' : 'warn');
  updateTelemetry(state);

  if (!speedLoaded && state.settings?.nav_speed_mps) {
    byId('nav-speed').value = state.settings.nav_speed_mps;
    speedLoaded = true;
  }

  const locked = state.busy || requested;
  byId('finish').disabled = locked;
  byId('apply-speed').disabled = locked || !state.navigation_ready;
  byId('save-map').disabled = locked;
  byId('handoff-nav').hidden = !mapping || !state.saved;
  byId('handoff-nav').disabled = locked || !state.saved || !state.pose_fresh;
  updateWaypointUi();

  if (state.error) showMessage(state.error, true);
  else if (state.busy) showMessage('处理中…');
  else if (state.saved && mapping) showMessage(`地图已保存：${state.saved_map}`);
  else showMessage('');
}

function canvasToWorld(cx, cy) {
  const rect = canvas.getBoundingClientRect();
  return [center[0] + (cx - rect.width / 2) / ppm, center[1] - (cy - rect.height / 2) / ppm];
}

function drawGridLayer(layer, x, y, alpha = 1.0) {
  if (!layer.img || !layer.info) return;
  const { resolution: res, width: w, height: h, origin } = layer.info;
  const yaw = yawOf(origin.orientation);
  ctx.save();
  ctx.globalAlpha = alpha;
  ctx.imageSmoothingEnabled = false;
  ctx.translate(x(origin.position.x), y(origin.position.y));
  ctx.rotate(-yaw);
  ctx.drawImage(layer.img, 0, -h * res * ppm, w * res * ppm, h * res * ppm);
  ctx.restore();
}

function drawPolyline(pts, x, y, color, width, dash = []) {
  if (!pts.length) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dash);
  ctx.beginPath();
  ctx.moveTo(x(pts[0][0]), y(pts[0][1]));
  for (let i = 1; i < pts.length; i++) ctx.lineTo(x(pts[i][0]), y(pts[i][1]));
  ctx.stroke();
  ctx.restore();
}

function drawArrowPose(x, y, px, py, yaw, color, label = '') {
  ctx.save();
  ctx.translate(x(px), y(py));
  ctx.rotate(-yaw);
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 2.4;
  ctx.beginPath();
  ctx.arc(0, 0, 6, 0, Math.PI * 2);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(0, 0);
  ctx.lineTo(26, 0);
  ctx.lineTo(19, -5);
  ctx.moveTo(26, 0);
  ctx.lineTo(19, 5);
  ctx.stroke();
  ctx.restore();
  if (label) {
    ctx.save();
    ctx.fillStyle = color;
    ctx.font = '12px system-ui';
    ctx.fillText(label, x(px) + 10, y(py) - 10);
    ctx.restore();
  }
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

    if (byId('show-grid').checked) drawGridLayer(mapLayer, x, y, 0.92);
    if (byId('show-costmap').checked) drawGridLayer(costmapLayer, x, y, 0.42);

    ctx.strokeStyle = '#25363866';
    ctx.lineWidth = 1;
    ctx.beginPath();
    const step = ppm < 16 ? 2 : 1;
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
      const pts = stream[1];
      for (let i = 0; i < pts.length; i += 2) ctx.fillRect(x(pts[i]) - size / 2, y(pts[i + 1]) - size / 2, size, size);
    }
    if (byId('show-scans').checked) {
      points('obstacle3d', '#7ebee888', 2.0);
      points('scan_left', '#f6b370', 2.3);
      points('scan_right', '#b99aea', 2.3);
      points('scan_nav', '#ff9eb5', 2.5);
    }
    if (byId('show-path').checked) drawPolyline(trajectory, x, y, '#ff9eb5aa', 1.8);
    if (byId('show-plan').checked) {
      drawPolyline(globalPlan, x, y, '#58f2c2', 2.6);
      drawPolyline(localPlan, x, y, '#f4b67d', 2.4, [6, 4]);
    }
    for (let i = 0; i < waypoints.length; i++) {
      const [wx, wy, wyaw] = waypoints[i];
      drawArrowPose(x, y, wx, wy, wyaw, '#7ebee8', `#${i + 1}`);
    }
    if (lastGoal) drawArrowPose(x, y, lastGoal[0], lastGoal[1], lastGoal[2], '#58f2c2', '目标');
    if (dragPose) drawArrowPose(x, y, dragPose[0], dragPose[1], dragPose[2], tool === 'initial' ? '#f4b67d' : '#58f2c2');
    if (pose) drawWheelchair(x, y, pose[0], pose[1], pose[2]);

    byId('scale').style.width = (step * ppm) + 'px';
    byId('scale').textContent = step + ' m';
  }
  requestAnimationFrame(draw);
}

canvas.addEventListener('pointerdown', event => {
  const rect = canvas.getBoundingClientRect();
  const cx = event.clientX - rect.left;
  const cy = event.clientY - rect.top;
  if (tool === 'view') {
    drag = { cx: event.clientX, cy: event.clientY, center: [...center] };
  } else {
    const [wx, wy] = canvasToWorld(cx, cy);
    dragPose = [wx, wy, pose ? pose[2] : 0];
    drag = { wx, wy, cx, cy };
  }
  canvas.setPointerCapture(event.pointerId);
});

canvas.addEventListener('pointermove', event => {
  if (!drag) return;
  if (tool === 'view') {
    center = [drag.center[0] - (event.clientX - drag.cx) / ppm, drag.center[1] + (event.clientY - drag.cy) / ppm];
    return;
  }
  const rect = canvas.getBoundingClientRect();
  const [wx, wy] = canvasToWorld(event.clientX - rect.left, event.clientY - rect.top);
  if (Math.hypot(wx - drag.wx, wy - drag.wy) > 0.08) {
    dragPose = [drag.wx, drag.wy, Math.atan2(wy - drag.wy, wx - drag.wx)];
  }
});

canvas.addEventListener('pointerup', event => {
  if (!drag) return;
  const current = dragPose;
  drag = null;
  dragPose = null;
  if (tool === 'view' || !current) return;
  const [wx, wy, wyaw] = current;
  if (tool === 'initial' && initialPosePub) {
    const cov = new Array(36).fill(0);
    cov[0] = 0.25; cov[7] = 0.25; cov[35] = 0.0685;
    initialPosePub.publish({
      header: { frame_id: 'map', stamp: stampNow() },
      pose: { pose: { position: { x: wx, y: wy, z: 0 }, orientation: quatOf(wyaw) }, covariance: cov },
    });
    navStatusText = '已发送初始位姿，等待 NDT 收敛';
    byId('nav-status').textContent = navStatusText;
    setTool('view');
  } else if (tool === 'goal' && goalPub) {
    if (joyReleasePub && state?.environment?.joy_state === 'awaiting_start') joyReleasePub.publish({});
    lastGoal = [wx, wy, wyaw];
    goalPub.publish({
      header: { frame_id: 'map', stamp: stampNow() },
      pose: { position: { x: wx, y: wy, z: 0 }, orientation: quatOf(wyaw) },
    });
    setTool('view');
  } else if (tool === 'waypoints') {
    waypoints.push([wx, wy, wyaw]);
    updateWaypointUi();
  }
  canvas.releasePointerCapture(event.pointerId);
});

canvas.addEventListener('lostpointercapture', () => { drag = null; dragPose = null; });
canvas.addEventListener('wheel', event => {
  event.preventDefault();
  ppm = Math.max(8, Math.min(160, ppm * Math.exp(-event.deltaY * 0.001)));
}, { passive: false });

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

for (const name of ['view', 'initial', 'goal', 'waypoints']) {
  byId('mode-' + name).onclick = () => setTool(name);
}
byId('center').onclick = () => { if (pose) center = pose.slice(0, 2); };
byId('finish').onclick = () => submit('stop');
byId('release-joy').onclick = () => { if (joyReleasePub) joyReleasePub.publish({}); };
byId('cancel-nav').onclick = () => { if (cancelNavPub) cancelNavPub.publish({}); };
byId('estop').onclick = () => {
  if (cancelNavPub) cancelNavPub.publish({});
  if (stopService) stopService.callService(new ROSLIB.ServiceRequest({ data: true }), () => {});
};
byId('release-estop').onclick = () => {
  if (stopService) stopService.callService(new ROSLIB.ServiceRequest({ data: false }), () => {});
};
byId('speed-form').onsubmit = event => {
  event.preventDefault();
  submit('set_navigation_speed', { settings: { nav_speed_mps: byId('nav-speed').valueAsNumber } });
};
byId('send-waypoints').onclick = () => {
  if (!waypointsPub || !waypoints.length) return;
  if (joyReleasePub && state?.environment?.joy_state === 'awaiting_start') joyReleasePub.publish({});
  const stamp = stampNow();
  waypointsPub.publish({
    header: { frame_id: 'map', stamp },
    poses: waypoints.map(([wx, wy, wyaw]) => ({
      header: { frame_id: 'map', stamp },
      pose: { position: { x: wx, y: wy, z: 0 }, orientation: quatOf(wyaw) },
    })),
  });
};
byId('undo-waypoint').onclick = () => { waypoints.pop(); updateWaypointUi(); };
byId('clear-waypoints').onclick = () => { waypoints.length = 0; updateWaypointUi(); };
byId('save-map').onclick = () => submit('save_map', { name: byId('map-name').value.trim() });
byId('handoff-nav').onclick = () => submit('handoff_navigation', { settings: { nav_speed_mps: byId('nav-speed').valueAsNumber || 0.45 } });

setInterval(fetchGridLayer, 1000);
setInterval(fetchCostmapLayer, 600);
fetchGridLayer();
poll(update);
requestAnimationFrame(draw);
