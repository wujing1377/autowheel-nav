import { act, byId, poll, showMessage } from './workbench.js';
import { updateTelemetry } from './telemetry.js';

const canvas = byId('map');
const ctx = canvas.getContext('2d');
const costMaskCanvas = document.createElement('canvas');
const costMaskCtx = costMaskCanvas.getContext('2d');
const layers = {};
const waypoints = [];
let state;
let pose;
let ros;
let requested = false;
let currentSession = '';
let stopFrontM = 0.88;
let inflationRadius = 0.50;
let center = [0, 0];
let centeredOnce = false;
let centeredOnMap = false;
const ZERO_STAMP = { sec: 0, nanosec: 0 };
let ppm = 32;
let tool = 'view';
let drag = null;
let dragPose = null;
let initialArrow = null;
let initProgress = null;
let autoGnssSentSession = '';
let locExpanded = false;
let rosConnected = false;
let lastGoal = null;
let globalPlan = [];
let localPlan = [];
let trajectory = [];
let mapLayer = { etag: '', info: null, img: null };
let costmapLayer = { info: null, img: null };
let navStatusText = '待命';
let collisionStop = false;
let activeTab = 'nav';

let goalPub, waypointsPub, initialPosePub, cancelNavPub, joyReleasePub, stopService;

const healthLabels = {
  waiting: '等待定位',
  initializing: '初始化',
  healthy: '正常',
  degraded: '降级',
  lost: '丢失',
  relocalizing: '重定位',
};

function setInspectorTab(tab) {
  activeTab = tab;
  document.querySelectorAll('.insp-tab').forEach(btn => {
    btn.classList.toggle('active', btn.dataset.tab === tab);
  });
  byId('pane-nav').hidden = tab !== 'nav';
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
  else if (view === 'main') setInspectorTab('nav');
}

document.querySelectorAll('.insp-tab').forEach(btn => {
  btn.addEventListener('click', () => setInspectorTab(btn.dataset.tab));
});
document.querySelectorAll('.m-seg-btn').forEach(btn => {
  btn.addEventListener('click', () => setMobileView(btn.dataset.mview));
});
byId('ndt-latency-pill')?.addEventListener('click', () => {
  setInspectorTab(activeTab === 'telemetry' ? 'nav' : 'telemetry');
});

function yawOf(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

function quatOf(yaw) {
  return { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) };
}

function syncSpeedUi(val) {
  const v = Math.max(0.10, Math.min(1.20, Number(val) || 0.50));
  byId('nav-speed').value = v.toFixed(2);
  byId('speed-val').innerHTML = `${v.toFixed(2)}<span>m/s</span>`;
  document.querySelectorAll('.preset-btn').forEach(btn => {
    btn.classList.toggle('active', Math.abs(Number(btn.dataset.speed) - v) < 0.01);
  });
}

function syncSafetyUi(settings = {}) {
  if (settings.stop_front_m !== undefined) {
    stopFrontM = Math.max(0.80, Math.min(1.50, Number(settings.stop_front_m) || 0.88));
  }
  if (settings.inflation_radius !== undefined) {
    inflationRadius = Math.max(0.25, Math.min(1.20, Number(settings.inflation_radius) || 0.50));
  }
}

function connect(port) {
  if (ros) return;
  const url = new URL(location.href);
  url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:';
  url.port = port;
  url.pathname = '/';
  ros = new ROSLIB.Ros({ url: url.origin });
  ros.on('connection', () => {
    rosConnected = true;
    if (state) maybeAutoGnss(state);
  });
  ros.on('close', () => { rosConnected = false; });
  ros.on('error', () => { rosConnected = false; });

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
  new ROSLIB.Topic({ ros, name: '/web/ndt_map', messageType: 'std_msgs/String', queue_length: 1 }).subscribe(msg => {
    const data = JSON.parse(msg.data);
    layers.ndt_map = [performance.now(), data.points || []];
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
    byId('nav-status').textContent = navStatusText;
  });
  new ROSLIB.Topic({ ros, name: '/collision_monitor_state', messageType: 'nav2_msgs/CollisionMonitorState' }).subscribe(msg => {
    collisionStop = msg.action_type === 1;
    const badge = byId('collision-status');
    badge.textContent = collisionStop ? '停障触发' : '安全';
    badge.className = collisionStop ? 'err' : 'ok';
  });
  new ROSLIB.Topic({ ros, name: '/ndt/initialization_progress', messageType: 'std_msgs/String' }).subscribe(msg => {
    try {
      initProgress = JSON.parse(msg.data);
    } catch (_err) {
      initProgress = null;
    }
  });
  new ROSLIB.Topic({ ros, name: '/vehicle/stop_latched', messageType: 'std_msgs/Bool' }).subscribe(msg => {
    byId('estop').hidden = Boolean(msg.data);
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
      if (!centeredOnce && !centeredOnMap && !pose && info?.origin?.position) {
        const yaw = yawOf(info.origin.orientation);
        const cx = info.width * info.resolution * 0.5;
        const cy = info.height * info.resolution * 0.5;
        center = [
          info.origin.position.x + Math.cos(yaw) * cx - Math.sin(yaw) * cy,
          info.origin.position.y + Math.sin(yaw) * cx + Math.cos(yaw) * cy,
        ];
        centeredOnMap = true;
      }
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

function publishInitialPose(wx, wy, wyaw, sigmaXy = 1.5, sigmaYaw = 0.26, label = '') {
  if (!initialPosePub || !rosConnected) return false;
  const cov = new Array(36).fill(0);
  cov[0] = sigmaXy * sigmaXy;
  cov[7] = sigmaXy * sigmaXy;
  cov[35] = sigmaYaw * sigmaYaw;
  initialPosePub.publish({
    header: { frame_id: 'map', stamp: ZERO_STAMP },
    pose: { pose: { position: { x: wx, y: wy, z: 0 }, orientation: quatOf(wyaw) }, covariance: cov },
  });
  initialArrow = [wx, wy, wyaw, sigmaXy];
  initProgress = { phase: 'searching', count: 0, total: 200, candidates: [], best: null };
  center = [wx, wy];
  centeredOnce = true;
  if (currentSession) autoGnssSentSession = currentSession;
  if (label) showMessage(label);
  return true;
}

function maybeAutoGnss(s) {
  if (!s || s.module !== 'navigation' || !s.session) return;
  if (autoGnssSentSession === s.session) return;
  if (s.ndt_health !== 'waiting') {
    autoGnssSentSession = s.session;
    return;
  }
  const seed = s.gnss_seed;
  if (seed?.status === 'ready' && Number.isFinite(seed.x) && Number.isFinite(seed.y) && Number.isFinite(seed.yaw)) {
    publishInitialPose(seed.x, seed.y, seed.yaw, seed.sigma_xy || 3.5, 0.35);
  }
}

function setTool(next) {
  if ((next === 'goal' || next === 'waypoints') && state?.module === 'navigation' && state?.ndt_health !== 'healthy') {
    next = 'view';
  }
  tool = next;
  for (const name of ['view', 'initial', 'goal', 'waypoints']) {
    byId('mode-' + name).classList.toggle('active', tool === name);
  }
  byId('btn-drag-init')?.classList.toggle('active', tool === 'initial');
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
  if (state.session && state.session !== currentSession) {
    currentSession = state.session;
    mapLayer = { etag: '', info: null, img: null };
    costmapLayer = { info: null, img: null };
    globalPlan = [];
    localPlan = [];
    centeredOnce = false;
    centeredOnMap = false;
    initialArrow = null;
    initProgress = null;
    locExpanded = false;
  }
  const healthy = state.ndt_health === 'healthy';
  if (healthy) {
    initialArrow = null;
    initProgress = null;
  }
  byId('session-title').textContent = mapping ? '点云建图' : '自主导航';
  byId('mode-initial').hidden = mapping;
  const toolSep = byId('tool-sep-loc');
  if (toolSep) toolSep.hidden = mapping;
  const navModesBlocked = !mapping && !healthy;
  for (const id of ['mode-goal', 'mode-waypoints']) {
    const el = byId(id);
    if (el) {
      el.disabled = navModesBlocked;
      el.title = navModesBlocked ? '请先完成定位' : '';
    }
  }
  if (mapping && tool === 'initial') setTool('view');
  if (navModesBlocked && (tool === 'goal' || tool === 'waypoints')) setTool('view');
  byId('mapping-panel').hidden = !mapping;

  const mapTag = byId('map-tag');
  const mapLabel = state.saved_map || state.artifact?.split('/').at(-1) || '';
  mapTag.hidden = !mapLabel;
  if (mapLabel) mapTag.textContent = mapLabel;

  // Control Authority Switch
  const joy = state.environment.joy_state;
  const joyActive = joy === 'awaiting_start';
  byId('auth-joy').className = 'auth-opt ' + (joyActive ? 'active-joy' : '');
  byId('auth-nav').className = 'auth-opt ' + (!joyActive ? 'active-nav' : '');
  byId('auth-nav').disabled = !joyActive;

  const displayPose = (state.pose && state.pose_fresh)
    ? state.pose
    : (state.fused_pose && state.ndt_health !== 'waiting' ? state.fused_pose : null);
  if (displayPose) {
    pose = displayPose;
    if (!centeredOnce) {
      center = pose.slice(0, 2);
      centeredOnce = true;
    }
  }
  byId('pose-x').textContent = pose ? pose[0].toFixed(2) : '—';
  byId('pose-y').textContent = pose ? pose[1].toFixed(2) : '—';
  byId('pose-yaw').textContent = pose ? `${(pose[2] * 180 / Math.PI) >= 0 ? '+' : ''}${(pose[2] * 180 / Math.PI).toFixed(1)}°` : '—';
  const previewTag = byId('pose-preview-tag');
  if (previewTag) previewTag.hidden = !(displayPose && !healthy);
  byId('keyframes').textContent = state.keyframes ?? '—';
  const rowKf = byId('row-keyframes');
  if (rowKf) rowKf.hidden = !mapping;
  const rowTrack = byId('row-tracking');
  if (rowTrack) rowTrack.hidden = !mapping;
  const active = state.active_sensors || [];
  const chipLeft = byId('chip-scan-left');
  if (chipLeft) chipLeft.hidden = !active.includes('n10');
  const chipRight = byId('chip-scan-right');
  if (chipRight) chipRight.hidden = !active.includes('n10_right');

  // Dedicated Localization Card (navigation mode only)
  const locCard = byId('loc-card');
  if (locCard) {
    locCard.hidden = mapping;
    if (!mapping) {
      locCard.classList.toggle('needs-loc', !healthy);
      const badge = byId('loc-badge');
      const toggleBtn = byId('loc-toggle');
      const body = byId('loc-body');
      const progWrap = byId('loc-progress-wrap');
      const progFill = byId('loc-progress-fill');
      const gnssBtn = byId('btn-gnss-init');
      const hintEl = byId('loc-hint');
      const searching = (state.ndt_health === 'initializing' || state.ndt_health === 'relocalizing');

      if (healthy) {
        badge.textContent = '正常';
        badge.className = 'loc-badge ok';
      } else if (searching && initProgress?.phase === 'failed') {
        badge.textContent = '未对齐';
        badge.className = 'loc-badge err';
      } else if (searching && initProgress?.phase === 'verifying') {
        badge.textContent = '验证中';
        badge.className = 'loc-badge cyan';
      } else if (searching && initProgress?.total > 0) {
        badge.textContent = `搜索 ${initProgress.count || 0}/${initProgress.total}`;
        badge.className = 'loc-badge warn';
      } else {
        badge.textContent = healthLabels[state.ndt_health] || state.ndt_health || '等待位姿';
        badge.className = state.ndt_health === 'lost' ? 'loc-badge err' : 'loc-badge warn';
      }

      toggleBtn.hidden = !healthy;
      toggleBtn.textContent = locExpanded ? '收起' : '重定位';
      body.hidden = healthy && !locExpanded;

      const showProg = searching && initProgress?.phase === 'searching' && initProgress?.total > 0;
      progWrap.hidden = !showProg;
      if (showProg) {
        const pct = Math.min(100, Math.round(((initProgress.count || 0) / initProgress.total) * 100));
        progFill.style.width = `${pct}%`;
      }

      const showGnss = active.includes('gnss');
      gnssBtn.hidden = !showGnss;
      const seed = state.gnss_seed;
      const gnssReady = showGnss && seed?.status === 'ready' && Number.isFinite(seed.yaw);
      gnssBtn.disabled = !gnssReady;

      let hint = '';
      let hintErr = false;
      if (!healthy && searching && initProgress?.phase === 'failed') {
        hint = '未对齐：请参考实时点云偏差重新拖拽初始位姿';
        hintErr = true;
      } else if (!healthy && searching) {
        hint = '可随时重新拖拽或点击 GNSS 立即打断重搜';
      } else if (showGnss && !gnssReady && seed?.message) {
        hint = seed.message;
      } else if (!healthy && state.ndt_health === 'waiting') {
        hint = '在地图上拖拽车体位置与朝向完成定位';
      }
      hintEl.hidden = !hint;
      hintEl.textContent = hint;
      hintEl.className = 'loc-hint' + (hintErr ? ' err' : '');
    }
  }
  maybeAutoGnss(state);

  const trackEl = byId('tracking');
  trackEl.textContent = healthLabels[state.ndt_health] || state.ndt_health || '—';
  trackEl.className = state.ndt_health === 'healthy' ? 'ok' : state.ndt_health === 'lost' ? 'err' : 'warn';

  byId('nav-ready-div').hidden = false;
  byId('nav-ready-chip').hidden = false;
  byId('nav-ready').textContent = state.navigation_ready ? 'Nav2 就绪' : 'Nav2 启动中';
  byId('nav-ready-dot').className = 'dot ' + (state.navigation_ready ? 'ok' : 'warn');
  updateTelemetry(state);

  const editingRange = document.activeElement?.type === 'range';
  if (!requested && !state.busy && !editingRange && state.settings) {
    if (state.settings.nav_speed_mps) syncSpeedUi(state.settings.nav_speed_mps);
    syncSafetyUi(state.settings);
  }

  const locked = state.busy || requested;
  const navControlsDisabled = locked || !state.navigation_ready;
  byId('finish').disabled = locked;
  byId('nav-speed').disabled = navControlsDisabled;
  document.querySelectorAll('.preset-btn').forEach(b => { b.disabled = navControlsDisabled; });
  byId('save-map').disabled = locked;
  byId('handoff-nav').hidden = !mapping || !state.saved;
  byId('handoff-nav').disabled = locked || !state.saved || !state.pose_fresh;
  updateWaypointUi();

  if (state.error) showMessage(state.error, true);
  else if (state.busy) showMessage('处理中…');
  else if (state.saved && mapping) showMessage(`已保存：${state.saved_map}`);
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

function drawCostmapLayer(layer, x, y, alpha = 0.85) {
  if (!layer.img || !layer.info) return;
  const { resolution: res, width: w, height: h, origin } = layer.info;
  const pw = Math.max(1, Math.round(w * res * ppm));
  const ph = Math.max(1, Math.round(h * res * ppm));
  if (costMaskCanvas.width !== pw || costMaskCanvas.height !== ph) {
    costMaskCanvas.width = pw;
    costMaskCanvas.height = ph;
  }
  costMaskCtx.save();
  costMaskCtx.globalCompositeOperation = 'source-over';
  costMaskCtx.clearRect(0, 0, pw, ph);
  costMaskCtx.imageSmoothingEnabled = false;
  costMaskCtx.drawImage(layer.img, 0, 0, pw, ph);
  costMaskCtx.globalCompositeOperation = 'destination-in';
  const r = Math.min(pw, ph) * 0.5;
  const grad = costMaskCtx.createRadialGradient(pw * 0.5, ph * 0.5, r * 0.62, pw * 0.5, ph * 0.5, r * 0.98);
  grad.addColorStop(0.0, 'rgba(0, 0, 0, 1)');
  grad.addColorStop(0.65, 'rgba(0, 0, 0, 0.72)');
  grad.addColorStop(1.0, 'rgba(0, 0, 0, 0)');
  costMaskCtx.fillStyle = grad;
  costMaskCtx.fillRect(0, 0, pw, ph);
  costMaskCtx.restore();

  const yaw = yawOf(origin.orientation);
  ctx.save();
  ctx.globalAlpha = alpha;
  ctx.translate(x(origin.position.x), y(origin.position.y));
  ctx.rotate(-yaw);
  ctx.drawImage(costMaskCanvas, 0, -ph, pw, ph);
  ctx.restore();
}

function drawPolyline(pts, x, y, color, width, dash = []) {
  if (!pts.length) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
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
  ctx.fillStyle = color;
  ctx.strokeStyle = color;
  ctx.lineWidth = 2.2;
  ctx.beginPath();
  ctx.arc(0, 0, 5.5, 0, Math.PI * 2);
  ctx.fill();
  ctx.beginPath();
  ctx.moveTo(0, 0);
  ctx.lineTo(24, 0);
  ctx.lineTo(17, -5);
  ctx.moveTo(24, 0);
  ctx.lineTo(17, 5);
  ctx.stroke();
  ctx.restore();
  if (label) {
    ctx.save();
    ctx.fillStyle = color;
    ctx.font = '600 11px "Inter", system-ui';
    ctx.fillText(label, x(px) + 10, y(py) - 10);
    ctx.restore();
  }
}

function drawParticleArrow(x, y, px, py, yaw, color, len = 14, width = 1.4) {
  ctx.save();
  ctx.translate(x(px), y(py));
  ctx.rotate(-yaw);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.beginPath();
  ctx.moveTo(0, 0);
  ctx.lineTo(len, 0);
  ctx.lineTo(len - 4.5, -3);
  ctx.moveTo(len, 0);
  ctx.lineTo(len - 4.5, 3);
  ctx.stroke();
  ctx.restore();
}

function drawInitParticles(x, y) {
  if (state?.ndt_health === 'healthy') return;
  if (initialArrow) {
    const [ix, iy, iyaw, isigma] = initialArrow;
    const radiusPx = Math.max(8, (isigma || 1.5) * 2.0 * ppm);
    ctx.save();
    ctx.strokeStyle = 'rgba(245, 158, 11, 0.55)';
    ctx.fillStyle = 'rgba(245, 158, 11, 0.04)';
    ctx.lineWidth = 1.3;
    ctx.setLineDash([6, 5]);
    ctx.beginPath();
    ctx.arc(x(ix), y(iy), radiusPx, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }
  const cands = initProgress?.candidates;
  if (Array.isArray(cands) && cands.length) {
    for (const c of cands) {
      if (c.length < 3) continue;
      const valid = c.length >= 4 ? Boolean(c[3]) : false;
      drawParticleArrow(x, y, c[0], c[1], c[2],
        valid ? 'rgba(56, 189, 248, 0.78)' : 'rgba(248, 113, 113, 0.34)',
        valid ? 15 : 11, valid ? 1.6 : 1.1);
    }
  }
  const best = initProgress?.best;
  if (Array.isArray(best) && best.length >= 3) {
    drawArrowPose(x, y, best[0], best[1], best[2], '#34D399', '最优');
  }
  if (initialArrow) {
    drawArrowPose(x, y, initialArrow[0], initialArrow[1], initialArrow[2], '#F59E0B', '初始');
  }
}

function drawWheelchair(x, y, px, py, yaw) {
  ctx.save();
  ctx.translate(x(px), y(py));
  ctx.rotate(-yaw);

  if (byId('show-inflation-zone')?.checked !== false) {
    // 1. Euclidean costmap inflation envelope around physical footprint [-0.28..0.78, -0.30..0.30]
    const infR = Math.max(0.05, inflationRadius) * ppm;
    ctx.save();
    ctx.beginPath();
    ctx.roundRect(
      -0.28 * ppm - infR,
      -0.30 * ppm - infR,
      1.06 * ppm + 2 * infR,
      0.60 * ppm + 2 * infR,
      infR,
    );
    ctx.fillStyle = 'rgba(245, 158, 11, 0.045)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(245, 158, 11, 0.65)';
    ctx.lineWidth = 1.3;
    ctx.setLineDash([5, 4]);
    ctx.stroke();
    ctx.restore();
  }

  if (byId('show-stop-zone')?.checked !== false) {
    // 2. CollisionMonitor PolygonStop hard-stop envelope [-0.33..stopFrontM, -0.35..0.35]
    ctx.save();
    ctx.fillStyle = collisionStop ? 'rgba(239, 68, 68, 0.24)' : 'rgba(239, 68, 68, 0.07)';
    ctx.strokeStyle = collisionStop ? '#F87171' : 'rgba(239, 68, 68, 0.85)';
    ctx.lineWidth = collisionStop ? 2.0 : 1.5;
    if (!collisionStop) ctx.setLineDash([6, 4]);
    const stopX = -0.33 * ppm;
    const stopY = -0.35 * ppm;
    const stopW = (stopFrontM + 0.33) * ppm;
    const stopH = 0.70 * ppm;
    ctx.fillRect(stopX, stopY, stopW, stopH);
    ctx.strokeRect(stopX, stopY, stopW, stopH);
    ctx.restore();
  }

  // 3. Physical wheelchair body footprint [-0.28..0.78, -0.30..0.30]
  ctx.fillStyle = '#0F172A';
  ctx.strokeStyle = '#34D399';
  ctx.lineWidth = 1.8;
  ctx.fillRect(-0.28 * ppm, -0.30 * ppm, 1.06 * ppm, 0.60 * ppm);
  ctx.strokeRect(-0.28 * ppm, -0.30 * ppm, 1.06 * ppm, 0.60 * ppm);
  ctx.strokeStyle = '#34D399';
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

    if (byId('show-grid').checked) drawGridLayer(mapLayer, x, y, 0.94);

    ctx.strokeStyle = 'rgba(255, 255, 255, 0.032)';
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

    function points(key, color, size, persist = false) {
      const stream = layers[key];
      if (!stream || (!persist && now - stream[0] > 1800)) return;
      ctx.fillStyle = color;
      const pts = stream[1];
      for (let i = 0; i < pts.length; i += 2) ctx.fillRect(x(pts[i]) - size / 2, y(pts[i + 1]) - size / 2, size, size);
    }
    if (byId('show-ndt-map')?.checked) points('ndt_map', 'rgba(148, 163, 184, 0.36)', 1.5, true);
    if (byId('show-costmap')?.checked) drawCostmapLayer(costmapLayer, x, y, 0.88);
    if (byId('show-obs3d')?.checked) points('obstacle3d', 'rgba(34, 211, 238, 0.62)', 2.0);
    if (byId('show-scan-left')?.checked) points('scan_left', '#FB923C', 2.2);
    if (byId('show-scan-right')?.checked) points('scan_right', '#A78BFA', 2.2);
    if (byId('show-scan-nav')?.checked) points('scan_nav', 'rgba(103, 232, 249, 0.78)', 2.3);
    if (byId('show-path')?.checked) drawPolyline(trajectory, x, y, 'rgba(16, 185, 129, 0.72)', 1.8);
    if (byId('show-global-plan')?.checked) drawPolyline(globalPlan, x, y, '#38BDF8', 2.8, [7, 5]);
    if (byId('show-local-plan')?.checked) drawPolyline(localPlan, x, y, '#FACC15', 2.4);
    for (let i = 0; i < waypoints.length; i++) {
      const [wx, wy, wyaw] = waypoints[i];
      drawArrowPose(x, y, wx, wy, wyaw, '#EC4899', `#${i + 1}`);
    }
    if (lastGoal) drawArrowPose(x, y, lastGoal[0], lastGoal[1], lastGoal[2], '#EC4899');
    drawInitParticles(x, y);
    if (dragPose) drawArrowPose(x, y, dragPose[0], dragPose[1], dragPose[2], tool === 'initial' ? '#F59E0B' : '#EC4899');
    if (pose) drawWheelchair(x, y, pose[0], pose[1], pose[2]);

    byId('scale-bar').style.width = Math.min(84, Math.max(24, step * ppm)) + 'px';
    byId('scale-text').textContent = step + ' m';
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
    publishInitialPose(wx, wy, wyaw, 1.5, 0.26);
    locExpanded = false;
    setTool('view');
  } else if (tool === 'goal' && goalPub) {
    if (joyReleasePub && state?.environment?.joy_state === 'awaiting_start') joyReleasePub.publish({});
    waypoints.length = 0;
    updateWaypointUi();
    lastGoal = [wx, wy, wyaw];
    goalPub.publish({
      header: { frame_id: 'map', stamp: ZERO_STAMP },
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
byId('loc-toggle').onclick = () => {
  locExpanded = !locExpanded;
  if (state) update(state);
};
byId('btn-drag-init').onclick = () => setTool(tool === 'initial' ? 'view' : 'initial');
byId('btn-gnss-init').onclick = () => {
  const seed = state?.gnss_seed;
  if (seed?.status === 'ready' && Number.isFinite(seed.x) && Number.isFinite(seed.y) && Number.isFinite(seed.yaw)) {
    publishInitialPose(seed.x, seed.y, seed.yaw, seed.sigma_xy || 3.5, 0.35);
    locExpanded = false;
    setTool('view');
  }
};
byId('center').onclick = () => { if (pose) center = pose.slice(0, 2); };
byId('finish').onclick = () => submit('stop');
byId('auth-nav').onclick = () => { if (joyReleasePub) joyReleasePub.publish({}); };
byId('cancel-nav').onclick = () => { if (cancelNavPub) cancelNavPub.publish({}); };
byId('estop').onclick = () => {
  if (cancelNavPub) cancelNavPub.publish({});
  if (stopService) stopService.callService(new ROSLIB.ServiceRequest({ data: true }), () => {});
};
byId('release-estop').onclick = () => {
  if (stopService) stopService.callService(new ROSLIB.ServiceRequest({ data: false }), () => {});
};

function currentNavSettings() {
  return {
    nav_speed_mps: Number(byId('nav-speed').value) || 0.50,
  };
}

byId('nav-speed').addEventListener('input', ev => syncSpeedUi(ev.target.value));
byId('nav-speed').addEventListener('change', ev => {
  const v = Number(ev.target.value);
  syncSpeedUi(v);
  submit('set_navigation_speed', { settings: { nav_speed_mps: v } });
});
document.querySelectorAll('.preset-btn').forEach(btn => {
  btn.addEventListener('click', () => {
    const v = Number(btn.dataset.speed);
    syncSpeedUi(v);
    submit('set_navigation_speed', { settings: { nav_speed_mps: v } });
  });
});

byId('send-waypoints').onclick = () => {
  if (!waypointsPub || !waypoints.length) return;
  if (joyReleasePub && state?.environment?.joy_state === 'awaiting_start') joyReleasePub.publish({});
  lastGoal = null;
  waypointsPub.publish({
    header: { frame_id: 'map', stamp: ZERO_STAMP },
    poses: waypoints.map(([wx, wy, wyaw]) => ({
      header: { frame_id: 'map', stamp: ZERO_STAMP },
      pose: { position: { x: wx, y: wy, z: 0 }, orientation: quatOf(wyaw) },
    })),
  });
};
byId('undo-waypoint').onclick = () => { waypoints.pop(); updateWaypointUi(); };
byId('clear-waypoints').onclick = () => { waypoints.length = 0; updateWaypointUi(); };
byId('save-map').onclick = () => submit('save_map', { name: byId('map-name').value.trim() });
byId('handoff-nav').onclick = () => submit('handoff_navigation', { settings: currentNavSettings() });

setInterval(fetchGridLayer, 1000);
setInterval(fetchCostmapLayer, 600);
fetchGridLayer();
poll(update);
requestAnimationFrame(draw);
