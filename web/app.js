/* global ROSLIB */
'use strict';

const $ = id => document.getElementById(id);
const canvas = $('map-canvas');
const ctx = canvas.getContext('2d');
window.addEventListener('error', event => {
  $('map-empty-message').textContent = event.message || '界面加载失败，请刷新。';
  $('map-empty').hidden = false;
});
const state = {
  connected: false, mode: 'view', map: null, mapImage: null, fitted: false, poseCentered: false,
  scale: 24, centerX: 0, centerY: 0, pose: null, yaw: 0, speed: 0,
  path: [], globalPath: [], localPath: [], waypoints: [], goal: null,
  stopLatched: false, motorState: '--', keyframes: 0,
  driveUnlocked: false, driveDuty: 0.65, steerDuty: 0.40,
  inputs: new Map(), cloud: null, previewCloud: null, alignedCloud: null,
  scans: {}, obstacles: null, costmaps: {}, gnssPoint: null,
  navigationFollowing: false, followScale: null,
  navigationStatus: '等待操作', navActive: false, navCommandPending: 0,
  navActivityReceived: 0, navCancelRequested: false, calibration: null, lastCalibStampMs: 0
};
let ros;
let toastTimer;
let drag = null;

function toast(text) {
  $('toast').textContent = text;
  $('toast').classList.add('show');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => $('toast').classList.remove('show'), 2600);
}

function topic(name, messageType, options = {}) {
  return new ROSLIB.Topic({ ros, name, messageType, ...options });
}

function publisher(name, messageType) {
  return topic(name, messageType);
}

ros = new ROSLIB.Ros();
const initialPosePub = publisher('/initialpose', 'geometry_msgs/PoseWithCovarianceStamped');
const manualPub = publisher('/web/manual_control', 'std_msgs/Bool');
const cancelNavPub = publisher('/web/cancel_navigation', 'std_msgs/Empty');
const goalPub = publisher('/web/goal_pose', 'geometry_msgs/PoseStamped');
const waypointsPub = publisher('/web/waypoints', 'nav_msgs/Path');
const pwmPub = publisher('/pwm', 'geometry_msgs/Twist');
const pushPub = publisher('/vehicle/push_cmd', 'geometry_msgs/Twist');
const stopService = new ROSLIB.Service({ ros, name: '/vehicle/stop', serviceType: 'std_srvs/srv/SetBool' });
const coastService = new ROSLIB.Service({ ros, name: '/vehicle/coast', serviceType: 'std_srvs/srv/SetBool' });
const calibStartService = new ROSLIB.Service({ ros, name: '/vehicle/calibration/start', serviceType: 'std_srvs/srv/Trigger' });
const calibSimPushService = new ROSLIB.Service({ ros, name: '/vehicle/calibration/sim_push', serviceType: 'std_srvs/srv/Trigger' });
const cancelPoseService = new ROSLIB.Service({ ros, name: '/navigate_to_pose/_action/cancel_goal', serviceType: 'action_msgs/srv/CancelGoal' });
const cancelPathService = new ROSLIB.Service({ ros, name: '/navigate_through_poses/_action/cancel_goal', serviceType: 'action_msgs/srv/CancelGoal' });

function callService(service, data, successText) {
  return new Promise((resolve, reject) => {
    service.callService(new ROSLIB.ServiceRequest(data), result => {
      if (result && result.success === false) {
        reject(new Error(result.message || '服务执行失败'));
      } else {
        if (successText || (result && result.message)) toast(successText || result.message);
        resolve(result);
      }
    }, error => reject(error));
  }).catch(error => {
    toast(error.message || String(error));
    throw error;
  });
}

function quaternion(yaw) {
  return { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) };
}

function stampNow() {
  if (state.rosTime) return state.rosTime;
  if (state.workflow?.environment?.kind === 'hardware') {
    const time = Date.now();
    return { sec: Math.floor(time / 1000), nanosec: (time % 1000) * 1000000 };
  }
  return { sec: 0, nanosec: 0 };
}

function setBadge(id, text, level) {
  const el = $(id);
  if (el.textContent !== text) el.textContent = text;
  const classes = `badge ${level}`;
  if (el.className !== classes) el.className = classes;
}

function updateCalibrationUi() {
  const calib = state.calibration;
  const active = calib && (Date.now() - state.lastCalibStampMs < 3000) && calib.state !== 'done';
  $('calibration-card').classList.toggle('active-session', Boolean(active));
  if (!calib) {
    $('calib-kf').textContent = `关键帧 ${state.keyframes || '--'}`;
    $('calib-actions').hidden = true;
    $('calib-progress').hidden = true;
    $('calib-start').disabled = $('calib-sim-push').disabled = true;
    return;
  }
  const measuring = (calib.kind === 'linear' ? '直线' : '旋转') + ' ' +
    (calib.phase_step ?? calib.step) + '/' + (calib.phase_total ?? calib.total_steps);
  const phaseLabels = {
    wait_tf: '等待传感器',
    warmup: calib.sim_push_phase ? '仿真手推中' : '手推建局部图',
    locking_coast: '切换抱闸',
    locking_map: '锁定局部图',
    static: 'IMU 零偏',
    run: measuring,
    hold: measuring + ' · 稳态',
    stop: measuring + ' · 制动',
    done: calib.exit_code ? '已中止' : '已完成'
  };
  const ready = state.connected && !state.stopLatched &&
    (state.workflow?.enabled === false || workflowActive('calibration'));
  const started = !['wait_tf', 'warmup', 'locking_coast', 'locking_map'].includes(calib.state);
  $('calib-progress').hidden = !started;
  const phaseTotal = calib.phase_total ?? Math.ceil(calib.total_steps / 2);
  if (phaseTotal > 0) {
    const finished = calib.state === 'done' && !calib.exit_code;
    const completed = (calib.phase_step ?? calib.step) - 1;
    $('linear-progress').max = $('angular-progress').max = phaseTotal;
    $('linear-progress').value = finished || calib.kind === 'angular' ? phaseTotal : Math.max(0, completed);
    $('angular-progress').value = finished ? phaseTotal : calib.kind === 'angular' ? Math.max(0, completed) : 0;
  }
  const label = phaseLabels[calib.state] || calib.state;
  const level = calib.exit_code ? 'error' : (calib.state === 'warmup' ? 'warn' : 'ok');
  setBadge('calib-badge', label, level);
  $('calib-hint').textContent = calib.hint || '';
  $('calib-kf').textContent = `关键帧 ${calib.keyframes}`;
  $('calib-pushed').textContent = `已推 ${Number(calib.push_path_m || 0).toFixed(1)} m`;
  $('calib-obstacle').textContent = calib.obstacle_m !== null && calib.obstacle_m !== undefined
    ? `前障 ${Number(calib.obstacle_m).toFixed(2)} m` : '前障 --';
  const inWarmup = calib.state === 'warmup';
  $('calib-actions').hidden = !inWarmup;
  $('calib-sim-push').disabled = !inWarmup || !active || !ready;
  $('calib-sim-push').textContent = calib.sim_push_phase ? '停止自动手推' : '自动往返手推';
  $('calib-start').disabled = !inWarmup || !active || !ready || !calib.ready_to_start || Boolean(calib.sim_push_phase);
  $('calib-start').title = calib.ready_reason || '';
}

async function connectRos() {
  let port = new URLSearchParams(location.search).get('rosbridge_port');
  if (!port) {
    try {
      const response = await fetch('/workflow/status', { signal: AbortSignal.timeout(3000) });
      const world = (await response.json()).environment;
      port = world?.links[world.kind]?.[1];
    } catch (_error) {}
  }
  ros.connect(`ws://${location.hostname}:${port || '9090'}`);
}
ros.on('connection', () => {
  state.connected = true;
  state.lastClockReceived = 0;
  state.lastCloudReceived = state.lastPreviewReceived = 0;
  state.lastPoseReceived = state.lastVehicleReceived = 0;
  if (state.workflow?.enabled) manualPub.publish({ data: false });
  setBadge('ros-status', 'ROS 已连接', 'ok');
  subscribeState();
  if (state.workflow) updateWorkflowUi();
});
ros.on('error', () => setBadge('ros-status', 'ROS 连接错误', 'error'));
ros.on('close', () => {
  state.connected = false;
  state.navActivityReceived = 0;
  setManual(false);
  setBadge('ros-status', 'ROS 已断开', 'error');
  releaseControls();
  if (state.workflow) updateWorkflowUi();
  setTimeout(connectRos, 2000);
});

function fresh(received) {
  return state.connected && received > 0 && Date.now() - received < 3000;
}

function updateSensorStatus() {
  const idle = state.workflow?.enabled && ['idle', 'error'].includes(state.workflow.status);
  const hardware = state.workflow?.environment?.kind === 'hardware';
  const hasClock = hardware ? state.workflow.environment.sensors_fresh : fresh(state.lastClockReceived);
  if (state.connected) {
    setBadge('ros-status', hasClock ? 'ROS 数据正常' : hardware ? '等待硬件数据' : idle ? 'ROS 已连接' : '等待 ROS 时钟',
      hasClock || idle ? 'ok' : 'warn');
  }
  if (idle && state.workflow.environment?.status !== 'running') {
    setBadge('scan-status', '点云待启动', 'muted');
    setBadge('ndt-status', '定位待启动', 'muted');
    setBadge('motor-status', '底盘待启动', 'muted');
    return;
  }
  if (fresh(state.lastCloudReceived)) {
    setBadge('scan-status', '点云 ' + state.cloud.length / 2 + ' 点', 'ok');
  } else if (fresh(state.lastPreviewReceived)) {
    setBadge('scan-status', '实时点云在线', 'ok');
  } else {
    setBadge('scan-status', state.lastPreviewReceived ? '点云断流' : '点云等待数据', 'warn');
  }
  if (!fresh(state.lastPoseReceived)) {
    setBadge('ndt-status', state.ndtHealth === 'lost' ? '定位丢失' :
      state.lastPoseReceived ? '定位数据过期' : '等待初始定位', state.ndtHealth === 'lost' ? 'error' : 'warn');
  } else if (state.ndtHealth) {
    const labels = { healthy: '定位正常', degraded: '定位降级', lost: '定位丢失',
      waiting: '等待初始定位', initializing: '初始定位中', relocalizing: '重定位中' };
    setBadge('ndt-status', labels[state.ndtHealth] || state.ndtHealth,
      state.ndtHealth === 'healthy' ? 'ok' : (state.ndtHealth === 'lost' ? 'error' : 'warn'));
  }
  const motor = { DRIVE: '底盘驱动', COAST: '底盘松开', BRAKE: '底盘抱闸',
    DISCONNECTED: '底盘未连接', ESTOP_OPEN: '硬件急停', ESTOP_LATCHED: '硬件急停锁存' };
  const label = motor[state.motorState];
  const motorLevel = state.motorState.startsWith('ESTOP') ? 'error' :
    ['BRAKE', 'DISCONNECTED'].includes(state.motorState) ? 'warn' : 'ok';
  setBadge('motor-status', label || '底盘等待数据', label ? motorLevel : 'muted');
}

let subscribed = false;
function subscribeState() {
  if (subscribed) return;
  subscribed = true;
  for (const command of [initialPosePub, goalPub, waypointsPub]) command.advertise();
  topic('/clock', 'rosgraph_msgs/Clock', { throttle_rate: 100, queue_length: 1 }).subscribe(msg => {
    state.rosTime = msg.clock;
    state.lastClockReceived = Date.now();
  });
  topic('/ndt/pose_with_covariance', 'geometry_msgs/PoseWithCovarianceStamped').subscribe(() => {
    state.lastPoseReceived = Date.now();
  });
  topic('/web/vehicle_pose', 'geometry_msgs/PoseStamped', { queue_length: 1 }).subscribe(msg => {
    const p = msg.pose.position;
    state.lastVehicleReceived = Date.now();
    state.pose = { x: p.x, y: p.y };
    const q = msg.pose.orientation;
    state.yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));

    if (!state.fitted && !state.poseCentered) {
      state.centerX = p.x;
      state.centerY = p.y;
      state.scale = 26;
      state.poseCentered = true;
    }
  });
  topic('/odom', 'nav_msgs/Odometry', { throttle_rate: 50, queue_length: 1 }).subscribe(msg => {
    state.speed = msg.twist.twist.linear.x;
    state.lastOdomReceived = Date.now();
    $('speed-value').title = '局部里程计估计速度';
  });
  topic('/web/cloud', 'std_msgs/String', { queue_length: 1 }).subscribe(msg => {
    const data = JSON.parse(msg.data);
    const now = Date.now();
    if (data.source) state.scans[data.source] = { ...data, time: now };
    if (data.obstacle3d) state.obstacles = { points: data.obstacle3d, time: now };
    if (data.preview) {
      state.previewCloud = data.preview;
      state.lastPreviewReceived = Date.now();
    }
    if (data.map) {
      state.cloud = data.map;
      state.lastCloudReceived = Date.now();
    }
  });
  topic('/web/aligned_cloud', 'std_msgs/String', { throttle_rate: 150, queue_length: 1 }).subscribe(msg => {
    state.alignedCloud = JSON.parse(msg.data);
    state.lastAlignedReceived = Date.now();
  });
  topic('/ndt/initialization_progress', 'std_msgs/String').subscribe(msg => {
    const progress = JSON.parse(msg.data);
    const stamp = state.initialPreview?.stamp;
    if (!stamp || stamp.sec !== progress.stamp[0] || stamp.nanosec !== progress.stamp[1]) return;
    state.initialProgress = progress;
    const phase = { searching: '正在匹配', verifying: '连续验证中', failed: '匹配失败，可重新放置' };
    $('mode-hint').textContent = phase[progress.phase] + ' ' + progress.count + '/' + progress.total;
  });
  topic('/ndt/trajectory', 'nav_msgs/Path', { throttle_rate: 200 }).subscribe(msg => { state.path = msg.poses; });
  topic('/plan', 'nav_msgs/Path', { throttle_rate: 150 }).subscribe(msg => { state.globalPath = msg.poses; });
  topic('/local_plan', 'nav_msgs/Path', { throttle_rate: 100 }).subscribe(msg => { state.localPath = msg.poses; });
  topic('/ndt/health', 'std_msgs/String').subscribe(msg => {
    state.ndtHealth = msg.data;
    const healthy = msg.data === 'healthy';
    if (healthy && state.initialProgress?.phase === 'verifying') {
      state.initialPreview = state.initialProgress = null;
      if (state.mode === 'view') $('mode-hint').textContent = '定位就绪';
    }
    updateSensorStatus();
  });
  topic('/ndt/keyframes', 'std_msgs/Int32').subscribe(msg => {
    state.keyframes = msg.data;
    if (!state.calibration) $('calib-kf').textContent = `关键帧 ${msg.data}`;
  });
  topic('/vehicle/motor_state', 'std_msgs/String').subscribe(msg => {
    const changed = state.motorState !== msg.data;
    state.motorState = msg.data;
    updateSensorStatus();
    if (msg.data !== 'COAST' && state.activeControl === 'push') releaseControls();
    if (changed && state.workflow?.enabled && state.workflow.module === 'calibration') updateWorkflowUi();
  });
  topic('/vehicle/stop_latched', 'std_msgs/Bool').subscribe(msg => {
    state.stopLatched = msg.data;
    $('release-stop').hidden = !msg.data;
    $('emergency-label').textContent = msg.data ? '已急停' : '急停';
    if (msg.data) {
      setManual(false);
      releaseControls();
    }
    if (state.workflow) updateWorkflowUi();
  });
  topic('/vehicle/calibration_state', 'std_msgs/String').subscribe(msg => {
    try {
      state.calibration = JSON.parse(msg.data);
      state.lastCalibStampMs = Date.now();
      if (state.workflow?.enabled && state.workflow.module === 'calibration') updateWorkflowUi();
      updateCalibrationUi();
    } catch (_err) {}
  });
  topic('/imu/data', 'sensor_msgs/Imu', { throttle_rate: 50 }).subscribe(msg => {
    $('yaw-value').textContent = `角速率 ${msg.angular_velocity.z.toFixed(2)} rad/s`;
  });
  topic('/ndt/transform_probability', 'std_msgs/Float32', { throttle_rate: 100 }).subscribe(msg => {
    $('ndt-quality').textContent = `配准 TP ${msg.data.toFixed(2)}`;
  });
  topic('/duty/left', 'std_msgs/Float64', { throttle_rate: 50 }).subscribe(msg => { $('left-duty').textContent = `左轮 ${msg.data.toFixed(2)}`; });
  topic('/duty/right', 'std_msgs/Float64', { throttle_rate: 50 }).subscribe(msg => { $('right-duty').textContent = `右轮 ${msg.data.toFixed(2)}`; });
  topic('/collision_monitor_state', 'nav2_msgs/CollisionMonitorState').subscribe(msg => {
    state.collisionStop = msg.action_type === 1;
    if (state.navigationFollowing) renderNavigationStatus();
  });
  topic('/web/navigation_active', 'std_msgs/Bool').subscribe(msg => {
    const changed = !fresh(state.navActivityReceived) || state.navActive !== msg.data;
    state.navActivityReceived = Date.now();
    state.navActive = msg.data;
    const expired = state.navCommandPending && Date.now() - state.navCommandPending > 3000;
    if (msg.data || expired) state.navCommandPending = 0;
    if (!msg.data && (changed || expired)) state.navCancelRequested = false;
    if ((changed || expired) && state.workflow?.enabled) updateWorkflowUi();
  });
  topic('/web/navigation_status', 'std_msgs/String').subscribe(msg => {
    state.navigationStatus = msg.data;
    if (state.navCommandPending && /^(正在提交导航目标|导航中)/.test(msg.data)) {
      state.navActive = true;
    }
    state.navCommandPending = 0;
    if (/^(已到达目标|导航已取消|导航失败|定位中断，已停车)/.test(msg.data)) {
      state.navCancelRequested = false;
    }
    renderNavigationStatus();
    const following = msg.data.startsWith('导航中');
    if (following && !state.navigationFollowing) {
      const viewport = canvas.getBoundingClientRect();
      state.followScale ??= Math.max(12, Math.min(48, Math.min(viewport.width, viewport.height) / 16));
      state.followZoom = true;
    } else if (!following && state.navigationFollowing) {
      state.followZoom = false;
      state.globalPath = [];
      state.localPath = [];
    }
    state.navigationFollowing = following;
    if (state.workflow?.enabled) updateWorkflowUi();
  });
}

function renderNavigationStatus() {
  const status = state.navigationStatus;
  $('navigation-status').textContent =
    state.collisionStop && status.startsWith('导航中') ? '等待障碍解除' : status;
}

function sendNavigationCommand(kind, points) {
  const header = { frame_id: 'map', stamp: stampNow() };
  state.navCommandPending = Date.now();
  state.navigationStatus = '正在提交导航目标';
  state.navCancelRequested = false;
  const poses = points.map(({ x, y, yaw }) => ({
    header, pose: { position: { x, y, z: 0 }, orientation: quaternion(yaw) },
  }));
  state.lastNavigationCommand = { kind, points: [...points] };
  if (kind === 'goal') goalPub.publish(poses[0]);
  else waypointsPub.publish({ header, poses });
  if (state.workflow?.enabled) updateWorkflowUi();
}

async function loadMapHttp() {
  if (state.mapLoading) return;
  state.mapLoading = true;
  const sessionKey = state.mapSession;
  let imageUrl;
  try {
    const headers = state.mapTag ? { 'If-None-Match': state.mapTag } : {};
    const response = await fetch('/map_frame.png', { cache: 'no-store', headers });
    if (response.status === 204 || !response.ok) return;
    const info = JSON.parse(response.headers.get('X-Map-Info'));
    const image = new Image();
    imageUrl = URL.createObjectURL(await response.blob());
    image.src = imageUrl;
    await image.decode();
    if (state.mapSession !== sessionKey) return;
    state.mapTag = response.headers.get('ETag');
    state.map = { info };
    state.mapImage = colorizeGrid(image, false);
    if (!state.fitted) fitMap();
    draw();
  } catch (error) {
    console.debug('地图读取失败', error);
  } finally {
    if (imageUrl) URL.revokeObjectURL(imageUrl);
    state.mapLoading = false;
  }
}

function colorizeGrid(image, costmap) {
  const output = document.createElement('canvas');
  output.width = image.width;
  output.height = image.height;
  const layer = output.getContext('2d', { willReadFrequently: true });
  layer.drawImage(image, 0, 0);
  const pixels = layer.getImageData(0, 0, output.width, output.height);
  const free = [38, 53, 71, 235];
  const occupied = [145, 161, 181, 255];
  for (let index = 0; index < pixels.data.length; index += 4) {
    const value = pixels.data[index];
    if (costmap) {
      pixels.data.set(value >= 98 ? [240, 100, 132, 180] :
        [123, 107, 221, Math.round(value * 1.35)], index);
    } else if (value === 13) pixels.data[index + 3] = 0;
    else pixels.data.set(value === 40 ? free : occupied, index);
  }
  layer.putImageData(pixels, 0, 0);
  return output;
}

async function loadCostmaps() {
  if (state.costmapLoading || !state.map) return;
  state.costmapLoading = true;
  const session = state.mapSession;
  try {
    await Promise.all(['local', 'global'].map(async kind => {
      if (!$('layer-' + kind).checked) return;
      const response = await fetch('/map_layer/' + kind + '.png', { signal: AbortSignal.timeout(2500) });
      if (response.status !== 200) {
        delete state.costmaps[kind];
        return;
      }
      const bitmap = await createImageBitmap(await response.blob());
      try {
        if (state.mapSession !== session) return;
        state.costmaps[kind] = { raster: colorizeGrid(bitmap, true), info: JSON.parse(response.headers.get('X-Map-Info')) };
      } finally {
        bitmap.close();
      }
    }));
  } catch (error) {
    console.debug('代价地图读取失败', error);
  } finally {
    state.costmapLoading = false;
  }
}

function syncMapChrome() {
  const workflow = state.workflow;
  const stage = workflow?.module;
  const map = Boolean(state.mapImage);
  const live = Boolean(fresh(state.lastCloudReceived) || fresh(state.lastVehicleReceived));
  const base = Boolean(fresh(state.lastPreviewReceived) || Object.values(state.scans).some(scan => fresh(scan.time)));
  const availability = map || live ? 'live' : base ? 'base' : 'waiting';
  if (availability !== state.mapAvailability || stage !== state.mapStage) {
    state.mapAvailability = availability;
    state.mapStage = stage;
    const ready = availability !== 'waiting';
    const title = stage === 'navigation' && map ? '导航地图' : stage === 'mapping' && ready ? '建图视图' :
      stage === 'calibration' && ready ? '标定局部图' : base ? '实时观测' : '地图';
    const selected = workflow?.artifacts?.maps.find(row => row.path === workflow.selected_artifact);
    $('map-title').textContent = stage === 'navigation' && map && selected?.label !== selected?.path?.split('/').at(-2)
      ? selected.label : title;
    $('map-source').textContent = availability === 'base' ? '车体坐标' : '地图坐标';
    $('map-source').hidden = !ready;
    $('map-empty').hidden = ready;
    $('map-empty-message').textContent = workflow?.status === 'starting' ? '正在载入任务数据' :
      workflow?.status === 'error' ? '会话已中断' : '等待会话数据';
    $('map-tools').hidden = !ready;
    $('map-layers').hidden = !ready;
    $('map-zoom').hidden = !ready;
    $('map-legend').hidden = !ready;
    $('map-caption').hidden = ready;
    $('map-scale').hidden = !ready;
  }
  const resolution = state.map?.info.resolution;
  const resolutionLabel = resolution ? `${Number(resolution.toFixed(3))} m/格` : '';
  const widthMeters = 100 / state.scale;
  const step = 10 ** Math.floor(Math.log10(widthMeters));
  const meters = Math.max(step, Math.floor(widthMeters / (2 * step)) * 2 * step);
  if ($('map-resolution').textContent !== resolutionLabel) $('map-resolution').textContent = resolutionLabel;
  $('scale-distance').textContent = `${Number(meters.toPrecision(2))} m`;
  $('scale-rule').style.width = `${meters * state.scale}px`;
}

function drawGrid(width, height) {
  const step = state.scale * Math.max(1, Math.ceil(22 / state.scale));
  const origin = worldToScreen(0, 0);
  ctx.lineWidth = 1;
  ctx.strokeStyle = '#91a8c222';
  ctx.beginPath();
  for (let x = ((origin.x % step) + step) % step; x < width; x += step) {
    ctx.moveTo(Math.round(x) + 0.5, 0);
    ctx.lineTo(Math.round(x) + 0.5, height);
  }
  for (let y = ((origin.y % step) + step) % step; y < height; y += step) {
    ctx.moveTo(0, Math.round(y) + 0.5);
    ctx.lineTo(width, Math.round(y) + 0.5);
  }
  ctx.stroke();
}

function resizeCanvas() {
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.max(1, Math.round(rect.width * dpr));
  canvas.height = Math.max(1, Math.round(rect.height * dpr));
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  draw();
}

function worldToScreen(x, y) {
  const rect = canvas.getBoundingClientRect();
  return {
    x: rect.width / 2 + (x - state.centerX) * state.scale,
    y: rect.height / 2 - (y - state.centerY) * state.scale
  };
}

function screenToWorld(x, y) {
  const rect = canvas.getBoundingClientRect();
  return {
    x: state.centerX + (x - rect.width / 2) / state.scale,
    y: state.centerY - (y - rect.height / 2) / state.scale
  };
}

function fitMap() {
  if (!state.map) {
    if (state.pose) {
      state.centerX = state.pose.x;
      state.centerY = state.pose.y;
      state.scale = 26;
      draw();
    }
    return;
  }
  const info = state.map.info;
  const rect = canvas.getBoundingClientRect();
  const metersX = Math.max(4, info.width * info.resolution);
  const metersY = Math.max(4, info.height * info.resolution);
  state.scale = Math.min(80, Math.min(rect.width / metersX, rect.height / metersY) * 0.92);
  state.centerX = info.origin.position.x + (info.width * info.resolution) / 2;
  state.centerY = info.origin.position.y + (info.height * info.resolution) / 2;
  state.fitted = true;
  updateWaypointButtons();
  draw();
}

function drawPath(poses, color, width = 2) {
  if (!poses || poses.length < 2) return;
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.beginPath();
  poses.forEach((pose, index) => {
    const p = pose.pose.position;
    const s = worldToScreen(p.x, p.y);
    if (index === 0) ctx.moveTo(s.x, s.y);
    else ctx.lineTo(s.x, s.y);
  });
  ctx.stroke();
}

function drawArrow(x, y, yaw, color, size = 12) {
  const p = worldToScreen(x, y);
  ctx.save();
  ctx.translate(p.x, p.y);
  ctx.rotate(-yaw);
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.moveTo(size, 0);
  ctx.lineTo(-size * 0.7, size * 0.55);
  ctx.lineTo(-size * 0.4, 0);
  ctx.lineTo(-size * 0.7, -size * 0.55);
  ctx.closePath();
  ctx.fill();
  ctx.restore();
}

function drawCloud(points, color, pose = null, size = 2, outline = false) {
  ctx.fillStyle = ctx.strokeStyle = color;
  ctx.lineWidth = 1;
  const cos = pose ? Math.cos(pose.yaw) : 1;
  const sin = pose ? Math.sin(pose.yaw) : 0;
  for (let i = 0; i < points.length; i += 2) {
    const x = points[i], y = points[i + 1];
    const p = pose ? worldToScreen(pose.x + x * cos - y * sin, pose.y + x * sin + y * cos)
      : worldToScreen(x, y);
    if (outline) ctx.strokeRect(p.x - size/2, p.y - size/2, size, size);
    else ctx.fillRect(p.x - size/2, p.y - size/2, size, size);
  }
}

function drawRaster(raster, info) {
  const { position, orientation } = info.origin;
  const q = orientation;
  const yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2));
  const origin = worldToScreen(position.x, position.y);
  const height = info.height * info.resolution * state.scale;
  ctx.save();
  ctx.translate(origin.x, origin.y);
  ctx.rotate(-yaw);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(raster, 0, -height, info.width * info.resolution * state.scale, height);
  ctx.restore();
}

function drawVehicle(pose, yaw) {
  const screen = worldToScreen(pose.x, pose.y);
  const scale = Math.max(15, state.scale);
  ctx.save();
  ctx.translate(screen.x, screen.y);
  ctx.rotate(-yaw);
  ctx.strokeStyle = '#e7f2ff';
  ctx.fillStyle = '#13283c';
  ctx.lineWidth = 2;
  ctx.fillRect(-.13 * scale, -.20 * scale, .54 * scale, .40 * scale);
  ctx.strokeRect(-.13 * scale, -.20 * scale, .54 * scale, .40 * scale);
  ctx.restore();
  drawArrow(pose.x, pose.y, yaw, '#e7f2ff', 8);
}

function updateCamera(seconds) {
  if (!state.navigationFollowing || !state.pose || !fresh(state.lastVehicleReceived) || drag) return;
  const gain = 1 - Math.exp(-seconds * 2.8);
  state.centerX += (state.pose.x - state.centerX) * gain;
  state.centerY += (state.pose.y - state.centerY) * gain;
  if (state.followZoom) state.scale += (state.followScale - state.scale) * gain;
}

function draggedPose(end) {
  const start = screenToWorld(drag.start.x, drag.start.y);
  const finish = screenToWorld(end.x, end.y);
  const yaw = drag.moved ? Math.atan2(finish.y - start.y, finish.x - start.x) : state.yaw;
  const point = state.mode === 'initial' ? state.gnssPoint : null;
  return {
    x: point ? point.x - point.antenna_x * Math.cos(yaw) + point.antenna_y * Math.sin(yaw) : start.x,
    y: point ? point.y - point.antenna_x * Math.sin(yaw) - point.antenna_y * Math.cos(yaw) : start.y,
    cloud: drag.cloud, yaw,
  };
}

function draw() {
  const rect = canvas.getBoundingClientRect();
  ctx.clearRect(0, 0, rect.width, rect.height);
  updateSensorStatus();
  syncMapChrome();
  const speed = fresh(state.lastOdomReceived) ? state.speed.toFixed(2) : '—';
  if ($('speed-value').textContent !== speed) $('speed-value').textContent = speed;
  drawGrid(rect.width, rect.height);
  const mapFrame = state.mapAvailability === 'live';
  if (state.mapImage && $('layer-map').checked) drawRaster(state.mapImage, state.map.info);
  for (const kind of ['global', 'local']) {
    const layer = state.costmaps[kind];
    if (layer && $('layer-' + kind).checked) drawRaster(layer.raster, layer.info);
  }
  drawPath(state.path, '#ad9ac5', 1.3);
  drawPath(state.globalPath, '#89b7ff', 3.1);
  drawPath(state.localPath, '#79dfb6', 2.4);
  const mapCloud = mapFrame ? state.cloud : state.previewCloud;
  if (!state.initialPreview && !state.gnssPoint && $('layer-3d').checked &&
      mapCloud && fresh(mapFrame ? state.lastCloudReceived : state.lastPreviewReceived)) {
    drawCloud(mapCloud, '#59e0ed', null, 1.6);
  }
  for (const scan of Object.values(state.scans)) {
    if (!fresh(scan.time)) continue;
    const points = mapFrame ? scan.scan2d : scan.base;
    if ($('layer-2d').checked && points) drawCloud(points, '#ffc06f', null, 2.25);
    if ($('layer-obstacle').checked && mapFrame && scan.obstacle2d)
      drawCloud(scan.obstacle2d, '#ffcf98', null, 4, true);
  }
  if ($('layer-obstacle').checked && state.obstacles && fresh(state.obstacles.time)) {
    drawCloud(state.obstacles.points, '#f39eb8', null, 4, true);
  }
  if ($('show-ndt').checked && state.alignedCloud && fresh(state.lastAlignedReceived))
    drawCloud(state.alignedCloud, '#f3a9dc');
  if (state.gnssPoint) {
    const point = worldToScreen(state.gnssPoint.x, state.gnssPoint.y);
    ctx.strokeStyle = '#c7a7ff';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(point.x, point.y, 11, 0, Math.PI * 2);
    ctx.stroke();
  }
  const pending = state.mode === 'initial' && drag ? draggedPose(drag.last) : state.initialPreview;
  if (pending) {
    drawArrow(pending.x, pending.y, pending.yaw, '#b65a11', 15);
    if (pending.cloud) drawCloud(pending.cloud, '#9c541b', pending);
  }
  const progress = state.initialProgress;
  if (progress) {
    progress.candidates.forEach(([x, y, yaw]) => drawArrow(x, y, yaw, '#6b708d', 4));
    if (progress.best) {
      const [x, y, yaw] = progress.best;
      drawArrow(x, y, yaw, '#08746a', 13);
      if (state.initialPreview?.cloud) drawCloud(state.initialPreview.cloud, '#08746a', { x, y, yaw });
    }
  }
  state.waypoints.forEach((waypoint, index) => {
    drawArrow(waypoint.x, waypoint.y, waypoint.yaw, '#244ec2', 9);
    const p = worldToScreen(waypoint.x, waypoint.y);
    ctx.fillStyle = '#172d43';
    ctx.font = '11px sans-serif';
    ctx.fillText(String(index + 1), p.x + 8, p.y - 8);
  });
  if (state.goal) drawArrow(state.goal.x, state.goal.y, state.goal.yaw, '#a62f35', 14);
  if (!state.initialPreview && state.pose && fresh(state.lastVehicleReceived)) {
    drawVehicle(state.pose, state.yaw);
  } else if (state.mapAvailability === 'base') {
    drawVehicle({ x: 0, y: 0 }, 0);
  }
}

function setMode(mode) {
  if (!canUseMapMode(mode)) return;
  state.mode = mode;
  if (mode !== 'initial') state.gnssPoint = null;
  $('map-wrap').dataset.mode = mode;
  updateWaypointButtons();
  ['view', 'initial', 'goal', 'waypoints'].forEach(name => {
    const button = $(`mode-${name}`);
    button.classList.toggle('active', name === mode);
    button.setAttribute('aria-pressed', String(name === mode));
  });
  const hints = {
    view: '拖动平移，滚轮缩放。',
    initial: '点击设置位置，拖动决定朝向。',
    goal: '点击设置目标，拖动决定朝向。',
    waypoints: '连续点击添加路径点，拖动决定各点朝向。'
  };
  $('mode-hint').textContent = hints[mode];
}

function publishPose(x, y, yaw) {
  if (!canUseMapMode(state.mode)) return;
  const point = { x, y, yaw };
  if (state.mode === 'initial') {
    const now = stampNow();
    const previous = state.initialPreview?.stamp;
    const current = now.sec * 1e9 + now.nanosec;
    const unique = previous ? Math.max(current, previous.sec * 1e9 + previous.nanosec + 1) : current;
    const stamp = { sec: Math.floor(unique / 1e9), nanosec: unique % 1e9 };
    if (state.gnssPoint && !drag?.moved) {
      toast('拖动箭头确定车头方向');
      return;
    }
    state.initialPreview = { ...point, stamp, cloud: drag?.cloud };
    state.initialProgress = null;
    initialPosePub.publish({
      header: { frame_id: 'map', stamp },
      pose: {
        pose: { position: { x, y, z: 0 }, orientation: quaternion(yaw) },
        covariance: [0.25, 0, 0, 0, 0, 0, 0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.1]
      }
    });
    toast('初始位姿已发送，等待 NDT 对齐');
    setMode('view');
    $('mode-hint').textContent = '等待 NDT 匹配，可重新放置';
  } else if (state.mode === 'goal') {
    state.goal = point;
    sendNavigationCommand('goal', [point]);
    $('navigation-status').textContent = '目标已发送';
    toast('导航目标已发送');
    setMode('view');
  } else if (state.mode === 'waypoints') {
    state.waypoints.push(point);
    updateWaypointButtons();
  }
}

function updateWaypointButtons() {
  const count = state.waypoints.length;
  $('waypoint-count').textContent = `路径点 ${count}`;
  const editing = state.mode === 'waypoints' && canUseMapMode('waypoints');
  $('undo-waypoint').disabled = $('clear-waypoints').disabled = $('send-waypoints').disabled = !count || !editing;
  const show = state.mode === 'waypoints' || count > 0;
  $('waypoint-actions').hidden = $('waypoint-count').hidden = !show ||
    (state.workflow?.enabled && state.workflowView !== 'navigation');
}

canvas.addEventListener('pointerdown', event => {
  if (state.mapAvailability === 'waiting' || !event.isPrimary || event.button !== 0) return;
  canvas.setPointerCapture(event.pointerId);
  const rect = canvas.getBoundingClientRect();
  const point = { x: event.clientX - rect.left, y: event.clientY - rect.top };
  drag = { start: point, last: point, moved: false,
    cloud: fresh(state.lastPreviewReceived) ? state.previewCloud : null };
});
canvas.addEventListener('pointermove', event => {
  if (!drag || !event.isPrimary) return;
  const rect = canvas.getBoundingClientRect();
  const point = { x: event.clientX - rect.left, y: event.clientY - rect.top };
  const dx = point.x - drag.last.x;
  const dy = point.y - drag.last.y;
  if (Math.hypot(point.x - drag.start.x, point.y - drag.start.y) > 3) drag.moved = true;
  if (state.mode === 'view') {
    state.centerX -= dx / state.scale;
    state.centerY += dy / state.scale;
    draw();
  }
  drag.last = point;
});
canvas.addEventListener('pointerup', event => {
  if (!drag || !event.isPrimary) return;
  const rect = canvas.getBoundingClientRect();
  const point = { x: event.clientX - rect.left, y: event.clientY - rect.top };
  if (state.mode !== 'view') {
    const pose = draggedPose(point);
    publishPose(pose.x, pose.y, pose.yaw);
  }
  drag = null;
});
canvas.addEventListener('pointercancel', () => { drag = null; });
function zoomMap(factor) {
  state.scale = Math.max(0.3, Math.min(250, state.scale * factor));
  if (state.navigationFollowing) state.followScale = state.scale;
  draw();
}

canvas.addEventListener('wheel', event => {
  if (state.mapAvailability === 'waiting') return;
  event.preventDefault();
  zoomMap(event.deltaY < 0 ? 1.15 : 1 / 1.15);
}, { passive: false });

const directionButtons = [...document.querySelectorAll('.drive-key')];
const keyCommands = {
  ArrowUp: '1,0', KeyW: '1,0', ArrowDown: '-1,0', KeyS: '-1,0',
  ArrowLeft: '0,1', KeyA: '0,1', ArrowRight: '0,-1', KeyD: '0,-1'
};
const motion = (v, w) => ({ linear: { x: v, y: 0, z: 0 }, angular: { x: 0, y: 0, z: w } });

function controlMode() {
  if (!state.workflow || !state.connected || state.stopLatched) return null;
  const workflow = state.workflow;
  if (workflow?.enabled && (!workflowActive(workflow.module) || workflow.module !== state.workflowView)) return null;
  if ((!workflow?.enabled || workflow.module === 'calibration') && state.motorState === 'COAST'
      && (!state.calibration || (state.calibration.state === 'warmup' && !state.calibration.sim_push_phase))) return 'push';
  if (workflow.module === 'manual' && state.driveUnlocked) return 'drive';
  if ((!workflow.enabled || ['mapping', 'navigation'].includes(workflow.module)) && state.driveUnlocked &&
      (!workflow.enabled || (!navigationInProgress() &&
        (workflow.session_open === undefined || fresh(state.navActivityReceived))))) return 'drive';
  return null;
}

function updateControls() {
  const mode = controlMode();
  if (state.activeControl && (!state.inputs.size || state.activeControl !== mode)) {
    const pub = state.activeControl === 'push' ? pushPub : pwmPub;
    if (state.connected) pub.publish(motion(0, 0));
    state.activeControl = null;
    state.inputs.clear();
  }
  const directions = new Set(state.inputs.values());
  directionButtons.forEach(button => {
    button.classList.toggle('pressed', directions.has(button.dataset.direction));
  });
  if (!directions.size || !mode) return;
  let forward = 0, turn = 0;
  directions.forEach(direction => {
    const [v, w] = direction.split(',').map(Number);
    forward += v;
    turn += w;
  });
  if (mode === 'push') {
    pushPub.publish(motion(forward * (state.calibration?.sim_push_speed ?? 0.9), turn * 0.35));
    return;
  }
  const v = forward * state.driveDuty;
  const w = turn * state.steerDuty;
  const scale = Math.max(1, Math.abs(v) + Math.abs(w));
  pwmPub.publish(motion(v / scale, w / scale));
}

function releaseControls() {
  state.inputs.clear();
  updateControls();
}

function setManual(enabled) {
  const changed = state.driveUnlocked !== enabled;
  state.driveUnlocked = enabled;
  $('control-unlock').checked = enabled;
  if (changed && state.connected && state.workflow?.enabled) manualPub.publish({ data: enabled });
  if (!enabled) releaseControls();
}

function beginInput(id, command) {
  const mode = controlMode();
  if (!mode) return;
  if (state.activeControl && state.activeControl !== mode) releaseControls();
  state.activeControl = mode;
  state.inputs.set(id, command);
  updateControls();
}

function endInput(id) {
  if (state.inputs.delete(id)) updateControls();
}

directionButtons.forEach(button => {
  button.dataset.direction = button.dataset.fwd + ',' + button.dataset.yaw;
  button.addEventListener('pointerdown', event => {
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    beginInput(event.pointerId, button.dataset.direction);
  });
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(type => {
    button.addEventListener(type, event => endInput(event.pointerId));
  });
});

window.addEventListener('keydown', event => {
  if (!controlMode() || !keyCommands[event.code] || event.target.closest('input:not([type=checkbox]), select, textarea')) return;
  event.preventDefault();
  if (!event.repeat) beginInput(event.code, keyCommands[event.code]);
});
window.addEventListener('keyup', event => endInput(event.code));
window.addEventListener('blur', releaseControls);
setInterval(updateControls, 50);

$('calib-sim-push').addEventListener('click', () => {
  if ($('calib-sim-push').disabled) return;
  releaseControls();
  callService(calibSimPushService, {}).catch(() => {});
});
$('calib-start').addEventListener('click', () => {
  if ($('calib-start').disabled) return;
  releaseControls();
  callService(calibStartService, {}).catch(() => {});
});
$('control-unlock').addEventListener('change', event => {
  setManual(event.target.checked);
  if (state.workflow?.enabled) updateWorkflowUi();
});
$('drive-duty').addEventListener('input', event => {
  state.driveDuty = Number(event.target.value);
  $('drive-value').textContent = Math.round(state.driveDuty * 100) + '%';
});
$('steer-duty').addEventListener('input', event => {
  state.steerDuty = Number(event.target.value);
  $('steer-value').textContent = Math.round(state.steerDuty * 100) + '%';
});
$('emergency-stop').addEventListener('click', () => {
  setManual(false);
  releaseControls();
  callService(stopService, { data: true }, '急停已锁存').catch(() => {});
});
$('release-stop').addEventListener('click', () => {
  callService(stopService, { data: false }, '急停已解除，重新解锁后方可驾驶').catch(() => {});
});
$('coast-enable').addEventListener('click', () => {
  callService(coastService, { data: true }, '电机已悬空，可手推载具').catch(() => {});
});
$('coast-disable').addEventListener('click', () => {
  releaseControls();
  callService(coastService, { data: false }, '电机已恢复抱闸').catch(() => {});
});

$('mode-view').addEventListener('click', () => setMode('view'));
$('mode-initial').addEventListener('click', () => setMode('initial'));
$('mode-goal').addEventListener('click', () => setMode('goal'));
$('mode-waypoints').addEventListener('click', () => setMode('waypoints'));
$('fit-map').addEventListener('click', fitMap);
$('zoom-in').addEventListener('click', () => zoomMap(1.25));
$('zoom-out').addEventListener('click', () => zoomMap(1 / 1.25));
$('undo-waypoint').addEventListener('click', () => {
  state.waypoints.pop();
  updateWaypointButtons();
});
$('clear-waypoints').addEventListener('click', () => {
  state.waypoints = [];
  updateWaypointButtons();
});
$('send-waypoints').addEventListener('click', () => {
  if ($('send-waypoints').disabled || !state.connected || state.driveUnlocked || state.stopLatched) return;
  sendNavigationCommand('waypoints', state.waypoints);
  $('navigation-status').textContent = `已提交 ${state.waypoints.length} 个路径点`;
});
$('resume-goal').addEventListener('click', () => {
  const command = state.lastNavigationCommand;
  if (command && !$('resume-goal').disabled && state.connected) {
    sendNavigationCommand(command.kind, command.points);
    $('resume-goal').disabled = true;
  }
});
$('cancel-navigation').addEventListener('click', () => {
  if (state.workflow?.enabled) {
    if ($('cancel-navigation').disabled) return;
    state.navCancelRequested = true;
    state.navigationStatus = '正在取消导航';
    renderNavigationStatus();
    cancelNavPub.publish({});
    updateWorkflowUi();
    return;
  }
  const request = { goal_info: { goal_id: { uuid: new Array(16).fill(0), stamp: { sec: 0, nanosec: 0 } } } };
  callService(cancelPoseService, request).catch(() => {});
  callService(cancelPathService, request).catch(() => {});
  releaseControls();
});
new ResizeObserver(resizeCanvas).observe($('map-wrap'));
let lastRenderTime = 0;
function renderFrame(now) {
  if (now - lastRenderTime >= 33) {
    draw();
    lastRenderTime = now;
  }
  requestAnimationFrame(renderFrame);
}
resizeCanvas();
loadMapHttp();
setInterval(() => {
  loadMapHttp();
  updateCalibrationUi();
}, 1500);
requestAnimationFrame(renderFrame);
setInterval(loadCostmaps, 600);
connectRos();
