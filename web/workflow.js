'use strict';

const stages = {
  manual: { title: '运控', description: '解除急停并解锁后，按住方向键控制底盘。' },
  navigation: { title: '定位与导航', description: '确认定位后，在地图上设置目标。' },
  mapping: { title: '点云建图', description: '覆盖需要通行的区域，再停车保存地图。' },
  calibration: { title: '油门标定', description: '先建局部图，再依次测量直行与旋转。' },
};
const setupUrl = '/setup.html' + location.search;
let workflowSelection = 'navigation';
let workflowSessionKey = '';
let workflowRequestPending = false;
let navigationSettingSession = null;
let resultKey = null;

function sessionIsOpen(workflow) {
  return workflow.session_open ?? workflow.status === 'running';
}

function workflowBusy(workflow) {
  return Boolean((workflow.busy && workflow.action !== 'open_gazebo') ||
    (workflowRequestPending && workflowRequestPending.action !== 'open_gazebo'));
}

function workflowActive(module) {
  const workflow = state.workflow;
  const world = workflow?.environment;
  return workflow?.enabled && sessionIsOpen(workflow) && workflow.module === module &&
    workflow.status === 'running' && world?.status === 'running' && !workflowBusy(workflow) &&
    (module === 'manual' ? world.kind !== 'hardware' || world.base_connected :
      (world.ready ?? (world.kind !== 'hardware' || (world.base_connected && world.sensors_fresh))));
}

function navigationInProgress() {
  if (state.navCommandPending || state.navCancelRequested) return true;
  return state.workflow?.session_open === undefined ?
    /^(导航中|正在提交导航目标|正在取消导航|定位中断，正在停车|已有导航任务)/.test(state.navigationStatus) :
    state.navActive;
}

function canUseMapMode(mode) {
  if (mode === 'view') return true;
  if (!state.workflow) return false;
  if (!state.workflow.enabled) return state.connected &&
    (mode === 'initial' || (!state.driveUnlocked && !state.stopLatched));
  const module = state.workflow.module;
  const navStateKnown = state.workflow.session_open === undefined || fresh(state.navActivityReceived);
  if (!workflowActive(module) || !state.connected || !state.map || !navStateKnown ||
      state.driveUnlocked || navigationInProgress()) return false;
  if (mode === 'initial') return module === 'navigation';
  if (module !== 'navigation' && (module !== 'mapping' || mode !== 'goal')) return false;
  const ready = state.workflow.navigation_ready ?? state.workflow.ndt_health === 'healthy';
  return ready && !state.stopLatched;
}

function resetWorkflowDisplay() {
  state.map = state.mapImage = state.mapTag = null;
  state.mapSession = (state.mapSession || 0) + 1;
  state.fitted = state.poseCentered = false;
  state.pose = state.goal = null;
  state.path = [];
  state.globalPath = [];
  state.localPath = [];
  state.waypoints = [];
  state.cloud = state.previewCloud = state.alignedCloud = null;
  state.initialPreview = state.initialProgress = null;
  state.lastVehicleReceived = state.lastCloudReceived = state.lastPreviewReceived = state.lastAlignedReceived = 0;
  state.calibration = null;
  state.lastCalibStampMs = state.lastPoseReceived = state.lastOdomReceived = state.lastClockReceived = 0;
  state.scans = {};
  state.obstacles = null;
  state.costmaps = {};
  state.navigationFollowing = state.followZoom = false;
  state.navActive = state.navCancelRequested = false;
  state.navCommandPending = 0;
  state.navActivityReceived = 0;
  state.lastNavigationCommand = null;
  state.collisionStop = false;
  $('gnss-hint').hidden = true;
  state.ndtHealth = '';
  state.motorState = '--';
  state.keyframes = 0;

  state.navigationStatus = '等待操作';
  $('navigation-status').textContent = state.navigationStatus;
  setManual(false);
  releaseControls();
  drag = null;
  setMode('view');
}

function updateCalibrationResult(workflow) {
  const result = workflow.experiment_result;
  const calibrated = workflow.artifacts.calibrations.find(row => row.path === `${workflow.session}/drive.json`);
  $('workflow-result-card').hidden = workflowSelection !== 'calibration' || (!calibrated && !result);
  if ($('workflow-result-card').hidden) return;
  const key = JSON.stringify([workflow.session, result, calibrated]);
  if (resultKey === key) return;
  resultKey = key;
  const container = $('workflow-calibration-result');
  container.replaceChildren();
  const paragraph = document.createElement('p');
  paragraph.className = 'hint';
  const format = (value, digits = 2) => value == null ? '—' : Number(value).toFixed(digits);
  if (!result) {
    paragraph.textContent = `${calibrated.samples} 个样本。左轮 ${calibrated.wheel_curves.left?.length || 0} 点，右轮 ${calibrated.wheel_curves.right?.length || 0} 点。`;
    container.append(paragraph);
    return;
  }
  paragraph.textContent = `时间常数：直行 ${format(result.linear_time_constant_s, 3)} s，旋转 ${format(result.angular_time_constant_s, 3)} s`;
  const labels = { steady: '稳态', not_started: '未起转', no_steady_state: '未达稳态', interrupted: '中止' };
  const table = document.createElement('table');
  table.setAttribute('aria-label', '标定样本');
  const heading = table.createTHead().insertRow();
  for (const name of ['方向', '油门', '状态', '速度', '停稳']) {
    const cell = document.createElement('th');
    cell.scope = 'col';
    cell.textContent = name;
    heading.append(cell);
  }
  const body = table.createTBody();
  for (const sample of result.samples) {
    const linear = sample.kind === 'linear';
    const direction = linear ? (sample.duty > 0 ? '前进' : '后退') : (sample.duty > 0 ? '左转' : '右转');
    const speed = linear ? sample.speed_mps : sample.angular_speed_radps;
    const row = body.insertRow();
    for (const value of [direction, `${Number((Math.abs(sample.duty) * 100).toFixed(3))}%`,
      sample.status === 'not_started' && linear ? '未起步' : labels[sample.status],
      speed == null ? '—' : `${format(speed)} ${linear ? 'm/s' : 'rad/s'}`,
      sample.stop_time_s == null ? '—' : `${format(sample.stop_time_s)} s`]) {
      row.insertCell().textContent = value;
    }
  }
  container.append(paragraph, table);
}

function updateEnvironment(workflow) {
  const world = workflow.environment;
  if (!world) return;
  const busy = workflow.busy || Boolean(workflowRequestPending);
  const hardware = world.kind === 'hardware';
  $('environment-menu').hidden = false;
  $('environment-label').textContent = hardware ? '实车' : '仿真';
  $('workspace-label').textContent = hardware ? '实车工作台' : '仿真工作台';
  $('open-gazebo').hidden = hardware;
  $('open-gazebo').textContent = world.gui_open ? 'Gazebo 已打开' : '打开 Gazebo';
  $('open-gazebo').disabled = busy || world.gui_open || world.status !== 'running';
  $('hardware-monitor').hidden = !hardware;
  $('hardware-monitor').href = 'sensors.html' + location.search;
}

function showGnssCandidate() {
  const seed = state.workflow?.gnss_seed;
  const hint = $('gnss-hint');
  hint.hidden = false;
  if (seed?.status !== 'ready') {
    hint.textContent = seed?.message || '等待定位数据';
    return;
  }
  setMode('initial');
  state.gnssPoint = seed;
  state.centerX = seed.x;
  state.centerY = seed.y;
  $('mode-hint').textContent = '拖动确定 GNSS 位置上的车头方向。';
  hint.textContent = '已标出 GNSS 位置。拖动地图上的箭头确定车头方向。';
}

function updateWorkflowUi() {
  const workflow = state.workflow;
  if (workflow?.enabled === false) {
    document.body.dataset.workflow = 'standalone';
    $('workspace-label').textContent = '独立控制台';
    $('stage-title').textContent = '车辆控制';
    $('stage-description').hidden = true;
    $('live-speed').hidden = true;
    $('calibration-card').hidden = !state.calibration;
    $('drive-card').hidden = false;
    $('hand-push-actions').hidden = false;
    $('navigation-card').hidden = false;
    $('cancel-navigation').disabled = false;
    $('emergency-stop').disabled = !state.connected || state.stopLatched;
    $('release-stop').disabled = !state.connected;
    for (const name of ['initial', 'goal', 'waypoints']) $(`mode-${name}`).hidden = false;
    setBadge('workflow-status', '独立会话', 'muted');
    return;
  }
  if (!workflow) return;
  updateEnvironment(workflow);

  const view = workflowSelection;
  const stage = stages[view];
  state.workflowView = view;
  const active = workflow.module === view && workflow.status === 'running';
  const busy = workflowBusy(workflow);
  const closing = workflow.action === 'stop' || workflowRequestPending?.action === 'stop';
  const handPush = view === 'calibration';
  const manual = view === 'manual';
  const mapping = view === 'mapping';
  const navigation = view === 'navigation';
  const phase = { idle: '已停止', starting: '启动中', running: '运行中', error: '失败' };
  $('stage-title').textContent = stage.title;
  $('stage-description').textContent = stage.description;
  setBadge('workflow-status', closing ? '结束中' : busy ? '处理中' : phase[workflow.status],
    workflow.error ? 'error' : active ? 'ok' : 'muted');
  $('workflow-stop').hidden = !sessionIsOpen(workflow);
  $('workflow-stop').disabled = workflow.busy || Boolean(workflowRequestPending);
  $('workflow-stop').textContent = closing ? '正在结束会话…' : '结束会话';
  $('workflow-error').textContent = workflow.error || state.workflowError || '';
  $('workflow-error').hidden = !$('workflow-error').textContent;
  $('workflow-detail').textContent = workflow.session || '';
  const world = workflow.environment;

  const worldConnected = world?.status === 'running' &&
    (world.kind !== 'hardware' || world.base_connected);
  $('emergency-stop').disabled = !state.connected || !worldConnected || state.stopLatched;
  $('release-stop').disabled = !state.connected || !worldConnected || busy;
  const driveAllowed = !handPush && state.connected && workflowActive(view);
  const movingOnGoal = navigationInProgress();
  const calibration = fresh(state.lastCalibStampMs) ? state.calibration : workflow.calibration_state;
  const inWarmup = handPush && calibration?.state === 'warmup';
  const pushAllowed = inWarmup && state.connected && workflowActive('calibration') && !state.stopLatched;
  const simPush = inWarmup && world?.kind !== 'hardware';
  const pushingAutomatically = Boolean(calibration?.sim_push_phase);
  $('calibration-card').hidden = !handPush || !active;
  $('mapping-card').hidden = !mapping || !active;
  $('drive-card').hidden = !active || (handPush && !simPush) || (navigation && !state.driveUnlocked);
  $('navigation-card').hidden = handPush || manual || !active;
  $('drive-title').textContent = handPush ? '手推方向' : '手动驾驶';
  $('drive-hint').textContent = 'WASD 或方向键';
  $('control-unlock').closest('label').hidden = handPush;
  $('control-unlock').disabled = !driveAllowed || state.stopLatched;
  $('drive-settings').hidden = handPush;
  $('hand-push-actions').hidden = !handPush;
  if (!driveAllowed && state.driveUnlocked) setManual(false);
  document.querySelectorAll('.drive-key').forEach(button => {
    button.disabled = !controlMode();
  });
  $('coast-enable').disabled = !pushAllowed || pushingAutomatically || state.motorState === 'COAST';
  $('coast-disable').disabled = !pushAllowed || pushingAutomatically || state.motorState !== 'COAST';
  const mapMayBeSaved = mapping && driveAllowed && !state.driveUnlocked && !movingOnGoal;
  $('workflow-save-map').disabled = $('map-name').disabled = !mapMayBeSaved;
  $('calib-sim-push').hidden = world?.kind === 'hardware';
  $('workflow-map-result').hidden = !workflow.saved;
  $('workflow-map-result').textContent = workflow.saved ? '地图已保存，可以继续补图。' : '';
  $('workflow-handoff').hidden = !workflow.saved;
  $('workflow-handoff').disabled = !mapMayBeSaved || !workflow.pose_fresh;

  const navAllowed = navigation && driveAllowed;
  const initialAllowed = canUseMapMode('initial');
  const goalAllowed = canUseMapMode('goal');
  const ready = workflow.navigation_ready ?? workflow.ndt_health === 'healthy';
  $('mode-initial').hidden = $('mode-waypoints').hidden = !navigation;
  $('mode-goal').hidden = handPush || manual;
  $('mode-initial').disabled = !initialAllowed;
  $('localization-actions').hidden = !navigation || !active;
  $('manual-localize').disabled = !initialAllowed;
  $('gnss-localize').disabled = !initialAllowed || workflow.gnss_seed?.status !== 'ready';
  $('gnss-localize').title = workflow.gnss_seed?.message || '在当前地图上放置 GNSS 位置';
  $('mode-waypoints').disabled = !canUseMapMode('waypoints');
  $('take-control').hidden = !navigation || !active;
  $('take-control').disabled = !navAllowed || state.stopLatched;
  $('take-control').textContent = state.driveUnlocked ? '结束手动驾驶' : '手动接管';
  $('resume-goal').hidden = !navigation || !state.lastNavigationCommand ||
    !state.navigationStatus.startsWith('定位中断，已停车');
  $('resume-goal').disabled = !goalAllowed;
  $('mode-goal').disabled = !goalAllowed;
  if (state.mode !== 'view' && $(`mode-${state.mode}`).disabled) {
    drag = null;
    setMode('view');
  }
  if (!handPush && active) {
    if (state.driveUnlocked) {
      $('navigation-status').textContent = movingOnGoal ? '正在接管，等待导航停车' : '手动驾驶中';
    } else if (state.stopLatched) {
      $('navigation-status').textContent = '急停已锁存';
    } else if (['等待操作', '待命', '手动驾驶，导航控制已让出'].includes(state.navigationStatus)) {
      $('navigation-status').textContent = ready ? '可在地图上设置目标' :
        navigation ? '请在地图上放置初始位姿' : '等待地图、定位和 Nav2';
    } else {
      renderNavigationStatus();
    }
  }
  const canCancel = workflow.session_open === undefined ? movingOnGoal : state.navActive;
  $('cancel-navigation').disabled = !driveAllowed || !canCancel || state.navCancelRequested;
  const speed = $('nav-speed');
  $('live-speed').hidden = handPush || manual || !active;
  if (!handPush && active && workflow.session !== navigationSettingSession && workflow.settings?.nav_speed_mps) {
    speed.value = workflow.settings.nav_speed_mps;
    navigationSettingSession = workflow.session;
  }
  $('apply-nav-speed').hidden = handPush || manual || !active;
  speed.disabled = !driveAllowed;
  $('apply-nav-speed').disabled = !driveAllowed || workflow.ndt_health !== 'healthy';
  const appliedSpeed = !handPush && active ? workflow.settings?.nav_speed_mps : null;
  $('nav-speed-applied').hidden = !appliedSpeed;
  $('nav-speed-applied').textContent = appliedSpeed ? `当前 ${appliedSpeed.toFixed(2)} m/s` : '';
  speed.title = appliedSpeed ? '修改后点应用' : '启动时应用';

  updateWaypointButtons();
  if (workflow.calibration_state && workflow.module === 'calibration' && workflow.status === 'running') {
    if (!fresh(state.lastCalibStampMs)) {
      state.calibration = workflow.calibration_state;
      state.lastCalibStampMs = Date.now();
    }
    updateCalibrationUi();
  }
  updateCalibrationResult(workflow);
}

async function refreshWorkflow() {
  const pending = workflowRequestPending?.accepted ? workflowRequestPending : null;
  try {
    const response = await fetch('/workflow/status', { cache: 'no-store', signal: AbortSignal.timeout(4000) });
    if (!response.ok) throw new Error(`工作流状态 HTTP ${response.status}`);
    const workflow = await response.json();
    const previousSession = state.workflow?.session;
    state.workflow = workflow;
    state.workflowError = '';
    if (pending && pending === workflowRequestPending && !workflow.busy) workflowRequestPending = null;
    if (workflow.enabled) {
      if (!workflow.busy && !sessionIsOpen(workflow)) {
        location.replace(setupUrl);
        return;
      }
      if (stages[workflow.module]) workflowSelection = workflow.module;
      const key = `${workflow.environment?.id || ''}:${workflow.session || ''}:${workflow.status}`;
      if (key !== workflowSessionKey) {
        workflowSessionKey = key;
        if (workflow.session !== previousSession || ['starting', 'idle', 'error'].includes(workflow.status)) {
          resetWorkflowDisplay();
        }
      }
    }
    updateWorkflowUi();
  } catch (error) {
    state.workflowError = error.message;
    $('workflow-error').textContent = error.message;
    $('workflow-error').hidden = false;
    $('workflow-stop').disabled = true;
    if (state.workflow?.enabled) {
      state.workflow.busy = true;
      state.workflow.action = null;
      updateWorkflowUi();
    }
  } finally {
    setTimeout(refreshWorkflow, 1000);
  }
}

async function workflowAction(action, extra = {}) {
  if (workflowRequestPending) return;
  const payload = { action, ...extra };
  if (action === 'set_navigation_speed') {
    if (!$('nav-speed').reportValidity()) return;
    payload.settings = { nav_speed_mps: $('nav-speed').valueAsNumber };
  }
  const pending = { action, accepted: false };
  workflowRequestPending = pending;
  if (action === 'stop' || action === 'handoff_navigation' || action === 'save_map') {
    setManual(false);
    releaseControls();
  }
  updateWorkflowUi();
  try {
    const response = await fetch('/workflow/action', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload), signal: AbortSignal.timeout(5000)
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || '工作流操作失败');
    pending.accepted = true;
    if (action === 'open_gazebo') $('environment-menu').open = false;
  } catch (error) {
    workflowRequestPending = null;
    toast(error.message);
  }
  updateWorkflowUi();
}

window.addEventListener('pageshow', event => {
  if (event.persisted) location.reload();
});
window.addEventListener('pagehide', () => {
  setManual(false);
  releaseControls();
});
$('workflow-stop').addEventListener('click', () => workflowAction('stop'));
$('workflow-save-map').addEventListener('click', () => workflowAction('save_map', { name: $('map-name').value }));
$('workflow-handoff').addEventListener('click', () => workflowAction('handoff_navigation'));
$('take-control').addEventListener('click', () => {
  setManual(!state.driveUnlocked);
  updateWorkflowUi();
});
$('manual-localize').addEventListener('click', () => {
  state.gnssPoint = null;
  $('gnss-hint').hidden = true;
  setMode('initial');
});
$('gnss-localize').addEventListener('click', showGnssCandidate);
$('open-gazebo').addEventListener('click', () => workflowAction('open_gazebo'));
$('apply-nav-speed').addEventListener('click', () => workflowAction('set_navigation_speed'));
refreshWorkflow();
