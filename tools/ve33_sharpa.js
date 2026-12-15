import {
  getLang,
  initLangToggle,
  jointLabel,
  onLangChange,
  t,
  translateBackendText,
  translateDemoStage,
} from '/i18n.mjs';
import {
  TelemetryChartPanel,
  extractSharpaFrame,
  loadSavedViewMode,
  saveViewMode,
} from '/telemetry-charts.mjs';

initLangToggle();

const taskButtons = Array.from(document.querySelectorAll('#task-tabs [data-task]'));
const handModelButtons = Array.from(document.querySelectorAll('#hand-model-tabs [data-hand-model]'));
const robotButtons = Array.from(document.querySelectorAll('#robot-tabs [data-robot]'));
const fbModeButtons = Array.from(document.querySelectorAll('#feedback-mode-tabs [data-fb-mode]'));
const dataTargetButtons = Array.from(document.querySelectorAll('#data-target-tabs [data-target]'));
const taskSwitchStatus = document.querySelector('#task-switch-status');
const statusText = document.querySelector('#sharpa-status-text');
const msgEl = document.querySelector('#sharpa-message');

const btnStop = document.querySelector('#sharpa-stop');
const btnConnectMotorHand = document.querySelector('#connect-motorhand');
const btnGlobalServoHome = document.querySelector('#global-servo-home');
const btnDiscover = document.querySelector('#sharpa-discover');
const detectedBadge = document.querySelector('#sharpa-detected-badge');
const devicePicker = document.querySelector('#sharpa-device-picker');
const btnStartSim = document.querySelector('#sharpa-start-sim');
const btnDemo = document.querySelector('#sharpa-btn-demo');
const btnStartReal = document.querySelector('#sharpa-start-real');
const btnDemoReal = document.querySelector('#sharpa-btn-demo-real');
const btnDemoStop = document.querySelector('#sharpa-btn-demo-stop');
const demoNotice = document.querySelector('#sharpa-demo-notice');
const virtualInput = document.querySelector('#sharpa-virtual-input');
const virtualButtons = ['index', 'grip', 'restore'].map(gesture => ({
  gesture, button: document.querySelector(`#sharpa-virtual-${gesture}`),
}));
const btnDemoHomeStop = document.querySelector('#sharpa-btn-demo-home-stop');
const btnDemoHomeTakeover = document.querySelector('#sharpa-btn-demo-home-takeover');

const trajSel = document.querySelector('#sharpa-trajectory');
const btnRefreshRec = document.querySelector('#sharpa-refresh-rec');
const btnRecord = document.querySelector('#sharpa-btn-record');
const btnReplay = document.querySelector('#sharpa-btn-replay');
const takeoverBtn = document.querySelector('#sharpa-takeover-toggle');
const handoverInfo = document.querySelector('#sharpa-handover');

const jointsHeading = document.querySelector('#sharpa-joints-heading');
const jointsColName = document.querySelector('#sharpa-joints-col-name');
const jointsColLoad = document.querySelector('#sharpa-joints-col-load');
const gloveHeading = document.querySelector('#sharpa-glove-heading');
const logsHeading = document.querySelector('#sharpa-logs-heading');
const jointsBody = document.querySelector('#sharpa-joints-body');
const gloveBody = document.querySelector('#sharpa-glove-body');
const logsPre = document.querySelector('#sharpa-logs');
const telemetryDrawer = document.querySelector('#sharpa-telemetry-drawer');
const viewControl = document.querySelector('#sharpa-view-control');
const viewSelect = document.querySelector('#telemetry-view-select');
const tableWrap = document.querySelector('#sharpa-table-wrap');
const chartWrap = document.querySelector('#sharpa-chart-wrap');

const ROBOT_UI = {
  wuji: {
    label: 'WujiHand2 (20-DOF)',
    shortLabel: 'WujiHand2',
    dof: 20,
    binary: 'motorhand_wuji',
    defaultFirmware: '',
  },
  sharpa: {
    label: 'Sharpa WaveSE (22-DOF)',
    shortLabel: 'Sharpa WaveSE',
    dof: 22,
    binary: 'motorhand_sharpa',
    defaultFirmware: '3.0.10',
  },
};

function getRobotUi(robot) {
  return ROBOT_UI[robot === 'wuji' ? 'wuji' : 'sharpa'];
}

let sharpaBusy = false;
let servoHomeRequest = null;
let takeoverPending = false;
let takeoverEpoch = 0;
let switchingToTask = null;
let loadedHandModel = null;
let switchingToHandModel = null;
let currentRobot = 'sharpa';
let lastRenderedRobot = null;
let dataTarget = (() => {
  try {
    return localStorage.getItem('superdex_data_target') === 'real' ? 'real' : 'sim';
  } catch {
    return 'sim';
  }
})();
let selectedSerial = '';
let selectedHand = 'right';
let selectedFirmware = '';
let selectedPn = '';
let currentFeedbackMode = 'linear';
let lastState = null;
let knownRecKey = '';
let knownDiscKey = '';
let discoveredList = [];
let defaultRateHz = 50;
let defaultHardness = 1.0;
let timer = 0;
let telemetryViewMode = loadSavedViewMode();
const chartPanel = chartWrap ? new TelemetryChartPanel(chartWrap, {showDeviceToggle: true}) : null;

function applyTelemetryViewMode(mode, {persist = true, autoOpen = false} = {}) {
  const next = (mode === 'angles' || mode === 'force') ? mode : 'table';
  telemetryViewMode = next;
  if (persist) saveViewMode(next);
  if (viewSelect && viewSelect.value !== next) viewSelect.value = next;
  const showChart = next !== 'table';
  if (tableWrap) tableWrap.hidden = showChart;
  if (chartWrap) chartWrap.hidden = !showChart;
  if (autoOpen && showChart && telemetryDrawer) {
    telemetryDrawer.open = true;
  }
  if (chartPanel && showChart) {
    chartPanel.setMode(next);
  } else if (lastState) {
    render(lastState, {recordSample: false});
  }
}

if (viewControl) {
  viewControl.addEventListener('click', (event) => event.stopPropagation());
  viewControl.addEventListener('keydown', (event) => {
    if (event.code === 'Space' || event.key === 'Enter') event.stopPropagation();
  });
}
if (viewSelect) {
  viewSelect.addEventListener('change', () => applyTelemetryViewMode(viewSelect.value, {autoOpen: true}));
}
if (telemetryDrawer) {
  telemetryDrawer.addEventListener('toggle', () => {
    if (telemetryDrawer.open && chartPanel && telemetryViewMode !== 'table') {
      chartPanel.render();
    }
  });
}
applyTelemetryViewMode(telemetryViewMode, {persist: false, autoOpen: telemetryViewMode !== 'table'});

function fmt(value, digits = 3) {
  return Number.isFinite(value) ? value.toFixed(digits) : '—';
}

function renderStaticHeadings() {
  const ui = getRobotUi(currentRobot);
  if (jointsHeading) {
    jointsHeading.textContent = t('sharpa.joints_heading', {robot: ui.shortLabel, dof: ui.dof});
  }
  if (jointsColName) {
    jointsColName.textContent = t('sharpa.joints_col_name', {robot: ui.shortLabel});
  }
  if (gloveHeading) {
    const activeFb = lastState?.frame?.feedback_mode || currentFeedbackMode;
    const isLinear = activeFb === 'linear' || activeFb === 'torque';
    gloveHeading.textContent = t(isLinear ? 'sharpa.glove_heading_linear' : 'sharpa.glove_heading', {
      dof: lastState?.dof || 16,
    });
  }
  if (logsHeading) {
    logsHeading.textContent = t('sharpa.logs_heading', {binary: ui.binary});
  }
}

function applyRobotUi(robot, {resetDevice = false} = {}) {
  const r = robot === 'wuji' ? 'wuji' : 'sharpa';
  const ui = getRobotUi(r);
  currentRobot = r;
  for (const b of robotButtons) {
    b.setAttribute('aria-pressed', String(b.dataset.robot === r));
  }
  renderStaticHeadings();
  if (chartPanel) {
    chartPanel.setRobot(r);
    if (resetDevice) chartPanel.clear();
  }
  if (resetDevice) {
    selectedSerial = '';
    selectedHand = 'right';
    selectedFirmware = ui.defaultFirmware;
    selectedPn = '';
    jointsBody.replaceChildren();
    knownRecKey = '';
  }
}

function setDataTarget(target) {
  dataTarget = target === 'real' ? 'real' : 'sim';
  try {
    localStorage.setItem('superdex_data_target', dataTarget);
  } catch {
    // ignore storage errors
  }
  for (const b of dataTargetButtons) {
    b.setAttribute('aria-pressed', String(b.dataset.target === dataTarget));
  }
}

for (const b of dataTargetButtons) {
  b.addEventListener('click', () => setDataTarget(b.dataset.target));
}
setDataTarget(dataTarget);
renderStaticHeadings();

function applyDefaults(cfg) {
  if (!cfg) return;
  if (Number.isFinite(cfg.default_rate_hz)) {
    defaultRateHz = Number(cfg.default_rate_hz);
  }
  if (Number.isFinite(cfg.default_hardness)) {
    defaultHardness = Number(cfg.default_hardness);
  }
  if (cfg.approved_firmware && currentRobot === 'sharpa' && !selectedFirmware) {
    selectedFirmware = String(cfg.approved_firmware);
  }
  if (cfg.default_feedback_mode && !lastState?.feedback_mode) {
    currentFeedbackMode = cfg.default_feedback_mode === 'driver-impedance' ? 'driver-impedance' : 'linear';
  }
}

function formatDeviceBrief(d) {
  const name = d.robot_label || getRobotUi(d.robot || currentRobot).shortLabel;
  const side = t(d.hand === 'left' ? 'sharpa.side_left' : 'sharpa.side_right');
  const ip = d.address ? ` · ${d.address}` : '';
  return `${name} ${side}${ip}`;
}

function applyDiscoveredDevice(d, connected = false) {
  if (!d) return;
  const ui = getRobotUi(d.robot || currentRobot);
  selectedSerial = d.serial || '';
  selectedHand = d.hand === 'left' ? 'left' : 'right';
  selectedFirmware = d.firmware || ui.defaultFirmware;
  selectedPn = d.pn || '';
  if (detectedBadge) {
    detectedBadge.textContent = t(connected ? 'sharpa.connected_badge' : 'sharpa.detected', {
      brief: formatDeviceBrief(d),
    });
    detectedBadge.className = 'detected-pill ok';
  }
}

function updateDiscoveredDevices(devices, force = false, statusObj = null) {
  discoveredList = Array.isArray(devices) ? devices : [];
  const discovering = Boolean(statusObj?.discovering);
  const hasScanned = Boolean(statusObj?.has_scanned);
  const connected = Boolean(statusObj?.device_connected);
  const key = `${discovering}:${hasScanned}:${connected}:` + discoveredList.map(d => `${d.robot}:${d.serial}:${d.pn || ''}:${d.address}:${d.hand}`).join('|');
  if (!force && key === knownDiscKey) return;
  knownDiscKey = key;
  if (!discoveredList.length) {
    if (devicePicker) devicePicker.hidden = true;
    if (detectedBadge) {
      const badgeKey = discovering
        ? 'sharpa.scanning_badge'
        : (hasScanned ? 'sharpa.no_device_badge' : 'sharpa.not_scanned');
      detectedBadge.textContent = t(badgeKey);
      detectedBadge.className = 'detected-pill';
    }
    return;
  }
  if (devicePicker) {
    devicePicker.replaceChildren();
    discoveredList.forEach((d, idx) => {
      devicePicker.append(new Option(formatDeviceBrief(d), String(idx)));
    });
    devicePicker.hidden = discoveredList.length <= 1;
  }
  const targetSerial = statusObj?.serial || selectedSerial;
  const matchedIdx = discoveredList.findIndex(d => d.serial && d.serial === targetSerial);
  const pickIdx = matchedIdx >= 0 ? matchedIdx : 0;
  if (devicePicker) devicePicker.value = String(pickIdx);
  applyDiscoveredDevice(discoveredList[pickIdx], connected);
}

function updateRecordings(recordings, force = false) {
  if (!Array.isArray(recordings)) return;
  const ui = getRobotUi(currentRobot);
  const filtered = recordings.filter(r => !r.robot || r.robot === currentRobot);
  const key = `${currentRobot}|` + filtered.map(r => `${r.name}:${r.size_kb}`).join('|');
  if (!force && key === knownRecKey) return;
  knownRecKey = key;
  const prev = trajSel.value;
  trajSel.replaceChildren();
  if (!filtered.length) {
    trajSel.append(new Option(t('sharpa.no_traj', {robot: ui.shortLabel}), ''));
    return;
  }
  for (const r of filtered) {
    trajSel.append(new Option(`${r.name} (${r.size_kb} KB)`, r.path));
  }
  if (prev && [...trajSel.options].some(o => o.value === prev)) trajSel.value = prev;
}

function isSharpaDemo(s) {
  return s.robot === 'sharpa' && s.demo_running && s.frame?.handover_mode !== 'grasp';
}

function blockedSharpaDemo(s) {
  return isSharpaDemo(s) && s.running && s.takeover && s.handover_blocked &&
    !s.frame?.handover_mode && ['grasp_conflict', 'contact_lost', 'pose_mismatch'].includes(s.handover_reason);
}

function waitingForPose(s) {
  return s.robot === 'sharpa' && s.running && s.takeover && s.frame?.handover_replanning === true &&
    !blockedSharpaDemo(s);
}

function resolveStatusPresentation(s, ui, running, runningSim) {
  if (running && !runningSim && s.last_error)
    return {text: translateBackendText(s.last_error), color: '#f6a497'};
  if (waitingForPose(s))
    return {text: t('sharpa.wave_waiting', {robot: ui.shortLabel}), color: '#86deed'};
  if (running && s.handover_blocked && s.takeover)
    return {text: t('sharpa.handover_blocked', {robot: ui.shortLabel}), color: '#f4ca89'};
  if (running && s.handover_blending && !s.takeover)
    return {text: t(s.robot === 'sharpa' ? 'sharpa.wave_returning' : 'sharpa.handover_blending', {robot: ui.shortLabel}), color: '#86deed'};
  if (s.demo_running) {
    const isSimDemo = Boolean(s.demo_simulated);
    const kind = t(isSimDemo ? 'sharpa.sim_demo' : 'sharpa.real_demo');
    if (s.homing_to_stop) {
      const pct = Math.round(Math.min(1, Math.max(0, Number(s.homing_progress || 0))) * 100);
      return {text: t('sharpa.status_demo_homing_stop', {robot: ui.shortLabel, kind, pct}), color: '#f4ca89'};
    }
    if (s.homing_to_takeover) {
      const pct = Math.round(Math.min(1, Math.max(0, Number(s.homing_progress || 0))) * 100);
      return {text: t('sharpa.status_demo_homing_takeover', {robot: ui.shortLabel, kind, pct}), color: '#86deed'};
    }
    if (s.takeover) {
      return {text: t('sharpa.status_demo_takeover', {robot: ui.shortLabel, kind}), color: '#8fe7cf'};
    }
    if (s.homed_hold) {
      return {text: t('sharpa.status_homed_hold', {robot: ui.shortLabel}), color: '#8fe7cf'};
    }
    const stage = s.demo_stage ? ` · ${translateDemoStage(s.demo_stage)}` : '';
    if (s.playback_paused) {
      return {text: t('sharpa.status_demo_paused', {robot: ui.shortLabel, kind, stage}), color: '#f4ca89'};
    }
    return {text: t('sharpa.status_demo_running', {robot: ui.shortLabel, kind, stage}), color: isSimDemo ? '#86deed' : '#8fe7cf'};
  }
  if (running) {
    if (s.homing_to_takeover) {
      const pct = Math.round(Math.min(1, Math.max(0, Number(s.homing_progress || 0))) * 100);
      return {text: t('sharpa.status_homing_takeover', {robot: ui.shortLabel, pct}), color: '#86deed'};
    }
    if (s.homed_hold) {
      return {text: t('sharpa.status_homed_hold', {robot: ui.shortLabel}), color: '#8fe7cf'};
    }
    const envLabel = t(runningSim ? 'sharpa.status_role_sim' : 'sharpa.status_role_real');
    let role = envLabel;
    if (s.can_takeover) role = t(s.takeover ? 'sharpa.status_role_takeover' : 'sharpa.status_role_replay');
    const recTag = s.active_output ? t('sharpa.status_rec_tag') : '';
    let color = '#f4ca89';
    if (runningSim) color = '#9ec5ff';
    else if (s.takeover || !s.can_takeover) color = '#8fe7cf';
    return {text: `${ui.shortLabel} · ${role}${recTag}`, color};
  }
  if (s.discovering) {
    return {text: t('sharpa.scanning_badge'), color: '#86deed'};
  }
  if (s.last_error) {
    return {text: t('sharpa.status_stopped', {err: translateBackendText(s.last_error)}), color: '#f6a497'};
  }
  if (s.device_connected && s.binary_ready) {
    return {text: t('sharpa.status_connected', {robot: ui.shortLabel}), color: '#8fe7cf'};
  }
  return {
    text: s.binary_ready
      ? t('sharpa.status_standby', {robot: ui.shortLabel})
      : t('sharpa.status_missing_bin', {binary: ui.binary}),
    color: s.binary_ready ? '#9cb7c7' : '#f6a497',
  };
}

function resolveRecordLabel(isRecording, canStartRecWhileSim) {
  if (isRecording) return t('sharpa.record_stop');
  if (canStartRecWhileSim) return t('sharpa.record_sim_start');
  return t('sharpa.record');
}

function needsDemoPause(s) {
  return Boolean(s.demo_running && !s.takeover && !s.playback_paused && !s.homed_hold && !s.handover_blending);
}

function resolveTakeoverLabel(s) {
  if (blockedSharpaDemo(s)) return t('sharpa.wave_demo_blocked_btn');
  if (waitingForPose(s)) return t('sharpa.wave_waiting_btn');
  if (s.homing_to_takeover) return t('sharpa.homing_dual');
  if (!s.can_takeover) return t('sharpa.takeover');
  if (s.takeover) return t(s.handover_blocked ? 'sharpa.handover_retry' : 'sharpa.handover');
  if (s.homed_hold) return t('sharpa.takeover_zero');
  if (needsDemoPause(s)) return t('sharpa.takeover_pause_first');
  return t(s.demo_running ? 'sharpa.takeover_start' : 'sharpa.takeover');
}

function fingerNames(mask) {
  if (!Array.isArray(mask) || mask.length !== 5 || !mask.every(v => typeof v === 'boolean')) return '';
  return ['thumb', 'index', 'middle', 'ring', 'pinky']
    .filter((_, idx) => mask[idx])
    .map(name => t(`finger.${name}`)).join(getLang() === 'zh' ? '、' : ', ');
}

function renderHandover(s) {
  const wave = s.robot === 'sharpa';
  const demo = isSharpaDemo(s);
  const blocked = s.takeover && s.handover_blocked && !waitingForPose(s);
  const parts = [];
  if (s.running && !s.last_error) {
    if (waitingForPose(s)) {
      parts.push(t('sharpa.wave_waiting_tip'));
    } else if (demo && (!blocked || blockedSharpaDemo(s))) {
      // 旧进程可能仍拒绝交还，不能把真实的受阻状态显示成已开始回正。
      if (blocked) parts.push(t('sharpa.wave_demo_blocked'));
      else if (s.handover_blending) parts.push(t('sharpa.wave_demo_blending'));
      else if (s.takeover && s.can_takeover) parts.push(t('sharpa.wave_demo_manual'));
    } else if (blocked) {
      const reasons = ['grasp_conflict', 'pose_mismatch', 'stale_action', 'contact_lost'];
      const reason = reasons.includes(s.handover_reason) ? s.handover_reason : 'unknown';
      const specific = wave && (reason === 'grasp_conflict' || reason === 'pose_mismatch');
      parts.push(t(`sharpa.${specific ? 'wave' : 'handover'}_${reason}`));
    } else if (s.handover_blending) {
      parts.push(t(wave ? 'sharpa.wave_blending' : 'sharpa.handover_blending_tip'));
    } else if (wave && s.takeover && s.can_takeover) {
      parts.push(t('sharpa.wave_manual'));
    }
    // 已保持的目标来自交还时的锁存状态，当前接触高亮不能替代它。
    const held = wave && !demo && !s.takeover && fingerNames(s.frame?.held_fingers);
    if (held) {
      parts.push(t('sharpa.wave_held', {fingers: held}));
    } else if (!demo && (blocked || s.handover_blending)) {
      const fingers = fingerNames(s.protected_fingers);
      if (fingers) parts.push(t('sharpa.handover_fingers', {fingers}));
    }
  }
  const text = parts.join(' ');
  handoverInfo.style.color = blocked ? 'var(--amber)' : 'var(--cyan)';
  if (handoverInfo.textContent !== text) handoverInfo.textContent = text;
}

function renderJointRows(frame, running) {
  const isAmpere = frame
    ? (frame.load_unit ? (frame.load_unit !== 'newton_metre' && frame.load_unit !== 'Nm') : (frame.robot !== 'sharpa' && currentRobot === 'wuji'))
    : currentRobot === 'wuji';
  if (jointsColLoad) jointsColLoad.textContent = t(isAmpere ? 'sharpa.col_load_a' : 'sharpa.col_load_nm');
  if (!frame || !Array.isArray(frame.joint_names)) {
    if (!running) jointsBody.replaceChildren();
    return;
  }
  const loadFullScale = isAmpere ? 1.0 : 0.5;
  const pos = frame.position_rad || [];
  const tgt = frame.hand_target_rad || [];
  const loads = frame.load_nm || [];
  const loadFracs = frame.load_fraction || [];
  const contacts = frame.contact || [];
  const isLinear = frame.feedback_mode === 'linear';
  const hitLabel = t('sharpa.hit');
  const trs = frame.joint_names.map((name, idx) => {
    const tr = document.createElement('tr');
    const load = Number.isFinite(loads[idx]) ? loads[idx] : null;
    const pct = load === null ? 0 : Math.min(100, Math.abs(load) / loadFullScale * 100);
    const isHit = Boolean(contacts[idx] || (isLinear && Number.isFinite(loadFracs[idx]) && Math.abs(loadFracs[idx]) >= 0.18));
    const tdIdx = document.createElement('td'); tdIdx.textContent = String(idx + 1);
    const tdName = document.createElement('td'); tdName.textContent = name;
    const tdPos = document.createElement('td'); tdPos.textContent = fmt(pos[idx], 3);
    const tdTgt = document.createElement('td'); tdTgt.textContent = fmt(tgt[idx], 3);
    const tdLoad = document.createElement('td');
    const wrap = document.createElement('span'); wrap.className = 'sharpa-bar-wrap';
    const val = document.createElement('span'); val.textContent = load === null ? '—' : load.toFixed(3);
    const bg = document.createElement('span'); bg.className = 'sharpa-bar-bg';
    const fill = document.createElement('span');
    fill.className = 'sharpa-bar-fill' + (isHit ? ' hot' : '');
    fill.style.width = `${pct.toFixed(0)}%`;
    bg.append(fill); wrap.append(val, bg); tdLoad.append(wrap);
    const tdHit = document.createElement('td');
    tdHit.textContent = isHit ? hitLabel : '—';
    tdHit.style.color = isHit ? '#f4ca89' : '#9cb7c7';
    tr.append(tdIdx, tdName, tdPos, tdTgt, tdLoad, tdHit);
    return tr;
  });
  jointsBody.replaceChildren(...trs);
}

function renderGloveRows(frame, jointKeys, running) {
  if (!frame || !Array.isArray(frame.glove_motor_rad)) {
    if (!running) gloveBody.replaceChildren();
    return;
  }
  const lang = getLang();
  const gPos = frame.glove_motor_rad || [];
  const gTgt = frame.glove_driver_target_rad || [];
  const hasDriverKp = Array.isArray(frame.glove_driver_kp);
  const hasDriverPd = Array.isArray(frame.glove_driver_pd_nm);
  const isTorqueMode = frame.feedback_mode === 'torque' || frame.feedback_mode === 'linear';
  const gKp = frame.glove_driver_kp || [];
  const gKd = frame.glove_driver_kd || [];
  const gNm = frame.glove_applied_nm || frame.glove_driver_pd_nm || frame.glove_nominal_nm || [];
  const trs = gPos.map((ang, i) => {
    const tr = document.createElement('tr');
    const kpVal = Number(gKp[i]);
    const nmVal = Number(gNm[i]);
    const activeForce = hasDriverKp
      ? ((Number.isFinite(kpVal) && kpVal > 1e-6) || (hasDriverPd && Number.isFinite(nmVal) && Math.abs(nmVal) > 0.05))
      : (isTorqueMode && Number.isFinite(nmVal) && Math.abs(nmVal) > 0.15);
    const key = jointKeys[i] || '';
    const label = key ? `J${i + 1} ${jointLabel(key, {compact: true, lang})}` : `J${i + 1}`;
    // 仅作显示换算（不改动底层控制逻辑）：1 MIT 单位 ≈ 10 mN·m。
    const estMnm = Number.isFinite(nmVal) ? nmVal * 10 : gNm[i];
    const cells = [label, fmt(ang, 3), fmt(gTgt[i], 3), fmt(gKp[i], 1), fmt(gKd[i], 2), fmt(estMnm, 1)];
    cells.forEach((text, colIdx) => {
      const td = document.createElement('td');
      td.textContent = text;
      if (activeForce && (colIdx === 0 || colIdx === 3 || colIdx === 5)) {
        td.style.color = '#f4ca89';
      }
      tr.append(td);
    });
    return tr;
  });
  gloveBody.replaceChildren(...trs);
}

function servoHoming() {
  return Boolean(servoHomeRequest || lastState?.servo_home_busy);
}

function servoHomeTarget(s) {
  if (!s || s.servo_home_busy !== false || !s.glove_port || s.discovering ||
      !['sharpa', 'wuji'].includes(s.robot) || s.robot !== currentRobot ||
      !['left', 'right'].includes(s.hand) || !['12dof', '16dof'].includes(s.hand_model) ||
      typeof s.serial !== 'string' || switchingToTask || switchingToHandModel) return null;
  if (s.servo_home_target === 'glove') return 'glove';
  // 双端动作只认后台本次核验的实机，不使用录制目标或本地缓存的设备身份。
  if (s.servo_home_target !== 'dual' || s.device_connected !== true || !s.serial.trim() ||
      /^(SIM-|AUTO-)/i.test(s.serial.trim()) || s.running_simulated !== false || s.demo_simulated ||
      s.frame?.simulated || (s.running && ['sim', 'sim-teleop'].includes(s.mode)) ||
      (selectedSerial && (s.serial !== selectedSerial || s.hand !== selectedHand))) return null;
  return 'dual';
}

function renderServoHome() {
  if (!btnGlobalServoHome) return;
  const active = servoHoming();
  const target = servoHomeTarget(lastState);
  const label = servoHomeRequest === 'unknown' ? 'unknown' : active ? 'busy' : (target || 'blocked');
  const vars = {robot: getRobotUi(currentRobot).shortLabel};
  btnGlobalServoHome.disabled = active || sharpaBusy || !target;
  btnGlobalServoHome.dataset.active = active ? 'yes' : 'no';
  btnGlobalServoHome.textContent = t(`sharpa.servo_${label}`, vars);
  btnGlobalServoHome.title = t(label === 'glove' ? 'btn.servo_home_title' : `sharpa.servo_${label}_title`, vars);
}

function supportsSharpaDemo(s) {
  return s?.robot === 'sharpa' && s.hand_model === '16dof' && s.hand === 'right';
}

function readyForSharpaHardwareDemo(s) {
  return supportsSharpaDemo(s) && s.sharpa_demo_real_ready === true && !s.running &&
    !s.last_error && !s.discovering && s.device_connected === true && s.glove_port && s.firmware &&
    s.pn === 'WaveSE-R-01' && s.serial && !/^(SIM-|AUTO-)/i.test(s.serial) &&
    (!selectedSerial || (s.serial === selectedSerial && selectedHand === 'right'));
}

function virtualInputAllowed(s) {
  return supportsSharpaDemo(s) && s.running && s.running_simulated && s.demo_running &&
    s.demo_simulated && s.demo_virtual_input_ready && s.takeover && s.can_takeover &&
    s.pid && !s.last_error && !s.handover_blending && !waitingForPose(s) && !blockedSharpaDemo(s);
}

function render(s, {forceLists = false, recordSample = true} = {}) {
  if (!s) return;
  lastState = s;
  const busy = sharpaBusy || servoHoming() || takeoverPending;
  const backendRobot = s.robot === 'wuji' ? 'wuji' : 'sharpa';
  if (lastRenderedRobot !== backendRobot) {
    applyRobotUi(backendRobot, {resetDevice: lastRenderedRobot !== null});
    lastRenderedRobot = backendRobot;
  }
  const ui = getRobotUi(currentRobot);
  const isWuji = currentRobot === 'wuji';
  applyDefaults(s.web_config);
  if (s.feedback_mode) {
    currentFeedbackMode = s.feedback_mode === 'driver-impedance' ? 'driver-impedance' : 'linear';
  }
  if (s.pn && !selectedPn) {
    selectedPn = s.pn;
  }
  const running = Boolean(s.running);
  const runningSim = Boolean(s.running_simulated);
  const frame = s.frame;

  const badge = resolveStatusPresentation(s, ui, running, runningSim);
  statusText.textContent = badge.text;
  statusText.style.color = badge.color;

  renderStaticHeadings();

  updateRecordings(s.recordings, forceLists);
  updateDiscoveredDevices(s.discovered_devices || [], forceLists, s);

  const showDemo = isWuji || supportsSharpaDemo(s);
  const demoRunning = Boolean(s.demo_running);
  const waveDemoActive = isSharpaDemo(s);
  const waveReturning = waveDemoActive && s.handover_blending && !s.takeover;
  const outdated = !isWuji && showDemo && s.sharpa_demo_supported !== true;
  const notice = outdated ? t('sharpa.wave_old_service') : '';
  if (demoNotice.textContent !== notice) demoNotice.textContent = notice;
  const demoSim = Boolean(demoRunning && s.demo_simulated);
  const demoReal = Boolean(demoRunning && !s.demo_simulated);
  const paused = Boolean(s.playback_paused);
  const homingToStop = Boolean(demoRunning && s.homing_to_stop);
  const homingToTakeover = Boolean(running && s.homing_to_takeover);
  const homedHold = Boolean(running && s.homed_hold);
  const homingAny = homingToStop || homingToTakeover;
  const canTakeover = Boolean(s.can_takeover);
  const taken = Boolean(s.takeover);

  for (const b of robotButtons) {
    b.disabled = busy || running || homingAny;
    b.setAttribute('aria-pressed', String(b.dataset.robot === currentRobot));
  }
  for (const b of fbModeButtons) {
    b.disabled = busy || running || homingAny;
    b.setAttribute('aria-pressed', String(b.dataset.fbMode === currentFeedbackMode));
  }

  btnDiscover.disabled = busy || running || !s.binary_ready;
  btnStartSim.disabled = busy || waveDemoActive || (running && !demoSim) || homingAny || !s.sim_binary_ready;
  if (btnDemo) {
    btnDemo.hidden = !showDemo;
    btnDemo.title = t(isWuji ? 'sharpa.sim_demo_title' : 'sharpa.wave_sim_title');
    if (!demoSim) {
      btnDemo.disabled = busy || outdated || (running && (!isWuji || !runningSim)) || homingAny || !s.sim_binary_ready;
      btnDemo.dataset.active = 'no';
      btnDemo.textContent = t('sharpa.sim_demo');
    } else if (homingAny || waveReturning) {
      btnDemo.disabled = true;
      btnDemo.dataset.active = 'no';
      btnDemo.textContent = t(waveReturning ? 'sharpa.wave_returning_short' : 'sharpa.homing_short');
    } else if (taken) {
      btnDemo.disabled = true;
      btnDemo.dataset.active = 'no';
      btnDemo.textContent = t('sharpa.takeover_short');
    } else if (paused || homedHold) {
      btnDemo.disabled = busy;
      btnDemo.dataset.active = 'resume';
      btnDemo.textContent = t('sharpa.resume_demo');
    } else {
      btnDemo.disabled = busy;
      btnDemo.dataset.active = 'pause';
      btnDemo.textContent = t('sharpa.pause_demo');
    }
  }
  btnStartReal.disabled = busy || waveDemoActive || !s.binary_ready || (running && !runningSim) || homingAny;
  btnStartReal.textContent = t(runningSim ? 'sharpa.switch_real' : 'sharpa.start_real');
  if (btnDemoReal) {
    btnDemoReal.hidden = !showDemo;
    btnDemoReal.title = t(isWuji ? 'sharpa.real_demo_title'
      : (demoReal || readyForSharpaHardwareDemo(s)) ? 'sharpa.wave_real_title' : 'sharpa.wave_verify');
    if (!demoReal) {
      btnDemoReal.disabled = busy || outdated || !s.binary_ready || (running && !runningSim) || homingAny ||
        (!isWuji && !readyForSharpaHardwareDemo(s));
      btnDemoReal.dataset.active = 'no';
      btnDemoReal.textContent = t(isWuji && runningSim ? 'sharpa.switch_real_demo' : 'sharpa.real_demo');
    } else if (homingAny || waveReturning) {
      btnDemoReal.disabled = true;
      btnDemoReal.dataset.active = 'no';
      btnDemoReal.textContent = t(waveReturning ? 'sharpa.wave_returning_short' : 'sharpa.homing_short');
    } else if (taken) {
      btnDemoReal.disabled = true;
      btnDemoReal.dataset.active = 'no';
      btnDemoReal.textContent = t('sharpa.takeover_short');
    } else if (paused || homedHold) {
      btnDemoReal.disabled = busy;
      btnDemoReal.dataset.active = 'resume';
      btnDemoReal.textContent = t('sharpa.resume_demo');
    } else {
      btnDemoReal.disabled = busy;
      btnDemoReal.dataset.active = 'pause';
      btnDemoReal.textContent = t('sharpa.pause_demo');
    }
  }
  if (btnDemoHomeTakeover) {
    const showInDemo = demoRunning && !taken && (paused || homingToTakeover || homedHold);
    const showInReplay = !demoRunning && running && !taken && (canTakeover || homingToTakeover || homedHold);
    const showHomeTakeover = isWuji && (showInDemo || showInReplay);
    btnDemoHomeTakeover.hidden = !showHomeTakeover;
    btnDemoHomeTakeover.disabled = busy || !showHomeTakeover || homingAny || homedHold;
    btnDemoHomeTakeover.textContent = t(
      homingToTakeover
        ? 'sharpa.homing_dual'
        : homedHold
          ? 'sharpa.homed_hold_btn'
          : 'sharpa.home_takeover'
    );
  }
  if (btnDemoHomeStop) {
    const showHomeStop = isWuji && demoRunning && !taken && (paused || homedHold || homingToStop);
    btnDemoHomeStop.hidden = !showHomeStop;
    btnDemoHomeStop.disabled = busy || !showHomeStop || homingAny;
    btnDemoHomeStop.textContent = t(homingToStop ? 'sharpa.homing_dual_sync' : 'sharpa.home_stop');
  }
  virtualInput.hidden = !virtualInputAllowed(s);
  for (const {button} of virtualButtons) button.disabled = virtualInput.hidden || busy;
  btnDemoStop.hidden = !waveDemoActive || !running || outdated;
  btnDemoStop.disabled = busy || btnDemoStop.hidden || !s.pid;
  btnStop.disabled = !servoHoming() && !running;
  if (devicePicker) devicePicker.disabled = busy || running;
  const switching = Boolean(switchingToTask || switchingToHandModel);
  for (const b of taskButtons) b.disabled = switching || servoHoming() || waveDemoActive;
  for (const b of handModelButtons) b.disabled = switching || busy || waveDemoActive;
  if (btnConnectMotorHand) {
    const port = s.glove_port || '';
    btnConnectMotorHand.disabled = busy || running;
    btnConnectMotorHand.dataset.mhState = port ? 'connected' : 'idle';
    btnConnectMotorHand.textContent = port
      ? t('mh.connected_port_btn', {port: port.replace(/^\/dev\//, '')})
      : t('mh.connect_btn');
  }
  renderServoHome();

  const isRecording = running && Boolean(s.active_output);
  const canStartRecWhileSim = running && runningSim && !demoRunning && !isRecording && !s.can_takeover;
  const canReplayWhileSim = running && runningSim && !demoRunning && dataTarget === 'sim' && !isRecording;
  btnRecord.disabled = busy || (running && !isRecording && !canStartRecWhileSim) || !s.sim_binary_ready;
  btnRecord.textContent = resolveRecordLabel(isRecording, canStartRecWhileSim);
  btnReplay.disabled = busy || (running && !canReplayWhileSim) || !s.sim_binary_ready || !trajSel.value;

  takeoverBtn.disabled = busy || waitingForPose(s) || blockedSharpaDemo(s) || !running || !canTakeover ||
    !s.pid || s.robot !== currentRobot || homingAny || needsDemoPause(s);
  takeoverBtn.dataset.active = taken ? 'yes' : 'no';
  takeoverBtn.textContent = resolveTakeoverLabel(s);
  renderHandover(s);

  const gloveJoints = Array.isArray(s.demo_axes_joints) ? s.demo_axes_joints : [];
  if (telemetryViewMode === 'table') {
    renderJointRows(frame, running);
    renderGloveRows(frame, gloveJoints, running);
  }
  if (chartPanel && frame) {
    if (recordSample) {
      chartPanel.pushSample(performance.now(), extractSharpaFrame(s, gloveJoints));
    }
    if (telemetryViewMode !== 'table' && telemetryDrawer?.open) {
      chartPanel.render();
    }
  }

  if (Array.isArray(s.logs)) {
    logsPre.textContent = s.logs.length ? s.logs.join('\n') : t('sharpa.logs_empty');
    logsPre.scrollTop = logsPre.scrollHeight;
  }
}

onLangChange(() => {
  renderStaticHeadings();
  if (chartPanel) {
    chartPanel.updateLabels();
    chartPanel.render();
  }
  if (lastState) {
    render(lastState, {forceLists: true, recordSample: false});
  } else if (trajSel && trajSel.options.length === 1 && !trajSel.options[0].value) {
    trajSel.options[0].textContent = t('sharpa.no_traj_generic');
  }
});

async function postSharpa(payload, {preserveMessage = false} = {}) {
  const epoch = takeoverEpoch;
  sharpaBusy = true;
  if (!preserveMessage) {
    msgEl.textContent = '';
  }
  try {
    const res = await fetch('/api/v1/sharpa', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload),
      signal: AbortSignal.timeout(15000),
    });
    const data = await res.json().catch(() => ({}));
    if (payload.action === 'set_takeover' && epoch !== takeoverEpoch) return null;
    if (!res.ok) {
      msgEl.textContent = data.error ? translateBackendText(data.error) : t('vr.req_failed', {status: res.status});
      if (data.status) render(data.status);
      if (payload.action === 'servo_home' && data.preflight_rejected === true)
        return {ok: false, preflight_rejected: true, error: data.error, status: data.status};
      return null;
    }
    if (data.status) render(data.status);
    return data;
  } catch (err) {
    if (payload.action === 'set_takeover' && epoch !== takeoverEpoch) return null;
    msgEl.textContent = t('sharpa.msg_comm_failed', {err: err.message || err});
    return null;
  } finally {
    sharpaBusy = false;
  }
}

async function startRealHardware({recordOutput = false} = {}) {
  const ui = getRobotUi(currentRobot);
  const switching = Boolean(lastState?.running_simulated);
  const action = t(switching ? 'sharpa.confirm_action_switch' : 'sharpa.confirm_action_start', {robot: ui.shortLabel});
  const rec = recordOutput ? t('sharpa.confirm_rec_suffix') : '';
  const isLinear = currentFeedbackMode !== 'driver-impedance';
  const confirmKey = isLinear ? 'sharpa.confirm_start_real_linear' : 'sharpa.confirm_start_real';
  if (!confirm(t(confirmKey, {action, rec}))) {
    return;
  }
  const pn = currentRobot === 'sharpa'
    ? (selectedPn || lastState?.pn || (selectedHand === 'left'
      ? (lastState?.web_config?.expected_pn_left || 'WaveSE-L-01')
      : (lastState?.web_config?.expected_pn_right || 'WaveSE-R-01')))
    : '';
  await postSharpa({
    action: 'start',
    robot: currentRobot,
    mode: isLinear ? 'force-linear' : 'force-contact',
    feedback_mode: currentFeedbackMode,
    hand: selectedHand,
    serial: selectedSerial,
    firmware: selectedFirmware || ui.defaultFirmware,
    pn,
    hardness: defaultHardness,
    rate: defaultRateHz,
    record_output: recordOutput,
    skip_glove_home: true,
    execute: true,
    feedback: true,
    replace_running: switching,
  });
}

async function startSimulation({recordOutput = false, replaceRunning = false} = {}) {
  setDataTarget('sim');
  await postSharpa({
    action: 'start',
    robot: currentRobot,
    mode: 'sim-teleop',
    hand: 'right',
    hardness: defaultHardness,
    rate: defaultRateHz,
    record_output: recordOutput,
    with_object: false,
    feedback: false,
    execute: false,
    replace_running: replaceRunning,
  });
}

async function poll() {
  const epoch = takeoverEpoch;
  try {
    const res = await fetch('/api/v1/control', {signal: AbortSignal.timeout(1200)});
    if (!res.ok) throw Error(res.status);
    const data = await res.json();
    if (takeoverPending || epoch !== takeoverEpoch) return;
    if (data.task && data.task !== 'sharpa_real') {
      window.location.replace(`${window.location.pathname}?t=${Date.now()}`);
      return;
    }
    const curModel = data.hand_model || data.sharpa?.hand_model || '16dof';
    if (!loadedHandModel) loadedHandModel = curModel;
    if (switchingToHandModel && curModel === switchingToHandModel) {
      window.location.replace(`${window.location.pathname}?m=${curModel}&t=${Date.now()}`);
      return;
    }
    if (!switchingToHandModel && loadedHandModel && curModel !== loadedHandModel) {
      window.location.replace(`${window.location.pathname}?m=${curModel}&t=${Date.now()}`);
      return;
    }
    for (const b of handModelButtons) {
      const m = b.dataset.handModel;
      b.setAttribute('aria-pressed', String(m === (switchingToHandModel ?? curModel)));
      b.disabled = sharpaBusy || Boolean(switchingToTask) || Boolean(switchingToHandModel);
    }
    if (Array.isArray(data.available_tasks)) {
      for (const b of taskButtons) {
        b.hidden = !data.available_tasks.includes(b.dataset.task);
        b.disabled = Boolean(switchingToTask) || Boolean(switchingToHandModel);
      }
    }
    if (!data.sharpa) throw Error('Missing Sharpa status');
    if (servoHomeRequest === 'unknown') servoHomeRequest = null;
    render(data.sharpa);
  } catch {
    // 轮询失败后不能凭过期快照驱动真机，保留急停能力。
    if (lastState) lastState = {...lastState, servo_home_target: 'blocked', can_takeover: false};
    takeoverBtn.disabled = true;
    virtualInput.hidden = true;
    renderServoHome();
    if (switchingToTask || switchingToHandModel) {
      taskSwitchStatus.textContent = t(switchingToHandModel ? 'sharpa.msg_switching_model' : 'sharpa.msg_switching_task_generic');
    }
  } finally {
    const fastChart = telemetryViewMode !== 'table' && Boolean(telemetryDrawer?.open);
    const pollMs = (switchingToTask || switchingToHandModel)
      ? 220
      : (document.visibilityState === 'hidden' ? 650 : (fastChart ? 90 : 200));
    timer = setTimeout(poll, pollMs);
  }
}

for (const btn of taskButtons) {
  btn.addEventListener('click', async () => {
    const target = btn.dataset.task;
    if (!target || target === 'sharpa_real' || switchingToTask || switchingToHandModel || servoHoming()) return;
    switchingToTask = target;
    for (const b of taskButtons) {
      b.disabled = true;
      b.setAttribute('aria-pressed', String(b.dataset.task === target));
    }
    taskSwitchStatus.textContent = t('sharpa.msg_switching_task', {label: btn.textContent});
    try {
      const res = await fetch('/api/v1/control', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({action: 'switch_task', task: target}),
        signal: AbortSignal.timeout(8000),
      });
      if (!res.ok) throw Error(res.status);
    } catch {
      switchingToTask = null;
      taskSwitchStatus.textContent = t('sharpa.msg_switch_failed');
      for (const b of taskButtons) b.disabled = false;
    }
  });
}

for (const btn of handModelButtons) {
  btn.addEventListener('click', async () => {
    const target = btn.dataset.handModel;
    if (!target || target === loadedHandModel || switchingToHandModel || switchingToTask || servoHoming()) return;
    switchingToHandModel = target;
    for (const b of handModelButtons) {
      b.disabled = true;
      b.setAttribute('aria-pressed', String(b.dataset.handModel === target));
    }
    taskSwitchStatus.textContent = t('sharpa.msg_switching_task', {label: btn.textContent});
    try {
      const res = await fetch('/api/v1/hand-model', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({hand_model: target}),
        signal: AbortSignal.timeout(8000),
      });
      if (!res.ok) throw Error(res.status);
    } catch {
      switchingToHandModel = null;
      taskSwitchStatus.textContent = t('sharpa.msg_switch_failed');
      for (const b of handModelButtons) b.disabled = false;
    }
  });
}

for (const btn of robotButtons) {
  btn.addEventListener('click', async () => {
    const target = btn.dataset.robot;
    if (!target || target === currentRobot || sharpaBusy || lastState?.running) return;
    applyRobotUi(target, {resetDevice: true});
    await postSharpa({action: 'set_robot', robot: target});
  });
}

for (const btn of fbModeButtons) {
  btn.addEventListener('click', async () => {
    const mode = btn.dataset.fbMode;
    if (!mode || mode === currentFeedbackMode || sharpaBusy || lastState?.running) return;
    currentFeedbackMode = mode;
    renderStaticHeadings();
    for (const b of fbModeButtons) {
      b.setAttribute('aria-pressed', String(b.dataset.fbMode === mode));
    }
    await postSharpa({action: 'set_feedback_mode', feedback_mode: mode});
  });
}

if (devicePicker) {
  devicePicker.addEventListener('change', async () => {
    const d = discoveredList[Number(devicePicker.value)];
    if (!d) return;
    if (d.robot && d.robot !== currentRobot) {
      await postSharpa({action: 'set_robot', robot: d.robot});
    }
    applyDiscoveredDevice(d, false);
    const ui = getRobotUi(d.robot || currentRobot);
    const data = await postSharpa({
      action: 'inspect',
      robot: d.robot || currentRobot,
      serial: d.serial || '',
      hand: d.hand === 'left' ? 'left' : 'right',
      firmware: d.firmware || ui.defaultFirmware,
      pn: d.pn || '',
    });
    if (data?.ok) {
      applyDiscoveredDevice(d, true);
      msgEl.textContent = t('sharpa.msg_auto_connected', {brief: formatDeviceBrief(d)});
    }
  });
}

btnDiscover.addEventListener('click', async () => {
  const ui = getRobotUi(currentRobot);
  msgEl.textContent = t('sharpa.msg_discovering_auto');
  if (detectedBadge) {
    detectedBadge.textContent = t('sharpa.scanning_badge');
    detectedBadge.className = 'detected-pill';
  }
  const data = await postSharpa({action: 'discover', robot: 'auto', auto_connect: true}, {preserveMessage: true});
  if (data?.devices) {
    updateDiscoveredDevices(data.devices, true, data.status);
    if (data.devices.length === 1) {
      const key = data.status?.device_connected ? 'sharpa.msg_auto_connected' : 'sharpa.msg_discovered_one';
      msgEl.textContent = t(key, {brief: formatDeviceBrief(data.devices[0])});
    } else if (data.devices.length > 1) {
      msgEl.textContent = t('sharpa.msg_discovered_many', {n: data.devices.length});
    } else {
      msgEl.textContent = t('sharpa.msg_discovered_none', {robot: ui.shortLabel});
    }
  }
});

btnStartSim.addEventListener('click', () => startSimulation({
  recordOutput: false,
  replaceRunning: Boolean(lastState?.demo_running && lastState?.demo_simulated),
}));
async function demoAction(simulation) {
  const s = lastState;
  const button = simulation ? btnDemo : btnDemoReal;
  if (!s || button.disabled || button.hidden || sharpaBusy || servoHoming() || s.robot !== currentRobot) return;
  const wave = s.robot === 'sharpa';
  if (wave && s.sharpa_demo_supported !== true) return;
  if (s.demo_running && Boolean(s.demo_simulated) === simulation) {
    if (s.takeover || !s.pid || (wave && s.handover_blending)) return;
    const resume = Boolean(s.playback_paused || s.homed_hold);
    const data = await postSharpa({action: resume ? 'resume_demo' : 'pause_demo', robot: s.robot, pid: s.pid});
    if (data?.ok) {
      const kind = simulation ? 'sim' : 'real';
      msgEl.textContent = t(wave && !resume ? 'sharpa.wave_paused'
        : `sharpa.msg_demo_${kind}_${resume ? 'resumed' : 'paused'}`);
    }
    return;
  }
  const base = {
    action: 'start_demo', robot: s.robot, glove_model: s.hand_model, simulation,
    fake_glove: simulation, hardness: defaultHardness, rate: defaultRateHz,
  };
  if (simulation) {
    const data = await postSharpa({...base, hand: 'right', execute: false});
    if (data?.ok) msgEl.textContent = t(wave ? 'sharpa.wave_sim_started' : 'sharpa.msg_demo_sim_started');
    return;
  }
  if (wave && !readyForSharpaHardwareDemo(s)) return;
  const switching = Boolean(s.running_simulated);
  const heading = t(switching ? 'sharpa.confirm_real_demo_switch' : 'sharpa.confirm_real_demo_start');
  const prompt = wave ? t('sharpa.wave_confirm', {serial: s.serial, port: s.glove_port})
                      : t('sharpa.confirm_real_demo', {heading});
  if (!confirm(prompt)) return;
  setDataTarget('real');
  const identity = wave
    ? {hand: s.hand, serial: s.serial, firmware: s.firmware, pn: s.pn, glove_port: s.glove_port}
    : {hand: selectedHand, serial: selectedSerial, firmware: selectedFirmware};
  const data = await postSharpa({
    ...base, ...identity, execute: true, feedback_mode: currentFeedbackMode, replace_running: switching,
  });
  if (data?.ok) msgEl.textContent = t(wave ? 'sharpa.wave_real_started' : 'sharpa.msg_demo_real_started');
}

btnDemo?.addEventListener('click', () => demoAction(true));
btnDemoReal?.addEventListener('click', () => demoAction(false));
btnDemoStop.addEventListener('click', async () => {
  const s = lastState;
  if (btnDemoStop.hidden || btnDemoStop.disabled || sharpaBusy || !s?.running ||
      !s.demo_running || s.robot !== 'sharpa' || !s.pid || !s.sharpa_demo_supported) return;
  const data = await postSharpa({action: 'stop_demo', robot: s.robot, pid: s.pid});
  if (data?.ok && data.status?.running === false && data.status.exit_code === 0 && !data.status.last_error)
    msgEl.textContent = t('sharpa.wave_stopped');
});

for (const {gesture, button} of virtualButtons) {
  button.addEventListener('click', async () => {
    const s = lastState;
    if (button.disabled || sharpaBusy || servoHoming() || takeoverPending || !virtualInputAllowed(s)) return;
    await postSharpa({action: 'demo_axes', robot: s.robot, pid: s.pid, gesture});
    render(lastState, {recordSample: false});
  });
}

if (btnDemoHomeTakeover) {
  btnDemoHomeTakeover.addEventListener('click', async () => {
    if (!lastState?.running || lastState?.takeover || lastState?.homing_to_stop || lastState?.homing_to_takeover || lastState?.homed_hold) return;
    if (lastState?.demo_running && !lastState?.playback_paused) return;
    msgEl.textContent = t('sharpa.msg_home_takeover_req');
    const data = await postSharpa({action: 'home_takeover'});
    if (data?.ok) {
      msgEl.textContent = t('sharpa.msg_home_takeover_ok');
    }
  });
}
if (btnDemoHomeStop) {
  btnDemoHomeStop.addEventListener('click', async () => {
    if (!lastState?.demo_running || lastState?.takeover || (!lastState?.playback_paused && !lastState?.homed_hold) || lastState?.homing_to_stop || lastState?.homing_to_takeover) return;
    msgEl.textContent = t('sharpa.msg_home_stop_req');
    const data = await postSharpa({action: 'home_stop_demo'});
    if (data?.ok) {
      msgEl.textContent = t('sharpa.msg_home_stop_ok');
    }
  });
}
btnStartReal.addEventListener('click', () => {
  setDataTarget('real');
  startRealHardware({recordOutput: false});
});
function emergencyStop() {
  takeoverEpoch++;
  takeoverBtn.disabled = true;
  return postSharpa({action: 'stop', emergency: true});
}
btnStop.addEventListener('click', emergencyStop);
btnRefreshRec.addEventListener('click', () => postSharpa({action: 'refresh'}));

if (btnConnectMotorHand) {
  btnConnectMotorHand.addEventListener('click', async () => {
    sharpaBusy = true;
    msgEl.textContent = t('mh.connecting', {port: 'auto'});
    try {
      const res = await fetch('/api/v1/motorhand/connect', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({action: 'connect', port: 'auto'}),
        signal: AbortSignal.timeout(5000),
      });
      const data = await res.json().catch(() => ({}));
      if (!res.ok || !data.ok) {
        msgEl.textContent = data.error ? translateBackendText(data.error) : t('mh.connect_failed', {err: res.status});
      } else {
        msgEl.textContent = t('mh.connected_msg', {port: data.port});
        if (data.status) render(data.status);
      }
    } catch (err) {
      msgEl.textContent = t('mh.connect_failed', {err: err.message || err});
    } finally {
      sharpaBusy = false;
    }
  });
}

if (btnGlobalServoHome) {
  btnGlobalServoHome.addEventListener('click', async () => {
    const target = servoHomeTarget(lastState);
    if (!target || sharpaBusy || servoHoming()) return;
    const {robot, serial, hand, hand_model: glove_model, glove_port, pid} = lastState;
    if (target === 'dual' && !confirm(t('sharpa.servo_confirm_dual', {
      robot: getRobotUi(robot).shortLabel, serial, side: t(`sharpa.side_${hand}`),
      glove: lastState.hand_model_label || glove_model,
    }))) return;
    servoHomeRequest = 'pending';
    render(lastState, {recordSample: false});
    if (taskSwitchStatus) taskSwitchStatus.textContent = t(target === 'dual' ? 'sharpa.servo_busy_title' : 'sharpa.msg_servo_homing');
    let data;
    try {
      const session = target === 'dual' ? {glove_port, pid} : {};
      data = await postSharpa({action: 'servo_home', target, execute: true, robot, serial, hand, glove_model, ...session});
      if (target === 'dual' && data?.preflight_rejected !== true &&
          (data?.ok !== true || data.result?.ok !== true || data.result.mode !== 'dual')) {
        const error = data?.error ? translateBackendText(data.error) : msgEl.textContent;
        const warning = t('sharpa.servo_unconfirmed');
        msgEl.textContent = error?.includes(warning) ? error : [error, warning].filter(Boolean).join(' · ');
      } else if (data?.result?.message) {
        msgEl.textContent = translateBackendText(data.result.message);
      }
      if (taskSwitchStatus) taskSwitchStatus.textContent = msgEl.textContent;
    } finally {
      // 请求中断时，后台可能仍在运动。等到下一次有效状态才解除互锁。
      servoHomeRequest = data?.status ? null : 'unknown';
      render(lastState, {recordSample: false});
    }
  });
}

btnRecord.addEventListener('click', async () => {
  if (lastState?.running && lastState?.active_output) {
    await postSharpa({action: 'stop'});
    msgEl.textContent = t('sharpa.msg_rec_saved');
    return;
  }
  if (lastState?.running && lastState?.running_simulated) {
    await startSimulation({recordOutput: true, replaceRunning: true});
    return;
  }
  if (dataTarget === 'sim') {
    await startSimulation({recordOutput: true});
  } else {
    await startRealHardware({recordOutput: true});
  }
});

btnReplay.addEventListener('click', async () => {
  const ui = getRobotUi(currentRobot);
  const traj = trajSel.value;
  if (!traj) {
    msgEl.textContent = t('sharpa.msg_select_traj');
    return;
  }
  const isSim = dataTarget === 'sim';
  const promptText = t(isSim ? 'sharpa.confirm_replay_sim' : 'sharpa.confirm_replay_real', {
    robot: ui.shortLabel,
    name: traj.split('/').pop(),
  });
  if (!confirm(promptText)) {
    return;
  }
  const pn = (!isSim && currentRobot === 'sharpa')
    ? (selectedPn || lastState?.pn || (selectedHand === 'left'
      ? (lastState?.web_config?.expected_pn_left || 'WaveSE-L-01')
      : (lastState?.web_config?.expected_pn_right || 'WaveSE-R-01')))
    : '';
  await postSharpa({
    action: 'start',
    robot: currentRobot,
    mode: 'takeover',
    feedback_mode: currentFeedbackMode,
    simulation: isSim,
    fake_glove: false,
    hand: isSim ? 'right' : selectedHand,
    serial: isSim ? '' : selectedSerial,
    firmware: selectedFirmware || ui.defaultFirmware,
    pn,
    hardness: defaultHardness,
    rate: defaultRateHz,
    trajectory: traj,
    skip_glove_home: true,
    with_object: false,
    execute: true,
    feedback: true,
    replace_running: Boolean(isSim && lastState?.running_simulated),
  });
});

async function requestTakeoverChange() {
  const s = lastState;
  if (!s?.running || !s.can_takeover || !s.pid || s.robot !== currentRobot || sharpaBusy || takeoverPending || servoHoming()) return;
  if (needsDemoPause(s)) {
    msgEl.textContent = t('sharpa.msg_pause_before_space');
    return;
  }
  if (takeoverBtn.disabled) return;
  // 明确发送用户看到的目标控制权。轮询晚到、重复点击都不能反向切换。
  takeoverPending = true;
  takeoverEpoch++;
  render(s, {recordSample: false});
  try {
    const data = await postSharpa({action: 'set_takeover', takeover: !s.takeover, robot: s.robot, pid: s.pid});
    if (!data?.status) lastState = {...lastState, can_takeover: false};
  } finally {
    takeoverPending = false;
    takeoverEpoch++;
    render(lastState, {recordSample: false});
  }
}

takeoverBtn.addEventListener('click', requestTakeoverChange);

window.addEventListener('keydown', event => {
  if (event.repeat || event.ctrlKey || event.metaKey || event.altKey) return;
  if (event.key === 'Escape' && (servoHoming() || lastState?.running)) {
    event.preventDefault();
    emergencyStop();
    return;
  }
  const tag = event.target?.tagName;
  if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
  if (!lastState?.running || servoHoming()) return;
  if (event.code === 'Space' && lastState.can_takeover) {
    event.preventDefault();
    return requestTakeoverChange();
  }
});

poll();
window.addEventListener('pagehide', () => clearTimeout(timer));
