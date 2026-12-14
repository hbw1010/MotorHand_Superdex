import {RotationControl} from './rotation-control.mjs';
import {sizePreview} from './size-preview.mjs';
import {updateVrButtonState} from './vr-connect.js';
import {updateMotorHandButtonState} from './motorhand-connect.js';
import {
  TelemetryChartPanel,
  extractWristFrame,
  loadSavedViewMode,
  saveViewMode,
} from './telemetry-charts.mjs';
import {
  graspAssetLabel,
  jointLabel,
  onLangChange,
  t,
  tabletopTaskLabel,
  translateBackendText,
} from './i18n.mjs';

const panel = document.querySelector('#g4-control');
const rows = document.querySelector('#axes-body');
const tableWrap = document.querySelector('#g4-table-wrap');
const chartWrap = document.querySelector('#g4-chart-wrap');
const viewSelect = document.querySelector('#telemetry-view-select');
const feedbackStatus = document.querySelector('#feedback-state');
const timing = document.querySelector('#timing');
const calibration = document.querySelector('#calibration-state');
const commandMessage = document.querySelector('#command-message');
const cubeSettings = document.querySelector('#cube-settings');
const tabletopTaskControl = document.querySelector('#tabletop-task-control');
const tabletopTaskTabs = document.querySelector('#tabletop-task-tabs');
const cubeModeControl = document.querySelector('#cube-mode-control');
const cubeMode = document.querySelector('#cube-mode');
const resetScene = document.querySelector('#reset-scene');
const sceneMessage = document.querySelector('#scene-message');
const graspPanel = document.querySelector('#local-grasp');
const graspInputs = [...graspPanel.querySelectorAll('[data-grasp]')];
const graspKind = graspPanel.querySelector('[data-grasp="kind"]');
const rotationInput = graspPanel.querySelector('[data-grasp="angle_deg"]');
const sizeInput = graspPanel.querySelector('[data-grasp="size_mm"]');
const graspMessage = document.querySelector('#grasp-message');
const offsetPanel = document.querySelector('#wrist-offset-cal');
const offsetCurrent = document.querySelector('#offset-cal-current');
const offsetStart = document.querySelector('#offset-cal-start');
const offsetCancel = document.querySelector('#offset-cal-cancel');
const offsetReset = document.querySelector('#offset-cal-reset');
const offsetStatus = document.querySelector('#offset-cal-status');
const taskTabs = document.querySelector('#task-tabs');
const taskButtons = taskTabs ? Array.from(taskTabs.querySelectorAll('[data-task]')) : [];
const handModelTabs = document.querySelector('#hand-model-tabs');
const handModelButtons = handModelTabs ? Array.from(handModelTabs.querySelectorAll('[data-hand-model]')) : [];
const taskSwitchStatus = document.querySelector('#task-switch-status');
const demoAxesPanel = document.querySelector('#demo-axes-panel');
const demoAxesTitle = document.querySelector('#demo-axes-title');
const demoAxesMode = document.querySelector('#demo-axes-mode');
const demoAxesGrid = document.querySelector('#demo-axes-grid');
const demoPresetButtons = demoAxesPanel ? Array.from(demoAxesPanel.querySelectorAll('[data-demo-preset]')) : [];
const buttons = Array.from(document.querySelectorAll('[data-control]'));
let busy = false, timer = 0;
let sceneRevision;
let loadedTask = null, switchingToTask = null;
let loadedHandModel = null, switchingToHandModel = null;
let switchingTabletopTask = null;
let tabletopTaskKey = '';
let tabletopTasksCatalog = [];
let graspAssetsCatalog = [];
let demoAxesDof = 0;
let demoAxisInputs = [];
let demoAxesJoints = [];
let demoAxesValues = [];
let demoAxesSendTimer = 0;
let switchingObject = false;
let sizeCancelled = false;
let sizeCommit = Promise.resolve();
let lastControlState = null;
let lastSceneNotice = null;
let telemetryViewMode = loadSavedViewMode();
const chartPanel = chartWrap ? new TelemetryChartPanel(chartWrap) : null;

function applyTelemetryViewMode(mode, {persist = true} = {}) {
  const next = (mode === 'angles' || mode === 'force') ? mode : 'table';
  telemetryViewMode = next;
  if (persist) saveViewMode(next);
  if (viewSelect && viewSelect.value !== next) viewSelect.value = next;
  const showChart = next !== 'table';
  if (tableWrap) tableWrap.hidden = showChart;
  if (chartWrap) chartWrap.hidden = !showChart;
  if (chartPanel && showChart) {
    chartPanel.setMode(next);
  } else if (lastControlState) {
    show(lastControlState, {recordSample: false});
  }
}

if (viewSelect) {
  viewSelect.addEventListener('change', () => applyTelemetryViewMode(viewSelect.value));
}
applyTelemetryViewMode(telemetryViewMode, {persist: false});

const rotation = new RotationControl((kind, angle) => postCommand(
  {action: 'configure_grasp', expected_kind: kind, values: {angle_deg: angle}}, graspMessage));

const number = (value, digits) => Number.isFinite(value) ? value.toFixed(digits) : '—';
// 仅用于表格显示换算（不改动底层控制）：1 MIT 名义单位 ≈ 0.01 N·m = 10 mN·m。
const NOMINAL_TO_MNM = 10;
const nominalMnm = (value, digits = 1) => Number.isFinite(value) ? (value * NOMINAL_TO_MNM).toFixed(digits) : '—';

function renderSceneNotice() {
  if (!sceneMessage || !lastSceneNotice) return;
  if (lastSceneNotice.kind === 'switching') {
    sceneMessage.textContent = t('g4.switching_tabletop', {
      label: tabletopTaskLabel(lastSceneNotice.id, lastSceneNotice.fallback),
    });
  } else if (lastSceneNotice.kind === 'switched') {
    sceneMessage.textContent = t('g4.switched_tabletop', {
      label: tabletopTaskLabel(lastSceneNotice.id, lastSceneNotice.fallback),
    });
  } else if (lastSceneNotice.kind === 'reset') {
    sceneMessage.textContent = t('g4.scene_reset_done');
  }
}

function refreshGraspAssetLabels() {
  if (!graspKind) return;
  for (const opt of graspKind.options) {
    if (opt.value === 'none') {
      opt.textContent = t('grasp.none');
    } else {
      const meta = graspAssetsCatalog.find(item => item.kind === opt.value);
      opt.textContent = graspAssetLabel(opt.value, meta?.label || opt.textContent);
    }
  }
}

function refreshTabletopTaskLabels() {
  if (!tabletopTaskTabs) return;
  for (const btn of tabletopTaskTabs.querySelectorAll('[data-tabletop-task]')) {
    const id = btn.dataset.tabletopTask;
    const meta = tabletopTasksCatalog.find(item => item.id === id);
    btn.textContent = tabletopTaskLabel(id, meta?.label || btn.textContent);
  }
}

function refreshDemoAxisLabels() {
  for (let i = 0; i < demoAxisInputs.length; i++) {
    const {title} = demoAxisInputs[i];
    if (title) {
      title.textContent = `J${i + 1} · ${jointLabel(demoAxesJoints[i] || `J${i + 1}`)}`;
    }
  }
}

onLangChange(() => {
  refreshGraspAssetLabels();
  refreshTabletopTaskLabels();
  refreshDemoAxisLabels();
  renderSceneNotice();
  if (chartPanel) {
    chartPanel.updateLabels();
    chartPanel.render();
  }
  if (lastControlState) show(lastControlState, {recordSample: false});
});

function tracks(state) {
  if (state.diagnostic_stale) {
    return t('g4.tracks_stale', {ms: number(state.snapshot_age_ms, 0)});
  }
  const dof = state.dof ?? 12;
  const modelLabel = state.hand_model === '16dof' ? '16-DOF' : '12-DOF (VE40)';
  const wristLabel = translateBackendText(state.wrist ?? '等待定位');
  return [
    `${modelLabel}`,
    t(state.demo ? 'g4.tracks_axes_demo' : 'g4.tracks_axes_online', {online: state.online ?? 0, dof}),
    wristLabel,
    t('g4.tracks_sample', {ms: number(state.motor_ms, 0)}),
    t('g4.tracks_sim_use', {ms: number(state.applied_ms, 0)}),
    t('g4.tracks_contact', {ms: number(state.contact_ms, 0)}),
    state.fixed_wrist ? translateBackendText('固定腕部') : t('g4.tracks_pose', {ms: number(state.wrist_ms, 0)}),
    t('g4.tracks_max_err', {err: number(state.max_angle_error_rad, 3)}),
  ].join(' · ');
}

function graspValue(input) {
  const key = input.dataset.grasp;
  const out = graspPanel.querySelector(`[data-value="${key}"]`);
  if (out) out.textContent = input.value + (key === 'size_mm' ? ' mm' : key === 'angle_deg' ? '°' : '');
}

function showGrasp(state) {
  const grasp = state.grasp;
  graspPanel.hidden = !grasp;
  if (!grasp) {
    sizePreview.clear();
    return;
  }
  sizePreview.controlSnapshot(grasp);
  document.querySelector('#grasp-clearance').hidden = !grasp.awaiting_hand_clearance;
  if (state.grasp_assets?.length) {
    graspAssetsCatalog = state.grasp_assets;
    if (graspKind.options.length <= 1) {
      for (const {kind, label} of state.grasp_assets) {
        graspKind.append(new Option(graspAssetLabel(kind, label), kind));
      }
    }
  }
  const noObject = grasp.kind === 'none';
  for (const input of graspInputs) {
    const key = input.dataset.grasp;
    input.disabled = busy || switchingObject || state.calibrating || (noObject && key !== 'kind');
    if (busy || switchingObject || input.matches(':active')) continue;
    const value = grasp[key];
    if (input === rotationInput && rotation.waitingForEcho(grasp.kind, value)) continue;
    if (input === sizeInput && sizePreview.target) continue;
    if (input.type === 'checkbox') input.checked = value;
    else input.value = value;
    graspValue(input);
  }
}

function fmtOffsetMm(vec) {
  if (!Array.isArray(vec) || vec.length !== 3) return '—';
  const f = v => `${v >= 0 ? '+' : ''}${(v * 1000).toFixed(1)}`;
  return `(${f(vec[0])}, ${f(vec[1])}, ${f(vec[2])}) mm`;
}

function showWristOffset(state) {
  if (!offsetPanel) return;
  const cal = state.wrist_offset;
  offsetPanel.hidden = Boolean(state.fixed_wrist || !cal);
  if (offsetPanel.hidden) return;
  const badge = cal.calibrated_6dof
    ? t('cal.badge_6dof', {offset: fmtOffsetMm(cal.offset_m)})
    : t('cal.badge_uncal', {offset: fmtOffsetMm(cal.offset_m)});
  offsetCurrent.textContent = t('cal.current_prefix', {badge});
  const active = Boolean(cal.overlay_active);
  offsetStart.hidden = active;
  offsetCancel.hidden = !active;
  offsetStart.disabled = busy || state.calibrating;
  offsetCancel.disabled = busy || !active;
  offsetReset.disabled = busy || active;
  if (active) {
    offsetStatus.textContent = t('cal.status_active');
  } else if (cal.message) {
    offsetStatus.textContent = translateBackendText(cal.message);
  } else {
    offsetStatus.textContent = t('cal.status_idle');
  }
}

function showTaskTabs(state) {
  if (!taskTabs) return;
  const tasks = state.available_tasks;
  const current = state.task;
  taskTabs.hidden = !Array.isArray(tasks) || tasks.length < 2;
  if (taskTabs.hidden) return;
  if (!loadedTask && current) loadedTask = current;
  if (switchingToTask && current === switchingToTask) {
    window.location.replace(`${window.location.pathname}?t=${Date.now()}`);
    return;
  }
  if (!switchingToTask && loadedTask && current && current !== loadedTask) {
    window.location.replace(`${window.location.pathname}?t=${Date.now()}`);
    return;
  }
  for (const btn of taskButtons) {
    const taskId = btn.dataset.task;
    btn.hidden = !tasks.includes(taskId);
    btn.setAttribute('aria-pressed', String(taskId === (switchingToTask ?? current)));
    btn.disabled = busy || Boolean(switchingToTask) || state.calibrating;
  }
  if (!switchingToTask && taskSwitchStatus) taskSwitchStatus.textContent = '';
}

function showHandModelTabs(state) {
  if (!handModelTabs) return;
  const current = state.hand_model || '16dof';
  const rawModels = Array.isArray(state.available_hand_models) ? state.available_hand_models : ['16dof'];
  const models = rawModels.map(item => (typeof item === 'string' ? item : item?.id)).filter(Boolean);
  handModelTabs.hidden = handModelButtons.length === 0;
  if (!loadedHandModel && current) loadedHandModel = current;
  if (switchingToHandModel && current === switchingToHandModel) {
    window.location.replace(`${window.location.pathname}?m=${current}&t=${Date.now()}`);
    return;
  }
  if (!switchingToHandModel && loadedHandModel && current && current !== loadedHandModel) {
    window.location.replace(`${window.location.pathname}?m=${current}&t=${Date.now()}`);
    return;
  }
  for (const btn of handModelButtons) {
    const m = btn.dataset.handModel;
    btn.hidden = !models.includes(m);
    btn.setAttribute('aria-pressed', String(m === (switchingToHandModel ?? current)));
    btn.disabled = busy || Boolean(switchingToTask) || Boolean(switchingToHandModel) || state.calibrating;
  }
}

async function sendDemoAxes(active, values) {
  try {
    await fetch('/api/v1/demo-axes', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(active ? {active: true, values} : {active: false}),
      signal: AbortSignal.timeout(1200),
    });
  } catch {
    // ignore transient poll overlap
  }
}

function scheduleDemoAxesSend() {
  clearTimeout(demoAxesSendTimer);
  demoAxesSendTimer = setTimeout(() => sendDemoAxes(true, [...demoAxesValues]), 25);
}

function buildDemoPreset(name, dof) {
  const v = new Array(dof).fill(0);
  if (name === 'open') return v;
  if (name === 'fist') {
    const base = [0.65, 0.90, 0.65, 0.70, 1.05, 1.05, 1.05, 1.05, 1.05, 1.05, 1.05, 1.05];
    for (let i = 0; i < 12; i++) v[i] = base[i];
    return v;
  }
  if (name === 'spread_out' && dof === 16) {
    v[12] = 0.30; v[13] = 0.10; v[14] = -0.10; v[15] = -0.30;
    return v;
  }
  if (name === 'spread_in' && dof === 16) {
    v[12] = -0.18; v[13] = -0.04; v[14] = 0.06; v[15] = 0.18;
    return v;
  }
  if (name === 'pinch_index') {
    v[0] = 0.75; v[1] = 0.95; v[2] = 0.55; v[3] = 0.45; v[4] = 0.95; v[5] = 0.85;
    return v;
  }
  if (name === 'pinch_middle') {
    v[0] = 0.90; v[1] = 1.15; v[2] = 0.65; v[3] = 0.55; v[6] = 1.00; v[7] = 0.90;
    return v;
  }
  return v;
}

function showDemoAxes(state) {
  if (!demoAxesPanel) return;
  const dof = state.dof ?? 12;
  const visible = Boolean(state.demo);
  demoAxesPanel.hidden = !visible;
  if (!visible) return;
  if (demoAxesTitle) {
    demoAxesTitle.textContent = t(dof === 16 ? 'demo.title_16' : 'demo.title_12');
  }
  for (const btn of demoPresetButtons) {
    btn.hidden = btn.dataset['16Only'] === '1' && dof !== 16;
    if (btn.dataset.demoPreset === 'auto') {
      btn.classList.toggle('active', !state.demo_axes_active);
    }
  }
  if (demoAxesMode) {
    demoAxesMode.textContent = t(state.demo_axes_active ? 'demo.mode_manual' : 'demo.mode_auto');
    demoAxesMode.style.color = state.demo_axes_active ? '#8fe7cf' : '#a6bfce';
  }
  const limits = Array.isArray(state.demo_axes_limits) && state.demo_axes_limits.length === dof
    ? state.demo_axes_limits
    : Array.from({length: dof}, (_, i) => (i >= 12 ? [-0.61, 0.61] : [0, 1.57]));
  const joints = Array.isArray(state.demo_axes_joints) && state.demo_axes_joints.length === dof
    ? state.demo_axes_joints
    : Array.from({length: dof}, (_, i) => `J${i + 1}`);
  demoAxesJoints = joints;
  if (demoAxesDof !== dof) {
    demoAxesDof = dof;
    demoAxesValues = new Array(dof).fill(0);
    demoAxisInputs = [];
    demoAxesGrid.replaceChildren();
    for (let i = 0; i < dof; i++) {
      const [lo, hi] = limits[i];
      const item = document.createElement('div');
      item.className = `demo-axis-item${i >= 12 ? ' abd-axis' : ''}`;
      const head = document.createElement('div');
      head.className = 'demo-axis-head';
      const title = document.createElement('strong');
      title.textContent = `J${i + 1} · ${jointLabel(joints[i])}`;
      const out = document.createElement('output');
      out.textContent = '0.0°';
      head.append(title, out);
      const input = document.createElement('input');
      input.type = 'range';
      input.min = String(lo);
      input.max = String(hi);
      input.step = '0.01';
      input.value = '0';
      input.addEventListener('input', () => {
        const val = Number(input.value);
        demoAxesValues[i] = val;
        out.textContent = `${(val * 180 / Math.PI).toFixed(1)}°`;
        scheduleDemoAxesSend();
      });
      item.append(head, input);
      demoAxesGrid.append(item);
      demoAxisInputs.push({input, out, title, lo, hi});
    }
  }
  const srcVals = state.demo_axes_active && Array.isArray(state.demo_axes)
    ? state.demo_axes
    : (Array.isArray(state.rows) ? state.rows.map(r => r.input_rad) : []);
  for (let i = 0; i < demoAxisInputs.length; i++) {
    const {input, out} = demoAxisInputs[i];
    if (input.matches(':active')) continue;
    const val = Number.isFinite(srcVals[i]) ? srcVals[i] : 0;
    demoAxesValues[i] = val;
    input.value = String(val);
    out.textContent = `${(val * 180 / Math.PI).toFixed(1)}°`;
  }
}

function showTabletopTasks(state) {
  if (!tabletopTaskControl || !tabletopTaskTabs) return;
  const tasks = Array.isArray(state.tabletop_tasks) ? state.tabletop_tasks : [];
  tabletopTasksCatalog = tasks;
  tabletopTaskControl.hidden = tasks.length <= 1;
  if (tasks.length <= 1) return;
  const key = tasks.map(item => `${item.id}:${item.label}`).join('|');
  if (key !== tabletopTaskKey) {
    tabletopTaskKey = key;
    tabletopTaskTabs.replaceChildren();
    for (const item of tasks) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'tabletop-task-tab';
      btn.dataset.tabletopTask = item.id;
      btn.textContent = tabletopTaskLabel(item.id, item.label);
      btn.addEventListener('click', async () => {
        if (busy || switchingTabletopTask || btn.disabled) return;
        if (btn.getAttribute('aria-pressed') === 'true') return;
        switchingTabletopTask = item.id;
        lastSceneNotice = {kind: 'switching', id: item.id, fallback: item.label};
        renderSceneNotice();
        for (const b of tabletopTaskTabs.querySelectorAll('[data-tabletop-task]')) {
          b.disabled = true;
          b.setAttribute('aria-pressed', String(b.dataset.tabletopTask === item.id));
        }
        const ok = await submit({action: 'set_tabletop_task', task: item.id}, sceneMessage);
        if (!ok) {
          switchingTabletopTask = null;
          lastSceneNotice = null;
        }
      });
      tabletopTaskTabs.append(btn);
    }
  }
  const active = state.tabletop_task || tasks[0].id;
  if (switchingTabletopTask && active === switchingTabletopTask) {
    switchingTabletopTask = null;
    lastSceneNotice = {kind: 'switched', id: active, fallback: state.tabletop_task_label || active};
    renderSceneNotice();
  }
  for (const btn of tabletopTaskTabs.querySelectorAll('[data-tabletop-task]')) {
    const id = btn.dataset.tabletopTask;
    btn.setAttribute('aria-pressed', String(id === (switchingTabletopTask ?? active)));
    btn.disabled = busy || Boolean(switchingTabletopTask) || state.calibrating;
  }
}

function show(state, {recordSample = true} = {}) {
  lastControlState = state;
  showTaskTabs(state);
  showHandModelTabs(state);
  showTabletopTasks(state);
  showDemoAxes(state);
  updateVrButtonState(state);
  updateMotorHandButtonState(state);
  const canReset = state.scene_revision !== undefined;
  const hasTabletopTasks = Array.isArray(state.tabletop_tasks) && state.tabletop_tasks.length > 0;
  cubeSettings.hidden = !state.cube_mode && !canReset && !hasTabletopTasks;
  cubeModeControl.hidden = !state.cube_mode;
  if (!busy && state.cube_mode) cubeMode.value = state.cube_mode;
  cubeMode.disabled = busy || !state.cube_mode || state.calibrating;
  resetScene.disabled = busy || !canReset || Boolean(switchingTabletopTask) || state.calibrating;
  if (sceneRevision !== undefined && canReset && state.scene_revision > sceneRevision && !switchingTabletopTask) {
    if (!hasTabletopTasks || lastSceneNotice?.kind !== 'switched') {
      lastSceneNotice = {kind: 'reset'};
      renderSceneNotice();
    }
  }
  sceneRevision = state.scene_revision;
  timing.textContent = tracks(state);
  showWristOffset(state);
  showGrasp(state);
  const mode = state.diagnostic_stale
    ? t('g4.mode_stale')
    : state.feedback_rearm_required
      ? t('g4.mode_rearm')
      : state.servo_homing
        ? t('g4.mode_homing')
        : state.active
          ? t('g4.mode_active')
          : state.requested
            ? t('g4.mode_standby')
            : t('g4.mode_off');
  const lastPause = state.last_feedback_interruption
    ? t('g4.interruption_tag', {
      n: state.feedback_interruptions,
      reason: translateBackendText(state.last_feedback_interruption),
    })
    : '';
  const handoff = state.feedback_handoffs
    ? t('g4.handoff_tag', {
      n: state.feedback_handoffs,
      ms: number(state.last_feedback_handoff_ms, 1),
    })
    : '';
  const fbMsg = state.feedback_message ? translateBackendText(state.feedback_message) : t('g4.waiting_proc');
  feedbackStatus.textContent = state.diagnostic_stale ? mode : `${mode} · ${fbMsg}${lastPause}${handoff}`;
  feedbackStatus.dataset.active = state.active ? 'yes' : 'no';
  calibration.textContent = state.demo
    ? t('g4.cal_demo')
    : state.homing
      ? t('g4.cal_homing')
      : state.calibrating
        ? t('g4.cal_zeroing')
        : state.zero_error
          ? t('g4.cal_error', {err: translateBackendText(state.zero_error)})
          : state.calibrated
            ? t('g4.cal_done')
            : t('g4.cal_pending');
  calibration.title = state.zero_path ?? '';
  if (telemetryViewMode === 'table') {
    const contents = (state.rows ?? []).map(row => {
      const tr = document.createElement('tr');
      const cells = [
        row.id, row.joint, number(row.raw_deg, 2), number(row.input_rad, 4),
        number(row.contact_input_rad, 4), number(row.sim_rad, 4), number(row.sim_minus_input_rad, 4),
        number(row.contact_motor_nm, 3), nominalMnm(row.position_motor_nm, 1),
        nominalMnm(row.nominal_nm, 1),
        nominalMnm(row.sent_motor_nm, 1), number(row.current_a, 3),
        number(row.age_ms, 1), translateBackendText(row.state),
      ];
      for (const value of cells) {
        const td = document.createElement('td');
        td.textContent = value;
        tr.append(td);
      }
      return tr;
    });
    rows.replaceChildren(...contents);
  }
  if (chartPanel && Array.isArray(state.rows) && state.rows.length) {
    if (recordSample) {
      chartPanel.pushSample(performance.now(), extractWristFrame(state));
    }
    if (telemetryViewMode !== 'table') {
      chartPanel.render();
    }
  }
  for (const button of buttons) {
    const action = button.dataset.control;
    if (action === 'align') {
      button.hidden = Boolean(state.fixed_wrist);
    }
    if (action === 'servo_home') {
      const homingNow = Boolean(state.servo_homing);
      button.dataset.active = homingNow ? 'yes' : 'no';
      button.textContent = t(homingNow ? 'btn.servo_home_stop' : 'btn.servo_home');
      button.disabled = busy || state.calibrating || state.homing || state.demo ||
        !state.transport_online || !state.calibrated || state.diagnostic_stale;
      continue;
    }
    button.disabled = busy || (state.calibrating && !(action === 'disable' && state.homing)) ||
      (action === 'enable' && (!state.can_feedback || state.requested || state.diagnostic_stale)) ||
      (action === 'disable' && !(state.requested || state.active || state.homing || state.servo_homing || state.diagnostic_stale)) ||
      (action === 'align' && !state.can_align) ||
      ((action === 'zero' || action === 'home') && state.can_zero === false);
  }
}

async function poll() {
  try {
    const response = await fetch('/api/v1/control', {signal:AbortSignal.timeout(900)});
    if (!response.ok) throw Error(response.status);
    show(await response.json());
  } catch {
    if (switchingToTask || switchingToHandModel) {
      if (taskSwitchStatus) {
        taskSwitchStatus.textContent = t(switchingToHandModel ? 'g4.switching_model_rebuild' : 'g4.loading_scene');
      }
    } else {
      feedbackStatus.textContent = t('g4.conn_lost');
      feedbackStatus.dataset.active = 'no';
    }
    for (const button of buttons) button.disabled = true;
    if (switchingToTask || switchingToHandModel) {
      for (const btn of taskButtons) btn.disabled = true;
    } else if (taskTabs && taskButtons.length) {
      taskTabs.hidden = false;
      for (const btn of taskButtons) {
        btn.hidden = false;
        btn.disabled = false;
      }
    }
    for (const btn of handModelButtons) btn.disabled = true;
    cubeMode.disabled = resetScene.disabled = true;
    for (const input of graspInputs) input.disabled = true;
  } finally {
    const pollMs = (switchingToTask || switchingToHandModel)
      ? 220
      : (document.visibilityState === 'hidden' ? 650 : (telemetryViewMode === 'table' ? 220 : 80));
    timer = setTimeout(poll, pollMs);
  }
}

async function postCommand(command, message) {
  message.textContent = '';
  try {
    const reply = await fetch('/api/v1/control', {
      method: 'POST', headers: {'Content-Type':'application/json'},
      body: JSON.stringify(command), signal:AbortSignal.timeout(1200),
    });
    if (!reply.ok) throw Error(reply.status);
    return true;
  } catch {
    message.textContent = t('g4.cmd_failed');
    return false;
  }
}

async function submit(command, message) {
  busy = true;
  for (const button of buttons) button.disabled = true;
  cubeMode.disabled = resetScene.disabled = true;
  try {
    return await postCommand(command, message);
  } finally {
    busy = false;
  }
}

for (const button of buttons) {
  button.addEventListener('click', () => {
    const action = button.dataset.control;
    if (action === 'zero' && !confirm(t('g4.confirm_zero'))) return;
    if (action === 'home' && !confirm(t('g4.confirm_home'))) return;
    submit({action}, commandMessage);
  });
}
cubeMode.addEventListener('change', () => submit({action:'cube_mode', mode:cubeMode.value}, sceneMessage));
resetScene.addEventListener('click', () => {
  lastSceneNotice = null;
  submit({action:'reset_scene'}, sceneMessage);
});
for (const input of graspInputs) {
  input.addEventListener('input', () => {
    graspValue(input);
    if (input === rotationInput && !switchingObject) rotation.update(graspKind.value, Number(input.value));
    if (input === sizeInput && !switchingObject && !sizeCancelled) sizePreview.update(graspKind.value, Number(input.value));
  });
  input.addEventListener('change', async () => {
    const value = input.type === 'checkbox' ? input.checked : input.type === 'range' ? Number(input.value) : input.value;
    if (input === rotationInput) {
      if (!switchingObject) rotation.update(graspKind.value, value, true);
      return;
    }
    const command = {action: 'configure_grasp', values: {[input.dataset.grasp]: value}};
    if (input === sizeInput) {
      if (switchingObject || sizeCancelled) return;
      const target = sizePreview.update(graspKind.value, value);
      sizeCommit = sizeCommit.then(async () => {
        if (sizePreview.target !== target) return;
        const ok = await submit({...command, expected_kind: target.kind}, graspMessage);
        sizePreview.submitted(target, ok);
      });
      return;
    }
    if (input !== graspKind) {
      await submit(command, graspMessage);
      return;
    }
    switchingObject = true;
    sizePreview.clear();
    rotationInput.disabled = graspKind.disabled = true;
    try {
      await Promise.all([rotation.cancel(), sizeCommit]);
      await submit(command, graspMessage);
    } finally {
      switchingObject = false;
    }
  });
}
sizeInput.addEventListener('pointerdown', () => { sizeCancelled = false; });
sizeInput.addEventListener('pointercancel', () => {
  sizeCancelled = true;
  sizePreview.clear();
});
sizeInput.addEventListener('keydown', event => {
  sizeCancelled = event.key === 'Escape';
  if (sizeCancelled) sizePreview.clear();
});
if (offsetPanel) {
  offsetStart.addEventListener('click', () => submit({action: 'start_overlay_cal'}, offsetStatus));
  offsetCancel.addEventListener('click', () => submit({action: 'cancel_overlay_cal'}, offsetStatus));
  offsetReset.addEventListener('click', () => submit({action: 'reset_offset_cal', auto_save: true}, offsetStatus));
}
for (const btn of taskButtons) {
  btn.addEventListener('click', async () => {
    const target = btn.dataset.task;
    if (!target || target === loadedTask || switchingToTask || switchingToHandModel) return;
    switchingToTask = target;
    for (const b of taskButtons) {
      b.disabled = true;
      b.setAttribute('aria-pressed', String(b.dataset.task === target));
    }
    if (taskSwitchStatus) taskSwitchStatus.textContent = t('g4.switching_task', {label: btn.textContent});
    const ok = await postCommand({action: 'switch_task', task: target}, taskSwitchStatus ?? commandMessage);
    if (!ok) {
      switchingToTask = null;
      for (const b of taskButtons) b.disabled = false;
    }
  });
}

for (const btn of handModelButtons) {
  btn.addEventListener('click', async () => {
    const target = btn.dataset.handModel;
    if (!target || target === loadedHandModel || switchingToHandModel || switchingToTask) return;
    switchingToHandModel = target;
    for (const b of handModelButtons) {
      b.disabled = true;
      b.setAttribute('aria-pressed', String(b.dataset.handModel === target));
    }
    if (taskSwitchStatus) taskSwitchStatus.textContent = t('g4.switching_model', {label: btn.textContent});
    try {
      const reply = await fetch('/api/v1/hand-model', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({hand_model: target}),
        signal: AbortSignal.timeout(4000),
      });
      if (!reply.ok) throw Error(reply.status);
    } catch {
      switchingToHandModel = null;
      if (taskSwitchStatus) taskSwitchStatus.textContent = t('g4.model_switch_failed');
      for (const b of handModelButtons) b.disabled = false;
    }
  });
}

for (const btn of demoPresetButtons) {
  btn.addEventListener('click', async () => {
    const preset = btn.dataset.demoPreset;
    if (preset === 'auto') {
      await sendDemoAxes(false, null);
      return;
    }
    const dof = demoAxesDof || 12;
    const vals = buildDemoPreset(preset, dof);
    for (let i = 0; i < demoAxisInputs.length; i++) {
      const {input, out, lo, hi} = demoAxisInputs[i];
      const clamped = Math.max(lo, Math.min(hi, vals[i]));
      demoAxesValues[i] = clamped;
      input.value = String(clamped);
      out.textContent = `${(clamped * 180 / Math.PI).toFixed(1)}°`;
    }
    await sendDemoAxes(true, [...demoAxesValues]);
  });
}

window.addEventListener('keydown', event => {
  if (event.repeat || event.ctrlKey || event.metaKey || event.altKey) return;
  const tag = event.target?.tagName;
  if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
  if (event.key === 'f' || event.key === 'F') {
    event.preventDefault();
    submit({action: 'toggle_feedback'}, commandMessage);
  } else if (event.code === 'Space') {
    event.preventDefault();
    submit({action: 'disable'}, commandMessage);
  } else if ((event.key === 'r' || event.key === 'R') && !resetScene.disabled) {
    event.preventDefault();
    lastSceneNotice = null;
    submit({action: 'reset_scene'}, sceneMessage);
  }
});

if (panel) poll();
window.addEventListener('pagehide', () => {
  clearTimeout(timer);
  rotation.cancel();
  sizePreview.clear();
});
