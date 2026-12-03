import {RotationControl} from './rotation-control.mjs';
import {sizePreview} from './size-preview.mjs';
import {updateVrButtonState} from './vr-connect.js';

const panel = document.querySelector('#g4-control');
const rows = document.querySelector('#axes-body');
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
let demoAxesDof = 0;
let demoAxisInputs = [];
let demoAxesValues = [];
let demoAxesSendTimer = 0;
let switchingObject = false;
let sizeCancelled = false;
let sizeCommit = Promise.resolve();

const JOINT_LABELS = {
  thumb_cmc_flex: '拇指腕掌屈伸', thumb_cmc_abd: '拇指腕掌外展', thumb_mcp: '拇指掌指', thumb_ip: '拇指指间',
  index_mcp_flex: '食指掌指屈伸', index_pip: '食指近端联动', middle_mcp_flex: '中指掌指屈伸', middle_pip: '中指近端联动',
  ring_mcp_flex: '无名指掌指屈伸', ring_pip: '无名指近端联动', pinky_mcp_flex: '小指掌指屈伸', pinky_pip: '小指近端联动',
  index_mcp_abd: '食指侧摆', middle_mcp_abd: '中指侧摆', ring_mcp_abd: '无名指侧摆', pinky_mcp_abd: '小指侧摆',
};

const rotation = new RotationControl((kind, angle) => postCommand(
  {action: 'configure_grasp', expected_kind: kind, values: {angle_deg: angle}}, graspMessage));

const number = (value, digits) => Number.isFinite(value) ? value.toFixed(digits) : '—';

function tracks(state) {
  if (state.diagnostic_stale) return `等待新控制快照 · 上次采样 ${number(state.snapshot_age_ms, 0)} ms 前`;
  const dof = state.dof ?? 12;
  const modelLabel = state.hand_model === '16dof' ? '16-DOF' : '12-DOF (VE40)';
  return [
    `${modelLabel}`,
    `${state.online ?? 0}/${dof} ${state.demo ? '轴演示' : '轴在线'}`,
    state.wrist ?? '等待定位',
    `采集 ${number(state.motor_ms, 0)} ms`,
    `仿真使用 ${number(state.applied_ms, 0)} ms`,
    `接触帧 ${number(state.contact_ms, 0)} ms`,
    state.fixed_wrist ? '固定腕部' : `定位 ${number(state.wrist_ms, 0)} ms`,
    `同帧最大角差 ${number(state.max_angle_error_rad, 3)} rad`,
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
  if (state.grasp_assets?.length && graspKind.options.length <= 1) {
    for (const {kind, label} of state.grasp_assets) graspKind.append(new Option(label, kind));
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
  const badge = cal.calibrated_6dof ? `6DoF 已标定 · 杆臂 ${fmtOffsetMm(cal.offset_m)}` : `未标定 · 偏移 ${fmtOffsetMm(cal.offset_m)}`;
  offsetCurrent.textContent = `当前：${badge}`;
  const active = Boolean(cal.overlay_active);
  offsetStart.hidden = active;
  offsetCancel.hidden = !active;
  offsetStart.disabled = busy || state.calibrating;
  offsetCancel.disabled = busy || !active;
  offsetReset.disabled = busy || active;
  if (active) {
    offsetStatus.textContent = '虚实重合标定中：在头显里把真实右手手套伸进眼前虚拟手重合，按【左手扳机 / X 键】确认并自动保存（【左手侧握】重摆位置，【左手 Y】取消）。';
  } else if (cal.message) {
    offsetStatus.textContent = cal.message;
  } else {
    offsetStatus.textContent = '全程在头显内用左手柄完成：未标定时进入头显自动触发，或随时按【左手 X / 侧握】重标。';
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
    const t = btn.dataset.task;
    btn.hidden = !tasks.includes(t);
    btn.setAttribute('aria-pressed', String(t === (switchingToTask ?? current)));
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
    demoAxesTitle.textContent = dof === 16
      ? '全 16 轴交互仿真控制（含 J13–J16 四指侧摆 · 无硬件测试）'
      : '全 12 轴交互仿真控制（无硬件测试）';
  }
  for (const btn of demoPresetButtons) {
    btn.hidden = btn.dataset['16Only'] === '1' && dof !== 16;
    if (btn.dataset.demoPreset === 'auto') {
      btn.classList.toggle('active', !state.demo_axes_active);
    }
  }
  if (demoAxesMode) {
    demoAxesMode.textContent = state.demo_axes_active ? '手动全轴控制中' : '自动演示波形中';
    demoAxesMode.style.color = state.demo_axes_active ? '#8fe7cf' : '#a6bfce';
  }
  const limits = Array.isArray(state.demo_axes_limits) && state.demo_axes_limits.length === dof
    ? state.demo_axes_limits
    : Array.from({length: dof}, (_, i) => (i >= 12 ? [-0.61, 0.61] : [0, 1.57]));
  const joints = Array.isArray(state.demo_axes_joints) && state.demo_axes_joints.length === dof
    ? state.demo_axes_joints
    : Array.from({length: dof}, (_, i) => `J${i + 1}`);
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
      title.textContent = `J${i + 1} · ${JOINT_LABELS[joints[i]] || joints[i]}`;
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
      demoAxisInputs.push({input, out, lo, hi});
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
  tabletopTaskControl.hidden = tasks.length <= 1;
  if (tasks.length <= 1) return;
  const key = tasks.map(t => `${t.id}:${t.label}`).join('|');
  if (key !== tabletopTaskKey) {
    tabletopTaskKey = key;
    tabletopTaskTabs.replaceChildren();
    for (const item of tasks) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'tabletop-task-tab';
      btn.dataset.tabletopTask = item.id;
      btn.textContent = item.label;
      btn.addEventListener('click', async () => {
        if (busy || switchingTabletopTask || btn.disabled) return;
        if (btn.getAttribute('aria-pressed') === 'true') return;
        switchingTabletopTask = item.id;
        sceneMessage.textContent = `正在切换至「${item.label}」…`;
        for (const b of tabletopTaskTabs.querySelectorAll('[data-tabletop-task]')) {
          b.disabled = true;
          b.setAttribute('aria-pressed', String(b.dataset.tabletopTask === item.id));
        }
        const ok = await submit({action: 'set_tabletop_task', task: item.id}, sceneMessage);
        if (!ok) {
          switchingTabletopTask = null;
        }
      });
      tabletopTaskTabs.append(btn);
    }
  }
  const active = state.tabletop_task || tasks[0].id;
  if (switchingTabletopTask && active === switchingTabletopTask) {
    switchingTabletopTask = null;
    sceneMessage.textContent = `已切换至「${state.tabletop_task_label || active}」`;
  }
  for (const btn of tabletopTaskTabs.querySelectorAll('[data-tabletop-task]')) {
    const id = btn.dataset.tabletopTask;
    btn.setAttribute('aria-pressed', String(id === (switchingTabletopTask ?? active)));
    btn.disabled = busy || Boolean(switchingTabletopTask) || state.calibrating;
  }
}

function show(state) {
  showTaskTabs(state);
  showHandModelTabs(state);
  showTabletopTasks(state);
  showDemoAxes(state);
  updateVrButtonState(state);
  const canReset = state.scene_revision !== undefined;
  const hasTabletopTasks = Array.isArray(state.tabletop_tasks) && state.tabletop_tasks.length > 0;
  cubeSettings.hidden = !state.cube_mode && !canReset && !hasTabletopTasks;
  cubeModeControl.hidden = !state.cube_mode;
  if (!busy && state.cube_mode) cubeMode.value = state.cube_mode;
  cubeMode.disabled = busy || !state.cube_mode || state.calibrating;
  resetScene.disabled = busy || !canReset || Boolean(switchingTabletopTask) || state.calibrating;
  if (sceneRevision !== undefined && canReset && state.scene_revision > sceneRevision && !switchingTabletopTask) {
    if (!hasTabletopTasks || !sceneMessage.textContent.startsWith('已切换至')) {
      sceneMessage.textContent = '场景已初始化';
    }
  }
  sceneRevision = state.scene_revision;
  timing.textContent = tracks(state);
  showWristOffset(state);
  showGrasp(state);
  const mode = state.diagnostic_stale ? '状态待更新' : state.feedback_rearm_required ? '保护停止'
    : state.servo_homing ? '伺服回零中' : state.active ? '输出中' : state.requested ? '待命' : '关闭';
  const lastPause = state.last_feedback_interruption
    ? ` · 中断 ${state.feedback_interruptions} 次 · 上次 ${state.last_feedback_interruption}` : '';
  const handoff = state.feedback_handoffs
    ? ` · 新帧接续 ${state.feedback_handoffs} 次 · 最近超期 ${number(state.last_feedback_handoff_ms, 1)} ms` : '';
  feedbackStatus.textContent = state.diagnostic_stale ? mode : `${mode} · ${state.feedback_message ?? '等待控制进程'}${lastPause}${handoff}`;
  feedbackStatus.dataset.active = state.active ? 'yes' : 'no';
  calibration.textContent = state.demo ? '演示模式 · 无真机输出' : state.homing ? '自动顶限位回零中' : state.calibrating ? '正在标零' : state.zero_error
    ? `标零/回零失败 · ${state.zero_error}` : state.calibrated ? '已标零' : '待标零';
  calibration.title = state.zero_path ?? '';
  const contents = (state.rows ?? []).map(row => {
    const tr = document.createElement('tr');
    const cells = [
      row.id, row.joint, number(row.raw_deg, 2), number(row.input_rad, 4),
      number(row.contact_input_rad, 4), number(row.sim_rad, 4), number(row.sim_minus_input_rad, 4),
      number(row.contact_motor_nm, 3), number(row.position_motor_nm, 3),
      number(row.nominal_nm, 3),
      number(row.sent_motor_nm, 3), number(row.current_a, 3),
      number(row.age_ms, 1), row.state,
    ];
    for (const value of cells) {
      const td = document.createElement('td');
      td.textContent = value;
      tr.append(td);
    }
    return tr;
  });
  rows.replaceChildren(...contents);
  for (const button of buttons) {
    const action = button.dataset.control;
    if (action === 'align') {
      button.hidden = Boolean(state.fixed_wrist);
    }
    if (action === 'servo_home') {
      const homingNow = Boolean(state.servo_homing);
      button.dataset.active = homingNow ? 'yes' : 'no';
      button.textContent = homingNow ? '急停回零' : '手动伺服回零 (2s)';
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
      if (taskSwitchStatus) taskSwitchStatus.textContent = switchingToHandModel ? '正在切换手部自由度模型并重建场景，请稍候…' : '正在加载新场景，请稍候…';
    } else {
      feedbackStatus.textContent = '网页控制连接中断';
      feedbackStatus.dataset.active = 'no';
    }
    for (const button of buttons) button.disabled = true;
    for (const btn of taskButtons) btn.disabled = true;
    for (const btn of handModelButtons) btn.disabled = true;
    cubeMode.disabled = resetScene.disabled = true;
    for (const input of graspInputs) input.disabled = true;
  } finally {
    // 头显帧交换走独立请求，控制面板无需每帧重绘。
    timer = setTimeout(poll, (switchingToTask || switchingToHandModel) ? 220 : (document.visibilityState === 'hidden' ? 650 : 220));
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
    message.textContent = '操作未提交，请检查连接后重试。';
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
    if (action === 'zero' && !confirm('将关闭真机出力并重录零位。请保持手套在参考姿态。')) return;
    if (action === 'home' && !confirm('将用极小力矩轻推手指至伸直机械硬限位并自动保存零位。\n\n请确认手套已取下并放在支架上（切勿佩戴在人手上）！')) return;
    submit({action}, commandMessage);
  });
}
cubeMode.addEventListener('change', () => submit({action:'cube_mode', mode:cubeMode.value}, sceneMessage));
resetScene.addEventListener('click', () => submit({action:'reset_scene'}, sceneMessage));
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
    if (taskSwitchStatus) taskSwitchStatus.textContent = `正在切换到「${btn.textContent}」（手套保持在线与标零）…`;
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
    if (taskSwitchStatus) taskSwitchStatus.textContent = `正在切换手部型号至 ${btn.textContent}（自动卸载旧闭链并加载新模型）…`;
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
      if (taskSwitchStatus) taskSwitchStatus.textContent = '手部型号切换失败，请重试。';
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
    submit({action: 'reset_scene'}, sceneMessage);
  }
});

if (panel) poll();
window.addEventListener('pagehide', () => {
  clearTimeout(timer);
  rotation.cancel();
  sizePreview.clear();
});
