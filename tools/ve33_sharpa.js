const taskButtons = Array.from(document.querySelectorAll('#task-tabs [data-task]'));
const handModelButtons = Array.from(document.querySelectorAll('#hand-model-tabs [data-hand-model]'));
const dataTargetButtons = Array.from(document.querySelectorAll('#data-target-tabs [data-target]'));
const taskSwitchStatus = document.querySelector('#task-switch-status');
const statusText = document.querySelector('#sharpa-status-text');
const msgEl = document.querySelector('#sharpa-message');

const btnStop = document.querySelector('#sharpa-stop');
const btnGlobalServoHome = document.querySelector('#global-servo-home');
const btnDiscover = document.querySelector('#sharpa-discover');
const detectedBadge = document.querySelector('#sharpa-detected-badge');
const devicePicker = document.querySelector('#sharpa-device-picker');
const btnStartSim = document.querySelector('#sharpa-start-sim');
const btnDemo = document.querySelector('#sharpa-btn-demo');
const btnStartReal = document.querySelector('#sharpa-start-real');
const btnDemoReal = document.querySelector('#sharpa-btn-demo-real');
const btnDemoHomeStop = document.querySelector('#sharpa-btn-demo-home-stop');
const btnDemoHomeTakeover = document.querySelector('#sharpa-btn-demo-home-takeover');

const trajSel = document.querySelector('#sharpa-trajectory');
const btnRefreshRec = document.querySelector('#sharpa-refresh-rec');
const btnRecord = document.querySelector('#sharpa-btn-record');
const btnReplay = document.querySelector('#sharpa-btn-replay');
const takeoverBtn = document.querySelector('#sharpa-takeover-toggle');

const jointsHeading = document.querySelector('#sharpa-joints-heading');
const jointsColName = document.querySelector('#sharpa-joints-col-name');
const jointsColLoad = document.querySelector('#sharpa-joints-col-load');
const gloveHeading = document.querySelector('#sharpa-glove-heading');
const logsHeading = document.querySelector('#sharpa-logs-heading');
const jointsBody = document.querySelector('#sharpa-joints-body');
const gloveBody = document.querySelector('#sharpa-glove-body');
const logsPre = document.querySelector('#sharpa-logs');

const WUJI_UI = {
  label: 'WujiHand2 (20-DOF)',
  shortLabel: 'WujiHand2',
  dof: 20,
  binary: 'motorhand_wuji',
  defaultFirmware: '',
};

const JOINT_LABELS = {
  thumb_cmc_flex: 'J1 拇指CMC屈伸',
  thumb_cmc_abd: 'J2 拇指CMC外展',
  thumb_mcp: 'J3 拇指MCP',
  thumb_ip: 'J4 拇指IP',
  index_mcp_flex: 'J5 食指MCP',
  index_pip: 'J6 食指PIP',
  middle_mcp_flex: 'J7 中指MCP',
  middle_pip: 'J8 中指PIP',
  ring_mcp_flex: 'J9 无名指MCP',
  ring_pip: 'J10 无名指PIP',
  pinky_mcp_flex: 'J11 小指MCP',
  pinky_pip: 'J12 小指PIP',
  index_mcp_abd: 'J13 食指侧摆',
  middle_mcp_abd: 'J14 中指侧摆',
  ring_mcp_abd: 'J15 无名指侧摆',
  pinky_mcp_abd: 'J16 小指侧摆',
};

let sharpaBusy = false;
let switchingToTask = null;
let loadedHandModel = null;
let switchingToHandModel = null;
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
let lastState = null;
let knownRecKey = '';
let knownDiscKey = '';
let discoveredList = [];
let defaultRateHz = 50;
let defaultHardness = 1.0;
let timer = 0;

function fmt(value, digits = 3) {
  return Number.isFinite(value) ? value.toFixed(digits) : '—';
}

function setDataTarget(target) {
  dataTarget = target === 'real' ? 'real' : 'sim';
  try {
    localStorage.setItem('superdex_data_target', dataTarget);
  } catch {
    // 忽略隐私模式存储限制
  }
  for (const b of dataTargetButtons) {
    b.setAttribute('aria-pressed', String(b.dataset.target === dataTarget));
  }
}

for (const b of dataTargetButtons) {
  b.addEventListener('click', () => setDataTarget(b.dataset.target));
}
setDataTarget(dataTarget);

if (jointsHeading) jointsHeading.textContent = `${WUJI_UI.shortLabel} ${WUJI_UI.dof} 轴实时姿态与受力反馈`;
if (jointsColName) jointsColName.textContent = `${WUJI_UI.shortLabel} 关节`;
if (logsHeading) logsHeading.textContent = `运行日志（${WUJI_UI.binary}）`;

function applyDefaults(cfg) {
  if (!cfg) return;
  if (Number.isFinite(cfg.default_rate_hz)) {
    defaultRateHz = Number(cfg.default_rate_hz);
  }
  if (Number.isFinite(cfg.default_hardness)) {
    defaultHardness = Number(cfg.default_hardness);
  }
}

function formatDeviceBrief(d) {
  const name = d.robot_label || WUJI_UI.shortLabel;
  const side = d.hand === 'left' ? '左手' : '右手';
  const ip = d.address ? ` · ${d.address}` : '';
  return `${name} ${side}${ip}`;
}

function applyDiscoveredDevice(d) {
  if (!d) return;
  selectedSerial = d.serial || '';
  selectedHand = d.hand === 'left' ? 'left' : 'right';
  selectedFirmware = d.firmware || WUJI_UI.defaultFirmware;
  if (detectedBadge) {
    detectedBadge.textContent = `已识别：${formatDeviceBrief(d)}`;
    detectedBadge.className = 'detected-pill ok';
  }
}

function updateDiscoveredDevices(devices) {
  discoveredList = Array.isArray(devices) ? devices : [];
  const key = discoveredList.map(d => `${d.robot}:${d.serial}:${d.address}:${d.hand}`).join('|');
  if (key === knownDiscKey) return;
  knownDiscKey = key;
  if (!discoveredList.length) {
    if (devicePicker) devicePicker.hidden = true;
    if (detectedBadge) {
      detectedBadge.textContent = '未扫描';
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
  const matchedIdx = discoveredList.findIndex(d => d.serial && d.serial === selectedSerial);
  const pickIdx = matchedIdx >= 0 ? matchedIdx : 0;
  if (devicePicker) devicePicker.value = String(pickIdx);
  applyDiscoveredDevice(discoveredList[pickIdx]);
}

function updateRecordings(recordings) {
  if (!Array.isArray(recordings)) return;
  const filtered = recordings.filter(r => !r.robot || r.robot === 'wuji');
  const key = filtered.map(r => `${r.name}:${r.size_kb}`).join('|');
  if (key === knownRecKey) return;
  knownRecKey = key;
  const prev = trajSel.value;
  trajSel.replaceChildren();
  if (!filtered.length) {
    trajSel.append(new Option(`（暂无 ${WUJI_UI.shortLabel} 轨迹）`, ''));
    return;
  }
  for (const r of filtered) {
    trajSel.append(new Option(`${r.name} (${r.size_kb} KB)`, r.path));
  }
  if (prev && [...trajSel.options].some(o => o.value === prev)) trajSel.value = prev;
}

function resolveStatusPresentation(s, ui, running, runningSim) {
  if (s.demo_running) {
    const isSimDemo = Boolean(s.demo_simulated);
    const kind = isSimDemo ? '仿真演示' : '真机演示';
    if (s.homing_to_stop) {
      const pct = Math.round(Math.min(1, Math.max(0, Number(s.homing_progress || 0))) * 100);
      return {text: `${ui.shortLabel} · ${kind}双端同步回零并关闭中… (${pct}%)`, color: '#f4ca89'};
    }
    if (s.homing_to_takeover) {
      const pct = Math.round(Math.min(1, Math.max(0, Number(s.homing_progress || 0))) * 100);
      return {text: `${ui.shortLabel} · ${kind}双端同步回零待接管… (${pct}%)`, color: '#86deed'};
    }
    if (s.takeover) {
      return {text: `${ui.shortLabel} · ${kind}人手接管中`, color: '#8fe7cf'};
    }
    if (s.homed_hold) {
      return {text: `${ui.shortLabel} · 双端已回零保位 · 请点「人手接管」`, color: '#8fe7cf'};
    }
    const stage = s.demo_stage ? ` · ${s.demo_stage}` : '';
    if (s.playback_paused) {
      return {text: `${ui.shortLabel} · ${kind}已暂停保位（可回零待接管/接管/关闭）${stage}`, color: '#f4ca89'};
    }
    return {text: `${ui.shortLabel} · ${kind}${stage}`, color: isSimDemo ? '#86deed' : '#8fe7cf'};
  }
  if (running) {
    if (s.homing_to_takeover) {
      const pct = Math.round(Math.min(1, Math.max(0, Number(s.homing_progress || 0))) * 100);
      return {text: `${ui.shortLabel} · 双端同步回零待接管… (${pct}%)`, color: '#86deed'};
    }
    if (s.homed_hold) {
      return {text: `${ui.shortLabel} · 双端已回零保位 · 请点「人手接管」`, color: '#8fe7cf'};
    }
    const envLabel = runningSim ? '仿真 Teleop' : '真机力反馈';
    let role = envLabel;
    if (s.can_takeover) role = s.takeover ? '人手接管中' : '回放中';
    const recTag = s.active_output ? ' · 录制中' : '';
    let color = '#f4ca89';
    if (runningSim) color = '#9ec5ff';
    else if (s.takeover || !s.can_takeover) color = '#8fe7cf';
    return {text: `${ui.shortLabel} · ${role}${recTag}`, color};
  }
  if (s.last_error) {
    return {text: `已停止 · ${s.last_error}`, color: '#f6a497'};
  }
  return {
    text: s.binary_ready ? `待命 · ${ui.shortLabel}` : `缺少 ${ui.binary}`,
    color: s.binary_ready ? '#9cb7c7' : '#f6a497',
  };
}

function resolveRecordLabel(isRecording, canStartRecWhileSim) {
  if (isRecording) return '停止录制并保存';
  if (canStartRecWhileSim) return '开始仿真录制';
  return '数据录制';
}

function resolveTakeoverLabel(canTakeover, taken, demoRunning = false, paused = false, homedHold = false, homingToTakeover = false) {
  if (homingToTakeover) return '双端回零中…';
  if (!canTakeover) return '人手接管 (Space)';
  if (taken) return demoRunning ? '接管中 · 恢复演示 (Space)' : '接管中 · 恢复回放 (Space)';
  if (homedHold) return '零位人手接管 (Space)';
  if (demoRunning && !paused) return '先暂停演示再接管';
  return demoRunning ? '开始人手接管 (Space)' : '人手接管 (Space)';
}

function renderJointRows(frame, running) {
  const isAmpere = frame?.load_unit !== 'newton_metre';
  if (jointsColLoad) jointsColLoad.textContent = isAmpere ? '负载电流 A' : '负载力矩 N·m';
  if (!frame || !Array.isArray(frame.joint_names)) {
    if (!running) jointsBody.replaceChildren();
    return;
  }
  const loadFullScale = isAmpere ? 1.0 : 0.5;
  const pos = frame.position_rad || [];
  const tgt = frame.hand_target_rad || [];
  const loads = frame.load_nm || [];
  const contacts = frame.contact || [];
  const trs = frame.joint_names.map((name, idx) => {
    const tr = document.createElement('tr');
    const load = Number.isFinite(loads[idx]) ? loads[idx] : null;
    const pct = load === null ? 0 : Math.min(100, Math.abs(load) / loadFullScale * 100);
    const tdIdx = document.createElement('td'); tdIdx.textContent = String(idx + 1);
    const tdName = document.createElement('td'); tdName.textContent = name;
    const tdPos = document.createElement('td'); tdPos.textContent = fmt(pos[idx], 3);
    const tdTgt = document.createElement('td'); tdTgt.textContent = fmt(tgt[idx], 3);
    const tdLoad = document.createElement('td');
    const wrap = document.createElement('span'); wrap.className = 'sharpa-bar-wrap';
    const val = document.createElement('span'); val.textContent = load === null ? '—' : load.toFixed(3);
    const bg = document.createElement('span'); bg.className = 'sharpa-bar-bg';
    const fill = document.createElement('span');
    fill.className = 'sharpa-bar-fill' + (contacts[idx] ? ' hot' : '');
    fill.style.width = `${pct.toFixed(0)}%`;
    bg.append(fill); wrap.append(val, bg); tdLoad.append(wrap);
    const tdHit = document.createElement('td');
    tdHit.textContent = contacts[idx] ? '● 接触' : '—';
    tdHit.style.color = contacts[idx] ? '#f4ca89' : '#9cb7c7';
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
  const gPos = frame.glove_motor_rad || [];
  const gTgt = frame.glove_driver_target_rad || [];
  const hasDriverKp = Array.isArray(frame.glove_driver_kp);
  const hasDriverPd = Array.isArray(frame.glove_driver_pd_nm);
  const isTorqueMode = frame.feedback_mode === 'torque';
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
    const label = JOINT_LABELS[jointKeys[i] || ''] || `J${i + 1}`;
    const cells = [label, fmt(ang, 3), fmt(gTgt[i], 3), fmt(gKp[i], 1), fmt(gKd[i], 2), fmt(gNm[i], 2)];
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

function render(s) {
  if (!s) return;
  lastState = s;
  const ui = WUJI_UI;
  applyDefaults(s.web_config);
  const running = Boolean(s.running);
  const runningSim = Boolean(s.running_simulated);
  const frame = s.frame;

  const badge = resolveStatusPresentation(s, ui, running, runningSim);
  statusText.textContent = badge.text;
  statusText.style.color = badge.color;

  if (gloveHeading) {
    gloveHeading.textContent = `MotorHand ${s.dof || 16} 轴位置阻抗力反馈`;
  }

  updateRecordings(s.recordings);
  updateDiscoveredDevices(s.discovered_devices || []);

  const demoRunning = Boolean(s.demo_running);
  const demoSim = Boolean(demoRunning && s.demo_simulated);
  const demoReal = Boolean(demoRunning && !s.demo_simulated);
  const paused = Boolean(s.playback_paused);
  const homingToStop = Boolean(demoRunning && s.homing_to_stop);
  const homingToTakeover = Boolean(running && s.homing_to_takeover);
  const homedHold = Boolean(running && s.homed_hold);
  const homingAny = homingToStop || homingToTakeover;
  const canTakeover = Boolean(s.can_takeover);
  const taken = Boolean(s.takeover);

  btnDiscover.disabled = sharpaBusy || running || !s.binary_ready;
  btnStartSim.disabled = sharpaBusy || (running && !demoSim) || homingAny || !s.sim_binary_ready;
  if (btnDemo) {
    btnDemo.hidden = false;
    if (!demoSim) {
      btnDemo.disabled = sharpaBusy || (running && !runningSim) || homingAny || !s.sim_binary_ready;
      btnDemo.dataset.active = 'no';
      btnDemo.textContent = '仿真演示';
    } else if (homingAny) {
      btnDemo.disabled = true;
      btnDemo.dataset.active = 'no';
      btnDemo.textContent = '回零中…';
    } else if (taken) {
      btnDemo.disabled = true;
      btnDemo.dataset.active = 'no';
      btnDemo.textContent = '接管中';
    } else if (paused || homedHold) {
      btnDemo.disabled = sharpaBusy;
      btnDemo.dataset.active = 'resume';
      btnDemo.textContent = '继续演示';
    } else {
      btnDemo.disabled = sharpaBusy;
      btnDemo.dataset.active = 'pause';
      btnDemo.textContent = '暂停演示';
    }
  }
  btnStartReal.disabled = sharpaBusy || !s.binary_ready || (running && !runningSim) || homingAny;
  btnStartReal.textContent = runningSim ? '切真机' : '启动真机';
  if (btnDemoReal) {
    btnDemoReal.hidden = false;
    if (!demoReal) {
      btnDemoReal.disabled = sharpaBusy || !s.binary_ready || (running && !runningSim) || homingAny;
      btnDemoReal.dataset.active = 'no';
      btnDemoReal.textContent = runningSim ? '切真机演示' : '真机演示';
    } else if (homingAny) {
      btnDemoReal.disabled = true;
      btnDemoReal.dataset.active = 'no';
      btnDemoReal.textContent = '回零中…';
    } else if (taken) {
      btnDemoReal.disabled = true;
      btnDemoReal.dataset.active = 'no';
      btnDemoReal.textContent = '接管中';
    } else if (paused || homedHold) {
      btnDemoReal.disabled = sharpaBusy;
      btnDemoReal.dataset.active = 'resume';
      btnDemoReal.textContent = '继续演示';
    } else {
      btnDemoReal.disabled = sharpaBusy;
      btnDemoReal.dataset.active = 'pause';
      btnDemoReal.textContent = '暂停演示';
    }
  }
  if (btnDemoHomeTakeover) {
    const showInDemo = demoRunning && !taken && (paused || homingToTakeover || homedHold);
    const showInReplay = !demoRunning && running && !taken && (canTakeover || homingToTakeover || homedHold);
    const showHomeTakeover = showInDemo || showInReplay;
    btnDemoHomeTakeover.hidden = !showHomeTakeover;
    btnDemoHomeTakeover.disabled = sharpaBusy || !showHomeTakeover || homingAny || homedHold;
    btnDemoHomeTakeover.textContent = homingToTakeover
      ? '双端回零中…'
      : homedHold
        ? '已在零位待接管'
        : '回零待接管';
  }
  if (btnDemoHomeStop) {
    const showHomeStop = demoRunning && !taken && (paused || homedHold || homingToStop);
    btnDemoHomeStop.hidden = !showHomeStop;
    btnDemoHomeStop.disabled = sharpaBusy || !showHomeStop || homingAny;
    btnDemoHomeStop.textContent = homingToStop ? '双端同步回零中…' : '同步回零并关闭';
  }
  btnStop.disabled = sharpaBusy || !running;
  if (btnGlobalServoHome) {
    btnGlobalServoHome.disabled = sharpaBusy || (!s.glove_port && !running);
  }

  const isRecording = running && Boolean(s.active_output);
  const canStartRecWhileSim = running && runningSim && !demoRunning && !isRecording && !s.can_takeover;
  const canReplayWhileSim = running && runningSim && !demoRunning && dataTarget === 'sim' && !isRecording;
  btnRecord.disabled = sharpaBusy || (running && !isRecording && !canStartRecWhileSim) || !s.sim_binary_ready;
  btnRecord.textContent = resolveRecordLabel(isRecording, canStartRecWhileSim);
  btnReplay.disabled = sharpaBusy || (running && !canReplayWhileSim) || !s.sim_binary_ready || !trajSel.value;

  const takeoverBlockedByMovingDemo = demoRunning && !taken && !paused && !homedHold;
  takeoverBtn.disabled = sharpaBusy || !canTakeover || homingAny || takeoverBlockedByMovingDemo;
  takeoverBtn.dataset.active = taken ? 'yes' : 'no';
  takeoverBtn.textContent = resolveTakeoverLabel(canTakeover, taken, demoRunning, paused, homedHold, homingToTakeover);

  renderJointRows(frame, running);
  renderGloveRows(frame, Array.isArray(s.demo_axes_joints) ? s.demo_axes_joints : [], running);

  if (Array.isArray(s.logs)) {
    logsPre.textContent = s.logs.length ? s.logs.join('\n') : '尚未启动控制会话。';
    logsPre.scrollTop = logsPre.scrollHeight;
  }
}

async function postSharpa(payload) {
  sharpaBusy = true;
  msgEl.textContent = '';
  try {
    const res = await fetch('/api/v1/sharpa', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload),
      signal: AbortSignal.timeout(15000),
    });
    const data = await res.json().catch(() => ({}));
    if (!res.ok) {
      msgEl.textContent = data.error || `请求失败 (${res.status})`;
      if (data.status) render(data.status);
      return null;
    }
    if (data.status) render(data.status);
    return data;
  } catch (err) {
    msgEl.textContent = `控制通信失败：${err.message || err}`;
    return null;
  } finally {
    sharpaBusy = false;
  }
}

async function startRealHardware({recordOutput = false} = {}) {
  const ui = WUJI_UI;
  const switching = Boolean(lastState?.running_simulated);
  const title = switching ? `停止当前仿真并启动 ${ui.shortLabel} 真机` : `启动 ${ui.shortLabel} 真机`;
  if (!confirm(`即将${title}并开启真机位置阻抗力反馈${recordOutput ? '（同时录制轨迹）' : ''}。\n请确认机械手与手套周围安全，随时可按 Esc 安全停机。`)) {
    return;
  }
  await postSharpa({
    action: 'start',
    robot: 'wuji',
    mode: 'force-contact',
    hand: selectedHand,
    serial: selectedSerial,
    firmware: selectedFirmware,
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
    robot: 'wuji',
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
  try {
    const res = await fetch('/api/v1/control', {signal: AbortSignal.timeout(1200)});
    if (!res.ok) throw Error(res.status);
    const data = await res.json();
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
    if (data.sharpa) render(data.sharpa);
  } catch {
    if (switchingToTask || switchingToHandModel) {
      taskSwitchStatus.textContent = switchingToHandModel ? '正在切换手部自由度型号…' : '正在切换任务…';
    }
  } finally {
    timer = setTimeout(poll, (switchingToTask || switchingToHandModel) ? 220 : (document.visibilityState === 'hidden' ? 650 : 200));
  }
}

for (const btn of taskButtons) {
  btn.addEventListener('click', async () => {
    const target = btn.dataset.task;
    if (!target || target === 'sharpa_real' || switchingToTask || switchingToHandModel) return;
    switchingToTask = target;
    for (const b of taskButtons) {
      b.disabled = true;
      b.setAttribute('aria-pressed', String(b.dataset.task === target));
    }
    taskSwitchStatus.textContent = `正在切换到「${btn.textContent}」…`;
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
      taskSwitchStatus.textContent = '切换失败，请重试。';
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
    taskSwitchStatus.textContent = `正在切换至 ${btn.textContent}…`;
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
      taskSwitchStatus.textContent = '型号切换失败，请重试。';
      for (const b of handModelButtons) b.disabled = false;
    }
  });
}

if (devicePicker) {
  devicePicker.addEventListener('change', () => {
    const d = discoveredList[Number(devicePicker.value)];
    if (!d) return;
    applyDiscoveredDevice(d);
  });
}

btnDiscover.addEventListener('click', async () => {
  msgEl.textContent = '正在扫描网口 WujiHand2…';
  const data = await postSharpa({action: 'discover', robot: 'wuji'});
  if (data?.devices) {
    updateDiscoveredDevices(data.devices);
    if (data.devices.length === 1) {
      msgEl.textContent = `已自动识别：${formatDeviceBrief(data.devices[0])}`;
    } else if (data.devices.length > 1) {
      msgEl.textContent = `已识别到 ${data.devices.length} 台设备，请从下拉列表选择。`;
    } else {
      msgEl.textContent = '网口未检测到在线 WujiHand2，请检查网线与供电，或点击「启动仿真」。';
    }
  }
});

btnStartSim.addEventListener('click', () => startSimulation({
  recordOutput: false,
  replaceRunning: Boolean(lastState?.demo_running && lastState?.demo_simulated),
}));
if (btnDemo) {
  btnDemo.addEventListener('click', async () => {
    if (lastState?.demo_running && lastState?.demo_simulated) {
      if (lastState?.takeover) return;
      if (lastState?.playback_paused) {
        const data = await postSharpa({action: 'resume_demo'});
        if (data?.ok) msgEl.textContent = '已恢复四动作循环仿真演示。';
      } else {
        const data = await postSharpa({action: 'pause_demo'});
        if (data?.ok) msgEl.textContent = '仿真演示已暂停并保持当前位姿（不会失力），可点击「开始人手接管 (Space)」、「继续演示」或「同步回零并关闭」。';
      }
      return;
    }
    const data = await postSharpa({
      action: 'start_demo',
      hand: 'right',
      simulation: true,
      fake_glove: true,
      hardness: defaultHardness,
      rate: defaultRateHz,
    });
    if (data?.ok) {
      msgEl.textContent = '已通过双向求解链路启动四动作仿真演示；如需中途接管，请先点「暂停演示」保位再接管。';
    }
  });
}
if (btnDemoReal) {
  btnDemoReal.addEventListener('click', async () => {
    if (lastState?.demo_running && !lastState?.demo_simulated) {
      if (lastState?.takeover) return;
      if (lastState?.playback_paused) {
        const data = await postSharpa({action: 'resume_demo'});
        if (data?.ok) msgEl.textContent = '已恢复真机四动作循环演示。';
      } else {
        const data = await postSharpa({action: 'pause_demo'});
        if (data?.ok) msgEl.textContent = '真机演示已暂停并保持当前位姿（不会失力），可点击「开始人手接管 (Space)」、「继续演示」或「同步回零并关闭」。';
      }
      return;
    }
    const switching = Boolean(lastState?.running_simulated);
    const heading = switching ? '停止当前仿真并启动 WujiHand2 真机四动作循环演示' : '启动 WujiHand2 真机四动作循环演示';
    if (!confirm(
      `即将${heading}（真机 WujiHand2 + 实物 MotorHand 16-DOF 外骨骼双向同步运动）。\n` +
      '• 动作轮循：完全张开(含侧摆) → 四指依次对指 → 完全张开(含侧摆)再并拢(无侧摆) → 平行握拳\n' +
      '• 中途如需人手接管或双端同步回零关闭，请先点「暂停演示」保持位姿不失力\n' +
      '• 请确认机械手与手套周围安全，随时可按 Esc 安全停机。'
    )) {
      return;
    }
    setDataTarget('real');
    const data = await postSharpa({
      action: 'start_demo',
      hand: selectedHand,
      simulation: false,
      fake_glove: false,
      execute: true,
      serial: selectedSerial,
      firmware: selectedFirmware,
      hardness: defaultHardness,
      rate: defaultRateHz,
      replace_running: switching,
    });
    if (data?.ok) {
      msgEl.textContent = '已启动 WujiHand2 真机四动作循环演示；如需中途接管或同步回零退出，请先点「暂停演示」保位。';
    }
  });
}
if (btnDemoHomeTakeover) {
  btnDemoHomeTakeover.addEventListener('click', async () => {
    if (!lastState?.running || lastState?.takeover || lastState?.homing_to_stop || lastState?.homing_to_takeover || lastState?.homed_hold) return;
    if (lastState?.demo_running && !lastState?.playback_paused) return;
    msgEl.textContent = '正在执行 WujiHand2 与 MotorHand 双端同步平滑回零并零位保位…';
    const data = await postSharpa({action: 'home_takeover'});
    if (data?.ok) {
      msgEl.textContent = '双端正在同步平滑回零（约 1.8 秒），到位后将保持零位，准备好后再点「零位人手接管 (Space)」。';
    }
  });
}
if (btnDemoHomeStop) {
  btnDemoHomeStop.addEventListener('click', async () => {
    if (!lastState?.demo_running || lastState?.takeover || (!lastState?.playback_paused && !lastState?.homed_hold) || lastState?.homing_to_stop || lastState?.homing_to_takeover) return;
    msgEl.textContent = '正在执行 WujiHand2 与 MotorHand 双端同步平滑回零并关闭演示…';
    const data = await postSharpa({action: 'home_stop_demo'});
    if (data?.ok) {
      msgEl.textContent = '双端正在同步平滑回零（约 1.8 秒），到位后将自动安全关闭演示。';
    }
  });
}
btnStartReal.addEventListener('click', () => {
  setDataTarget('real');
  startRealHardware({recordOutput: false});
});
btnStop.addEventListener('click', () => postSharpa({action: 'stop'}));
btnRefreshRec.addEventListener('click', () => postSharpa({action: 'refresh'}));

if (btnGlobalServoHome) {
  btnGlobalServoHome.addEventListener('click', async () => {
    btnGlobalServoHome.dataset.active = 'yes';
    btnGlobalServoHome.textContent = '伺服回零中 (2s)…';
    if (taskSwitchStatus) taskSwitchStatus.textContent = '正在执行手套 2s 平滑伺服回零…';
    try {
      const data = await postSharpa({action: 'servo_home'});
      if (data?.result?.message) {
        msgEl.textContent = data.result.message;
        if (taskSwitchStatus) taskSwitchStatus.textContent = data.result.message;
      } else if (data?.error && taskSwitchStatus) {
        taskSwitchStatus.textContent = data.error;
      }
    } finally {
      btnGlobalServoHome.dataset.active = 'no';
      btnGlobalServoHome.textContent = '手动伺服回零 (2s)';
    }
  });
}

btnRecord.addEventListener('click', async () => {
  if (lastState?.running && lastState?.active_output) {
    await postSharpa({action: 'stop'});
    msgEl.textContent = '录制已停止并保存。';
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
  const ui = WUJI_UI;
  const traj = trajSel.value;
  if (!traj) {
    msgEl.textContent = '请先录制并选择一条轨迹。';
    return;
  }
  const isSim = dataTarget === 'sim';
  const promptText = isSim
    ? `即将启动 ${ui.shortLabel} 仿真回放（仅驱动实物 MotorHand 手套跟随轨迹，不连真机灵巧手；随时按 Space 人手接管 / Esc 安全停机）：\n轨迹：${traj.split('/').pop()}`
    : `即将启动 ${ui.shortLabel} 真机回放（真机灵巧手 + 实物 MotorHand 同步运动；随时按 Space 接管 / Esc 安全停机）：\n轨迹：${traj.split('/').pop()}`;
  if (!confirm(promptText)) {
    return;
  }
  await postSharpa({
    action: 'start',
    robot: 'wuji',
    mode: 'takeover',
    simulation: isSim,
    fake_glove: false,
    hand: isSim ? 'right' : selectedHand,
    serial: isSim ? '' : selectedSerial,
    firmware: selectedFirmware,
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

takeoverBtn.addEventListener('click', () => postSharpa({action: 'toggle_takeover'}));

window.addEventListener('keydown', event => {
  if (event.repeat || event.ctrlKey || event.metaKey || event.altKey) return;
  const tag = event.target?.tagName;
  if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
  if (!lastState?.running) return;
  if (event.code === 'Space' && lastState.can_takeover) {
    event.preventDefault();
    if (lastState.demo_running && !lastState.takeover && !lastState.playback_paused) {
      msgEl.textContent = '请先点击「暂停演示」保持当前位姿不失力，再按 Space 开始接管。';
      return;
    }
    postSharpa({action: 'toggle_takeover'});
  } else if (event.key === 'Escape') {
    event.preventDefault();
    postSharpa({action: 'stop'});
  }
});

poll();
window.addEventListener('pagehide', () => clearTimeout(timer));
