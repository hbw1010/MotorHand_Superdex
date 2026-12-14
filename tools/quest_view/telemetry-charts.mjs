/**
 * 三个 Demo 统一的遥测数据可视化模块（表格 / 角度曲线 / 力反馈对比曲线）。
 * 纯前端展示与缓存逻辑，不涉及任何底层物理或控制回路改动。
 */
import { getLang, jointLabel, t } from './i18n.mjs';

export const VIEW_MODES = ['table', 'angles', 'force'];
export const VIEW_STORAGE_KEY = 'superdex_telemetry_view';

export const FINGER_ORDER = ['thumb', 'index', 'middle', 'ring', 'pinky'];

// 五根手指高对比度区分色（深色数据台背景 #0b1521 下对比度均 >= 6:1）
export const FINGER_COLORS = {
  thumb: '#ff9f1c',   // 琥珀橙 · Thumb / 拇指
  index: '#00d9ff',   // 电光青 · Index / 食指
  middle: '#2ee68a',  // 翠绿色 · Middle / 中指
  ring: '#c77dff',    // 亮紫色 · Ring / 无名指
  pinky: '#ff4d8d',   // 玫红色 · Pinky / 小指
};

// 力反馈单关节双曲线对比配色（仿真 vs 真机响应 vs 规划参考）
export const COMPARE_COLORS = {
  sim: '#38e2ff',      // 仿真曲线（电光青实线）
  real: '#ff6b4a',     // 真机响应曲线（炽橙红实线）
  planned: '#ffd166',  // 规划名义参考（暖黄虚线）
  actual: '#38e2ff',   // 单关节角度：实测/输入角（实线）
  target: '#ffd166',   // 单关节角度：仿真/目标角（虚线）
};

export const ROLE_DASH = {
  flex: [],            // MCP / CMC Flex 主屈伸：实线
  pip: [7, 4],         // PIP / DIP / IP 指间：虚线
  abd: [2.5, 3.5],     // Abd 侧摆：点线
};

export const RAD_TO_DEG = 180 / Math.PI;
export const NOMINAL_UNIT_TO_MNM = 10;
// 12-DOF (GW01 ±10 MIT -> ±2 A): 5 MIT/A × 10 mN·m/MIT = 50 mN·m/A
// 16-DOF (GW02 ±20 MIT -> ±2 A): 10 MIT/A × 10 mN·m/MIT = 100 mN·m/A（经 16-DOF 真机 9805 帧实测 sent/I 中位数 10.04）
export const MOTOR_KT_MNM_PER_A_12DOF = 50;
export const MOTOR_KT_MNM_PER_A_16DOF = 100;
export const MOTOR_KT_MNM_PER_A = MOTOR_KT_MNM_PER_A_16DOF;
export const WUJI_AMP_TO_MNM = 500;
// 单电机纯物理扭矩常数估算：8 N @ 26 mm 杠杆 = 0.208 N·m @ 0.70 A -> Kt ≈ 0.297143 N·m/A
export const MOTOR_KT_PHYS_NM_PER_A = 0.208 / 0.70;
export const PAD_LEVELS = ['proximal', 'middle', 'distal'];
// 16-DOF 闭链求解器（hand_tree_only.urdf）零位各截指腹中心等效力臂 r_eff（mm）；null 表示该电机不作用于该节指腹
export const PAD_LEVER_ARM_MM = {
  thumb_cmc_flex: { proximal: 59.8, middle: 59.8, distal: 58.0 },
  thumb_cmc_abd:  { proximal: 59.9, middle: 59.9, distal: 96.7 },
  thumb_mcp:      { proximal: 27.0, middle: 27.0, distal: 58.0 },
  thumb_ip:       { proximal: null, middle: null, distal: 14.4 },
  index_mcp_flex: { proximal: 27.0, middle: 66.8, distal: 83.3 },
  index_pip:      { proximal: null, middle: 14.3, distal: 25.2 },
  index_mcp_abd:  { proximal: 24.5, middle: 74.2, distal: 93.0 },
  middle_mcp_flex:{ proximal: 27.0, middle: 71.2, distal: 90.0 },
  middle_pip:     { proximal: null, middle: 14.5, distal: 26.5 },
  middle_mcp_abd: { proximal: 24.5, middle: 79.3, distal: 100.8 },
  ring_mcp_flex:  { proximal: 27.0, middle: 67.3, distal: 84.9 },
  ring_pip:       { proximal: null, middle: 14.5, distal: 25.9 },
  ring_mcp_abd:   { proximal: 24.5, middle: 74.7, distal: 94.8 },
  pinky_mcp_flex: { proximal: 27.0, middle: 48.9, distal: 77.5 },
  pinky_pip:      { proximal: null, middle: 24.1, distal: 57.5 },
  pinky_mcp_abd:  { proximal: 24.5, middle: 54.2, distal: 88.2 },
};

export function loadSavedViewMode() {
  try {
    const v = localStorage.getItem(VIEW_STORAGE_KEY);
    if (VIEW_MODES.includes(v)) return v;
  } catch {
    // ignore storage errors
  }
  return 'table';
}

export function saveViewMode(mode) {
  if (!VIEW_MODES.includes(mode)) return;
  try {
    localStorage.setItem(VIEW_STORAGE_KEY, mode);
  } catch {
    // ignore storage errors
  }
}

export function canonicalJointKey(name) {
  let s = String(name || '').trim().toLowerCase();
  if (s.startsWith('right_')) s = s.slice(6);
  else if (s.startsWith('left_')) s = s.slice(5);
  else if (s.startsWith('r_') || s.startsWith('l_')) s = s.slice(2);
  s = s.replace(/_finger_/g, '_');
  s = s.replace(/_motor_joint$/, '').replace(/_joint$/, '');
  if (s === 'thumb_cmc_fe') s = 'thumb_cmc_flex';
  else if (s === 'thumb_cmc_aa') s = 'thumb_cmc_abd';
  else if (s === 'thumb_mcp_fe') s = 'thumb_mcp';
  else if (s.endsWith('_mcp_fe')) s = s.replace(/_mcp_fe$/, '_mcp_flex');
  else if (s.endsWith('_mcp_aa')) s = s.replace(/_mcp_aa$/, '_mcp_abd');
  if (s.endsWith('_pip_dip')) s = s.replace(/_pip_dip$/, '_pip');
  if (/^(index|middle|ring|pinky)_mcp$/.test(s)) s += '_flex';
  return s;
}

/**
 * 根据关节名称或轴号（1..16）解析所属手指与关节类型（flex / pip / abd）。
 */
export function classifyJoint(jointName, axisId = 0) {
  const key = canonicalJointKey(jointName);
  let finger = FINGER_ORDER.find((f) => key === f || key.startsWith(`${f}_`)) || null;
  if (!finger) {
    // 兼容 finger1_joint1 .. finger5_joint4 命名
    const fm = key.match(/^finger([1-5])_/);
    if (fm) finger = FINGER_ORDER[Number(fm[1]) - 1] || null;
  }
  if (!finger && Number.isInteger(axisId) && axisId >= 1) {
    if (axisId <= 4) finger = 'thumb';
    else if (axisId === 5 || axisId === 6 || axisId === 13) finger = 'index';
    else if (axisId === 7 || axisId === 8 || axisId === 14) finger = 'middle';
    else if (axisId === 9 || axisId === 10 || axisId === 15) finger = 'ring';
    else if (axisId === 11 || axisId === 12 || axisId === 16) finger = 'pinky';
  }
  finger = finger || 'thumb';

  let rest = key;
  if (rest.startsWith(`${finger}_`)) rest = rest.slice(finger.length + 1);
  else rest = rest.replace(/^finger[1-5]_/, '');

  let role = 'flex';
  if (rest.includes('abd') || rest.includes('splay') || rest.endsWith('_aa') || rest === 'joint2') {
    role = 'abd';
  } else if (
    rest.includes('pip') ||
    rest.includes('dip') ||
    rest === 'ip' ||
    rest.endsWith('_ip') ||
    rest.includes('middle') ||
    rest.includes('distal') ||
    rest === 'joint3' ||
    rest === 'joint4'
  ) {
    role = 'pip';
  } else if (!rest || /^j\d+$/.test(rest)) {
    if (axisId >= 13 && axisId <= 16) {
      role = 'abd';
    } else if (axisId === 2) {
      role = 'abd';
    } else if (axisId === 4 || axisId === 6 || axisId === 8 || axisId === 10 || axisId === 12) {
      role = 'pip';
    }
  }
  return { finger, role, key };
}

export function fingerLabel(finger, lang = getLang()) {
  return t(`finger.${finger}`, null, lang);
}

/**
 * 将 WujiHand2 20-DOF 负载数组映射到与 MotorHand 16-DOF 对齐的逐轴数组（用于双曲线对比）。
 */
export function mapWujiLoadsToGloveAxes(gloveJointNames, wujiJointNames, wujiLoads, loadUnit) {
  const isNm = loadUnit === 'newton_metre';
  const scale = isNm ? 1000 : WUJI_AMP_TO_MNM;
  const byCanon = new Map();
  if (Array.isArray(wujiJointNames) && Array.isArray(wujiLoads)) {
    for (let i = 0; i < wujiJointNames.length; i++) {
      const val = Number(wujiLoads[i]);
      if (!Number.isFinite(val)) continue;
      const canon = canonicalJointKey(wujiJointNames[i]);
      byCanon.set(canon, val);
    }
  }
  const mnm = [];
  const raw = [];
  for (let i = 0; i < gloveJointNames.length; i++) {
    const canon = canonicalJointKey(gloveJointNames[i]);
    let chosen = byCanon.has(canon) ? byCanon.get(canon) : null;
    if (canon.endsWith('_pip')) {
      const dipKey = canon.slice(0, -4) + '_dip';
      if (byCanon.has(dipKey)) {
        const dipVal = byCanon.get(dipKey);
        if (chosen === null || Math.abs(dipVal) > Math.abs(chosen)) chosen = dipVal;
      }
    }
    if (canon === 'thumb_mcp' && byCanon.has('thumb_mcp_abd')) {
      const aaVal = byCanon.get('thumb_mcp_abd');
      if (chosen === null || Math.abs(aaVal) > Math.abs(chosen)) chosen = aaVal;
    }
    if (canon === 'pinky_mcp_flex' && byCanon.has('pinky_cmc')) {
      const cmcVal = byCanon.get('pinky_cmc');
      if (chosen === null || Math.abs(cmcVal) > Math.abs(chosen)) chosen = cmcVal;
    }
    if (chosen === null && canon.endsWith('_mcp_flex')) {
      const alt = canon.replace(/_mcp_flex$/, '_proximal');
      if (byCanon.has(alt)) chosen = byCanon.get(alt);
    }
    raw.push(chosen);
    mnm.push(chosen === null ? null : chosen * scale);
  }
  return { mnm, raw, unit: isNm ? 'mN·m' : 'A' };
}

/**
 * 固定时长滚动环形缓冲区（零外部依赖，支持暂停冻结）。
 */
export class TimeSeriesBuffer {
  constructor(maxDurationMs = 25000, maxSamples = 600) {
    this.maxDurationMs = maxDurationMs;
    this.maxSamples = maxSamples;
    this.samples = [];
  }

  push(tMs, entry) {
    if (!Number.isFinite(tMs)) return;
    if (this.samples.length && tMs < this.samples[this.samples.length - 1].tMs) {
      // 时钟跳变/场景重置时清空历史避免折返线
      this.samples.length = 0;
    }
    this.samples.push({ tMs, ...entry });
    const cutoff = tMs - this.maxDurationMs;
    while (this.samples.length > this.maxSamples || (this.samples.length > 2 && this.samples[0].tMs < cutoff)) {
      this.samples.shift();
    }
  }

  clear() {
    this.samples.length = 0;
  }

  window(windowSec = 10) {
    if (!this.samples.length) return { items: [], tEnd: 0, tStart: -windowSec * 1000 };
    const tEnd = this.samples[this.samples.length - 1].tMs;
    const tStart = tEnd - windowSec * 1000;
    let first = 0;
    while (first < this.samples.length - 1 && this.samples[first + 1].tMs < tStart) first++;
    return { items: this.samples.slice(first), tStart, tEnd };
  }
}

/**
 * 根据当前可见曲线计算平滑、规整的 Y 轴上下限与刻度。
 */
export function computeYRange(seriesList, { minSpan = 20, symmetric = false, includeZero = true } = {}) {
  let lo = includeZero ? 0 : Infinity;
  let hi = includeZero ? 0 : -Infinity;
  let hasData = false;
  for (const s of seriesList) {
    for (const v of s.values) {
      if (!Number.isFinite(v)) continue;
      hasData = true;
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
  }
  if (!hasData) {
    return symmetric
      ? { min: -minSpan / 2, max: minSpan / 2, step: niceStep(minSpan / 4) }
      : { min: 0, max: minSpan, step: niceStep(minSpan / 4) };
  }
  if (symmetric) {
    const absMax = Math.max(Math.abs(lo), Math.abs(hi), minSpan / 2);
    const padded = absMax * 1.15;
    const step = niceStep((padded * 2) / 4);
    const bound = Math.ceil(padded / step) * step;
    return { min: -bound, max: bound, step };
  }
  const span = Math.max(hi - lo, minSpan);
  const pad = span * 0.12;
  let yMin = lo - pad;
  let yMax = hi + pad;
  if (includeZero && lo >= 0) yMin = 0;
  if (includeZero && hi <= 0) yMax = 0;
  const step = niceStep((yMax - yMin) / 4);
  return {
    min: Math.floor(yMin / step) * step,
    max: Math.ceil(yMax / step) * step,
    step,
  };
}

export function niceStep(rawStep) {
  const safe = Math.max(Math.abs(rawStep) || 1, 1e-4);
  const pow = Math.pow(10, Math.floor(Math.log10(safe)));
  const norm = safe / pow;
  const nice = norm <= 1 ? 1 : norm <= 2 ? 2 : norm <= 2.5 ? 2.5 : norm <= 5 ? 5 : 10;
  return nice * pow;
}

/**
 * 从 MotorHand /api/v1/control 快照提取单帧角度与力反馈数据（Demos 1 & 2）。
 */
export function extractWristFrame(state) {
  const rows = Array.isArray(state?.rows) ? state.rows : [];
  const axesMeta = state?.axes && typeof state.axes === 'object' ? state.axes : {};
  const is12Dof = state?.hand_model === '12dof' || state?.dof === 12 || (state?.dof == null && rows.length === 12);
  const ktMnmPerA = is12Dof ? MOTOR_KT_MNM_PER_A_12DOF : MOTOR_KT_MNM_PER_A_16DOF;
  const meta = [];
  const angleActual = [];
  const angleSim = [];
  const forceSim = [];
  const forceReal = [];
  const forcePlanned = [];
  const rawContactNm = [];
  const rawCurrentA = [];
  let hasRealCurrent = false;
  let hasSentTorque = false;

  for (let i = 0; i < rows.length; i++) {
    const r = rows[i];
    const id = Number(r.id) || (i + 1);
    const signRaw = axesMeta[String(id)]?.[1];
    const sign = signRaw === -1 ? -1 : 1;
    const info = classifyJoint(r.joint, id);
    meta.push({ id, joint: r.joint || `J${id}`, finger: info.finger, role: info.role, key: info.key, sign });

    const inpDeg = Number.isFinite(r.input_rad) ? r.input_rad * RAD_TO_DEG : (Number.isFinite(r.raw_deg) ? r.raw_deg : null);
    const simDeg = Number.isFinite(r.sim_rad) ? r.sim_rad * RAD_TO_DEG : null;
    angleActual.push(inpDeg);
    angleSim.push(simDeg);

    // 仿真力反馈曲线：优先使用映射到手套力反馈尺度的 mapped_contact_nm（×10 mN·m），
    // 与规划名义目标及真机响应完全同尺度对比；若后端未提供映射值则回退原始接触投影（×1000 mN·m）。
    const simMnm = Number.isFinite(r.mapped_contact_nm)
      ? r.mapped_contact_nm * NOMINAL_UNIT_TO_MNM
      : (Number.isFinite(r.contact_motor_nm) ? r.contact_motor_nm * 1000 : null);
    // 规划名义曲线：经滤波限幅的力反馈目标（1 MIT 单位 = 10 mN·m）
    const planMnm = Number.isFinite(r.nominal_nm) ? r.nominal_nm * NOMINAL_UNIT_TO_MNM : null;
    // 真机响应曲线：按型号实际 MIT/电流比换算（16-DOF 100 mN·m/A，12-DOF 50 mN·m/A），对齐模型符号
    let realMnm = null;
    if (Number.isFinite(r.current_a)) {
      hasRealCurrent = true;
      realMnm = r.current_a * sign * ktMnmPerA;
    } else if (Number.isFinite(r.sent_motor_nm)) {
      hasSentTorque = true;
      realMnm = r.sent_motor_nm * sign * NOMINAL_UNIT_TO_MNM;
    } else if (state?.active === false) {
      realMnm = 0;
    }

    forceSim.push(simMnm);
    forcePlanned.push(planMnm);
    forceReal.push(realMnm);
    rawContactNm.push(Number.isFinite(r.contact_motor_nm) ? r.contact_motor_nm : null);
    rawCurrentA.push(Number.isFinite(r.current_a) ? r.current_a : null);
  }

  const realSource = hasRealCurrent ? 'current' : hasSentTorque ? 'sent' : 'off';
  return { meta, angleActual, angleSim, forceSim, forceReal, forcePlanned, rawContactNm, rawCurrentA, realSource, ktMnmPerA };
}

/**
 * 从 Demo 3 (/api/v1/sharpa/state) 提取 MotorHand 与 WujiHand2 的角度和力反馈对比数据。
 */
export function extractSharpaFrame(state, gloveJointNames) {
  const frame = state?.frame;
  if (!frame) return null;

  // 1) MotorHand 16-DOF / 12-DOF 手套轴
  const gPos = Array.isArray(frame.glove_motor_rad) ? frame.glove_motor_rad : [];
  const gTgt = Array.isArray(frame.glove_driver_target_rad)
    ? frame.glove_driver_target_rad
    : (Array.isArray(frame.glove_motor_target_rad) ? frame.glove_motor_target_rad : []);
  const gNm = frame.glove_applied_nm || frame.glove_driver_pd_nm || frame.glove_nominal_nm || [];
  const gCur = Array.isArray(frame.glove_current_a) ? frame.glove_current_a : [];
  const dof = Math.max(gPos.length, Array.isArray(gloveJointNames) ? gloveJointNames.length : 0);
  const gNames = Array.from({ length: dof }, (_, i) => (gloveJointNames && gloveJointNames[i]) || `J${i + 1}`);

  const gloveMeta = [];
  const gloveAngleActual = [];
  const gloveAngleTarget = [];
  const gloveForceReal = [];
  const gloveCurrentA = [];
  for (let i = 0; i < dof; i++) {
    const id = i + 1;
    const info = classifyJoint(gNames[i], id);
    gloveMeta.push({ id, joint: gNames[i], finger: info.finger, role: info.role, key: info.key });
    gloveAngleActual.push(Number.isFinite(gPos[i]) ? gPos[i] * RAD_TO_DEG : null);
    gloveAngleTarget.push(Number.isFinite(gTgt[i]) ? gTgt[i] * RAD_TO_DEG : null);
    gloveForceReal.push(Number.isFinite(gNm[i]) ? gNm[i] * NOMINAL_UNIT_TO_MNM : 0);
    gloveCurrentA.push(Number.isFinite(gCur[i]) ? gCur[i] : null);
  }

  // 2) 灵巧手轴（WujiHand2 20-DOF / Sharpa WaveSE 22-DOF）
  const robot = state?.robot === 'sharpa' ? 'sharpa' : 'wuji';
  const wNames = Array.isArray(frame.joint_names) ? frame.joint_names : [];
  const wPos = Array.isArray(frame.position_rad) ? frame.position_rad : [];
  const wTgt = Array.isArray(frame.hand_target_rad) ? frame.hand_target_rad : [];
  const wLoads = Array.isArray(frame.filtered_load_nm) && frame.filtered_load_nm.length
    ? frame.filtered_load_nm
    : (Array.isArray(frame.load_nm) ? frame.load_nm : []);
  const wRawLoads = Array.isArray(frame.load_nm) && frame.load_nm.length ? frame.load_nm : wLoads;
  const wujiMeta = [];
  const wujiAngleActual = [];
  const wujiAngleTarget = [];
  const wujiLoadValues = [];
  for (let i = 0; i < wNames.length; i++) {
    const info = classifyJoint(wNames[i], 0);
    wujiMeta.push({ id: i + 1, joint: wNames[i], finger: info.finger, role: info.role, key: info.key });
    wujiAngleActual.push(Number.isFinite(wPos[i]) ? wPos[i] * RAD_TO_DEG : null);
    wujiAngleTarget.push(Number.isFinite(wTgt[i]) ? wTgt[i] * RAD_TO_DEG : null);
    wujiLoadValues.push(Number.isFinite(wRawLoads[i]) ? wRawLoads[i] : null);
  }

  // 3) 仿真/灵巧手侧负载映射到手套 16 轴，实现与手套响应双曲线同图对比
  const mapped = mapWujiLoadsToGloveAxes(gNames, wNames, wLoads, frame.load_unit);
  return {
    robot,
    gloveMeta,
    gloveAngleActual,
    gloveAngleTarget,
    gloveCurrentA,
    wujiMeta,
    wujiAngleActual,
    wujiAngleTarget,
    wujiLoadValues,
    wujiLoadUnit: frame.load_unit === 'newton_metre' ? 'N·m' : 'A',
    forceSim: mapped.mnm,
    forceSimRaw: mapped.raw,
    forceSimUnit: mapped.unit,
    forceReal: gloveForceReal,
    simulated: Boolean(frame.simulated),
  };
}

/**
 * 构建右侧「各关节真机电机电流曲线 (A)」绘图规格（严格仅使用真机实测 current_a，不伪造零值）。
 */
export function buildCurrentPlotSpec(
  items,
  meta,
  {
    selection = 'all',
    isolatedFinger = null,
    showDeviceToggle = false,
    useRealWujiCurrent = false,
    lang = getLang(),
  } = {},
) {
  const latest = items.length ? items[items.length - 1] : null;
  const getCurArr = (s) => {
    if (!s) return null;
    if (showDeviceToggle) return useRealWujiCurrent ? s.wujiLoadValues : s.gloveCurrentA;
    return s.rawCurrentA;
  };

  const isSingleJoint = selection.startsWith('joint:');
  const singleIdx = isSingleJoint ? Number(selection.slice(6)) : -1;
  const filterFinger = selection.startsWith('finger:') ? selection.slice(7) : isolatedFinger;

  const series = [];
  const readouts = [];
  let hasAnyFinite = false;

  if (isSingleJoint && singleIdx >= 0 && singleIdx < meta.length) {
    const m = meta[singleIdx];
    const vals = items.map((s) => {
      const v = getCurArr(s)?.[singleIdx];
      if (Number.isFinite(v)) {
        hasAnyFinite = true;
        return v;
      }
      return null;
    });
    const color = FINGER_COLORS[m.finger] || COMPARE_COLORS.actual;
    const jName = jointLabel(m.key, { compact: true, lang }) || m.joint;
    series.push({
      label: `J${m.id} ${jName}`,
      finger: m.finger,
      role: m.role,
      color,
      dash: [],
      width: 2.5,
      values: vals,
    });

    const curNow = latest ? getCurArr(latest)?.[singleIdx] : null;
    let winPeakAbs = null;
    for (const v of vals) {
      if (Number.isFinite(v) && (winPeakAbs === null || Math.abs(v) > winPeakAbs)) {
        winPeakAbs = Math.abs(v);
      }
    }
    readouts.push(
      { label: t('chart.current_actual', null, lang), value: fmtSigned(curNow, 3, ' A'), color },
      { label: t('chart.current_win_peak', null, lang), value: fmtNum(winPeakAbs, 3, ' A'), color: '#86deed' },
    );
  } else {
    for (let i = 0; i < meta.length; i++) {
      const m = meta[i];
      if (filterFinger && m.finger !== filterFinger) continue;
      const vals = items.map((s) => {
        const v = getCurArr(s)?.[i];
        if (Number.isFinite(v)) {
          hasAnyFinite = true;
          return v;
        }
        return null;
      });
      series.push({
        label: `J${m.id} ${jointLabel(m.key, { compact: true, lang })}`,
        finger: m.finger,
        role: m.role,
        color: FINGER_COLORS[m.finger] || '#86deed',
        dash: ROLE_DASH[m.role] || [],
        width: m.role === 'flex' ? 2.2 : m.role === 'pip' ? 1.8 : 1.5,
        values: vals,
      });
    }

    for (const f of FINGER_ORDER) {
      if (filterFinger && f !== filterFinger) continue;
      let peak = null;
      for (let i = 0; i < meta.length; i++) {
        if (meta[i].finger !== f) continue;
        const v = latest ? getCurArr(latest)?.[i] : null;
        if (Number.isFinite(v) && (peak === null || Math.abs(v) > Math.abs(peak))) peak = v;
      }
      readouts.push({ label: fingerLabel(f, lang), value: fmtSigned(peak, 2, ' A'), color: FINGER_COLORS[f] });
    }
  }

  // 全轴当前帧真机电流汇总（Σ|I| 与峰值）
  const latestArr = getCurArr(latest);
  let sumAbs = 0;
  let peakSigned = null;
  let latestHasAny = false;
  if (Array.isArray(latestArr)) {
    for (let i = 0; i < meta.length; i++) {
      const v = latestArr[i];
      if (!Number.isFinite(v)) continue;
      latestHasAny = true;
      sumAbs += Math.abs(v);
      if (peakSigned === null || Math.abs(v) > Math.abs(peakSigned)) peakSigned = v;
    }
  }

  return {
    unit: 'A',
    series,
    readouts,
    yOpts: { minSpan: 0.3, symmetric: true, includeZero: true },
    isSingleJoint,
    filterFinger,
    hasAnyFinite,
    latestHasAny,
    sumAbs: latestHasAny ? sumAbs : null,
    peakSigned,
    emptyKey: 'chart.waiting_current',
  };
}

/**
 * 根据单帧各电机实测电流计算指定指腹位置（近节/中节/远节）的纯理论机电受力（N，未扣机械损耗）。
 */
export function computeFingerpadForces(currents, meta, pad = 'distal') {
  const padKey = PAD_LEVELS.includes(pad) ? pad : 'distal';
  const jointForces = [];
  const jointLeversMm = [];
  const flexMax = {};
  const abdMax = {};
  const fingerHasAny = {};
  let hasAnyFinite = false;

  for (let i = 0; i < meta.length; i++) {
    const m = meta[i];
    const leverMm = PAD_LEVER_ARM_MM[m.key]?.[padKey] ?? null;
    jointLeversMm.push(leverMm);
    const cur = Array.isArray(currents) ? currents[i] : null;
    if (!Number.isFinite(cur)) {
      jointForces.push(null);
      continue;
    }
    hasAnyFinite = true;
    fingerHasAny[m.finger] = true;
    if (!Number.isFinite(leverMm) || leverMm <= 0) {
      jointForces.push(0);
      continue;
    }
    const fN = (Math.abs(cur) * MOTOR_KT_PHYS_NM_PER_A) / (leverMm / 1000);
    jointForces.push(fN);
    if (m.role === 'abd') {
      abdMax[m.finger] = Math.max(abdMax[m.finger] || 0, fN);
    } else {
      flexMax[m.finger] = Math.max(flexMax[m.finger] || 0, fN);
    }
  }

  const byFinger = {};
  let activeSum = 0;
  let activeCount = 0;
  let allSum = 0;
  let allCount = 0;
  let peak = null;
  for (const f of FINGER_ORDER) {
    if (!fingerHasAny[f]) {
      byFinger[f] = null;
      continue;
    }
    const val = Math.hypot(flexMax[f] || 0, abdMax[f] || 0);
    byFinger[f] = val;
    allSum += val;
    allCount++;
    if (val > 0.1) {
      activeSum += val;
      activeCount++;
    }
    if (peak === null || val > peak) peak = val;
  }

  const mean = activeCount > 0 ? activeSum / activeCount : (allCount > 0 ? allSum / allCount : null);
  return { pad: padKey, byFinger, jointForces, jointLeversMm, hasAnyFinite, mean, peak };
}

/**
 * 构建右侧「指腹点位理论受力曲线 (N)」绘图规格（纯按实测电流与闭链零位指腹力臂计算）。
 */
export function buildPadForcePlotSpec(
  items,
  meta,
  {
    pad = 'distal',
    selection = 'all',
    isolatedFinger = null,
    showDeviceToggle = false,
    lang = getLang(),
  } = {},
) {
  const padKey = PAD_LEVELS.includes(pad) ? pad : 'distal';
  const getCurArr = (s) => {
    if (!s) return null;
    return showDeviceToggle ? s.gloveCurrentA : s.rawCurrentA;
  };
  const perSample = items.map((s) => computeFingerpadForces(getCurArr(s), meta, padKey));
  const latestPad = perSample.length ? perSample[perSample.length - 1] : null;
  const isSingleJoint = selection.startsWith('joint:');
  const singleIdx = isSingleJoint ? Number(selection.slice(6)) : -1;
  const filterFinger = selection.startsWith('finger:') ? selection.slice(7) : isolatedFinger;

  const series = [];
  const readouts = [];
  let hasAnyFinite = false;

  if (isSingleJoint && singleIdx >= 0 && singleIdx < meta.length) {
    const m = meta[singleIdx];
    const leverMm = PAD_LEVER_ARM_MM[m.key]?.[padKey] ?? null;
    const vals = perSample.map((p) => {
      const v = p.jointForces[singleIdx];
      if (Number.isFinite(v)) {
        hasAnyFinite = true;
        return v;
      }
      return null;
    });
    const color = FINGER_COLORS[m.finger] || COMPARE_COLORS.actual;
    const jName = jointLabel(m.key, { compact: true, lang }) || m.joint;
    series.push({
      label: `J${m.id} ${jName}`,
      finger: m.finger,
      role: m.role,
      color,
      dash: [],
      width: 2.5,
      values: vals,
    });
    const fNow = latestPad ? latestPad.jointForces[singleIdx] : null;
    let winPeak = null;
    for (const v of vals) {
      if (Number.isFinite(v) && (winPeak === null || v > winPeak)) winPeak = v;
    }
    readouts.push(
      { label: t('chart.pad_force_val', null, lang), value: fmtNum(fNow, 2, ' N'), color },
      {
        label: t('chart.pad_lever_arm', null, lang),
        value: Number.isFinite(leverMm) ? `${leverMm.toFixed(1)} mm` : t('chart.pad_not_acting', null, lang),
        color: '#86deed',
      },
      { label: t('chart.pad_win_peak', null, lang), value: fmtNum(winPeak, 2, ' N'), color: '#f4ca89' },
    );
  } else {
    const fingers = filterFinger ? [filterFinger] : FINGER_ORDER;
    for (const f of fingers) {
      const vals = perSample.map((p) => {
        const v = p.byFinger[f];
        if (Number.isFinite(v)) {
          hasAnyFinite = true;
          return v;
        }
        return null;
      });
      series.push({
        label: fingerLabel(f, lang),
        finger: f,
        color: FINGER_COLORS[f],
        dash: [],
        width: 2.3,
        values: vals,
      });
      const fNow = latestPad ? latestPad.byFinger[f] : null;
      readouts.push({ label: fingerLabel(f, lang), value: fmtNum(fNow, 2, ' N'), color: FINGER_COLORS[f] });
    }
  }

  return {
    unit: 'N',
    pad: padKey,
    series,
    readouts,
    yOpts: { minSpan: 2.0, symmetric: false, includeZero: true },
    isSingleJoint,
    filterFinger,
    hasAnyFinite,
    latestHasAny: Boolean(latestPad?.hasAnyFinite),
    mean: latestPad?.mean ?? null,
    peak: latestPad?.peak ?? null,
    latestByFinger: latestPad?.byFinger || {},
    emptyKey: 'chart.waiting_pad_force',
  };
}

/**
 * 通用实时曲线渲染面板（同时支持角度曲线模式与力反馈仿真/真机双曲线对比模式，右侧同步绘制真机电机电流与指腹理论受力曲线）。
 */
export class TelemetryChartPanel {
  constructor(container, { showDeviceToggle = false, onDeviceChange = null } = {}) {
    this.container = container;
    this.showDeviceToggle = showDeviceToggle;
    this.onDeviceChange = onDeviceChange;
    this.mode = 'angles';       // 'angles' | 'force'
    this.rightView = 'current'; // 右侧视图：'current' | 'pad_force'
    this.padLevel = 'distal';   // 指腹基准：'proximal' | 'middle' | 'distal'
    this.robot = 'wuji';        // Demo 3 灵巧手类型：'wuji' | 'sharpa'
    this.device = 'glove';      // Demo 3 角度模式可选 'glove' | 'wuji' (灵巧手侧)
    this.selection = 'all';     // 'all' | 'finger:<name>' | 'joint:<idx>'
    this.isolatedFinger = null; // 点击图例快速高亮/隔离某根手指
    this.windowSec = 10;
    this.paused = false;
    this.meta = [];
    this.metaSig = '';
    this.buffer = new TimeSeriesBuffer(25000, 600);
    this.lastSnapshot = null;
    this.buildDOM();
  }

  buildDOM() {
    this.container.classList.add('telemetry-chart-panel');
    this.container.replaceChildren();

    // 1. 顶部工具条（关节分析选择器 + 前后切轴 + 时间窗 + 暂停/清空）
    const bar = document.createElement('div');
    bar.className = 'tc-toolbar';

    const left = document.createElement('div');
    left.className = 'tc-toolbar-group';

    if (this.showDeviceToggle) {
      this.deviceWrap = document.createElement('div');
      this.deviceWrap.className = 'tc-device-tabs';
      this.btnGlove = document.createElement('button');
      this.btnGlove.type = 'button';
      this.btnGlove.className = 'tc-pill-btn';
      this.btnGlove.dataset.device = 'glove';
      this.btnWuji = document.createElement('button');
      this.btnWuji.type = 'button';
      this.btnWuji.className = 'tc-pill-btn';
      this.btnWuji.dataset.device = 'wuji';
      this.btnGlove.addEventListener('click', () => this.setDevice('glove'));
      this.btnWuji.addEventListener('click', () => this.setDevice('wuji'));
      this.deviceWrap.append(this.btnGlove, this.btnWuji);
      left.append(this.deviceWrap);
    }

    const jointLabelEl = document.createElement('label');
    jointLabelEl.className = 'tc-select-label';
    this.jointSelectText = document.createElement('span');
    this.jointSelect = document.createElement('select');
    this.jointSelect.className = 'tc-select';
    this.jointSelect.addEventListener('change', () => {
      this.selection = this.jointSelect.value || 'all';
      this.isolatedFinger = null;
      this.render();
    });
    jointLabelEl.append(this.jointSelectText, this.jointSelect);

    this.btnPrev = document.createElement('button');
    this.btnPrev.type = 'button';
    this.btnPrev.className = 'tc-icon-btn';
    this.btnPrev.textContent = '◀';
    this.btnPrev.addEventListener('click', () => this.stepJoint(-1));

    this.btnNext = document.createElement('button');
    this.btnNext.type = 'button';
    this.btnNext.className = 'tc-icon-btn';
    this.btnNext.textContent = '▶';
    this.btnNext.addEventListener('click', () => this.stepJoint(1));

    left.append(jointLabelEl, this.btnPrev, this.btnNext);

    const right = document.createElement('div');
    right.className = 'tc-toolbar-group';

    const winLabel = document.createElement('label');
    winLabel.className = 'tc-select-label';
    this.winLabelText = document.createElement('span');
    this.winSelect = document.createElement('select');
    this.winSelect.className = 'tc-select';
    for (const sec of [5, 10, 20]) {
      this.winSelect.append(new Option(`${sec}s`, String(sec)));
    }
    this.winSelect.value = String(this.windowSec);
    this.winSelect.addEventListener('change', () => {
      this.windowSec = Number(this.winSelect.value) || 10;
      this.render();
    });
    winLabel.append(this.winLabelText, this.winSelect);

    this.btnPause = document.createElement('button');
    this.btnPause.type = 'button';
    this.btnPause.className = 'tc-action-btn';
    this.btnPause.addEventListener('click', () => {
      this.paused = !this.paused;
      this.updateLabels();
      if (!this.paused) this.render();
    });

    this.btnClear = document.createElement('button');
    this.btnClear.type = 'button';
    this.btnClear.className = 'tc-action-btn';
    this.btnClear.addEventListener('click', () => {
      this.buffer.clear();
      this.render();
    });

    right.append(winLabel, this.btnPause, this.btnClear);
    bar.append(left, right);

    // 2. 左右双曲线同步视区（左侧：角度或力反馈对比曲线；右侧：各关节真机电机电流曲线）
    this.mainGrid = document.createElement('div');
    this.mainGrid.className = 'tc-main';

    const leftPane = document.createElement('div');
    leftPane.className = 'tc-pane';
    const leftHead = document.createElement('div');
    leftHead.className = 'tc-pane-head';
    this.leftTitleEl = document.createElement('span');
    this.leftTitleEl.className = 'tc-pane-title';
    leftHead.append(this.leftTitleEl);
    this.readoutBar = document.createElement('div');
    this.readoutBar.className = 'tc-readout-bar';
    this.canvasWrap = document.createElement('div');
    this.canvasWrap.className = 'tc-canvas-wrap';
    this.canvas = document.createElement('canvas');
    this.canvas.className = 'tc-canvas';
    this.ctx = this.canvas.getContext('2d');
    this.canvasWrap.append(this.canvas);
    leftPane.append(leftHead, this.readoutBar, this.canvasWrap);

    const rightPane = document.createElement('div');
    rightPane.className = 'tc-pane';
    const curHead = document.createElement('div');
    curHead.className = 'tc-pane-head';
    const rightTabs = document.createElement('div');
    rightTabs.className = 'tc-right-tabs';
    this.btnRightCurrent = document.createElement('button');
    this.btnRightCurrent.type = 'button';
    this.btnRightCurrent.className = 'tc-mini-tab';
    this.btnRightCurrent.addEventListener('click', () => {
      if (this.rightView === 'current') return;
      this.rightView = 'current';
      this.updateLabels();
      this.render();
    });
    this.btnRightPadForce = document.createElement('button');
    this.btnRightPadForce.type = 'button';
    this.btnRightPadForce.className = 'tc-mini-tab';
    this.btnRightPadForce.addEventListener('click', () => {
      if (this.rightView === 'pad_force') return;
      this.rightView = 'pad_force';
      this.updateLabels();
      this.render();
    });
    rightTabs.append(this.btnRightCurrent, this.btnRightPadForce);
    this.currentPeakEl = document.createElement('span');
    this.currentPeakEl.className = 'tc-current-peak';
    curHead.append(rightTabs, this.currentPeakEl);
    this.currentReadoutBar = document.createElement('div');
    this.currentReadoutBar.className = 'tc-readout-bar';
    this.currentCanvasWrap = document.createElement('div');
    this.currentCanvasWrap.className = 'tc-canvas-wrap';
    this.currentCanvas = document.createElement('canvas');
    this.currentCanvas.className = 'tc-canvas';
    this.currentCtx = this.currentCanvas.getContext('2d');
    this.currentCanvasWrap.append(this.currentCanvas);

    // 右侧底部：常驻五指各截指腹理论受力条（近节 / 中节 / 远节一键切换）
    this.padStrip = document.createElement('div');
    this.padStrip.className = 'tc-pad-strip';
    const padLeft = document.createElement('div');
    padLeft.className = 'tc-pad-controls';
    this.padLabelEl = document.createElement('span');
    this.padLabelEl.className = 'tc-pad-label';
    const padTabWrap = document.createElement('div');
    padTabWrap.className = 'tc-pad-tabs';
    this.padButtons = {};
    for (const lvl of PAD_LEVELS) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'tc-pad-btn';
      btn.dataset.pad = lvl;
      btn.addEventListener('click', () => {
        if (this.padLevel === lvl) return;
        this.padLevel = lvl;
        this.updateLabels();
        this.render();
      });
      this.padButtons[lvl] = btn;
      padTabWrap.append(btn);
    }
    padLeft.append(this.padLabelEl, padTabWrap);
    this.padPillsEl = document.createElement('div');
    this.padPillsEl.className = 'tc-pad-pills';
    this.padStrip.append(padLeft, this.padPillsEl);

    rightPane.append(curHead, this.currentReadoutBar, this.currentCanvasWrap, this.padStrip);

    this.mainGrid.append(leftPane, rightPane);

    // 3. 下方颜色与线型注释区（清晰标明每根颜色对应的手指 + 仿真/真机曲线说明）
    this.legendEl = document.createElement('div');
    this.legendEl.className = 'tc-legend';

    this.container.append(bar, this.mainGrid, this.legendEl);

    if (typeof ResizeObserver !== 'undefined') {
      this._rafResize = 0;
      this.resizeObserver = new ResizeObserver(() => {
        if (this._rafResize) return;
        this._rafResize = requestAnimationFrame(() => {
          this._rafResize = 0;
          this.render();
        });
      });
      this.resizeObserver.observe(this.canvasWrap);
      this.resizeObserver.observe(this.currentCanvasWrap);
    }
    this.updateLabels();
  }

  syncMetaFromSnapshot(snapshot) {
    if (!snapshot) return;
    const activeMeta = this.resolveMeta(snapshot);
    this.meta = activeMeta;
    this.metaSig = activeMeta.map((m) => `${m.id}:${m.key}`).join('|');
  }

  setMode(mode) {
    if (mode !== 'angles' && mode !== 'force') return;
    this.mode = mode;
    if (this.deviceWrap) {
      this.deviceWrap.hidden = mode !== 'angles';
    }
    this.syncMetaFromSnapshot(this.lastSnapshot);
    this.updateLabels();
    this.render();
  }

  setRobot(robot) {
    const next = robot === 'sharpa' ? 'sharpa' : 'wuji';
    if (this.robot === next) return;
    this.robot = next;
    this.metaSig = '';
    this.updateLabels();
    this.render();
  }

  setDevice(device) {
    const next = device === 'wuji' ? 'wuji' : 'glove';
    if (this.device === next) return;
    this.device = next;
    this.selection = 'all';
    this.isolatedFinger = null;
    this.metaSig = '';
    this.syncMetaFromSnapshot(this.lastSnapshot);
    if (this.onDeviceChange) this.onDeviceChange(next);
    this.updateLabels();
    this.render();
  }

  stepJoint(dir) {
    const count = this.meta.length;
    if (!count) return;
    if (this.selection.startsWith('joint:')) {
      const cur = Number(this.selection.slice(6));
      const next = (cur + dir + count) % count;
      this.selection = `joint:${next}`;
    } else {
      this.selection = dir > 0 ? 'joint:0' : `joint:${count - 1}`;
    }
    this.isolatedFinger = null;
    this.jointSelect.value = this.selection;
    this.render();
  }

  updateLabels() {
    const lang = getLang();
    if (this.jointSelectText) this.jointSelectText.textContent = t('chart.joint_scope', null, lang);
    if (this.winLabelText) this.winLabelText.textContent = t('chart.window', null, lang);
    if (this.btnPause) {
      this.btnPause.textContent = t(this.paused ? 'chart.resume' : 'chart.pause', null, lang);
      this.btnPause.dataset.active = this.paused ? 'yes' : 'no';
    }
    if (this.btnClear) this.btnClear.textContent = t('chart.clear', null, lang);
    if (this.btnPrev) this.btnPrev.title = t('chart.prev_joint', null, lang);
    if (this.btnNext) this.btnNext.title = t('chart.next_joint', null, lang);
    if (this.btnGlove) {
      this.btnGlove.textContent = t('chart.dev_glove', null, lang);
      this.btnGlove.setAttribute('aria-pressed', String(this.device === 'glove'));
    }
    if (this.btnWuji) {
      this.btnWuji.textContent = t(this.robot === 'sharpa' ? 'chart.dev_sharpa' : 'chart.dev_wuji', null, lang);
      this.btnWuji.setAttribute('aria-pressed', String(this.device === 'wuji'));
    }
    if (this.btnRightCurrent) {
      this.btnRightCurrent.textContent = t('chart.right_tab_current', null, lang);
      this.btnRightCurrent.setAttribute('aria-pressed', String(this.rightView === 'current'));
    }
    if (this.btnRightPadForce) {
      this.btnRightPadForce.textContent = t('chart.right_tab_pad_force', null, lang);
      this.btnRightPadForce.setAttribute('aria-pressed', String(this.rightView === 'pad_force'));
    }
    if (this.padLabelEl) {
      this.padLabelEl.textContent = t('chart.pad_label', null, lang);
      this.padStrip.title = t('chart.pad_formula_tip', null, lang);
    }
    if (this.padButtons) {
      const padKeyMap = {
        proximal: 'chart.pad_proximal',
        middle: 'chart.pad_middle',
        distal: 'chart.pad_distal',
      };
      for (const lvl of PAD_LEVELS) {
        const btn = this.padButtons[lvl];
        if (!btn) continue;
        btn.textContent = t(padKeyMap[lvl], null, lang);
        btn.setAttribute('aria-pressed', String(this.padLevel === lvl));
      }
    }
    this.rebuildJointOptions();
  }

  rebuildJointOptions() {
    const lang = getLang();
    const prev = this.selection;
    this.jointSelect.replaceChildren();
    this.jointSelect.append(new Option(t('chart.scope_all', null, lang), 'all'));

    const fingerGroup = document.createElement('optgroup');
    fingerGroup.label = t('chart.group_fingers', null, lang);
    for (const f of FINGER_ORDER) {
      fingerGroup.append(new Option(fingerLabel(f, lang), `finger:${f}`));
    }
    this.jointSelect.append(fingerGroup);

    if (this.meta.length) {
      const jointGroup = document.createElement('optgroup');
      jointGroup.label = t('chart.group_joints', null, lang);
      for (let i = 0; i < this.meta.length; i++) {
        const m = this.meta[i];
        const jName = jointLabel(m.key, { compact: true, lang }) || m.joint;
        jointGroup.append(new Option(`J${m.id} · ${jName}`, `joint:${i}`));
      }
      this.jointSelect.append(jointGroup);
    }

    const valid = [...this.jointSelect.options].some((o) => o.value === prev);
    this.selection = valid ? prev : 'all';
    this.jointSelect.value = this.selection;
  }

  pushSample(tMs, snapshot) {
    if (!snapshot) return;
    if (snapshot.robot && snapshot.robot !== this.robot) {
      this.robot = snapshot.robot === 'sharpa' ? 'sharpa' : 'wuji';
      this.updateLabels();
    }
    const activeMeta = this.resolveMeta(snapshot);
    const sig = activeMeta.map((m) => `${m.id}:${m.key}`).join('|');
    if (sig !== this.metaSig) {
      this.meta = activeMeta;
      this.metaSig = sig;
      this.rebuildJointOptions();
    }
    this.lastSnapshot = snapshot;
    if (!this.paused) {
      this.buffer.push(tMs, snapshot);
    }
  }

  resolveMeta(snapshot) {
    if (this.showDeviceToggle) {
      if (this.mode === 'angles' && this.device === 'wuji' && snapshot.wujiMeta?.length) {
        return snapshot.wujiMeta;
      }
      return snapshot.gloveMeta || [];
    }
    return snapshot.meta || [];
  }

  clear() {
    this.buffer.clear();
    this.render();
  }

  buildPlotSpec(items) {
    const lang = getLang();
    const meta = this.meta;
    const isAngles = this.mode === 'angles';
    const isSingleJoint = this.selection.startsWith('joint:');
    const singleIdx = isSingleJoint ? Number(this.selection.slice(6)) : -1;
    const filterFinger = this.selection.startsWith('finger:')
      ? this.selection.slice(7)
      : this.isolatedFinger;

    const series = [];
    const latest = items.length ? items[items.length - 1] : null;
    const readouts = [];

    if (isAngles) {
      const useWuji = this.showDeviceToggle && this.device === 'wuji';
      const getAct = (s) => (this.showDeviceToggle ? (useWuji ? s.wujiAngleActual : s.gloveAngleActual) : s.angleActual);
      const getSim = (s) => (this.showDeviceToggle ? (useWuji ? s.wujiAngleTarget : s.gloveAngleTarget) : s.angleSim);

      if (isSingleJoint && singleIdx >= 0 && singleIdx < meta.length) {
        const m = meta[singleIdx];
        const actVals = items.map((s) => getAct(s)?.[singleIdx] ?? null);
        const simVals = items.map((s) => getSim(s)?.[singleIdx] ?? null);
        const fingerColor = FINGER_COLORS[m.finger] || COMPARE_COLORS.actual;
        const lblActual = t(this.showDeviceToggle ? 'chart.curve_actual_deg' : 'chart.curve_input_deg', null, lang);
        const lblSim = t(this.showDeviceToggle ? 'chart.curve_target_deg' : 'chart.curve_sim_deg', null, lang);

        series.push({
          label: lblActual,
          color: fingerColor,
          dash: [],
          width: 2.5,
          values: actVals,
        });
        series.push({
          label: lblSim,
          color: COMPARE_COLORS.target,
          dash: [6, 4],
          width: 2.0,
          values: simVals,
        });

        const aNow = latest ? getAct(latest)?.[singleIdx] : null;
        const sNow = latest ? getSim(latest)?.[singleIdx] : null;
        const err = Number.isFinite(aNow) && Number.isFinite(sNow) ? sNow - aNow : null;
        readouts.push(
          { label: lblActual, value: fmtNum(aNow, 1, '°'), color: fingerColor },
          { label: lblSim, value: fmtNum(sNow, 1, '°'), color: COMPARE_COLORS.target },
          { label: t('chart.delta', null, lang), value: fmtSigned(err, 1, '°'), color: '#a6bfce' },
        );
      } else {
        for (let i = 0; i < meta.length; i++) {
          const m = meta[i];
          if (filterFinger && m.finger !== filterFinger) continue;
          const vals = items.map((s) => getAct(s)?.[i] ?? null);
          const color = FINGER_COLORS[m.finger] || '#86deed';
          series.push({
            label: `J${m.id} ${jointLabel(m.key, { compact: true, lang })}`,
            finger: m.finger,
            role: m.role,
            color,
            dash: ROLE_DASH[m.role] || [],
            width: m.role === 'flex' ? 2.2 : m.role === 'pip' ? 1.8 : 1.5,
            values: vals,
          });
        }
        // 摘要显示五指当前最大角度
        for (const f of FINGER_ORDER) {
          if (filterFinger && f !== filterFinger) continue;
          let peak = null;
          for (let i = 0; i < meta.length; i++) {
            if (meta[i].finger !== f) continue;
            const v = latest ? getAct(latest)?.[i] : null;
            if (Number.isFinite(v) && (peak === null || Math.abs(v) > Math.abs(peak))) peak = v;
          }
          readouts.push({ label: fingerLabel(f, lang), value: fmtNum(peak, 1, '°'), color: FINGER_COLORS[f] });
        }
      }
      return {
        unit: '°',
        series,
        readouts,
        yOpts: { minSpan: 30, symmetric: false, includeZero: true },
        isSingleJoint,
        filterFinger,
      };
    }

    // === 力反馈对比曲线模式 (force)：仿真曲线 vs 真机响应曲线 ===
    if (isSingleJoint && singleIdx >= 0 && singleIdx < meta.length) {
      const m = meta[singleIdx];
      const simVals = items.map((s) => s.forceSim?.[singleIdx] ?? null);
      const realVals = items.map((s) => s.forceReal?.[singleIdx] ?? null);
      const planVals = !this.showDeviceToggle ? items.map((s) => s.forcePlanned?.[singleIdx] ?? null) : null;

      const handLoadKey = this.robot === 'sharpa' ? 'chart.curve_sharpa_load' : 'chart.curve_wuji_load';
      const lblSim = t(this.showDeviceToggle ? handLoadKey : 'chart.curve_sim_force', null, lang);
      const lblReal = t(this.showDeviceToggle ? 'chart.curve_glove_resp' : 'chart.curve_hw_resp', null, lang);
      const lblPlan = t('chart.curve_nominal_plan', null, lang);

      series.push({
        label: lblSim,
        color: COMPARE_COLORS.sim,
        dash: [],
        width: 2.6,
        values: simVals,
      });
      series.push({
        label: lblReal,
        color: COMPARE_COLORS.real,
        dash: [],
        width: 2.3,
        values: realVals,
      });
      if (planVals) {
        series.push({
          label: lblPlan,
          color: COMPARE_COLORS.planned,
          dash: [6, 4],
          width: 1.7,
          values: planVals,
        });
      }

      const simNow = latest ? latest.forceSim?.[singleIdx] : null;
      const realNow = latest ? latest.forceReal?.[singleIdx] : null;
      const planNow = latest && !this.showDeviceToggle ? latest.forcePlanned?.[singleIdx] : null;
      const rawA = latest && !this.showDeviceToggle ? latest.rawCurrentA?.[singleIdx] : null;
      const rawContact = latest && !this.showDeviceToggle ? latest.rawContactNm?.[singleIdx] : null;
      const rawSim = latest && this.showDeviceToggle
        ? latest.forceSimRaw?.[singleIdx] : null;

      const simExtra = Number.isFinite(rawSim)
        ? (latest.forceSimUnit === 'A' ? ` (${rawSim.toFixed(2)} A)` : ` (${rawSim.toFixed(3)} N·m)`)
        : (Number.isFinite(rawContact) ? ` (${t('chart.raw_proj', null, lang)} ${rawContact.toFixed(3)} N·m)` : '');
      const realExtra = Number.isFinite(rawA) ? ` (${rawA.toFixed(2)} A)` : (
        !this.showDeviceToggle && latest?.realSource === 'off' ? ` · ${t('chart.hw_off', null, lang)}` : ''
      );
      readouts.push(
        { label: lblSim, value: `${fmtNum(simNow, 1, ' mN·m')}${simExtra}`, color: COMPARE_COLORS.sim },
        { label: lblReal, value: `${fmtNum(realNow, 1, ' mN·m')}${realExtra}`, color: COMPARE_COLORS.real },
      );
      if (planVals) {
        readouts.push({ label: lblPlan, value: fmtNum(planNow, 1, ' mN·m'), color: COMPARE_COLORS.planned });
      }
      const diff = Number.isFinite(simNow) && Number.isFinite(realNow) ? realNow - simNow : null;
      readouts.push({ label: t('chart.delta', null, lang), value: fmtSigned(diff, 1, ' mN·m'), color: '#a6bfce' });

      return {
        unit: 'mN·m',
        series,
        readouts,
        yOpts: { minSpan: 40, symmetric: true, includeZero: true },
        isSingleJoint: true,
        singleMeta: m,
        filterFinger: null,
      };
    }

    // 全部手指或单根手指总览：按手指分色，实线 = 仿真曲线，虚线 = 真机响应曲线
    const activeFingers = filterFinger ? [filterFinger] : FINGER_ORDER;
    for (const f of activeFingers) {
      const idxs = [];
      for (let i = 0; i < meta.length; i++) {
        if (meta[i].finger === f) idxs.push(i);
      }
      if (!idxs.length) continue;
      const color = FINGER_COLORS[f];

      const simPeak = items.map((s) => pickSignedPeak(s.forceSim, idxs));
      const realPeak = items.map((s) => pickSignedPeak(s.forceReal, idxs));

      series.push({
        label: `${fingerLabel(f, lang)} · ${t('chart.short_sim', null, lang)}`,
        finger: f,
        color,
        dash: [],
        width: 2.3,
        values: simPeak,
      });
      series.push({
        label: `${fingerLabel(f, lang)} · ${t('chart.short_real', null, lang)}`,
        finger: f,
        color,
        dash: [6, 4],
        width: 1.8,
        values: realPeak,
      });

      const sNow = latest ? pickSignedPeak(latest.forceSim, idxs) : null;
      const rNow = latest ? pickSignedPeak(latest.forceReal, idxs) : null;
      readouts.push({
        label: fingerLabel(f, lang),
        value: `${t('chart.short_sim', null, lang)} ${fmtNum(sNow, 1, '')} / ${t('chart.short_real', null, lang)} ${fmtNum(rNow, 1, ' mN·m')}`,
        color,
      });
    }

    return {
      unit: 'mN·m',
      series,
      readouts,
      yOpts: { minSpan: 40, symmetric: true, includeZero: true },
      isSingleJoint: false,
      filterFinger,
    };
  }

  render() {
    if (this.container.hidden) return;
    const lang = getLang();
    const { items, tStart, tEnd } = this.buffer.window(this.windowSec);
    const spec = this.buildPlotSpec(items);
    if (this.leftTitleEl) {
      this.leftTitleEl.textContent = t(
        this.mode === 'angles' ? 'chart.pane_angles' : 'chart.pane_force',
        null,
        lang,
      );
    }
    this.renderReadouts(spec.readouts, this.readoutBar);
    this.drawPlot(this.canvas, this.ctx, this.canvasWrap, items, tStart, tEnd, spec);
    this.renderCurrentChart(items, tStart, tEnd);
    this.renderLegend(spec);
  }

  renderCurrentChart(items, tStart, tEnd) {
    if (!this.currentCanvas || !this.currentCtx) return;
    const lang = getLang();
    const latest = items.length ? items[items.length - 1] : this.lastSnapshot;
    const useRealWujiCurrent = Boolean(
      this.showDeviceToggle &&
      this.mode === 'angles' &&
      this.device === 'wuji' &&
      latest &&
      !latest.simulated &&
      latest.wujiLoadUnit === 'A',
    );

    const gloveMeta = this.showDeviceToggle ? (latest?.gloveMeta || this.meta) : this.meta;
    const currentMeta = this.showDeviceToggle
      ? (useRealWujiCurrent ? (latest?.wujiMeta || this.meta) : gloveMeta)
      : this.meta;

    // 若左侧正在查看 20/22 轴灵巧手的单关节而右侧显示 16 轴手套指标，则按同手指过滤右侧曲线避免轴号错位
    let rightSelection = this.selection;
    const targetMeta = this.rightView === 'pad_force' ? gloveMeta : currentMeta;
    if (targetMeta !== this.meta && this.selection.startsWith('joint:')) {
      const idx = Number(this.selection.slice(6));
      const finger = this.meta[idx]?.finger;
      rightSelection = finger ? `finger:${finger}` : 'all';
    }

    // 同步更新底部常驻五指指腹理论受力条（无论右侧曲线显示电流还是理论力，均可同屏看五指 N 值）
    const latestCurArr = latest ? (this.showDeviceToggle ? latest.gloveCurrentA : latest.rawCurrentA) : null;
    const latestPadSummary = computeFingerpadForces(latestCurArr, gloveMeta, this.padLevel);
    if (this.padPillsEl) {
      const chips = [];
      for (const f of FINGER_ORDER) {
        const chip = document.createElement('span');
        chip.className = 'tc-pad-chip';
        const dot = document.createElement('span');
        dot.className = 'tc-dot';
        dot.style.background = FINGER_COLORS[f];
        const lbl = document.createElement('span');
        lbl.className = 'tc-pad-fname';
        lbl.textContent = fingerLabel(f, lang);
        const val = document.createElement('strong');
        val.className = 'tc-pad-fval';
        const fVal = latestPadSummary.byFinger[f];
        val.textContent = Number.isFinite(fVal) ? `${fVal.toFixed(2)} N` : '—';
        chip.append(dot, lbl, val);
        chips.push(chip);
      }
      this.padPillsEl.replaceChildren(...chips);
    }

    if (this.rightView === 'pad_force') {
      const padSpec = buildPadForcePlotSpec(items, gloveMeta, {
        pad: this.padLevel,
        selection: rightSelection,
        isolatedFinger: this.isolatedFinger,
        showDeviceToggle: this.showDeviceToggle,
        lang,
      });
      if (this.currentPeakEl) {
        if (padSpec.latestHasAny && Number.isFinite(padSpec.mean) && Number.isFinite(padSpec.peak)) {
          this.currentPeakEl.textContent = t(
            'chart.pad_summary',
            { avg: padSpec.mean.toFixed(2), peak: padSpec.peak.toFixed(2) },
            lang,
          );
          this.currentPeakEl.dataset.active = 'yes';
        } else {
          this.currentPeakEl.textContent = t('chart.current_hw_off', null, lang);
          this.currentPeakEl.dataset.active = 'no';
        }
      }
      this.renderReadouts(padSpec.readouts, this.currentReadoutBar);
      this.drawPlot(this.currentCanvas, this.currentCtx, this.currentCanvasWrap, items, tStart, tEnd, padSpec);
      return;
    }

    const curSpec = buildCurrentPlotSpec(items, currentMeta, {
      selection: rightSelection,
      isolatedFinger: this.isolatedFinger,
      showDeviceToggle: this.showDeviceToggle,
      useRealWujiCurrent,
      lang,
    });

    if (this.currentPeakEl) {
      if (curSpec.latestHasAny && Number.isFinite(curSpec.sumAbs) && Number.isFinite(curSpec.peakSigned)) {
        const peakTxt = `${curSpec.peakSigned >= 0 ? '+' : ''}${curSpec.peakSigned.toFixed(2)}`;
        this.currentPeakEl.textContent = t(
          'chart.current_summary',
          { sum: curSpec.sumAbs.toFixed(2), peak: peakTxt },
          lang,
        );
        this.currentPeakEl.dataset.active = 'yes';
      } else {
        this.currentPeakEl.textContent = t('chart.current_hw_off', null, lang);
        this.currentPeakEl.dataset.active = 'no';
      }
    }

    this.renderReadouts(curSpec.readouts, this.currentReadoutBar);
    this.drawPlot(this.currentCanvas, this.currentCtx, this.currentCanvasWrap, items, tStart, tEnd, curSpec);
  }

  renderReadouts(readouts, targetBar = this.readoutBar) {
    if (!targetBar) return;
    targetBar.replaceChildren();
    for (const item of readouts) {
      const pill = document.createElement('span');
      pill.className = 'tc-readout-pill';
      const dot = document.createElement('span');
      dot.className = 'tc-dot';
      dot.style.background = item.color;
      const name = document.createElement('span');
      name.className = 'tc-readout-label';
      name.textContent = item.label;
      const val = document.createElement('strong');
      val.className = 'tc-readout-val';
      val.textContent = item.value;
      pill.append(dot, name, val);
      targetBar.append(pill);
    }
  }

  renderLegend(spec) {
    const lang = getLang();
    this.legendEl.replaceChildren();

    if (spec.isSingleJoint) {
      // 单关节对比注释：明确标注每根曲线颜色和虚实线含义
      const row = document.createElement('div');
      row.className = 'tc-legend-row';
      for (const s of spec.series) {
        const chip = document.createElement('span');
        chip.className = 'tc-legend-item';
        const swatch = document.createElement('span');
        swatch.className = 'tc-line-swatch' + (s.dash?.length ? ' dashed' : '');
        swatch.style.borderColor = s.color;
        const txt = document.createElement('span');
        txt.textContent = s.label;
        chip.append(swatch, txt);
        row.append(chip);
      }
      const hint = document.createElement('span');
      hint.className = 'tc-legend-hint';
      hint.textContent = t(
        this.mode === 'force' ? 'chart.compare_hint_force' : 'chart.compare_hint_angle',
        null,
        lang,
      );
      row.append(hint);
      this.legendEl.append(row);
      return;
    }

    // 多指视图：下方明确注释每根不同颜色的线代表哪个手指（支持点击快速过滤单指）
    const fingerRow = document.createElement('div');
    fingerRow.className = 'tc-legend-row';
    const note = document.createElement('span');
    note.className = 'tc-legend-title';
    note.textContent = t('chart.legend_fingers_note', null, lang);
    fingerRow.append(note);

    for (const f of FINGER_ORDER) {
      const ids = this.meta.filter((m) => m.finger === f).map((m) => `J${m.id}`);
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'tc-finger-chip';
      const active = !spec.filterFinger || spec.filterFinger === f;
      btn.dataset.dim = active ? 'no' : 'yes';
      btn.dataset.selected = this.isolatedFinger === f ? 'yes' : 'no';
      btn.addEventListener('click', () => {
        if (this.selection.startsWith('finger:')) {
          this.selection = 'all';
          this.jointSelect.value = 'all';
        }
        this.isolatedFinger = this.isolatedFinger === f ? null : f;
        this.render();
      });
      const swatch = document.createElement('span');
      swatch.className = 'tc-line-swatch';
      swatch.style.borderColor = FINGER_COLORS[f];
      const text = document.createElement('span');
      text.textContent = ids.length ? `${fingerLabel(f, lang)} (${ids.join('/')})` : fingerLabel(f, lang);
      btn.append(swatch, text);
      fingerRow.append(btn);
    }
    this.legendEl.append(fingerRow);

    // 线型注释行
    const styleRow = document.createElement('div');
    styleRow.className = 'tc-legend-row tc-legend-styles';
    if (this.mode === 'angles') {
      const items = [
        { cls: '', text: t('chart.style_flex', null, lang) },
        { cls: ' dashed', text: t('chart.style_pip', null, lang) },
        { cls: ' dotted', text: t('chart.style_abd', null, lang) },
      ];
      for (const it of items) {
        const span = document.createElement('span');
        span.className = 'tc-legend-item';
        const sw = document.createElement('span');
        sw.className = 'tc-line-swatch' + it.cls;
        sw.style.borderColor = '#a6bfce';
        const tx = document.createElement('span');
        tx.textContent = it.text;
        span.append(sw, tx);
        styleRow.append(span);
      }
    } else {
      const simItem = document.createElement('span');
      simItem.className = 'tc-legend-item';
      const swSim = document.createElement('span');
      swSim.className = 'tc-line-swatch';
      swSim.style.borderColor = '#d8eff5';
      const handLoadKey = this.robot === 'sharpa' ? 'chart.curve_sharpa_load' : 'chart.curve_wuji_load';
      simItem.append(swSim, document.createTextNode(t(this.showDeviceToggle ? handLoadKey : 'chart.curve_sim_force', null, lang)));

      const realItem = document.createElement('span');
      realItem.className = 'tc-legend-item';
      const swReal = document.createElement('span');
      swReal.className = 'tc-line-swatch dashed';
      swReal.style.borderColor = '#d8eff5';
      realItem.append(swReal, document.createTextNode(t(this.showDeviceToggle ? 'chart.curve_glove_resp' : 'chart.curve_hw_resp', null, lang)));

      const tip = document.createElement('span');
      tip.className = 'tc-legend-hint';
      tip.textContent = t('chart.tip_select_joint', null, lang);
      styleRow.append(simItem, realItem, tip);
    }
    this.legendEl.append(styleRow);
  }

  drawPlot(canvas, ctx, wrap, items, tStart, tEnd, spec) {
    const rect = wrap.getBoundingClientRect();
    const cssW = Math.max(280, Math.round(rect.width || 560));
    const cssH = Math.max(240, Math.round(rect.height || 310));
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(cssW * dpr) || canvas.height !== Math.round(cssH * dpr)) {
      canvas.width = Math.round(cssW * dpr);
      canvas.height = Math.round(cssH * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // 背景
    ctx.fillStyle = '#0b1521';
    ctx.fillRect(0, 0, cssW, cssH);

    const padL = 58;
    const padR = 16;
    const padT = 24;
    const padB = 28;
    const plotW = Math.max(40, cssW - padL - padR);
    const plotH = Math.max(40, cssH - padT - padB);

    const { min: yMin, max: yMax, step: yStep } = computeYRange(spec.series, spec.yOpts);
    const yToPx = (v) => padT + plotH * (1 - (v - yMin) / Math.max(yMax - yMin, 1e-6));
    const tSpan = Math.max(tEnd - tStart, this.windowSec * 1000);
    const tToPx = (tMs) => padL + plotW * ((tMs - (tEnd - tSpan)) / tSpan);

    // 水平网格与 Y 轴刻度
    ctx.font = '12px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    const ticks = [];
    for (let v = yMin; v <= yMax + yStep * 0.01; v += yStep) {
      ticks.push(Math.abs(v) < 1e-9 ? 0 : Number(v.toFixed(4)));
    }
    for (const v of ticks) {
      const y = Math.round(yToPx(v)) + 0.5;
      ctx.strokeStyle = v === 0 ? '#385772' : '#182b3e';
      ctx.lineWidth = v === 0 ? 1.4 : 1;
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + plotW, y);
      ctx.stroke();

      ctx.fillStyle = v === 0 ? '#c8e3f0' : '#85a6bd';
      const label = Math.abs(v) >= 100
        ? v.toFixed(0)
        : (Math.abs(yStep) < 0.1 ? v.toFixed(2) : (Math.abs(yStep) < 1 ? v.toFixed(1) : v.toFixed(0)));
      ctx.fillText(label, padL - 8, y);
    }

    // Y 轴单位角标（置于绘图区左上方，避免与最顶行刻度数字重叠）
    ctx.fillStyle = '#86deed';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    ctx.font = '600 12px system-ui, sans-serif';
    ctx.fillText(spec.unit, padL, 5);

    // 垂直网格与 X 轴时间刻度
    ctx.font = '11.5px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    const xDivs = 5;
    for (let k = 0; k <= xDivs; k++) {
      const frac = k / xDivs;
      const x = Math.round(padL + plotW * frac) + 0.5;
      ctx.strokeStyle = '#152638';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + plotH);
      ctx.stroke();

      const relS = -Math.round((1 - frac) * this.windowSec);
      ctx.fillStyle = '#7b9db5';
      ctx.fillText(relS === 0 ? '0s' : `${relS}s`, x, padT + plotH + 7);
    }

    // 边框
    ctx.strokeStyle = '#253c52';
    ctx.lineWidth = 1;
    ctx.strokeRect(padL + 0.5, padT + 0.5, plotW, plotH);

    // 空数据提示（无样本或全部实测值为空）
    const noFinite = spec.hasAnyFinite === false;
    if (items.length < 2 || noFinite) {
      ctx.fillStyle = '#8aa7bc';
      ctx.font = '13.5px system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(
        t(noFinite && spec.emptyKey ? spec.emptyKey : 'chart.waiting_data', null, getLang()),
        padL + plotW / 2,
        padT + plotH / 2,
      );
      return;
    }

    // 绘制裁剪区域内的实时曲线
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, plotW, plotH);
    ctx.clip();

    for (const s of spec.series) {
      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.width || 2;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.setLineDash(s.dash || []);
      ctx.beginPath();
      let started = false;
      let lastX = null;
      let lastY = null;
      for (let i = 0; i < items.length; i++) {
        const val = s.values[i];
        if (!Number.isFinite(val)) {
          started = false;
          continue;
        }
        const x = tToPx(items[i].tMs);
        const y = yToPx(val);
        if (!started) {
          ctx.moveTo(x, y);
          started = true;
        } else {
          ctx.lineTo(x, y);
        }
        lastX = x;
        lastY = y;
      }
      ctx.stroke();

      // 末端实时数据点
      if (lastX !== null && lastY !== null) {
        ctx.setLineDash([]);
        ctx.fillStyle = s.color;
        ctx.beginPath();
        ctx.arc(lastX, lastY, spec.isSingleJoint ? 3.5 : 2.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    ctx.restore();
  }
}

function pickSignedPeak(arr, indices) {
  if (!Array.isArray(arr)) return null;
  let best = null;
  for (const idx of indices) {
    const v = arr[idx];
    if (Number.isFinite(v) && (best === null || Math.abs(v) > Math.abs(best))) best = v;
  }
  return best;
}

function fmtNum(v, digits = 1, suffix = '') {
  return Number.isFinite(v) ? `${v.toFixed(digits)}${suffix}` : '—';
}

function fmtSigned(v, digits = 1, suffix = '') {
  if (!Number.isFinite(v)) return '—';
  return `${v >= 0 ? '+' : ''}${v.toFixed(digits)}${suffix}`;
}
