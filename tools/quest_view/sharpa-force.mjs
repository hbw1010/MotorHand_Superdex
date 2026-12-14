/**
 * 真机力反馈 3D 视窗（左 MotorHand + 右 WujiHand2）关节级受力映射与配色纯函数。
 */

export const FINGER_ORDER = ["thumb", "index", "middle", "ring", "pinky"];

export const FINGER_LABELS_ZH = {
  thumb: "拇指",
  index: "食指",
  middle: "中指",
  ring: "无名指",
  pinky: "小指",
};

export const FINGER_LABELS_EN = {
  thumb: "Thumb",
  index: "Index",
  middle: "Middle",
  ring: "Ring",
  pinky: "Pinky",
};

const FINGER_CONTEXT_INTENSITY = 0.18;
const LEGACY_FINGER_INTENSITY = 0.38;

/**
 * 将 GLB 中的 body 名称映射为 { side: 'glove'|'wuji', finger, joint }；
 * 手掌/手腕/底板/软垫覆盖壳返回 null，不参与手指受力染色。
 */
export function classifySceneBody(bodyName) {
  if (typeof bodyName !== "string" || !bodyName) return null;

  if (bodyName.startsWith("sharpa_")) {
    let link = bodyName.slice(7).toLowerCase();
    if (link.startsWith("right_")) link = link.slice(6);
    else if (link.startsWith("left_")) link = link.slice(5);
    if (link.includes("hand_c_mc") || link.startsWith("root_")) {
      return null;
    }
    const finger = FINGER_ORDER.find((f) => link.startsWith(`${f}_`));
    if (!finger) return null;
    const rest = link.slice(finger.length + 1);
    if (finger === "thumb") {
      if (rest.startsWith("cmc_vl")) return { side: "wuji", finger, joint: "thumb_cmc_flex" };
      if (rest === "mc") return { side: "wuji", finger, joint: "thumb_cmc_abd" };
      if (rest.startsWith("mcp") || rest === "pp") return { side: "wuji", finger, joint: "thumb_mcp" };
      if (rest === "dp" || rest.includes("elastomer")) return { side: "wuji", finger, joint: "thumb_ip" };
      return { side: "wuji", finger, joint: null };
    }
    if (rest.startsWith("mcp_vl") || rest === "mc") return { side: "wuji", finger, joint: `${finger}_mcp_flex` };
    if (rest === "pp") return { side: "wuji", finger, joint: `${finger}_mcp_abd` };
    if (rest === "mp") return { side: "wuji", finger, joint: `${finger}_pip` };
    if (rest === "dp" || rest.includes("elastomer")) return { side: "wuji", finger, joint: `${finger}_dip` };
    return { side: "wuji", finger, joint: null };
  }

  if (bodyName.startsWith("wuji_")) {
    let link = bodyName.slice(5);
    if (link.startsWith("r_") || link.startsWith("l_")) {
      link = link.slice(2);
    }
    if (
      link === "mount" ||
      link === "wrist" ||
      link.includes("palm") ||
      link.includes("thenar") ||
      link.includes("adductor")
    ) {
      return null;
    }
    const finger = FINGER_ORDER.find((f) => link.startsWith(`${f}_`));
    if (!finger) return null;
    let rest = link.slice(finger.length + 1);
    if (rest.startsWith("finger_")) {
      rest = rest.slice(7);
    }
    if (finger === "thumb") {
      if (rest.startsWith("proximal_abd")) return { side: "wuji", finger, joint: "thumb_cmc_abd" };
      if (rest.startsWith("proximal")) return { side: "wuji", finger, joint: "thumb_cmc_flex" };
      if (rest.startsWith("middle")) return { side: "wuji", finger, joint: "thumb_mcp" };
      if (rest.startsWith("distal") || rest.startsWith("tip")) return { side: "wuji", finger, joint: "thumb_ip" };
      return { side: "wuji", finger, joint: null };
    }
    if (rest.startsWith("proximal_abd")) return { side: "wuji", finger, joint: `${finger}_mcp_abd` };
    if (rest.startsWith("proximal")) return { side: "wuji", finger, joint: `${finger}_mcp_flex` };
    if (rest.startsWith("middle")) return { side: "wuji", finger, joint: `${finger}_pip` };
    if (rest.startsWith("distal") || rest.startsWith("tip")) return { side: "wuji", finger, joint: `${finger}_dip` };
    return { side: "wuji", finger, joint: null };
  }

  const link = bodyName.startsWith("glove_") ? bodyName.slice(6) : bodyName;
  if (link === "base_link") return null;
  const finger = FINGER_ORDER.find((f) => link.startsWith(`${f}_`));
  if (!finger) return null;
  const rest = link.slice(finger.length + 1);

  if (finger === "thumb") {
    if (rest.startsWith("cmc_flex")) return { side: "glove", finger, joint: "thumb_cmc_flex" };
    if (rest.startsWith("cmc_abd")) return { side: "glove", finger, joint: "thumb_cmc_abd" };
    if (rest.startsWith("mcp")) return { side: "glove", finger, joint: "thumb_mcp" };
    if (rest.startsWith("ip")) return { side: "glove", finger, joint: "thumb_ip" };
    return { side: "glove", finger, joint: null };
  }
  if (rest.startsWith("mount") || rest.startsWith("mcp_abd")) {
    return { side: "glove", finger, joint: `${finger}_mcp_abd` };
  }
  if (rest.startsWith("mcp")) return { side: "glove", finger, joint: `${finger}_mcp_flex` };
  if (rest.startsWith("pip")) return { side: "glove", finger, joint: `${finger}_pip` };
  if (rest.startsWith("dip")) return { side: "glove", finger, joint: `${finger}_dip` };
  return { side: "glove", finger, joint: null };
}

function hasActiveJointOnFinger(jointMap, finger) {
  if (!jointMap || typeof jointMap !== "object") return false;
  const prefix = `${finger}_`;
  for (const [k, v] of Object.entries(jointMap)) {
    if (k.startsWith(prefix) && Number(v) > 0) return true;
  }
  return false;
}

/**
 * 解析某个 body 在当前帧的归一化受力强度 [0, 1]：
 * - 精准受力关节：返回 [0.38, 1.0] 强高亮（按受力大小从暖橙渐变至炽红橙）；
 * - 同手指其余非主受力节段：返回 0.18 柔和暖琥珀提示，便于从任意视角快速定位受力手指，同时突出具体受力关节；
 * - 无逐关节字典时的旧格式数据：回退到 0.38（与原 WujiHand2 0x883a08 配色完全一致）。
 */
export function resolveBodyForceIntensity(bodyName, sceneData) {
  if (!sceneData || typeof sceneData !== "object") return 0;
  const info = classifySceneBody(bodyName);
  if (!info) return 0;

  const jointMap = info.side === "wuji" ? sceneData.wuji_joint_forces : sceneData.glove_joint_forces;
  if (info.joint && jointMap && typeof jointMap === "object") {
    const raw = Number(jointMap[info.joint]);
    if (Number.isFinite(raw) && raw > 0) {
      return Math.min(1, Math.max(0, raw));
    }
  }

  const fingerHasJointForce = hasActiveJointOnFinger(jointMap, info.finger);
  if (fingerHasJointForce) {
    return FINGER_CONTEXT_INTENSITY;
  }

  const contacts = Array.isArray(sceneData.contact_fingers) ? sceneData.contact_fingers : [];
  if (contacts.includes(info.finger)) {
    const otherJointMap = info.side === "wuji" ? sceneData.glove_joint_forces : sceneData.wuji_joint_forces;
    const anyJointData = Boolean(
      (jointMap && Object.keys(jointMap).length > 0) ||
      (otherJointMap && Object.keys(otherJointMap).length > 0)
    );
    return anyJointData ? FINGER_CONTEXT_INTENSITY : LEGACY_FINGER_INTENSITY;
  }

  return 0;
}

/**
 * 提取指定侧（'glove' 或 'wuji'）当前存在受力的手指列表（按拇→小指顺序）。
 */
export function activeFingersForSide(side, sceneData) {
  if (!sceneData || typeof sceneData !== "object") return [];
  const active = new Set();
  const jointMap = side === "wuji" ? sceneData.wuji_joint_forces : sceneData.glove_joint_forces;
  if (jointMap && typeof jointMap === "object") {
    for (const [key, val] of Object.entries(jointMap)) {
      if (Number(val) > 0) {
        const finger = FINGER_ORDER.find((f) => key === f || key.startsWith(`${f}_`));
        if (finger) active.add(finger);
      }
    }
  }
  const contacts = Array.isArray(sceneData.contact_fingers) ? sceneData.contact_fingers : [];
  for (const f of contacts) {
    if (FINGER_ORDER.includes(f)) active.add(f);
  }
  return FINGER_ORDER.filter((f) => active.has(f));
}

export function formatFingerLabels(fingers, lang = "zh") {
  if (!Array.isArray(fingers) || !fingers.length) return "";
  if (lang === "en") {
    return fingers.map((f) => FINGER_LABELS_EN[f] || f).join(", ");
  }
  return fingers.map((f) => FINGER_LABELS_ZH[f] || f).join("、");
}

function lerpChannel(a, b, t) {
  return Math.round(a + (b - a) * t);
}

/**
 * 将归一化受力强度 (0, 1] 映射为 sRGB 十六进制自发光颜色：
 * - 0.18（同指柔和底色）：0x522205（暖琥珀）
 * - 0.38（轻接触基准）：  0x883a08（与原 WujiHand2 受力色完全一致）
 * - 0.72（中等受力）：    0xcc4c08（亮橙）
 * - 1.00（高负载峰值）：  0xf23206（炽红橙）
 */
export function forceEmissiveHex(intensity) {
  const x = Number(intensity);
  if (!Number.isFinite(x) || x <= 0) return null;
  const clamped = Math.min(1, Math.max(0, x));
  const stops = [
    [0.0, 0x26, 0x10, 0x02],
    [0.18, 0x52, 0x22, 0x05],
    [0.38, 0x88, 0x3a, 0x08],
    [0.72, 0xcc, 0x4c, 0x08],
    [1.0, 0xf2, 0x32, 0x06],
  ];
  for (let i = 1; i < stops.length; i += 1) {
    const [p0, r0, g0, b0] = stops[i - 1];
    const [p1, r1, g1, b1] = stops[i];
    if (clamped <= p1) {
      const t = p1 > p0 ? (clamped - p0) / (p1 - p0) : 1;
      const r = lerpChannel(r0, r1, t);
      const g = lerpChannel(g0, g1, t);
      const b = lerpChannel(b0, b1, t);
      return (r << 16) | (g << 8) | b;
    }
  }
  return 0xf23206;
}
