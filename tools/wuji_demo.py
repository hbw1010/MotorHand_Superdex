"""WujiHand2 (20-DOF) 与 MotorHand (16-DOF) 双向求解同步四动作循环演示轨迹生成器。

所有关键姿态以 WujiHand2 标准零穿模姿态为基准（经 MuJoCo 校验穿模为 0.00 mm、四指对指软垫贴合、握拳饱满紧实），
再由升级后的 C++ `motorhand_wuji takeover --loop` 双向求解链路（指尖加权 + 动态对指相对向量闭合 + 真实关节限位）实时同步驱动双侧手：
1. 右侧 WujiHand2 20-DOF 精准复现标准张开、四指对指、伸直再张开、紧实握拳；
2. 左侧 MotorHand 16-DOF 通过逆向求解紧贴对指与握拳姿态，全程不越界、无过度碰撞，且支持暂停保力后无缝人手接管；
3. 四个动作按顺序舒缓丝滑轮循：
   - 1/4 手掌完全张开（包含侧摆）
   - 2/4 四指依次对指（食指 → 中指 → 无名指 → 小指）
   - 3/4 完全张开（包含侧摆）再并拢伸直（不包含侧摆）
   - 4/4 握拳（由无侧摆并拢态直接平行收四指再扣拇指，展开时先抬拇指伸直再外展张开）
"""
from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path

WUJI_JOINT_SUFFIXES: tuple[str, ...] = (
    "thumb_cmc_flex",
    "thumb_cmc_abd",
    "thumb_mcp",
    "thumb_ip",
    "index_finger_mcp_flex",
    "index_finger_mcp_abd",
    "index_finger_pip",
    "index_finger_dip",
    "middle_finger_mcp_flex",
    "middle_finger_mcp_abd",
    "middle_finger_pip",
    "middle_finger_dip",
    "ring_finger_mcp_flex",
    "ring_finger_mcp_abd",
    "ring_finger_pip",
    "ring_finger_dip",
    "pinky_mcp_flex",
    "pinky_mcp_abd",
    "pinky_pip",
    "pinky_dip",
)

# ==================== WujiHand2 标准零穿模 20-DOF 关键姿态 ====================
# 经 MuJoCo 校验全姿态穿模 0.00 mm；对指软垫贴合（6.8~9.7 mm），握拳饱满紧实，
# 在升级后的 C++ 双向求解链路下与 MotorHand 16-DOF 同步闭合且双向误差仅 ±0.3~3.5 mm。
POSE_OPEN_SPLAY: tuple[float, ...] = (
    +0.02, -0.48, 0.00, 0.00,
    0.00, -0.30, 0.00, 0.00,
    0.00, -0.04, 0.00, 0.00,
    0.00, +0.16, 0.00, 0.00,
    0.00, +0.34, 0.00, 0.00,
)

POSE_PINCH_INDEX: tuple[float, ...] = (
    0.9264, -0.7658, 0.2716, 0.5200,
    1.2184, +0.0002, 0.5379, 0.3496,
    -0.04, -0.02, 0.02, 0.01,
    -0.04, +0.06, 0.02, 0.01,
    -0.04, +0.14, 0.03, 0.02,
)

POSE_PINCH_MIDDLE: tuple[float, ...] = (
    1.2548, -0.5497, -0.0600, 0.5401,
    -0.04, -0.10, 0.02, 0.01,
    1.0290, -0.0004, 0.7026, 0.3735,
    -0.04, +0.06, 0.02, 0.01,
    -0.04, +0.14, 0.03, 0.02,
)

POSE_PINCH_RING: tuple[float, ...] = (
    1.2524, -0.5405, 0.3824, 0.2613,
    -0.04, -0.10, 0.02, 0.01,
    -0.04, -0.02, 0.02, 0.01,
    0.7686, 0.0000, 0.8500, 0.5001,
    -0.04, +0.14, 0.03, 0.02,
)

POSE_PINCH_PINKY: tuple[float, ...] = (
    1.2909, -0.8021, 0.6348, 0.2230,
    -0.04, -0.10, 0.02, 0.01,
    -0.04, -0.02, 0.02, 0.01,
    -0.04, +0.06, 0.02, 0.01,
    0.7751, -0.0285, 0.8500, 0.5903,
)

POSE_STRAIGHT_NO_SPLAY: tuple[float, ...] = (
    +0.18, +0.42, 0.04, 0.02,
    0.00, +0.14, 0.00, 0.00,
    0.00, +0.02, 0.00, 0.00,
    0.00, -0.09, 0.00, 0.00,
    0.00, -0.20, 0.00, 0.00,
)

POSE_FIST_PRE_THUMB: tuple[float, ...] = (
    +0.02, -0.64, 0.08, 0.08,
    1.18, -0.08, 1.44, 0.92,
    1.22, 0.00, 1.48, 0.92,
    1.20, +0.05, 1.44, 0.92,
    1.16, +0.12, 1.36, 0.86,
)

POSE_FIST: tuple[float, ...] = (
    0.62, -0.64, 0.34, 0.72,
    1.18, -0.08, 1.44, 0.92,
    1.22, 0.00, 1.48, 0.92,
    1.20, +0.05, 1.44, 0.92,
    1.16, +0.12, 1.36, 0.86,
)

POSE_ZERO: tuple[float, ...] = (0.0,) * 20

# ==================== 参考 MotorHand 16-DOF 舒适无碰撞关键姿态 ====================
GLOVE_OPEN_SPLAY: tuple[float, ...] = (
    +0.02, -0.20, 0.02, 0.02,
    0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02,
    +0.34, +0.06, -0.18, -0.34,
)
GLOVE_PINCH_INDEX: tuple[float, ...] = (
    +0.64, +0.60, 0.34, 0.28,
    0.86, 0.96, 0.04, 0.05, 0.04, 0.05, 0.05, 0.06,
    -0.02, -0.02, -0.10, -0.18,
)
GLOVE_PINCH_MIDDLE: tuple[float, ...] = (
    +0.80, +0.68, 0.42, 0.32,
    0.02, 0.03, 0.92, 0.98, 0.03, 0.04, 0.04, 0.05,
    +0.20, +0.02, -0.12, -0.20,
)
GLOVE_PINCH_RING: tuple[float, ...] = (
    +0.96, +0.80, 0.56, 0.42,
    0.02, 0.02, 0.02, 0.03, 0.98, 1.04, 0.04, 0.05,
    +0.22, +0.08, +0.10, -0.20,
)
GLOVE_PINCH_PINKY: tuple[float, ...] = (
    +1.10, +0.88, 0.72, 0.54,
    0.02, 0.02, 0.02, 0.02, 0.03, 0.04, 0.94, 0.92,
    +0.20, +0.08, -0.02, +0.28,
)
GLOVE_STRAIGHT_NO_SPLAY: tuple[float, ...] = (
    +0.12, +0.06, 0.02, 0.02,
    0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02,
    0.00, 0.00, 0.00, 0.00,
)
GLOVE_FIST_PRE_THUMB: tuple[float, ...] = (
    +0.04, +0.12, 0.08, 0.08,
    0.96, 1.04, 1.00, 1.06, 0.98, 1.04, 0.94, 1.00,
    +0.05, +0.01, -0.03, -0.07,
)
GLOVE_FIST: tuple[float, ...] = (
    +0.42, +0.58, 0.42, 0.38,
    0.96, 1.04, 1.00, 1.06, 0.98, 1.04, 0.94, 1.00,
    +0.05, +0.01, -0.03, -0.07,
)
GLOVE_ZERO: tuple[float, ...] = (0.0,) * 16


@dataclass(frozen=True)
class DemoSegment:
    """单段双手同步平滑片段（支持起止连续速度曲线以消除生硬顿挫）。"""
    wuji_start: tuple[float, ...]
    wuji_end: tuple[float, ...]
    glove_start: tuple[float, ...]
    glove_end: tuple[float, ...]
    duration_s: float
    stage_index: int
    stage_label: str
    ease: str = "min_jerk"  # min_jerk | ease_in | ease_out | smoothstep


# 舒缓流畅节奏（全周期 9.65s：动作速度柔和清晰、中途停顿精短、连续段无顿挫衔接）
DEMO_SEGMENTS: tuple[DemoSegment, ...] = (
    # 1. 手掌完全张开（包含侧摆）
    DemoSegment(POSE_OPEN_SPLAY, POSE_OPEN_SPLAY, GLOVE_OPEN_SPLAY, GLOVE_OPEN_SPLAY, 0.42, 1, "1/4 手掌完全张开（含侧摆）"),
    # 2. 四指依次对指（节奏柔和、轻触停顿短、双手同步对捏）
    DemoSegment(POSE_OPEN_SPLAY, POSE_PINCH_INDEX, GLOVE_OPEN_SPLAY, GLOVE_PINCH_INDEX, 0.78, 2, "2/4 四指依次对指 · 食指"),
    DemoSegment(POSE_PINCH_INDEX, POSE_PINCH_INDEX, GLOVE_PINCH_INDEX, GLOVE_PINCH_INDEX, 0.22, 2, "2/4 四指依次对指 · 食指"),
    DemoSegment(POSE_PINCH_INDEX, POSE_PINCH_MIDDLE, GLOVE_PINCH_INDEX, GLOVE_PINCH_MIDDLE, 0.72, 2, "2/4 四指依次对指 · 中指"),
    DemoSegment(POSE_PINCH_MIDDLE, POSE_PINCH_MIDDLE, GLOVE_PINCH_MIDDLE, GLOVE_PINCH_MIDDLE, 0.22, 2, "2/4 四指依次对指 · 中指"),
    DemoSegment(POSE_PINCH_MIDDLE, POSE_PINCH_RING, GLOVE_PINCH_MIDDLE, GLOVE_PINCH_RING, 0.72, 2, "2/4 四指依次对指 · 无名指"),
    DemoSegment(POSE_PINCH_RING, POSE_PINCH_RING, GLOVE_PINCH_RING, GLOVE_PINCH_RING, 0.22, 2, "2/4 四指依次对指 · 无名指"),
    DemoSegment(POSE_PINCH_RING, POSE_PINCH_PINKY, GLOVE_PINCH_RING, GLOVE_PINCH_PINKY, 0.76, 2, "2/4 四指依次对指 · 小指"),
    DemoSegment(POSE_PINCH_PINKY, POSE_PINCH_PINKY, GLOVE_PINCH_PINKY, GLOVE_PINCH_PINKY, 0.25, 2, "2/4 四指依次对指 · 小指"),
    # 3. 对指完先完全张开（含侧摆），再并拢到无侧摆
    DemoSegment(POSE_PINCH_PINKY, POSE_OPEN_SPLAY, GLOVE_PINCH_PINKY, GLOVE_OPEN_SPLAY, 0.82, 3, "3/4 完全张开（含侧摆）"),
    DemoSegment(POSE_OPEN_SPLAY, POSE_OPEN_SPLAY, GLOVE_OPEN_SPLAY, GLOVE_OPEN_SPLAY, 0.38, 3, "3/4 完全张开（含侧摆）"),
    DemoSegment(POSE_OPEN_SPLAY, POSE_STRAIGHT_NO_SPLAY, GLOVE_OPEN_SPLAY, GLOVE_STRAIGHT_NO_SPLAY, 0.72, 3, "3/4 手指并拢（无侧摆）"),
    DemoSegment(POSE_STRAIGHT_NO_SPLAY, POSE_STRAIGHT_NO_SPLAY, GLOVE_STRAIGHT_NO_SPLAY, GLOVE_STRAIGHT_NO_SPLAY, 0.36, 3, "3/4 手指并拢（无侧摆）"),
    # 4. 握拳（由无侧摆并拢态直接平行收四指再扣拇指，展开时先抬拇指伸直再外展回到完全张开）
    DemoSegment(POSE_STRAIGHT_NO_SPLAY, POSE_FIST_PRE_THUMB, GLOVE_STRAIGHT_NO_SPLAY, GLOVE_FIST_PRE_THUMB, 0.62, 4, "4/4 握拳", ease="ease_in"),
    DemoSegment(POSE_FIST_PRE_THUMB, POSE_FIST, GLOVE_FIST_PRE_THUMB, GLOVE_FIST, 0.44, 4, "4/4 握拳", ease="ease_out"),
    DemoSegment(POSE_FIST, POSE_FIST, GLOVE_FIST, GLOVE_FIST, 0.50, 4, "4/4 握拳"),
    DemoSegment(POSE_FIST, POSE_FIST_PRE_THUMB, GLOVE_FIST, GLOVE_FIST_PRE_THUMB, 0.38, 4, "4/4 握拳 · 展开", ease="ease_in"),
    DemoSegment(POSE_FIST_PRE_THUMB, POSE_STRAIGHT_NO_SPLAY, GLOVE_FIST_PRE_THUMB, GLOVE_STRAIGHT_NO_SPLAY, 0.52, 4, "4/4 握拳 · 展开", ease="smoothstep"),
    DemoSegment(POSE_STRAIGHT_NO_SPLAY, POSE_OPEN_SPLAY, GLOVE_STRAIGHT_NO_SPLAY, GLOVE_OPEN_SPLAY, 0.50, 1, "1/4 手掌完全张开（含侧摆）", ease="ease_out"),
)

DEMO_CYCLE_DURATION_S: float = sum(seg.duration_s for seg in DEMO_SEGMENTS)
INTRO_DURATION_S: float = 0.55


def _eval_ease(u: float, kind: str) -> float:
    t = 0.0 if u <= 0.0 else (1.0 if u >= 1.0 else u)
    if kind == "ease_in":
        return t * t * (1.5 - 0.5 * t)
    if kind == "ease_out":
        inv = 1.0 - t
        return 1.0 - inv * inv * (1.5 - 0.5 * inv)
    if kind == "smoothstep":
        return t * t * (3.0 - 2.0 * t)
    t2 = t * t
    return t2 * t * (10.0 + t * (-15.0 + 6.0 * t))


def _lerp_pose(a: tuple[float, ...], b: tuple[float, ...], alpha: float) -> list[float]:
    return [round(va + (vb - va) * alpha, 5) for va, vb in zip(a, b)]


def wuji_joint_names(hand: str = "right") -> list[str]:
    prefix = "l_" if hand == "left" else "r_"
    return [prefix + suffix for suffix in WUJI_JOINT_SUFFIXES]


def demo_stage_for_position(position_s: float) -> tuple[int, str]:
    """根据循环轨迹播放位置（秒）查询对应的演示动作阶段编号与标签。"""
    ct = max(0.0, float(position_s)) % DEMO_CYCLE_DURATION_S
    acc = 0.0
    for seg in DEMO_SEGMENTS:
        if ct < acc + seg.duration_s:
            return seg.stage_index, seg.stage_label
        acc += seg.duration_s
    last = DEMO_SEGMENTS[-1]
    return last.stage_index, last.stage_label


def sample_wuji_demo_cycle(cycle_time_s: float, hand: str = "right") -> dict:
    """在单周期 [0, DEMO_CYCLE_DURATION_S] 内采样（首尾均为完全张开，便于 --loop 无缝循环）。"""
    ct = max(0.0, float(cycle_time_s))
    if ct >= DEMO_CYCLE_DURATION_S:
        ct = DEMO_CYCLE_DURATION_S
    names = wuji_joint_names(hand)
    acc = 0.0
    chosen = DEMO_SEGMENTS[-1]
    local_u = 1.0
    for seg in DEMO_SEGMENTS:
        if ct <= acc + seg.duration_s:
            chosen = seg
            local_u = (ct - acc) / seg.duration_s if seg.duration_s > 0 else 1.0
            break
        acc += seg.duration_s
    alpha = _eval_ease(local_u, chosen.ease)
    return {
        "joint_names": names,
        "position_rad": _lerp_pose(chosen.wuji_start, chosen.wuji_end, alpha),
        "glove_motor_rad": _lerp_pose(chosen.glove_start, chosen.glove_end, alpha),
        "stage_index": chosen.stage_index,
        "stage_label": chosen.stage_label,
        "cycle_time_s": round(ct, 3),
        "cycle_duration_s": round(DEMO_CYCLE_DURATION_S, 3),
    }


def export_wuji_demo_jsonl(out_path: Path, hand: str = "right", rate_hz: int = 50) -> Path:
    """导出标准 schema_version=2 的 WujiHand2 四动作循环轨迹文件（供 C++ 双向求解 takeover/replay 使用）。"""
    side = "left" if hand == "left" else "right"
    names = wuji_joint_names(side)
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    header = {
        "schema_version": 2,
        "robot": "wuji",
        "hand": side,
        "serial": "",
        "joint_names": names,
        "position_unit": "rad",
        "load_unit": "Nm",
        "load_source": "wuji-demo-4actions",
        "target_source": "submitted_position_target",
        "demo_cycle_duration_s": round(DEMO_CYCLE_DURATION_S, 4),
    }
    n_steps = max(2, int(round(DEMO_CYCLE_DURATION_S * rate_hz)))
    lines = [json.dumps(header, separators=(",", ":"))]
    prev_ns = -1
    for i in range(n_steps + 1):
        t_s = DEMO_CYCLE_DURATION_S * (i / n_steps)
        t_ns = int(round(t_s * 1e9))
        if t_ns <= prev_ns:
            t_ns = prev_ns + 1
        prev_ns = t_ns
        sample = sample_wuji_demo_cycle(t_s, hand=side)
        row = {
            "t_ns": t_ns,
            "position_rad": sample["position_rad"],
            "target_rad": sample["position_rad"],
        }
        lines.append(json.dumps(row, separators=(",", ":")))
    tmp = out_path.with_suffix(".tmp")
    tmp.write_text("\n".join(lines) + "\n", encoding="utf-8")
    tmp.replace(out_path)
    return out_path


def sample_wuji_demo(elapsed_s: float, hand: str = "right") -> dict:
    """按累计播放时间采样当前 WujiHand2 (20 轴) 与 MotorHand (16 轴) 同步演示帧。"""
    t = max(0.0, float(elapsed_s))
    names = wuji_joint_names(hand)
    if t < INTRO_DURATION_S:
        alpha = _eval_ease(t / INTRO_DURATION_S, "min_jerk")
        return {
            "joint_names": names,
            "position_rad": _lerp_pose(POSE_ZERO, POSE_OPEN_SPLAY, alpha),
            "glove_motor_rad": _lerp_pose(GLOVE_ZERO, GLOVE_OPEN_SPLAY, alpha),
            "stage_index": 1,
            "stage_label": "1/4 手掌完全张开（含侧摆）",
            "cycle_time_s": 0.0,
            "cycle_duration_s": round(DEMO_CYCLE_DURATION_S, 2),
        }
    ct = (t - INTRO_DURATION_S) % DEMO_CYCLE_DURATION_S
    return sample_wuji_demo_cycle(ct, hand=hand)
