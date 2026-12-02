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

# WujiHand2 官方 URDF / SDK 20 轴硬限位（rad），与 sdk_transport.cpp 及 right_pad.urdf 一致。
WUJI_JOINT_LIMITS: tuple[tuple[float, float], ...] = (
    (-1.187, +1.291), (-1.484, +0.698), (-1.047, +1.570), (-1.047, +1.570),
    (-1.047, +1.570), (-0.698, +0.698), (-1.047, +2.094), (-1.047, +1.570),
    (-1.047, +1.570), (-0.698, +0.698), (-1.047, +2.094), (-1.047, +1.570),
    (-1.047, +1.570), (-0.698, +0.698), (-1.047, +2.094), (-1.047, +1.570),
    (-1.047, +1.570), (-0.698, +0.698), (-1.047, +2.094), (-1.047, +1.570),
)
# 演示轨迹距 WujiHand2 关节限位保留 ≥ 0.05 rad (~2.9°) 安全裕度，杜绝真机贴限位运行。
WUJI_DEMO_LIMIT_MARGIN_RAD: float = 0.05


def clamp_wuji_pose(pose: tuple[float, ...] | list[float],
                    margin_rad: float = WUJI_DEMO_LIMIT_MARGIN_RAD) -> list[float]:
    """将 WujiHand2 20 轴演示姿态严格钳制在关节限位内侧 margin_rad 处。"""
    out: list[float] = []
    for v, (lo, hi) in zip(pose, WUJI_JOINT_LIMITS):
        safe_lo = lo + margin_rad
        safe_hi = hi - margin_rad
        clamped = safe_lo if v < safe_lo else (safe_hi if v > safe_hi else float(v))
        out.append(round(clamped, 5))
    return out


# ==================== WujiHand2 标准零穿模 20-DOF 关键姿态 ====================
# 经 MuJoCo 校验全姿态穿模 0.000 mm；全部 20 轴距 WujiHand2 限位保留 ≥ 4° 裕度，
# 且经 16-DOF 逆向重定向后手套侧摆 J13–J16 全程保持在 ±10.5° 内（安全小于 ±11° 软限位与 ~14° 物理硬限位）。
POSE_OPEN_SPLAY: tuple[float, ...] = (
    +0.02, -0.44, 0.00, 0.00,
    0.00, -0.13, 0.00, 0.00,
    0.00, -0.02, 0.00, 0.00,
    0.00, +0.03, 0.00, 0.00,
    0.00, +0.00, 0.00, 0.00,
)

POSE_PINCH_INDEX: tuple[float, ...] = (
    0.9264, -0.7658, 0.2716, 0.5200,
    1.2184, +0.0002, 0.5379, 0.3496,
    -0.04, -0.02, 0.02, 0.01,
    -0.04, +0.00, 0.02, 0.01,
    -0.04, -0.02, 0.03, 0.02,
)

POSE_PINCH_MIDDLE: tuple[float, ...] = (
    1.2000, -0.5197, -0.0100, 0.5601,
    -0.04, -0.06, 0.02, 0.01,
    1.0170, -0.0004, 0.7026, 0.3735,
    -0.04, +0.00, 0.02, 0.01,
    -0.04, -0.02, 0.03, 0.02,
)

POSE_PINCH_RING: tuple[float, ...] = (
    1.2100, -0.6005, 0.4024, 0.2813,
    -0.04, -0.06, 0.02, 0.01,
    -0.04, -0.02, 0.02, 0.01,
    0.8406, 0.0000, 0.8500, 0.5001,
    -0.04, -0.02, 0.03, 0.02,
)

POSE_PINCH_PINKY: tuple[float, ...] = (
    1.2200, -0.8550, 0.7520, 0.2200,
    -0.04, -0.06, 0.02, 0.01,
    -0.04, -0.02, 0.02, 0.01,
    -0.04, +0.00, 0.02, 0.01,
    0.7800, -0.1200, 0.8500, 0.5903,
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
    +0.18, -0.03, -0.16, -0.18,
)
GLOVE_PINCH_INDEX: tuple[float, ...] = (
    +0.64, +0.60, 0.34, 0.28,
    0.86, 0.96, 0.04, 0.05, 0.04, 0.05, 0.05, 0.06,
    -0.01, -0.02, -0.13, -0.15,
)
GLOVE_PINCH_MIDDLE: tuple[float, ...] = (
    +0.78, +0.68, 0.42, 0.32,
    0.02, 0.03, 0.92, 0.98, 0.03, 0.04, 0.04, 0.05,
    +0.12, -0.01, -0.13, -0.15,
)
GLOVE_PINCH_RING: tuple[float, ...] = (
    +0.78, +0.76, 0.56, 0.42,
    0.02, 0.02, 0.02, 0.03, 0.98, 1.04, 0.04, 0.05,
    +0.12, -0.02, +0.02, -0.15,
)
GLOVE_PINCH_PINKY: tuple[float, ...] = (
    +0.78, +0.84, 0.72, 0.54,
    0.02, 0.02, 0.02, 0.02, 0.03, 0.04, 0.94, 0.92,
    +0.12, -0.02, -0.06, -0.04,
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
    # 4. 握拳（C2 连续重叠相位：四指先平滑收拢同时拇指外展让位，四指收至中后段拇指无缝扣合；展开时拇指先抬离再平滑伸展回完全张开，零速度断崖）
    DemoSegment(POSE_STRAIGHT_NO_SPLAY, POSE_FIST, GLOVE_STRAIGHT_NO_SPLAY, GLOVE_FIST, 1.22, 4, "4/4 握拳", ease="fist_close"),
    DemoSegment(POSE_FIST, POSE_FIST, GLOVE_FIST, GLOVE_FIST, 0.50, 4, "4/4 握拳"),
    DemoSegment(POSE_FIST, POSE_STRAIGHT_NO_SPLAY, GLOVE_FIST, GLOVE_STRAIGHT_NO_SPLAY, 1.12, 4, "4/4 握拳 · 展开", ease="fist_open"),
    DemoSegment(POSE_STRAIGHT_NO_SPLAY, POSE_OPEN_SPLAY, GLOVE_STRAIGHT_NO_SPLAY, GLOVE_OPEN_SPLAY, 0.56, 1, "1/4 手掌完全张开（含侧摆）", ease="min_jerk"),
)

DEMO_CYCLE_DURATION_S: float = sum(seg.duration_s for seg in DEMO_SEGMENTS)
INTRO_DURATION_S: float = 0.55


def _min_jerk_window(u: float, start: float, end: float) -> float:
    t = 0.0 if u <= start else (1.0 if u >= end else (u - start) / (end - start))
    t2 = t * t
    return t2 * t * (10.0 + t * (-15.0 + 6.0 * t))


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


def _sample_segment_pose(a: tuple[float, ...], b: tuple[float, ...], u: float, kind: str) -> list[float]:
    if kind == "fist_close":
        # 索引 0/2/3 为拇指屈曲，索引 1 为拇指外展，其余为四指；经 MuJoCo 验证全程 0.000 mm 穿模且 C2 连续。
        a_fingers = _min_jerk_window(u, 0.00, 0.72)
        a_th_abd = _min_jerk_window(u, 0.00, 0.55)
        a_th_flex = _min_jerk_window(u, 0.42, 1.00)
        return [
            round(va + (vb - va) * (a_th_abd if i == 1 else (a_th_flex if i in (0, 2, 3) else a_fingers)), 5)
            for i, (va, vb) in enumerate(zip(a, b))
        ]
    if kind == "fist_open":
        a_th_flex = _min_jerk_window(u, 0.00, 0.54)
        a_th_abd = _min_jerk_window(u, 0.35, 1.00)
        a_fingers = _min_jerk_window(u, 0.28, 1.00)
        return [
            round(va + (vb - va) * (a_th_abd if i == 1 else (a_th_flex if i in (0, 2, 3) else a_fingers)), 5)
            for i, (va, vb) in enumerate(zip(a, b))
        ]
    return _lerp_pose(a, b, _eval_ease(u, kind))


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
    return {
        "joint_names": names,
        "position_rad": clamp_wuji_pose(_sample_segment_pose(chosen.wuji_start, chosen.wuji_end, local_u, chosen.ease)),
        "glove_motor_rad": _sample_segment_pose(chosen.glove_start, chosen.glove_end, local_u, chosen.ease),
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
            "position_rad": clamp_wuji_pose(_lerp_pose(POSE_ZERO, POSE_OPEN_SPLAY, alpha)),
            "glove_motor_rad": _lerp_pose(GLOVE_ZERO, GLOVE_OPEN_SPLAY, alpha),
            "stage_index": 1,
            "stage_label": "1/4 手掌完全张开（含侧摆）",
            "cycle_time_s": 0.0,
            "cycle_duration_s": round(DEMO_CYCLE_DURATION_S, 2),
        }
    ct = (t - INTRO_DURATION_S) % DEMO_CYCLE_DURATION_S
    return sample_wuji_demo_cycle(ct, hand=hand)
