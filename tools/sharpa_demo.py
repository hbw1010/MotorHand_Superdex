"""Sharpa WaveSE 右手 22 轴接管演示。生成轨迹，不访问设备。"""
from __future__ import annotations

from bisect import bisect_right
import json
import math
from pathlib import Path
from tempfile import NamedTemporaryFile

# 顺序等同 Sharpa SDK。小指掌根和拇指侧摆是独立轴，不复用其他手型的轨迹。
JOINT_NAMES = tuple("right_" + name for name in (
    "thumb_CMC_FE", "thumb_CMC_AA", "thumb_MCP_FE", "thumb_MCP_AA", "thumb_IP",
    "index_MCP_FE", "index_MCP_AA", "index_PIP", "index_DIP",
    "middle_MCP_FE", "middle_MCP_AA", "middle_PIP", "middle_DIP",
    "ring_MCP_FE", "ring_MCP_AA", "ring_PIP", "ring_DIP",
    "pinky_CMC", "pinky_MCP_FE", "pinky_MCP_AA", "pinky_PIP", "pinky_DIP",
))
FINGERS = (5, 9, 13, 18)
STAGES = ((0., "1/4 张手展开"), (3., "2/4 四指依次屈伸"),
          (10.2, "3/4 合拢抓握"), (14.2, "4/4 保持后松开"))
CYCLE_S = 20.


def _poses():
    zero = [0.] * 22
    spread = zero.copy()
    spread[:5] = [.12, -.07, .08, -.03, .06]
    for j, angle in zip(FINGERS, (-.15, -.045, .045, .15)):
        spread[j+1] = angle
    relaxed = zero.copy()
    relaxed[:5] = [.18, -.04, .12, .0, .08]
    for j in FINGERS:
        relaxed[j:j+4] = [.07, 0., .08, .05]
    keys = [(0., zero), (1., spread), (2., spread), (3., relaxed)]
    for i, j in enumerate(FINGERS):
        curl = relaxed.copy()
        curl[j:j+4] = [.58, 0., .72, .45]
        t = 3. + 1.8*i
        keys.extend(((t+.75, curl), (t+1.05, curl), (t+1.8, relaxed)))
    grasp = zero.copy()
    grasp[:5] = [.65, -.08, .42, -.04, .32]
    grasp[17] = .08
    for j in FINGERS:
        grasp[j:j+4] = [.82, 0., .94, .62]
    # 两个静止平台便于试接管，握持时保持原始目标。首尾均严格归零。
    keys.extend(((11.4, relaxed), (14.2, grasp), (17.2, grasp), (19.6, zero), (CYCLE_S, zero)))
    return keys


KEYS = _poses()
TIMES = tuple(t for t, _ in KEYS)


def sharpa_demo_stage_for_position(position_s: float) -> tuple[int, str]:
    t = max(float(position_s), 0.) % CYCLE_S
    index = bisect_right([at for at, _ in STAGES], t)
    return index, STAGES[index-1][1]


def sample_sharpa_demo_cycle(position_s: float) -> list[float]:
    """逐段五次插值，在每个关键帧两侧保持连续速度和加速度。"""
    t = min(CYCLE_S, max(0., position_s))
    i = min(len(KEYS)-1, bisect_right(TIMES, t))
    a, start = KEYS[i-1]
    b, end = KEYS[i]
    u = (t-a)/(b-a)
    w = u**3 * (10 + u*(-15 + 6*u))
    return [round(x+(y-x)*w, 8) for x, y in zip(start, end)]


def export_sharpa_demo_jsonl(out_path: Path, hand: str = "right", rate_hz: int = 100) -> Path:
    if hand != "right":
        raise ValueError("此演示只提供 Sharpa 右手轨迹")
    if type(rate_hz) is not int or not 1 <= rate_hz <= 200:
        raise ValueError("演示采样频率必须为 1～200 Hz 的整数")
    path = Path(out_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    header = dict(schema_version=2, robot="sharpa", hand=hand, serial="", joint_names=JOINT_NAMES,
                  position_unit="rad", load_unit="Nm", target_source="sharpa-demo-4actions")
    with NamedTemporaryFile(mode="w", dir=path.parent, encoding="utf-8", delete=False) as out:
        temp = Path(out.name)
        try:
            print(json.dumps(header, separators=(",", ":")), file=out)
            for i in range(round(CYCLE_S*rate_hz)+1):
                q = sample_sharpa_demo_cycle(i / rate_hz)
                row = dict(t_ns=round(i*1_000_000_000/rate_hz), position_rad=q, target_rad=q)
                print(json.dumps(row, separators=(",", ":"), allow_nan=False), file=out)
            out.flush()
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)
    return path
