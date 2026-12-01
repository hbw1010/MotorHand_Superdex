"""MotorHand (12-DOF VE40/VE33 & 16-DOF) 三栏统一外观材质分类与 PBR 参数。

三类材质（固定腕部、VR 移动腕部、真机力反馈三栏共用）：
- motor_silver:        仅电机本体（指节圆柱电机、指间电机定子/动子）→ 银色金属材质
- linkage_black_metal: 其余连杆、驱动臂、拇指 CMC 金属支架与轴承件 → 黑色阳极金属材质
- nylon_black:         指节包覆套（外骨骼一/二/三指节）、指根、手背底板与线夹 → 黑色哑光尼龙材质
"""
from __future__ import annotations

import json
from pathlib import Path, PureWindowsPath
from typing import Any

# (r, g, b, alpha, metallic, roughness) —— 线性 RGB，VTK 与 glTF 2.0 PBR 共用
MOTOR_SILVER_METAL: tuple[float, float, float, float, float, float] = (0.83, 0.85, 0.88, 1.0, 0.96, 0.30)
LINKAGE_BLACK_METAL: tuple[float, float, float, float, float, float] = (0.14, 0.155, 0.175, 1.0, 0.88, 0.32)
NYLON_BLACK: tuple[float, float, float, float, float, float] = (0.018, 0.021, 0.025, 1.0, 0.0, 0.84)

_MOTOR_PART_NAMES = frozenset({
    "指节3-模型",
    "指间电机定子",
    "指间电机动子",
})

_BLACK_METAL_PART_NAMES = frozenset({
    "大拇指CMC轴屈伸动子",
    "大拇指CMC轴定子",
    "大拇指CMC轴屈伸定子",
    "大拇指CMC轴侧摆定子",
    "测试-F68811",
    "轴承盖",
})


def load_cad_components(model_dir: Path) -> tuple[dict[str, dict[str, Any]], dict[str, dict[str, Any]], bool]:
    """加载模型目录的 config/cad_components.json，返回 (by_mesh_name, by_mesh_stem, has_explicit_motor_parts)。"""
    cad_path = Path(model_dir) / "config/cad_components.json"
    if not cad_path.is_file():
        return {}, {}, False
    items = json.loads(cad_path.read_text(encoding="utf-8"))
    by_mesh: dict[str, dict[str, Any]] = {}
    by_stem: dict[str, dict[str, Any]] = {}
    has_explicit_motors = False
    for item in items:
        mesh_name = str(item.get("mesh", ""))
        if not mesh_name:
            continue
        by_mesh[mesh_name] = item
        by_stem[Path(mesh_name).stem] = item
        stem = PureWindowsPath(str(item.get("source_part", ""))).stem
        if stem in ("指间电机定子", "指间电机动子"):
            has_explicit_motors = True
    return by_mesh, by_stem, has_explicit_motors


def classify_motorhand_part(
    component: dict[str, Any] | None,
    *,
    link_name: str = "",
    has_explicit_motor_parts: bool = True,
) -> str:
    """将单个 MotorHand CAD 零件分类为 'motor_silver' / 'linkage_black_metal' / 'nylon_black'。"""
    link = str((component or {}).get("link") or link_name)
    part = PureWindowsPath(str((component or {}).get("source_part") or "")).stem

    # 1. 电机本体 → 银色金属（VE40 12-DOF 共 12 颗电机，16-DOF 共 16 颗电机）
    if part in _MOTOR_PART_NAMES:
        return "motor_silver"
    # 兼容旧版 VE33（无独立“指间电机定子/动子”零件，大拇指 CMC 电机即动子/定子本体）
    if not has_explicit_motor_parts and ("动子" in part or "定子" in part):
        return "motor_silver"

    # 2. 其余连杆、平行四连杆、驱动连杆、拇指 CMC 金属支架与轴承件 → 黑色金属
    if (
        part in _BLACK_METAL_PART_NAMES
        or "连杆" in part
        or part.startswith("测试-关节")
        or "connecting_rod" in link
        or "drive_link" in link
    ):
        return "linkage_black_metal"

    # 3. 指节包覆处（联动机构-外骨骼第一/二/三指关节）、指根、手背底板、线夹等 → 黑色尼龙
    return "nylon_black"


def motorhand_material_spec(
    component: dict[str, Any] | None,
    *,
    link_name: str = "",
    has_explicit_motor_parts: bool = True,
) -> tuple[float, float, float, float, float, float]:
    """返回 MotorHand 零件的统一 PBR 材质参数 (r, g, b, a, metallic, roughness)。"""
    kind = classify_motorhand_part(
        component,
        link_name=link_name,
        has_explicit_motor_parts=has_explicit_motor_parts,
    )
    if kind == "motor_silver":
        return MOTOR_SILVER_METAL
    if kind == "linkage_black_metal":
        return LINKAGE_BLACK_METAL
    return NYLON_BLACK
