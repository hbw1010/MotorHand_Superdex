"""为 MotorHand 创建魔方支撑桌或 Quest 可切换四任务官方桌面交互场景。"""

from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np
import trimesh
import vtk

from ve33_grasp_assets import (
    TABLETOP_PREFAB_ASSETS,
    authored_bounds,
    instantiate,
    nested_parts,
    pose_values,
    prefab_path,
    render_models,
)


PREFAB_ROOT = Path(__file__).resolve().parents[1] / "assets/prefabs"
TABLE_TOP_Z = -0.080


@dataclass(frozen=True)
class TabletopTaskSpec:
    task_id: str
    label: str
    asset_key: str
    scale: float
    center_xy: tuple[float, float]
    yaw_deg: float = 0.0
    settle_steps: int = 0
    piece_scale: float | None = None  # 若指定，则容器/底板按 scale 放大、可抓取零件按 piece_scale 放大，从而扩大配对孔隙
    lock_root_joint: bool = False  # 关节体根部固定到桌面（如 MIDI 电子琴防滑动）
    key_spring_scale: float = 1.0  # 琴键回弹弹簧刚度倍率（增强外骨骼手套按压层次感）


# VR 桌面（Demo 2）交互任务场景：
# 1. shape_box: 6 孔圆角木质「形状配对板」+ 六色漆木积木；
# 2. midi: 37 键（C3-C6）带独立回弹弹簧与硬触底限位的「MIDI 电子琴」（旋转 180° 使琴键朝向用户，低音 C3 在左、高音 C6 在右）；
# 3. hammer_assembly: 一体化工坊「装配锤子」（橡木炭灰装配盘，后排同轴锤头卡槽+核桃木锤柄与黄铜内螺纹榫头，前左金/蓝内六角锁紧螺钉停靠座，前右横置六角螺丝刀）。
TABLETOP_TASKS = (
    TabletopTaskSpec("shape_box", "形状配对板", "official_shape_board", 1.00, (0.315, 0.00), 0.0, 0),
    TabletopTaskSpec(
        "midi", "MIDI 电子琴", "official_midi", 1.00, (0.335, 0.00), 180.0, 0,
        lock_root_joint=True, key_spring_scale=1.5,
    ),
    TabletopTaskSpec("hammer_assembly", "装配锤子", "official_hammer_assembly", 1.00, (0.300, 0.00), 0.0, 0),
)
TABLETOP_TASK_MAP = {spec.task_id: spec for spec in TABLETOP_TASKS}
DEFAULT_TABLETOP_TASK = TABLETOP_TASKS[0].task_id

OBJECT_LABELS = {spec.task_id: spec.label for spec in TABLETOP_TASKS}
OBJECT_LABELS["table"] = "桌面"

_CONTAINER_ACTORS = {
    "shape_box": frozenset({"ShapeBoard"}),
}


def normalize_tabletop_task(task_id: str | None) -> str:
    key = str(task_id or DEFAULT_TABLETOP_TASK).strip().lower()
    if key not in TABLETOP_TASK_MAP:
        raise ValueError(f"未知的桌面场景任务: {task_id}")
    return key


def tabletop_task_catalog() -> list[dict[str, str]]:
    return [{"id": spec.task_id, "label": spec.label} for spec in TABLETOP_TASKS]


def _is_container_part(task_id: str, rel_name: str) -> bool:
    return rel_name in _CONTAINER_ACTORS.get(task_id, ())


def _midi_key_id(rel_name: str) -> str | None:
    """将 MIDI 琴键链接名（如 midi/key_c_sharp4）提取为规范音名键（如 c_sharp4）。"""
    leaf = rel_name.rsplit("/", 1)[-1]
    if leaf.startswith("key_") and len(leaf) > 4:
        return leaf[4:]
    return None


def _prefab_link_layers(data: dict) -> dict[str, str]:
    layers: dict[str, str] = {}
    for art in data.get("actors", {}).get("articulated", ()):
        aname = str(art.get("name", ""))
        for link in art.get("links", ()):
            layer = link.get("layer")
            if layer:
                layers[f"{aname}/{link['name']}"] = str(layer)
    return layers


def _extract_midi_key_dofs(data: dict) -> list[tuple[str, int, float]]:
    """按关节顺序计算 MIDI 37 枚琴键在 articulated actor 中的 DOF 索引及满行程（rad）。"""
    arts = data.get("actors", {}).get("articulated", ())
    if not arts:
        return []
    out: list[tuple[str, int, float]] = []
    dof_offset = 0
    for joint in arts[0].get("joints", ()):
        jtype = str(joint.get("type", ""))
        if jtype == "Hard":
            continue
        nd = 3 if jtype == "Spherical" else (6 if jtype == "Free" else 1)
        jname = str(joint.get("name", ""))
        if jname.startswith("key_") and jname.endswith("_joint"):
            key_id = jname[4:-6]
            max_lim = joint.get("maxLimit") or [0.057]
            max_rad = max(1e-4, float(max_lim[0]))
            out.append((key_id, dof_offset, max_rad))
        dof_offset += nd
    return out


def _instantiate_tabletop_prefab(
    sdp,
    scene,
    path: Path,
    *,
    name: str,
    task_id: str,
    container_scale: float,
    piece_scale: float,
    translation: list[float],
    rotation: list[float] | None = None,
    lock_root_joint: bool = False,
    key_spring_scale: float = 1.0,
):
    """支持缩放、旋转、根部锁固及琴键弹簧刚度微调，返回 (instance, link_layers, midi_key_dofs)。"""
    data = json.loads(path.read_text(encoding="utf-8"))
    link_layers = _prefab_link_layers(data)
    needs_json_patch = (
        abs(piece_scale - container_scale) > 1e-6
        or lock_root_joint
        or abs(key_spring_scale - 1.0) > 1e-6
    )

    if lock_root_joint:
        for art in data.get("actors", {}).get("articulated", ()):
            joints = art.get("joints") or []
            if joints and joints[0].get("type") == "Free":
                joints[0]["type"] = "Hard"

    if abs(key_spring_scale - 1.0) > 1e-6:
        damp_scale = math.sqrt(max(0.1, float(key_spring_scale)))
        key_joint_indices: set[int] = set()
        for art in data.get("actors", {}).get("articulated", ()):
            for idx, j in enumerate(art.get("joints") or ()):
                if str(j.get("name", "")).startswith("key_"):
                    key_joint_indices.add(idx)
        for cons in data.get("constraints", {}).get("articulatedSingleDofTarget", ()):
            if cons.get("jointIndex") in key_joint_indices:
                cons["stiffness"] = float(cons["stiffness"]) * float(key_spring_scale)
                if "damping" in cons:
                    cons["damping"] = float(cons["damping"]) * damp_scale

    midi_key_dofs = _extract_midi_key_dofs(data) if task_id == "midi" else []

    placement: dict = {"name": name, "translation": translation}
    if rotation is not None:
        placement["rotation"] = rotation

    if not needs_json_patch:
        inst = instantiate(sdp, scene, path, scale=container_scale, **placement)
        return inst, link_layers, midi_key_dofs

    if abs(piece_scale - container_scale) > 1e-6:
        for actor in data.get("actors", {}).get("rigid", ()):
            rel = str(actor.get("name", ""))
            s = container_scale if _is_container_part(task_id, rel) else piece_scale
            base_s = np.array(actor.get("scale") or [1., 1., 1.], dtype=float)
            base_t = np.array(actor.get("translation") or [0., 0., 0.], dtype=float)
            actor["scale"] = (base_s * s).tolist()
            actor["translation"] = (base_t * container_scale).tolist()
        for sub in data.get("prefabs", ()):
            base_s = sub.get("scale")
            if base_s is None:
                sub["scale"] = float(piece_scale)
            elif isinstance(base_s, (int, float)):
                sub["scale"] = float(base_s) * float(piece_scale)
            else:
                sub["scale"] = (np.array(base_s, dtype=float) * float(piece_scale)).tolist()
            base_t = np.array(sub.get("translation") or [0., 0., 0.], dtype=float)
            sub["translation"] = (base_t * container_scale).tolist()
        prefab_scale = 1.0
    else:
        prefab_scale = container_scale

    prefab = sdp.prefab.load_from_json_string(json.dumps(data), str(path.parent))
    params = sdp.prefab.PrefabParams(apply_scene_settings=False, scale=prefab_scale, **placement)
    return sdp.prefab.add_to_scene(prefab, scene, params), link_layers, midi_key_dofs


def _place_part_on_table(sdp, part, target_x: float, target_y: float, clearance_m: float = 0.001) -> None:
    """按当前世界 AABB 将零件水平移至指定桌面坐标，并使最低点贴合桌面上表面。"""
    bounds = part.get_aabb_world()
    lo = np.asarray(bounds.min, dtype=float)
    hi = np.asarray(bounds.max, dtype=float)
    cur_ctr_xy = 0.5 * (lo[:2] + hi[:2])
    tf = part.get_root_transform()
    cur_pos = np.asarray(tf.translation, dtype=float)
    new_pos = (
        cur_pos[0] + (target_x - cur_ctr_xy[0]),
        cur_pos[1] + (target_y - cur_ctr_xy[1]),
        cur_pos[2] + (TABLE_TOP_Z + clearance_m - lo[2]),
    )
    part.set_root_transform(sdp.TransformRT(tf.rotation, sdp.Real3(*new_pos)))


def _stage_task_materials(sdp, task_id: str, parts_by_rel: dict, *, container_scale: float = 1.0) -> None:
    """在形状配对板左右两侧整齐摆放 6 枚待交互积木，并留出操作空位。"""
    if task_id == "shape_box":
        # 将 6 枚与板面坑洞一一对应的六色漆木积木对称摆放在圆角木板左右两侧（每侧 3 枚直立待抓）。
        left_names = ("triangle", "square", "diamond")
        right_names = ("cylinder", "cross", "star")
        xs = (0.225, 0.315, 0.405)
        for side_sign, names in ((1.0, left_names), (-1.0, right_names)):
            for idx, name in enumerate(names):
                part = parts_by_rel.get(name)
                if part is not None:
                    _place_part_on_table(sdp, part, xs[idx], side_sign * 0.205)


class Tabletop:
    def __init__(self, sdp, scene, view, *, puzzle_shells=None, grasp_table=False, task=DEFAULT_TABLETOP_TASK):
        self.sdp = sdp
        self.scene = scene
        self.view = view
        self.groups = {}
        self.contact_actors = []
        self.dynamic_actors = []
        self.task_contact_actors = []
        self.render_parts = []
        self.transforms = []
        self._initial_transforms = []
        self._task_instance = None
        self.task_id = None
        self.task_label = ""
        self.task_revision = 0
        self._table_handle = None
        self._table_params = None
        self._midi_actor = None
        self._midi_key_dofs: list[tuple[str, int, float]] = []
        self._midi_dof_indices: list[int] = []
        self._midi_dof_buf = None

        layer = "tabletop"
        self.interactive = puzzle_shells is None and not grasp_table
        if grasp_table:
            from ve33_local_grasp import DESK_CENTER, DESK_SIZE
            static_objects = (("table", DESK_SIZE, DESK_CENTER, (.25, .32, .37)),)
        elif self.interactive:
            # 交互桌面（66 x 80 cm，近端桌沿保持在 x = +150 mm，上表面 z = -80 mm），容纳放大后的配对盒与插销板。
            static_objects = (("table", (.66, .80, .03), (.48, 0., TABLE_TOP_Z - .015), (.25, .32, .37)),)
        else:
            layer = "puzzle_table"
            # 桌面上表面 z=-2 mm，魔方从原来位置解锁时只落下一点。
            static_objects = (("table", (.76, .70, .03), (.50, -.015, -.017), (.29, .34, .39)),)

        names = []
        for name, extent, position, color in static_objects:
            mesh = trimesh.creation.box(extents=extent)
            shape = sdp.create_model_shape(mesh=sdp.MeshData(
                nodes_per_element=3, coordinates=mesh.vertices.ravel(),
                connectivity=mesh.faces.ravel(),
            ))
            transform = sdp.TransformRT(sdp.Quaternion(0, 0, 0, 1), sdp.Real3(*position))
            actor = scene.create_rigid_actor(
                name=name, layer=layer, shape=shape, world_from_local=transform,
                collider_type=sdp.ColliderType.BOX, is_static=True, has_gravity=False,
            )
            names.append(name)
            self.contact_actors.append((name, actor))
            self.transforms.append(transform)
            self._initial_transforms.append(transform)

            source = vtk.vtkCubeSource()
            source.SetXLength(extent[0])
            source.SetYLength(extent[1])
            source.SetZLength(extent[2])
            triangles = vtk.vtkTriangleFilter()
            triangles.SetInputConnection(source.GetOutputPort())
            mapper = vtk.vtkPolyDataMapper()
            mapper.SetInputConnection(triangles.GetOutputPort())
            part = vtk.vtkActor()
            part.SetMapper(mapper)
            part.GetProperty().SetColor(*color)
            part.GetProperty().SetInterpolationToPBR()
            part.GetProperty().SetRoughness(.78)

            group = vtk.vtkAssembly()
            group.AddPart(part)
            group.SetPosition(*position)
            self.groups[name] = group
            view.scene.AddActor(group)

        self.names = tuple(names)
        if self.interactive:
            self._table_handle = self.contact_actors[0][1].get_handle()
            self._table_params = sdp.ContactPairParamsOverride(
                coulomb_friction_coefficient=0.90,
                normal_viscous_damping_coefficient=2.5,
            )
            # 禁用手与桌面的双向碰撞（避免误碰桌面触发电机持续堵转过热），保留物体与桌面支撑碰撞；
            # 禁用 TabletopObj -> RightHand 反向采样，避免多体 SDF 反向遍历 81 段手部网格造成求解卡顿。
            scene.enable_layer_contact_symmetric(layer, "RightHand", False)
            scene.enable_layer_contact_asymmetric("TabletopObj", "RightHand", False)
            scene.enable_layer_contact_symmetric(layer, "LeftHand", False)
            # MIDI 琴键与控件保留独立层 midi_controls：相邻琴键/按键之间不自碰撞，且禁用反向采样保证 240Hz 流畅按压。
            scene.enable_layer_contact_symmetric("midi_controls", "midi_controls", False)
            scene.enable_layer_contact_symmetric(layer, "midi_controls", False)
            scene.enable_layer_contact_asymmetric("midi_controls", "RightHand", False)
            scene.enable_layer_contact_asymmetric("midi_controls", "LeftHand", False)
            scene.enable_layer_contact_symmetric("jack_socket", "jack_socket", False)
            scene.enable_layer_contact_symmetric(layer, "jack_socket", False)
            scene.enable_layer_contact_symmetric("jack_socket", "RightHand", False)
            scene.enable_layer_contact_symmetric("jack_socket", "LeftHand", False)
            self.load_task(task)
        elif puzzle_shells is None:
            scene.enable_layer_contact_symmetric(layer, "RightHand", False)
        else:
            for other in ("puzzle_cube_core", "RightHand", "LeftHand"):
                scene.enable_layer_contact_symmetric(layer, other, False)
            # 只给桌面与外壳接触增加摩擦和冲击阻尼，保留角块及手指现有参数。
            params = sdp.ContactPairParamsOverride(coulomb_friction_coefficient=.8,
                                                   normal_viscous_damping_coefficient=2.)
            table = self.contact_actors[0][1].get_handle()
            for _, shell in puzzle_shells:
                scene.set_contact_pair_params_override(table, shell.get_handle(), params)

    def destroy_task(self):
        if self._task_instance is None:
            return
        for constraint in self._task_instance.constraints:
            self.scene.destroy_constraint(constraint)
        for actor in self._task_instance.actors:
            self.scene.destroy_actor(actor)
        self._task_instance = None
        self.task_contact_actors = []
        self.dynamic_actors = []
        self.render_parts = []
        self._midi_actor = None
        self._midi_key_dofs = []
        self._midi_dof_indices = []
        self._midi_dof_buf = None

    def load_task(self, task_id: str):
        spec = TABLETOP_TASK_MAP[normalize_tabletop_task(task_id)]
        self.destroy_task()

        asset = TABLETOP_PREFAB_ASSETS[spec.asset_key]
        path = prefab_path(asset)
        low, high = authored_bounds(self.sdp, path)
        scale = float(spec.scale)
        piece_scale = float(spec.piece_scale) if spec.piece_scale is not None else scale
        cx, cy = spec.center_xy
        yaw_rad = math.radians(float(spec.yaw_deg))
        c0x = 0.5 * float(low[0] + high[0])
        c0y = 0.5 * float(low[1] + high[1])
        cos_y = math.cos(yaw_rad)
        sin_y = math.sin(yaw_rad)
        rot_cx = c0x * cos_y - c0y * sin_y
        rot_cy = c0x * sin_y + c0y * cos_y
        tx = cx - rot_cx * scale
        ty = cy - rot_cy * scale
        clearance = 0.0 if spec.lock_root_joint else 0.001
        tz = TABLE_TOP_Z - float(low[2]) * scale + clearance
        rotation = [0.0, 0.0, math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)] if abs(spec.yaw_deg) > 1e-6 else None

        self.task_revision += 1
        prefix = f"tt{self.task_revision}"
        self._task_instance, link_layers, midi_key_dofs = _instantiate_tabletop_prefab(
            self.sdp,
            self.scene,
            path,
            name=prefix,
            task_id=spec.task_id,
            container_scale=scale,
            piece_scale=piece_scale,
            translation=[tx, ty, tz],
            rotation=rotation,
            lock_root_joint=spec.lock_root_joint,
            key_spring_scale=spec.key_spring_scale,
        )

        models = render_models(path)
        task_contacts = []
        dynamics = []
        render_parts = []
        parts_by_rel = {}
        midi_actor = None
        for actor in self._task_instance.actors:
            if spec.task_id == "midi" and actor.get_type() == self.sdp.ActorType.ARTICULATED and midi_actor is None:
                midi_actor = actor
            for part in nested_parts(self.sdp, self.scene, actor):
                rel = part.get_name().removeprefix(prefix + "/")
                authored_layer = link_layers.get(rel)
                if authored_layer in ("midi_controls", "jack_socket"):
                    part.set_contact_layer(authored_layer)
                else:
                    part.set_contact_layer("TabletopObj")
                if not part.is_static() and not spec.lock_root_joint and authored_layer not in ("midi_controls", "jack_socket"):
                    self.scene.set_contact_pair_params_override(
                        self._table_handle, part.get_handle(), self._table_params
                    )
                parts_by_rel[rel] = part
                if rel in models:
                    model, model_scale = models[rel]
                    part_scale = scale if (spec.piece_scale is None or _is_container_part(spec.task_id, rel)) else piece_scale
                    key_id = _midi_key_id(rel) if spec.task_id == "midi" else None
                    render_parts.append((part, model, (part_scale * model_scale).tolist(), key_id))
                if authored_layer == "jack_socket" or rel.rsplit("/", 1)[-1].startswith("foot_"):
                    continue
                contact_key = spec.task_id
                task_contacts.append((contact_key, part))
                if not part.is_static():
                    dynamics.append((contact_key, part))

        _stage_task_materials(self.sdp, spec.task_id, parts_by_rel, container_scale=scale)

        self.task_id = spec.task_id
        self.task_label = spec.label
        self.task_contact_actors = task_contacts
        self.dynamic_actors = dynamics
        self.render_parts = render_parts
        if midi_actor is not None and midi_key_dofs:
            self._midi_actor = midi_actor
            self._midi_key_dofs = midi_key_dofs
            self._midi_dof_indices = [idx for _, idx, _ in midi_key_dofs]
            self._midi_dof_buf = self.sdp.DynamicArrayReal(len(midi_key_dofs))

        if spec.settle_steps > 0:
            for _ in range(spec.settle_steps):
                self.scene.step(1.0 / 240.0)
        else:
            self.scene.step(1e-6)

    def update(self):
        return

    def reset(self):
        if self.interactive and self.task_id is not None:
            self.load_task(self.task_id)

    def _read_midi_keys(self) -> dict[str, float]:
        if self._midi_actor is None or self._midi_dof_buf is None or not self._midi_key_dofs:
            return {}
        self._midi_actor.get_dof_values(self._midi_dof_indices, self._midi_dof_buf)
        pressed: dict[str, float] = {}
        for i, (key_id, _, max_rad) in enumerate(self._midi_key_dofs):
            val = float(self._midi_dof_buf[i])
            if val > 0.0:
                norm = min(1.0, val / max_rad)
                if norm > 0.03:
                    pressed[key_id] = round(norm, 3)
        return pressed

    def packet(self) -> dict:
        parts = []
        for part, model, scale, key_id in self.render_parts:
            entry = {
                "model": model,
                "scale": scale,
                "pose": pose_values(part.get_root_transform()),
            }
            if key_id is not None:
                entry["key"] = key_id
            parts.append(entry)
        payload = {
            "task": self.task_id,
            "label": self.task_label,
            "mesh_revision": self.task_revision,
            "parts": parts,
        }
        if self._midi_actor is not None:
            payload["midi_keys"] = self._read_midi_keys()
        return payload
