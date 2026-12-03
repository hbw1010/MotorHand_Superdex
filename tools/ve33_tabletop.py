"""为 MotorHand 创建魔方支撑桌或 Quest 可切换四任务官方桌面交互场景。"""

from dataclasses import dataclass
import json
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


# VR 桌面（Demo 2）交互任务场景（仅保留 6 孔圆角木质「形状配对板」，贴近桌面前沿摆放方便自然触达）：
# 276 × 276 × 34 mm 四边倒圆角天然木纹 6 孔凹槽板（深 22 mm，4.5 mm 单边间隙 + 3 mm 45° 导角），
# 搭配 6 种与坑洞一一对应、配色互不相同的漆木积木（红三角、绿正方、蓝圆柱、黄菱形、紫十字、橙五角星）。
TABLETOP_TASKS = (
    TabletopTaskSpec("shape_box", "形状配对板", "official_shape_board", 1.00, (0.315, 0.00), 0.0, 0),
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


def _instantiate_tabletop_prefab(sdp, scene, path: Path, *, name: str, task_id: str,
                                 container_scale: float, piece_scale: float, translation: list[float]):
    """支持容器/底板与待插零件采用不同缩放倍率，确保物理 SDF 与渲染网格一致。"""
    if abs(piece_scale - container_scale) <= 1e-6:
        return instantiate(sdp, scene, path, name=name, scale=container_scale, translation=translation)

    data = json.loads(path.read_text(encoding="utf-8"))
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

    prefab = sdp.prefab.load_from_json_string(json.dumps(data), str(path.parent))
    params = sdp.prefab.PrefabParams(apply_scene_settings=False, name=name, scale=1.0, translation=translation)
    return sdp.prefab.add_to_scene(prefab, scene, params)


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

    def load_task(self, task_id: str):
        spec = TABLETOP_TASK_MAP[normalize_tabletop_task(task_id)]
        self.destroy_task()

        asset = TABLETOP_PREFAB_ASSETS[spec.asset_key]
        path = prefab_path(asset)
        low, high = authored_bounds(self.sdp, path)
        scale = float(spec.scale)
        piece_scale = float(spec.piece_scale) if spec.piece_scale is not None else scale
        cx, cy = spec.center_xy
        tx = cx - 0.5 * float(low[0] + high[0]) * scale
        ty = cy - 0.5 * float(low[1] + high[1]) * scale
        tz = TABLE_TOP_Z - float(low[2]) * scale + 0.001

        self.task_revision += 1
        prefix = f"tt{self.task_revision}"
        self._task_instance = _instantiate_tabletop_prefab(
            self.sdp,
            self.scene,
            path,
            name=prefix,
            task_id=spec.task_id,
            container_scale=scale,
            piece_scale=piece_scale,
            translation=[tx, ty, tz],
        )

        models = render_models(path)
        task_contacts = []
        dynamics = []
        render_parts = []
        parts_by_rel = {}
        for actor in self._task_instance.actors:
            for part in nested_parts(self.sdp, self.scene, actor):
                part.set_contact_layer("TabletopObj")
                if not part.is_static():
                    self.scene.set_contact_pair_params_override(
                        self._table_handle, part.get_handle(), self._table_params
                    )
                rel = part.get_name().removeprefix(prefix + "/")
                parts_by_rel[rel] = part
                if rel in models:
                    model, model_scale = models[rel]
                    part_scale = scale if (spec.piece_scale is None or _is_container_part(spec.task_id, rel)) else piece_scale
                    render_parts.append((part, model, (part_scale * model_scale).tolist()))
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

    def packet(self) -> dict:
        return {
            "task": self.task_id,
            "label": self.task_label,
            "mesh_revision": self.task_revision,
            "parts": [
                {
                    "model": model,
                    "scale": scale,
                    "pose": pose_values(part.get_root_transform()),
                }
                for part, model, scale in self.render_parts
            ],
        }
