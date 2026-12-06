"""固定腕部抓握场景可加载的 SuperDex 官方与本地定制物体。"""

from dataclasses import dataclass
from functools import lru_cache
import json
from pathlib import Path

import h5py
import numpy as np
from scipy.spatial.transform import Rotation


ASSET_ROOT = Path(__file__).resolve().parents[1] / "assets/prefabs"
# 固定腕部掌心摆放基准（base_link 坐标系）：
# X=77mm、Y=+2mm 使物体紧贴手心与手指/拇指合拢包络区，同时避开小指根部下垂斜面；
# Z=-2mm 在零位掌面（Z≈0）前方保留 2mm 安全净空，避免悬空过远抓不到。
PALM_ANCHOR = (.077, .002)
PALM_CLEARANCE_Z = -.002


@dataclass(frozen=True)
class GraspAsset:
    label: str
    file: str
    palm_rotation: tuple[float, float, float, float] | None = None
    default_hardness: float | None = None
    core_anchors: bool = True
    core_anchor_span: tuple[float, float] = (.22, .22)


# 掌心基础姿态（腕部坐标系四元数 [qx, qy, qz, qw]）：
# - _PALM_FLAT_ACROSS = Rz(+90°)：使扁平海绵长边沿手掌横轴（小指→拇指），四指与拇指可同时深压其宽面。
# - _PALM_ACROSS_FINGERS = Rx(-90°)：使物体 +Z 轴沿手掌横轴（小指→拇指），与掌心法线垂直，适合圆柱体四指包络抓握。
# - _PALM_UPRIGHT = wrist_rotation.inv()：使物体 +Z 轴沿世界竖直向上（腕→指尖），同样与掌心法线垂直，适合直立梨。
# - _PALM_DUCK_SIDE = Ry(+90°) * Rz(180°)：使小黄鸭头顶竖直向上、鸭嘴横向朝拇指侧、鸭子侧面严格平行于掌面。
_PALM_FLAT_ACROSS = (0.0, 0.0, 0.7071067811865475, 0.7071067811865476)
_PALM_ACROSS_FINGERS = (-0.7071067811865475, 0.0, 0.0, 0.7071067811865476)
_PALM_UPRIGHT = (0.5, 0.5, 0.5, 0.5)
_PALM_DUCK_SIDE = (0.7071067811865475, 0.0, 0.7071067811865476, 0.0)

# Demo 1（固定腕部抓握）下拉列表可见的 5 个统一资产（不再区分 SuperDex 资产与其他资产）。
# 海绵与小黄鸭切换时默认切入软体模量 0.25（仍可手动调至 1.0 变刚体）；梨/易拉罐/玻璃罐默认刚体 1.0。
GRASP_ASSETS = {
    "official_sponge": GraspAsset("海绵", "kitchen/sponge/sponge_soft.mochi_prefab",
                                  palm_rotation=_PALM_FLAT_ACROSS, default_hardness=.25,
                                  core_anchors=True, core_anchor_span=(.28, .22)),
    "official_rubber_duck": GraspAsset("小黄鸭", "rubber_duck/rubber_duck.superdex_prefab",
                                       palm_rotation=_PALM_DUCK_SIDE, default_hardness=.25,
                                       core_anchors=True, core_anchor_span=(.22, .22)),
    "official_pear": GraspAsset("梨", "pear/pear.mochi_prefab", palm_rotation=_PALM_UPRIGHT, default_hardness=1.),
    "official_cola_can": GraspAsset("易拉罐", "cola_can/cola_can.mochi_prefab",
                                    palm_rotation=_PALM_ACROSS_FINGERS, default_hardness=1.),
    "official_jar": GraspAsset("玻璃罐", "kitchen/jar/jar.mochi_prefab",
                               palm_rotation=_PALM_ACROSS_FINGERS, default_hardness=1.),
}

# Demo 2（VR 桌面多物体）内部使用的组合场景资产，不暴露在 Demo 1 抓握下拉菜单中。
TABLETOP_PREFAB_ASSETS = {
    "official_shape_board": GraspAsset("形状配对板", "shape_board/shape_board.mochi_prefab"),
    "official_midi": GraspAsset("MIDI 电子琴", "midi/midi.mochi_prefab"),
    "official_hammer_assembly": GraspAsset("装配锤子", "hammer_assembly/hammer_assembly.mochi_prefab"),
}

ALL_PREFAB_ASSETS = {**GRASP_ASSETS, **TABLETOP_PREFAB_ASSETS}


def catalog():
    return [{"kind": kind, "label": asset.label} for kind, asset in GRASP_ASSETS.items()]


def prefab_path(asset):
    file = asset.file
    if file.endswith((".mochi_prefab", ".superdex_prefab")):
        return ASSET_ROOT / file
    for suffix in (".mochi_prefab", ".superdex_prefab"):
        candidate = ASSET_ROOT / f"{file}{suffix}"
        if candidate.is_file():
            return candidate
    return ASSET_ROOT / f"{file}.mochi_prefab"


@lru_cache(maxsize=None)
def _render_model_specs(path):
    """按 prefab 生成的 actor 路径关联原版 GLB、渲染缩放和可选旋转。"""
    source = json.loads(path.read_text())
    models = {}
    for reference in source.get("prefabs", ()):
        child = (path.parent / reference["path"]).resolve()
        for name, (model, scale, rot) in _render_model_specs(child).items():
            models[f"{reference['name']}/{name}"] = (model, scale * reference.get("scale", 1.), rot)
    actors = source.get("actors", {})
    links = [(actor["name"], actor, 1.) for actor in actors.get("rigid", ())]
    links.extend((actor["name"], actor, 1.) for actor in actors.get("soft", ()))
    links.extend((f"{actor['name']}/{link['name']}", link, actor.get("scale", 1.))
                 for actor in actors.get("articulated", ()) for link in actor["links"])
    for name, link, scale in links:
        if link.get("renderModel"):
            model = (path.parent / link["renderModel"]).resolve().relative_to(ASSET_ROOT)
            rot = tuple(float(v) for v in link["renderModelRotation"]) if link.get("renderModelRotation") else None
            models[name] = (model.as_posix(), np.array(link.get("renderModelScale", (1., 1., 1.))) * scale, rot)
    return models


@lru_cache(maxsize=None)
def render_models(path):
    """按 prefab 生成的 actor 路径关联原版 GLB 和渲染缩放（兼容 Tabletop 解包）。"""
    return {name: (model, scale) for name, (model, scale, _rot) in _render_model_specs(path).items()}


@lru_cache(maxsize=None)
def render_model_rotations(path):
    """按 prefab 生成的 actor 路径返回非单位 renderModelRotation 四元数。"""
    return {name: list(rot) for name, (_model, _scale, rot) in _render_model_specs(path).items() if rot is not None}


@lru_cache(maxsize=None)
def soft_tet_shapes(path):
    """按 prefab 生成的 soft actor 路径返回相对 ASSET_ROOT 的 .mochi.h5 路径。"""
    source = json.loads(path.read_text())
    shapes = {}
    for reference in source.get("prefabs", ()):
        child = (path.parent / reference["path"]).resolve()
        for name, rel in soft_tet_shapes(child).items():
            shapes[f"{reference['name']}/{name}"] = rel
    for actor in source.get("actors", {}).get("soft", ()):
        if actor.get("shape"):
            rel = (path.parent / actor["shape"]).resolve().relative_to(ASSET_ROOT).as_posix()
            shapes[actor["name"]] = rel
    return shapes


@lru_cache(maxsize=1)
def render_model_files():
    return {model: ASSET_ROOT / model for asset in ALL_PREFAB_ASSETS.values()
            for model, _ in render_models(prefab_path(asset)).values()}


def render_model_path(name):
    return render_model_files().get(name)


@lru_cache(maxsize=1)
def soft_tet_files():
    return {rel: ASSET_ROOT / rel for asset in ALL_PREFAB_ASSETS.values()
            for rel in soft_tet_shapes(prefab_path(asset)).values()}


@lru_cache(maxsize=None)
def soft_tet_data(name):
    """读取白名单内的软体四面体网格（未缩放物理局部坐标），供前端 GLB 蒙皮变形。"""
    path = soft_tet_files().get(name)
    if path is None or not path.is_file():
        return None
    with h5py.File(path, "r") as f:
        coords = np.asarray(f["mesh/coordinates"][:], dtype=np.float64).reshape(-1, 3)
        tets = np.asarray(f["mesh/connectivity"][:], dtype=np.int32).reshape(-1, 4)
    payload = {
        "nodes": coords.round(6).ravel().tolist(),
        "tets": tets.ravel().tolist(),
    }
    return json.dumps(payload, separators=(",", ":")).encode()


def nested_parts(sdp, scene, actor):
    if actor.get_type() == sdp.ActorType.ARTICULATED:
        return [scene.get_actor(handle) for handle in actor.get_nested_link_actors()]
    return [actor]


def contact_stiffness(hardness):
    return 1e7 * 10. ** (4. * hardness)


@lru_cache(maxsize=None)
def _has_soft_actors(path):
    source = json.loads(path.read_text())
    return bool(source.get("actors", {}).get("soft"))


def instantiate(sdp, scene, path, *, hardness=None, **placement):
    params = sdp.prefab.PrefabParams(apply_scene_settings=False, **placement)
    if _has_soft_actors(path):
        # 含软体的 prefab 在修改模量/转为刚体时须先在 JSON 内缩放网格和平移，再以 scale=1 加载。
        data = json.loads(path.read_text())
        scale = float(params.scale)
        for group in ("rigid", "soft"):
            for actor in data.get("actors", {}).get(group, ()):
                actor["scale"] = (np.array(actor.get("scale", [1., 1., 1.]), dtype=float) * scale).tolist()
                actor["translation"] = (np.array(actor.get("translation", [0., 0., 0.]), dtype=float) * scale).tolist()
        has_constraints = bool(data.get("constraints"))
        remaining_soft = []
        for sactor in data.get("actors", {}).get("soft", ()):
            sactor["boundaryElementType"] = "P1Q1"
            if hardness == 1. and not has_constraints:
                # 纯软体在硬度 1.0 时切换为刚体（使用内建 SDF），移除软体专属字段。
                sactor.pop("material", None)
                sactor.pop("useContactSkin", None)
                data["actors"].setdefault("rigid", []).append(sactor)
            else:
                mat = sactor.get("material", {}).get("neoHookean")
                if mat is not None:
                    if hardness == 1.:
                        # 含刚柔绑定约束的复合资产（如海绵）保持软体节点绑定不变，大幅提高模量模拟刚性手感。
                        mat["youngsModulus"] *= 64.
                    elif hardness is not None:
                        # 0.25 对应原始标定模量，随滑条按相同指数倍率软硬可调。
                        mat["youngsModulus"] *= 16. ** (hardness - .25)
                remaining_soft.append(sactor)
        if remaining_soft:
            data["actors"]["soft"] = remaining_soft
        else:
            data["actors"].pop("soft", None)
        prefab = sdp.prefab.load_from_json_string(json.dumps(data), str(path.parent))
        params.scale = 1.
        return sdp.prefab.add_to_scene(prefab, scene, params)
    return sdp.prefab.add_to_scene(str(path), str(path.parent), scene, params)


def sample_surface_triangles(coords, connectivity, step):
    """对长边大于 step 的表面三角形做均匀重心采样，避免长平片/圆柱侧面漏检碰撞。"""
    coords = np.asarray(coords, dtype=float).reshape(-1, 3)
    tris = np.asarray(connectivity, dtype=int).reshape(-1, 3)
    if not len(coords) or not len(tris):
        return coords
    v0, v1, v2 = coords[tris[:, 0]], coords[tris[:, 1]], coords[tris[:, 2]]
    max_edge = np.maximum(
        np.linalg.norm(v1 - v0, axis=1),
        np.maximum(np.linalg.norm(v2 - v1, axis=1), np.linalg.norm(v0 - v2, axis=1)),
    )
    big = np.where(max_edge > step)[0]
    if not len(big):
        return coords
    samples = [coords]
    for idx in big:
        n = min(14, max(2, int(np.ceil(max_edge[idx] / step))))
        ii, jj = np.tril_indices(n + 1)
        w0 = (n - ii) / n
        w1 = jj / n
        w2 = (ii - jj) / n
        samples.append(w0[:, None] * v0[idx] + w1[:, None] * v1[idx] + w2[:, None] * v2[idx])
    return np.concatenate(samples, axis=0)


@lru_cache(maxsize=None)
def authored_bounds(sdp, path):
    scene = sdp.create_scene("抓握资产尺寸")
    try:
        instance = instantiate(sdp, scene, path)
        bounds = [part.get_aabb_world() for actor in instance.actors
                  for part in nested_parts(sdp, scene, actor) if len(part.get_surface_mesh().coordinates)]
        return (np.min([list(box.min) for box in bounds], axis=0),
                np.max([list(box.max) for box in bounds], axis=0))
    finally:
        sdp.destroy_scene(scene)


@lru_cache(maxsize=None)
def authored_palm_surface(sdp, path, palm_rotation):
    """缓存归一化单位尺寸且已旋至掌心基础姿态的致密表面点，供精确避让。"""
    low, high = authored_bounds(sdp, path)
    span = high - low
    scale = 1. / float(np.max(span))
    base_rot = Rotation.from_quat(palm_rotation) if palm_rotation is not None else Rotation.identity()
    translation = -base_rot.apply((low + high) * (scale / 2.))
    scene = sdp.create_scene("抓握资产轮廓")
    try:
        instance = instantiate(sdp, scene, path, hardness=1., name="profile", scale=scale,
                               rotation=base_rot.as_quat(), translation=translation)
        parts = []
        for actor in instance.actors:
            for part in nested_parts(sdp, scene, actor):
                mesh = part.get_surface_mesh()
                coords = np.asarray(mesh.coordinates, dtype=float).reshape(-1, 3)
                if not len(coords):
                    continue
                pose = part.get_root_transform()
                world = Rotation.from_quat(list(pose.rotation)).apply(coords) + np.asarray(pose.translation)
                parts.append(sample_surface_triangles(world, mesh.connectivity, step=.025))
        return np.concatenate(parts, axis=0) if parts else None
    finally:
        sdp.destroy_scene(scene)


def pose_values(pose):
    return [*map(float, pose.translation), *map(float, pose.rotation)]


def yaw_step_degrees(current, target, dt):
    """以有界速度调角，并在目标附近减速，避免解锁时带着转速越过目标。"""
    error = target - current
    if abs(error) <= .0001:
        return error
    return float(np.clip(error * (-np.expm1(-dt / .05)), -150. * dt, 150. * dt))


def pick_interior_core_anchors(soft_actor, rest_nodes, frac_x=.25, frac_y=.22):
    """优先从严格内部（排除表面节点）选取 5 个中层核心锚点，锁住朝向同时让外表面完全自由形变。"""
    nodes = np.asarray(rest_nodes, dtype=float).reshape(-1, 3)
    if not len(nodes):
        return []
    pool = np.arange(len(nodes))
    try:
        surf = np.asarray(soft_actor.get_surface_mesh().coordinates, dtype=float).reshape(-1, 3)
        if len(surf):
            dists = np.min(np.linalg.norm(nodes[:, None, :] - surf[None, :, :], axis=2), axis=1)
            interior = np.where(dists > 5e-4)[0]
            if len(interior) >= 5:
                pool = interior
    except Exception:
        pass
    lo, hi = nodes.min(axis=0), nodes.max(axis=0)
    center = (lo + hi) / 2.
    span = hi - lo
    targets = (
        center,
        center + np.array([span[0] * frac_x, 0., 0.]),
        center - np.array([span[0] * frac_x, 0., 0.]),
        center + np.array([0., span[1] * frac_y, 0.]),
        center - np.array([0., span[1] * frac_y, 0.]),
    )
    picked = []
    for pt in targets:
        order = np.argsort(np.linalg.norm(nodes[pool] - pt, axis=1))
        for j in order:
            idx = int(pool[j])
            if idx not in picked:
                picked.append(idx)
                break
    return picked


class SoftRotationPins:
    """转动期间用三个不共线的节点引导方向，目标从当前变形姿态开始。"""

    def __init__(self, scene, actor, nodes_local, center_node):
        self.scene, self.actor = scene, actor
        self.rest = np.asarray(nodes_local)
        self.center_node = center_node
        self.pins = []

    def update(self, step_rotation, pivot_world):
        if step_rotation is None:
            self.release()
            return
        if not self.pins:
            current = np.asarray(self.actor.get_node_positions_local()).reshape(-1, 3)
            nodes = current if len(current) else self.rest
            pose = self.actor.get_root_transform()
            rotation = Rotation.from_quat(list(pose.rotation))
            offsets = rotation.apply(nodes - nodes[self.center_node])
            axis = step_rotation.as_rotvec()
            axis /= np.linalg.norm(axis)
            radial = offsets - np.outer(offsets @ axis, axis)
            first = np.argmax(np.linalg.norm(radial, axis=1))
            second = np.argmax(np.linalg.norm(np.cross(radial[first], radial), axis=1))
            for index in (first, second):
                pin = self.scene.create_deformable_node_position_constraint(
                    actor=self.actor.get_handle(), node_index=int(index),
                    position=pivot_world + offsets[index], stiffness=4000., damping=8.)
                self.pins.append((pin, offsets[index].copy()))
        for pin, offset in self.pins:
            offset[:] = step_rotation.apply(offset)
            pin.set_target_position(pivot_world + offset)

    def release(self):
        for pin, _ in self.pins:
            self.scene.destroy_constraint(pin)
        self.pins.clear()


class GraspPrefab:
    @staticmethod
    def palm_center(half_span, angle_deg, surface, *, surface_points=None):
        center = np.array([PALM_ANCHOR[0], PALM_ANCHOR[1], PALM_CLEARANCE_Z - half_span[2]])
        if surface is None:
            return center
        x, y, z = Rotation.from_euler("z", -angle_deg, degrees=True).apply(surface - center).T
        margin = .002
        if surface_points is not None and len(surface_points):
            cell = .0025
            ox_min = float(surface_points[:, 0].min()) - margin
            ox_max = float(surface_points[:, 0].max()) + margin
            oy_min = float(surface_points[:, 1].min()) - margin
            oy_max = float(surface_points[:, 1].max()) + margin
            inside = (x >= ox_min) & (x <= ox_max) & (y >= oy_min) & (y <= oy_max)
            if not inside.any():
                return center
            nx = int(np.ceil((ox_max - ox_min) / cell)) + 2
            ny = int(np.ceil((oy_max - oy_min) / cell)) + 2
            grid = np.full((nx, ny), -1e9)
            ix = np.clip(((surface_points[:, 0] - ox_min) / cell).astype(int), 0, nx - 1)
            iy = np.clip(((surface_points[:, 1] - oy_min) / cell).astype(int), 0, ny - 1)
            np.maximum.at(grid, (ix, iy), surface_points[:, 2])
            # 3x3 膨胀 1 格（约 2.5mm）覆盖径向安全净空与微网格缝隙。
            envelope = grid.copy()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    shifted = np.full_like(grid, -1e9)
                    sx0, sx1 = max(0, dx), min(nx, nx + dx)
                    tx0, tx1 = max(0, -dx), min(nx, nx - dx)
                    sy0, sy1 = max(0, dy), min(ny, ny + dy)
                    ty0, ty1 = max(0, -dy), min(ny, ny - dy)
                    shifted[sx0:sx1, sy0:sy1] = grid[tx0:tx1, ty0:ty1]
                    envelope = np.maximum(envelope, shifted)
            hix = np.clip(((x[inside] - ox_min) / cell).astype(int), 0, nx - 1)
            hiy = np.clip(((y[inside] - oy_min) / cell).astype(int), 0, ny - 1)
            obj_z = envelope[hix, hiy]
            valid = obj_z > -1e8
            if valid.any():
                center[2] += min(0., float(np.min(z[inside][valid] - obj_z[valid] - margin)))
            return center
        footprint = (abs(x) <= half_span[0] + margin) & (abs(y) <= half_span[1] + margin)
        if footprint.any():
            center[2] += min(0., float(z[footprint].min() - half_span[2] - margin))
        return center

    def __init__(self, sdp, scene, asset, settings, revision, wrist_rotation, open_surface):
        self.sdp, self.scene = sdp, scene
        path = prefab_path(asset)
        low, high = authored_bounds(sdp, path)
        span = high - low
        # size_mm 为初始姿态下整组碰撞包围盒的最长边。
        scale = settings["size_mm"] / (1000. * np.max(span))
        half_span = span * scale / 2.
        yaw = Rotation.from_euler("z", settings["angle_deg"], degrees=True)
        if settings["layout"] == "palm":
            base_rot = Rotation.from_quat(asset.palm_rotation) if asset.palm_rotation is not None else Rotation.identity()
            palm_half = abs(base_rot.as_matrix()) @ half_span
            self.half_span = palm_half
            unit_surface = authored_palm_surface(sdp, path, asset.palm_rotation)
            self.palm_surface_points = (
                unit_surface * (settings["size_mm"] / 1000.) if unit_surface is not None else None
            )
            palm_center = self.palm_center(
                palm_half, settings["angle_deg"], open_surface, surface_points=self.palm_surface_points
            )
            rotation = wrist_rotation * yaw * base_rot
            self.center = wrist_rotation.apply(palm_center)
            yaw_axis = wrist_rotation.apply([0., 0., 1.])
        else:
            self.half_span = half_span
            self.palm_surface_points = None
            extent = abs(yaw.as_matrix()) @ half_span
            rotation = yaw
            self.center = np.array([.11, -.025 - extent[1], .045])
            if open_surface is not None:
                x, y, z = (wrist_rotation.apply(open_surface) - self.center).T
                footprint = (abs(x) <= extent[0] + .008) & (abs(z) <= extent[2] + .008)
                if footprint.any():
                    self.center[1] += min(0., float(y[footprint].min() - extent[1] - .008))
            yaw_axis = rotation.apply([0., 0., 1.])
        translation = self.center - rotation.apply((low + high) * (scale / 2.))
        prefix = f"grasp{revision}"
        hardness = settings.get("hardness", 1.)
        self.instance = instantiate(sdp, scene, path, hardness=hardness, name=prefix, scale=scale,
                                    rotation=rotation.as_quat(), translation=translation)
        self.parts = []
        self.soft_parts = []
        self.contacts = []
        self.roots = []
        self.position_pins = []
        self.rotation_pins = []
        self.static_roots = []
        self.angle = settings["angle_deg"]
        self.was_free = False
        self.yaw_axis = yaw_axis
        self.soft = None
        self.node = -1
        self.anchor_nodes = []
        self.rest_node = None
        self.soft_rotation = None
        models = render_models(path)
        rotations = render_model_rotations(path)
        tet_shapes = soft_tet_shapes(path)

        for actor in self.instance.actors:
            if actor.get_type() == sdp.ActorType.SOFT:
                name = actor.get_name().removeprefix(prefix + "/")
                actor.register_query_and_compute(sdp.QueryType.NODE_POSITIONS)
                actor.register_query(sdp.QueryType.SURFACE_NODE_POSITIONS)
                actor.set_contact_layer("GraspSoft")
                self.contacts.append(("grasp_object", actor))
                rest_nodes = np.asarray(actor.get_mesh().coordinates, dtype=np.float64).copy().reshape(-1, 3)
                if name in models:
                    model, model_scale = models[name]
                    self.soft_parts.append((
                        actor, model, (scale * model_scale).tolist(),
                        rotations.get(name), tet_shapes.get(name), rest_nodes,
                    ))
                continue
            leaves = nested_parts(sdp, scene, actor)
            root = leaves[0]
            if not root.is_static():
                self.roots.append(root)
            else:
                self.static_roots.append(actor)
            for part in leaves:
                name = part.get_name().removeprefix(prefix + "/")
                if name not in models:
                    continue
                model, model_scale = models[name]
                self.parts.append((part, model, (scale * model_scale).tolist(), rotations.get(name)))
                self.contacts.append(("grasp_object", part))

        # 仅对无刚体/静态根的纯软体（如海绵、小黄鸭）启用软体内部节点锚定；
        # 复合资产由刚体底座钉住，软体通过内部 deformableNodeToRigid 随动。
        if not self.roots and not self.static_roots and self.soft_parts:
            primary_soft = self.soft_parts[0][0]
            nodes = self.soft_parts[0][5]
            self.soft = primary_soft
            center_pt = (nodes.min(axis=0) + nodes.max(axis=0)) / 2.
            self.node = int(np.argmin(np.linalg.norm(nodes - center_pt, axis=1)))
            self.rest_node = nodes[self.node].copy()
            if asset.core_anchors:
                # 锚定严格内部中层 5 个核心节点（排除表面），旋转后稳固锁住角度，
                # 防止被手指一碰就翻转或自转，同时让整个外层充分受压形变并产生清晰弹性恢复力。
                fx, fy = asset.core_anchor_span
                self.anchor_nodes = pick_interior_core_anchors(primary_soft, nodes, frac_x=fx, frac_y=fy)
            else:
                self.anchor_nodes = [self.node]
            self.soft_rotation = (
                None if len(self.anchor_nodes) >= 3
                else SoftRotationPins(scene, primary_soft, nodes, self.node)
            )

        for _, part in self.contacts:
            params = part.get_contact_params()
            params.penalty_coefficient = contact_stiffness(hardness)
            part.set_contact_params(params)

        # 软体表面采样点查询手部碰撞面；刚体 SDF 由手部采样点查询物体 SDF，避免反向遍历高密手部网格。
        if self.soft_parts:
            scene.enable_layer_contact_asymmetric("RightHand", "GraspSoft", False)
        sdf_parts = [part for _, part in self.contacts
                     if part.get_type() != sdp.ActorType.SOFT
                     and part.get_collider_type() == sdp.ColliderType.SDF
                     and part.get_contact_layer() in ("", "default")]
        if sdf_parts:
            layer = "MotorHandRigidPrefab"
            for part in sdf_parts:
                part.set_contact_layer(layer)
            scene.enable_layer_contact_asymmetric(layer, "RightHand", False)
        self.asset_scale = float(scale)

    def release_pins(self):
        for pins in (self.position_pins, self.rotation_pins):
            for pin, _ in pins:
                self.scene.destroy_constraint(pin)
            pins.clear()
        if self.soft_rotation:
            self.soft_rotation.release()

    def destroy(self):
        self.release_pins()
        for constraint in self.instance.constraints:
            self.scene.destroy_constraint(constraint)
        for actor in self.instance.actors:
            self.scene.destroy_actor(actor)

    def step(self, settings, dt, *, target_center=None):
        dragging = settings["drag"]
        delta = yaw_step_degrees(self.angle, settings["angle_deg"], dt)
        goal = (np.asarray(dragging, dtype=float) if dragging is not None else
                (np.asarray(target_center, dtype=float) if (settings["locked"] and target_center is not None and len(target_center) == 3) else None))
        moving_center = goal is not None and float(np.linalg.norm(goal - self.center)) > 1e-5
        if not settings["locked"] and dragging is None and not delta:
            self.release_pins()
            self.was_free = True
            return
        if self.was_free:
            bounds = [part.get_aabb_world() for _, part in self.contacts]
            low = np.min([box.min for box in bounds], axis=0)
            high = np.max([box.max for box in bounds], axis=0)
            self.center = (low + high) / 2.
            self.was_free = False
        if not self.position_pins:
            for actor in self.roots:
                pose = actor.get_root_transform()
                handle = actor.get_handle()
                position = np.asarray(pose.translation)
                pull = self.scene.create_rigid_pivot_position_constraint(
                    actor=handle, local_position=[0., 0., 0.], target_position=position,
                    stiffness=4000., damping=12.)
                self.position_pins.append((pull, position - self.center))
                rotation = self.scene.create_rigid_pivot_rotation_constraint(
                    actor=handle, local_rotation=[0., 0., 0.],
                    target_rotation=Rotation.from_quat(list(pose.rotation)).as_rotvec(),
                    stiffness=30., damping=1.2)
                self.rotation_pins.append((rotation, Rotation.from_quat(list(pose.rotation))))
            if self.soft is not None:
                nodes = np.asarray(self.soft.get_node_positions_local()).reshape(-1, 3)
                rest_nodes = self.soft_parts[0][5]
                src = nodes if len(nodes) == len(rest_nodes) else rest_nodes
                pose = self.soft.get_root_transform()
                rot = Rotation.from_quat(list(pose.rotation))
                trans = np.asarray(pose.translation)
                anchors = self.anchor_nodes or [self.node]
                stiffness, damping = (2500., 2.) if len(anchors) > 1 else (4000., 1.)
                for idx in anchors:
                    point = rot.apply(src[idx]) + trans
                    pull = self.scene.create_deformable_node_position_constraint(
                        actor=self.soft.get_handle(), node_index=int(idx),
                        position=point, stiffness=stiffness, damping=damping)
                    self.position_pins.append((pull, point - self.center))
        old_center = self.center.copy()
        if moving_center:
            move = goal - self.center
            self.center += move * min(1., .35 * dt / max(np.linalg.norm(move), 1e-9))
        step_rotation = Rotation.from_rotvec(self.yaw_axis * np.deg2rad(delta)) if delta else None
        self.angle += delta
        if step_rotation is not None:
            for i, (pin, rotation) in enumerate(self.rotation_pins):
                target = step_rotation * rotation
                pin.set_target_rotation(target.as_quat())
                self.rotation_pins[i] = pin, target
        if delta or moving_center:
            for pin, offset in self.position_pins:
                if step_rotation is not None:
                    offset[:] = step_rotation.apply(offset)
                pin.set_target_position(self.center + offset)
            for actor in self.static_roots:
                pose = actor.get_root_transform()
                offset = np.asarray(pose.translation) - old_center
                rotation = Rotation.from_quat(list(pose.rotation))
                if step_rotation is not None:
                    offset = step_rotation.apply(offset)
                    rotation = step_rotation * rotation
                actor.set_root_transform(self.sdp.TransformRT(rotation=rotation.as_quat(), translation=self.center + offset))
        if self.soft_rotation:
            self.soft_rotation.update(step_rotation, self.center + self.position_pins[-1][1])

    def packet(self):
        parts = []
        for part, model, scale, rot in self.parts:
            entry = {"model": model, "scale": scale, "pose": pose_values(part.get_root_transform())}
            if rot is not None:
                entry["rotation"] = rot
            parts.append(entry)
        for actor, model, scale, rot, shape_key, rest_nodes in self.soft_parts:
            current = np.asarray(actor.get_node_positions_local(), dtype=np.float64).reshape(-1, 3)
            nodes = current if len(current) == len(rest_nodes) else rest_nodes
            entry = {
                "model": model,
                "scale": scale,
                "pose": pose_values(actor.get_root_transform()),
            }
            if rot is not None:
                entry["rotation"] = rot
            if shape_key is not None:
                entry["soft_key"] = shape_key
                entry["soft_nodes"] = nodes.round(5).ravel().tolist()
            parts.append(entry)
        return {
            "asset": True,
            "asset_scale": self.asset_scale,
            "desk_only": False,
            "pose": [*self.center, 0., 0., 0., 1.],
            "parts": parts,
        }
