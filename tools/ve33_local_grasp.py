"""本地抓握物体和物理线程内的摆放、固定与拖动。"""

from functools import lru_cache
import math
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from motorhand.g4_types import G4Joint
from ve33_grasp_assets import (
    GRASP_ASSETS,
    GraspPrefab,
    PALM_ANCHOR,
    PALM_CLEARANCE_Z,
    SoftRotationPins,
    contact_stiffness,
    pick_interior_core_anchors,
    sample_surface_triangles,
    yaw_step_degrees,
)


GRASP_KINDS = ("none", "ball", "box", "cylinder")
LEGACY_PRESETS = {f"{shape}_{material}": (shape, hardness) for shape in ("ball", "box", "cylinder")
                  for material, hardness in (("soft", .25), ("hard", 1.))}
DEFAULT_GRASP = {"kind": "none", "size_mm": 120., "hardness": 1.,
                 "layout": "palm", "locked": True, "angle_deg": 0., "drag": None}
# 沿用参考仿真朝向，手的 +X 指向世界 +Z，掌面 -Z 指向世界 -Y。
UPRIGHT_WRIST_POSE = (0., 0., 0., -.5, -.5, -.5, .5)
DESK_SIZE = (.46, .42, .025)
DESK_CENTER = (.15, 0., -.155)
MESH_ROOT = Path(__file__).resolve().parents[1] / "superdex_physics/assets"


def grasp_settings(current, changes):
    if not isinstance(changes, dict) or changes.keys() - DEFAULT_GRASP.keys():
        raise ValueError("无效的抓握设置")
    result = {**current, **changes}
    kind = result["kind"]
    if isinstance(kind, str) and kind in LEGACY_PRESETS:
        kind, preset = LEGACY_PRESETS[kind]
        result["kind"] = kind
        if "kind" in changes and "hardness" not in changes:
            result["hardness"] = preset
    if not isinstance(kind, str) or (kind not in GRASP_KINDS and kind not in GRASP_ASSETS):
        raise ValueError("未知抓握物体")
    if kind != current["kind"]:
        for key in ("layout", "locked"):
            if key not in changes:
                result[key] = DEFAULT_GRASP[key]
        if "hardness" not in changes:
            asset = GRASP_ASSETS.get(kind)
            if asset is not None and asset.default_hardness is not None:
                result["hardness"] = asset.default_hardness
    if result["layout"] not in ("palm", "desk") or type(result["locked"]) is not bool:
        raise ValueError("无效的场景或锁定状态")
    for key, low, high in (("size_mm", 20., 150.), ("hardness", 0., 1.), ("angle_deg", -180., 180.)):
        value = result[key]
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"{key} 超出范围")
        result[key] = float(value)
    if (result["layout"] != current["layout"] or kind != current["kind"]) and "drag" not in changes:
        result["drag"] = None
    drag = result["drag"]
    if drag is not None and (result["layout"] != "desk" or not isinstance(drag, (list, tuple)) or len(drag) != 3
                             or any(type(x) not in (int, float) or not -.15 <= x <= .45 for x in drag)):
        raise ValueError("拖动位置超出桌面工作区")
    return result


def grasp_needs_rebuild(old, settings):
    keys = ("kind", "size_mm", "hardness", "layout")
    return old is None or any(old[key] != settings[key] for key in keys)


@lru_cache(maxsize=3)
def soft_mesh(sdp, kind):
    files = {"ball": "sphere/icosphere_3subdiv.1.mochi.json", "box": "cube/cube_mesh.mochi.json",
             "cylinder": "cube/cube_fine_mesh.mochi.json"}
    mesh = sdp.model.load_from_file(str(MESH_ROOT / files[kind])).mesh
    points = np.array(mesh.coordinates).reshape(-1, 3)
    points -= (points.min(axis=0) + points.max(axis=0)) / 2.
    points /= np.ptp(points[:, 0])
    if kind == "cylinder":
        # 将四面体网格的每个 XZ 方形截面映射到圆盘，保留相邻单元的共享面。
        x, z = points[:, 0].copy(), points[:, 2].copy()
        points[:, 0] = x * np.sqrt(1. - 2. * z**2)
        points[:, 2] = z * np.sqrt(1. - 2. * x**2)
        points[:, [0, 2]] /= np.ptp(points[:, 0])
        points[:, 1] *= 1.4
    return points, np.array(mesh.connectivity)


def collect_hand_link_meshes(scene, hand, *, step=.005):
    """预采样手部各连杆（含掌心 base_link）的局部表面网格，避免长平片三角面漏检碰撞。"""
    meshes = []
    for i, handle in enumerate(hand.get_nested_link_actors()):
        part = scene.get_actor(handle)
        mesh = part.get_surface_mesh()
        coords = np.asarray(mesh.coordinates, dtype=float).reshape(-1, 3)
        if not len(coords):
            continue
        sampled = sample_surface_triangles(coords, mesh.connectivity, step=step)
        # 2mm 体素去重，将单次位姿变换开销压到 2ms 以内且保留完整碰撞包络。
        _, unique = np.unique(np.floor(sampled / .002).astype(np.int32), axis=0, return_index=True)
        meshes.append((i, part, np.ascontiguousarray(sampled[unique])))
    return meshes


def open_hand_surface(sdp, scene, hand, *, include_target=False, link_meshes=None):
    """摆放时在腕部坐标系采样手表面（含掌心外壳）；重建还需避让驱动器当前正在追踪的姿态。"""
    parts = []
    handles = hand.get_nested_link_actors()
    targets = None
    if include_target:
        targets = sdp.DynamicArrayTransformRT(len(handles))
        hand.get_articulated_target_link_transforms(targets)
    if link_meshes is None:
        link_meshes = collect_hand_link_meshes(scene, hand)
    for i, part, points in link_meshes:
        poses = (part.get_root_transform(),) if targets is None else (part.get_root_transform(), targets[i])
        for pose in poses:
            parts.append(Rotation.from_quat(list(pose.rotation)).apply(points) + np.asarray(pose.translation))
    root = hand.get_root_transform()
    inverse = Rotation.from_quat(list(root.rotation)).inv()
    return inverse.apply(np.concatenate(parts) - np.asarray(root.translation))


class LocalGrasp:
    def __init__(self, sdp, scene, settings, *, hand=None, open_surface=None):
        self.sdp = sdp
        self.scene = scene
        self.hand = hand
        self._hand_link_meshes = collect_hand_link_meshes(scene, hand) if hand is not None else None
        self.placement_surface = open_surface
        self.open_reference = open_surface
        self.awaiting_hand_clearance = False
        self.wrist_rotation = Rotation.from_quat(UPRIGHT_WRIST_POSE[3:])
        self.actor = None
        self.prefab = None
        self.anchor_nodes = []
        self.pins = ()
        self.soft_rotation = None
        self.mesh_revision = 0
        self.settings = None
        self.configure(settings)

    @property
    def contact_actors(self):
        if self.prefab is not None:
            return self.prefab.contacts
        if self.actor is None:
            return []
        return [("grasp_object", self.actor)]

    def configure(self, settings, *, reset=False):
        old = self.settings
        rebuild = reset or grasp_needs_rebuild(old, settings)
        if rebuild:
            if self.hand is not None:
                # 首次构造场景时姿态控制器尚未安装；以后每次几何重建都采样同一刻的两组姿态。
                self.placement_surface = open_hand_surface(
                    self.sdp, self.scene, self.hand, include_target=old is not None,
                    link_meshes=self._hand_link_meshes)
                if old is None:
                    self.open_reference = self.placement_surface
                else:
                    self.placement_surface = np.concatenate((self.open_reference, self.placement_surface))
            previous = self.actor
            previous_prefab = self.prefab
            previous_rotation = self.soft_rotation
            if settings["kind"] == "none":
                self.prefab = None
                self.actor = None
                self.soft = False
                self.soft_rotation = None
            else:
                asset = GRASP_ASSETS.get(settings["kind"])
                if asset is not None:
                    self.prefab = GraspPrefab(self.sdp, self.scene, asset, settings, self.mesh_revision + 1,
                                              self.wrist_rotation, self.placement_surface)
                    self.actor = None
                    self.soft_rotation = None
                else:
                    home = self.home(settings)
                    if not reset and previous is not None and settings["layout"] == old["layout"] == "desk":
                        bounds = previous.get_aabb_world()
                        home = (np.asarray(bounds.min) + np.asarray(bounds.max)) / 2.
                    if settings["layout"] == "desk" and self.placement_surface is not None:
                        # 桌面允许拖动，调整尺寸时先沿掌面法线让出被手占据的空间。
                        radius = settings["size_mm"] / 2000.
                        half = np.full(3, radius)
                        if settings["kind"] == "cylinder":
                            half[1] *= 1.4
                        rotation = self.object_rotation("desk", settings["angle_deg"])
                        extent = np.abs(rotation.as_matrix()) @ half + .0015
                        x, y, z = (self.wrist_rotation.apply(self.placement_surface) - home).T
                        overlap = (abs(x) < extent[0]) & (abs(z) < extent[2]) & (abs(y) < extent[1])
                        if overlap.any():
                            footprint = (abs(x) < extent[0]) & (abs(z) < extent[2])
                            home[1] += float(y[footprint].min() - extent[1])
                    self.create(settings, home)
                    self.anchor = home
                    self.angle = settings["angle_deg"]
                    self.prefab = None
            self.release_pins()
            if previous_rotation is not None:
                previous_rotation.release()
            if previous is not None:
                self.scene.destroy_actor(previous)
            if previous_prefab is not None:
                previous_prefab.destroy()
            self.mesh_revision += 1
            self.awaiting_hand_clearance = bool(
                settings["kind"] != "none" and self.hand is not None and settings["layout"] == "palm" and settings["locked"]
                and self._placement_z(settings, self.open_reference)
                - self._placement_z(settings, self.placement_surface) > .002)
            self.next_clearance_check = 0.
        if not settings["locked"] or settings["kind"] == "none":
            self.awaiting_hand_clearance = False
        self.settings = settings.copy()
        return rebuild

    def _placement_z(self, settings, surface):
        if self.prefab is not None:
            return self.prefab.palm_center(
                self.prefab.half_span, settings["angle_deg"], surface,
                surface_points=self.prefab.palm_surface_points)[2]
        return self.palm_center(settings, surface)[2]

    def palm_target_center(self, settings):
        """固定掌心模式下按当前 angle_deg 计算避让开掌后的世界目标中心，避免旋转时扫撞张开的手指。"""
        if settings["kind"] == "none" or settings["layout"] != "palm" or not settings["locked"]:
            return []
        if self.prefab is not None:
            local_center = self.prefab.palm_center(
                self.prefab.half_span, settings["angle_deg"], self.placement_surface,
                surface_points=self.prefab.palm_surface_points)
            return (self.wrist_rotation.apply(local_center) + UPRIGHT_WRIST_POSE[:3]).tolist()
        if self.actor is not None:
            local_center = self.palm_center(settings, self.placement_surface)
            return (self.wrist_rotation.apply(local_center) + UPRIGHT_WRIST_POSE[:3]).tolist()
        return []

    def ready_to_return(self, touching, now):
        if not self.awaiting_hand_clearance or touching or now < self.next_clearance_check:
            return False
        self.next_clearance_check = now + .05
        surface = open_hand_surface(
            self.sdp, self.scene, self.hand, include_target=True,
            link_meshes=self._hand_link_meshes)
        # 两种姿态都能避让时，下次按新版本重新摆放；允许 2mm 容差确保自动演示张手波谷和真手自然张开都能及时归位。
        return self._placement_z(self.settings, surface) >= self._placement_z(self.settings, self.open_reference) - .002

    def home(self, settings):
        if settings["layout"] == "desk":
            return np.array([.18, -.06, -.05])
        return self.wrist_rotation.apply(self.palm_center(settings, self.placement_surface)) + UPRIGHT_WRIST_POSE[:3]

    def palm_center(self, settings, placement_surface):
        radius = settings["size_mm"] / 2000.
        center = np.array([PALM_ANCHOR[0], PALM_ANCHOR[1], PALM_CLEARANCE_Z - radius])
        if placement_surface is None:
            return center
        surface = Rotation.from_euler("z", -settings["angle_deg"], degrees=True).apply(placement_surface - center)
        x, y, z = surface.T
        # 沿掌面法线留出间隙；掌心平面坐标保持不变。
        margin = .002
        extent = radius + margin
        shape = settings["kind"].split("_")[0]
        if shape == "box":
            footprint = (abs(x) <= extent) & (abs(y) <= extent)
            top = extent
        else:
            horizontal2 = x*x + y*y if shape == "ball" else x*x
            footprint = horizontal2 <= extent**2
            if shape == "cylinder":
                footprint &= abs(y) <= radius * 1.4 + margin
            top = np.sqrt(extent**2 - horizontal2[footprint])
        if footprint.any():
            center[2] += min(0., float(np.min(z[footprint] - top)))
        return center

    def object_rotation(self, layout, angle):
        rotation = Rotation.from_euler("z", angle, degrees=True)
        return self.wrist_rotation * rotation if layout == "palm" else rotation

    def create(self, settings, center):
        sdp = self.sdp
        size = settings["size_mm"] / 1000.
        kind, hardness, angle = (settings[k] for k in ("kind", "hardness", "angle_deg"))
        self.soft = hardness < 1.
        self.origin = np.asarray(center)
        self.rotation = self.object_rotation(settings["layout"], angle)
        transform = sdp.TransformRT(rotation=self.rotation.as_quat(), translation=center)
        params = sdp.ContactParams(penalty_coefficient=contact_stiffness(hardness),
                                   penalty_smoothing_half_distance=.001,
                                   normal_viscous_damping_coefficient=.5, coulomb_friction_coefficient=.8)
        if self.soft:
            vertices, tets = soft_mesh(sdp, kind)
            material = sdp.SoftMaterialParams(type=sdp.SoftMaterialType.NEO_HOOKEAN,
                neo_hookean=sdp.NeoHookeanMaterialParams(youngs_modulus=10000. * 16.**hardness, poisson_ratio=.45),
                density=1000., stiffness_damping_coefficient=.025)
            shape = sdp.create_model_shape(mesh=sdp.MeshData(nodes_per_element=4,
                coordinates=(vertices * size).ravel(), connectivity=tets))
            self.actor = self.scene.create_soft_actor(name=kind, layer="GraspSoft", shape=shape,
                world_from_local=transform, material=material, contact=params, has_gravity=False,
                boundary_element_type=sdp.ActorBoundaryElementType.P1Q1)
            self.actor.register_query(sdp.QueryType.NODE_POSITIONS)
            self.actor.register_query(sdp.QueryType.SURFACE_NODE_POSITIONS)
            self.node = int(np.argmin(np.linalg.norm(vertices, axis=1)))
            self.anchor_nodes = pick_interior_core_anchors(self.actor, vertices * size)
            self.soft_rotation = (
                None if len(self.anchor_nodes) >= 3
                else SoftRotationPins(self.scene, self.actor, vertices * size, self.node)
            )
            self.node_rest = self.rotation.apply(vertices[self.node] * size)
            self.rest_nodes_local = vertices * size
            self.indices = list(self.actor.get_surface_mesh().connectivity)
            self.has_frame = False
            return
        if kind.startswith("ball"):
            mesh, collider = trimesh.creation.icosphere(subdivisions=2, radius=size / 2.), sdp.ColliderType.SPHERE
        else:
            if kind.startswith("box"):
                mesh, collider = trimesh.creation.box(extents=[size] * 3), sdp.ColliderType.BOX
            else:
                mesh, collider = trimesh.creation.cylinder(radius=size / 2., height=size * 1.4, sections=32), sdp.ColliderType.MESH
                mesh.vertices = Rotation.from_euler("x", 90, degrees=True).apply(mesh.vertices)
        shape = sdp.create_model_shape(mesh=sdp.MeshData(nodes_per_element=3,
            coordinates=mesh.vertices.ravel(), connectivity=mesh.faces.ravel()))
        self.actor = self.scene.create_rigid_actor(name=kind, layer="GraspRigid", shape=shape,
            world_from_local=transform, collider_type=collider, contact=params, has_gravity=False)
        self.anchor_nodes = []
        self.soft_rotation = None

    def release_pins(self):
        for pin in self.pins:
            self.scene.destroy_constraint(pin)
        self.pins = ()

    def pin_position(self):
        if not self.soft:
            return np.asarray(self.actor.get_root_transform().translation)
        if not self.has_frame:
            return self.origin + self.node_rest
        points = np.asarray(self.actor.get_node_positions_local()).reshape(-1, 3)
        if len(points) <= self.node:
            return self.origin + self.node_rest
        pose = self.actor.get_root_transform()
        return np.asarray(pose.translation) + Rotation.from_quat(list(pose.rotation)).apply(points[self.node])

    def step(self, dt):
        if self.prefab is not None:
            self.prefab.step(self.settings, dt, target_center=self.palm_target_center(self.settings))
            return
        if self.actor is None:
            return
        dragging = self.settings["drag"]
        target_angle = self.settings["angle_deg"]
        angle_step = yaw_step_degrees(self.angle, target_angle, dt)
        if self.soft_rotation is not None and not angle_step:
            self.soft_rotation.release()
        if not (self.settings["locked"] or dragging is not None or angle_step):
            self.release_pins()
            return
        if not self.pins:
            handle = self.actor.get_handle()
            self.anchor = self.pin_position()
            if self.soft:
                anchors = self.anchor_nodes or [self.node]
                pose = self.actor.get_root_transform()
                rot = Rotation.from_quat(list(pose.rotation))
                trans = np.asarray(pose.translation)
                local_pts = np.asarray(self.actor.get_node_positions_local()).reshape(-1, 3) if self.has_frame else np.empty((0, 3))
                src = local_pts if len(local_pts) == len(self.rest_nodes_local) else self.rest_nodes_local
                stiffness, damping = (2500., 2.) if len(anchors) > 1 else (4000., 1.)
                self.pin_offsets = []
                pins = []
                for idx in anchors:
                    pt = rot.apply(src[idx]) + trans
                    pins.append(self.scene.create_deformable_node_position_constraint(
                        actor=handle, node_index=int(idx), position=pt, stiffness=stiffness, damping=damping))
                    self.pin_offsets.append(pt - self.anchor)
                self.pins = tuple(pins)
            else:
                pose = self.actor.get_root_transform()
                current = Rotation.from_quat(list(pose.rotation))
                self.rigid_pin_rotation = current
                pull = self.scene.create_rigid_pivot_position_constraint(actor=handle, local_position=[0., 0., 0.],
                    target_position=self.anchor, stiffness=4000., damping=12.)
                twist = self.scene.create_rigid_pivot_rotation_constraint(actor=handle, local_rotation=[0., 0., 0.],
                    target_rotation=current.as_rotvec(), stiffness=30., damping=1.2)
                self.pins = (pull, twist)
        palm_goal = self.palm_target_center(self.settings)
        if dragging is not None:
            desired = np.asarray(dragging) + (self.node_rest if self.soft else 0.)
            delta = desired - self.anchor
            self.anchor += delta * min(1., .35 * dt / max(np.linalg.norm(delta), 1e-9))
        elif palm_goal:
            desired = np.asarray(palm_goal) + (self.node_rest if self.soft else 0.)
            delta = desired - self.anchor
            if float(np.linalg.norm(delta)) > 1e-5:
                self.anchor += delta * min(1., .35 * dt / max(np.linalg.norm(delta), 1e-9))
        if angle_step:
            before = self.object_rotation(self.settings["layout"], self.angle)
            self.angle += angle_step
            after = self.object_rotation(self.settings["layout"], self.angle)
            increment = after * before.inv()
            if self.soft:
                if self.soft_rotation is not None:
                    self.soft_rotation.update(increment, self.anchor)
                else:
                    for offset in self.pin_offsets:
                        offset[:] = increment.apply(offset)
            else:
                self.rigid_pin_rotation = increment * self.rigid_pin_rotation
                self.pins[1].set_target_rotation(self.rigid_pin_rotation.as_quat())
        if self.soft:
            for pin, offset in zip(self.pins, self.pin_offsets):
                pin.set_target_position(self.anchor + offset)
        else:
            self.pins[0].set_target_position(self.anchor)

    def packet(self):
        payload = {**self.settings, "mesh_revision": self.mesh_revision,
                   "awaiting_hand_clearance": self.awaiting_hand_clearance}
        if self.prefab is not None:
            return {**payload, **self.prefab.packet()}
        if self.actor is None:
            payload["pose"] = None
            return payload
        if self.soft:
            local = np.asarray(self.actor.get_surface_mesh_node_positions_local()).reshape(-1, 3)
            self.has_frame = True
            if not len(local):
                local = np.asarray(self.actor.get_surface_mesh().coordinates).reshape(-1, 3)
            pose = self.actor.get_root_transform()
            world = Rotation.from_quat(list(pose.rotation)).apply(local) + np.asarray(pose.translation)
            payload.update(vertices=world.round(6).ravel().tolist(), indices=self.indices,
                           pose=[*world.mean(axis=0), 0., 0., 0., 1.])
        else:
            pose = self.actor.get_root_transform()
            payload["pose"] = [*map(float, pose.translation), *map(float, pose.rotation)]
        return payload


class DemoGlove:
    """本地演示编码器，无法向串口发送任何指令。"""

    GRIP = (.20, .15, .60, .60, .80, 1.20, .80, 1.20, .80, 1.20, .80, 1.20)

    def __init__(self, axes, manual):
        self.axes = axes
        self.manual = manual
        self.start = time.monotonic()

    def __call__(self):
        fraction = self.manual.value
        if fraction < 0:
            fraction = .5 - .5 * math.cos((time.monotonic() - self.start) * math.tau / 7.)
        stamp = time.monotonic_ns()
        return {mid: G4Joint(id=mid, bus=3 - (mid - 1) // 4, valid=1, received_ns=stamp,
                            angle_deg=math.degrees(self.GRIP[mid - 1] * fraction) / (m.sign * m.scale))
                for mid, (_, m) in self.axes.items()}

    def release(self):
        pass  # 演示中没有硬件令牌或输出

    def send(self, batch, deadline):
        raise RuntimeError("演示模式没有真机输出")
