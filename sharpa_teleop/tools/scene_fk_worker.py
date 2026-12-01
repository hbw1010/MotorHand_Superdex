#!/usr/bin/env python3
"""导出 MotorHand (12-DOF VE40 / 16-DOF) + 灵巧手 (Sharpa WaveSE / WujiHand2) 并排 GLB，并以低延迟通过 stdio 提供实时 FK 姿态。"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import struct
import sys
from xml.etree import ElementTree

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
SHARPA_ROOT = ROOT / "sharpa_teleop"
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

from motorhand.materials import load_cad_components, motorhand_material_spec


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], dtype=float)


def _quat_rot(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    u = np.array([x, y, z], dtype=float)
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def _rpy_to_mat(rpy: np.ndarray) -> np.ndarray:
    rx, ry, rz = float(rpy[0]), float(rpy[1]), float(rpy[2])
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
    Ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]])
    Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    return Rz @ Ry @ Rx


def _load_binary_stl(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """纯 NumPy 读取二进制 STL，返回 (verts[N,3] float32, faces[M,3] uint32)。"""
    raw = path.read_bytes()
    if len(raw) < 84:
        return np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.uint32)
    tri_count = struct.unpack_from("<I", raw, 80)[0]
    expected = 84 + 50 * tri_count
    if expected != len(raw) or tri_count == 0:
        return np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.uint32)
    dt = np.dtype([("normal", "<3f4"), ("v", "<3f4", (3,)), ("attr", "<u2")])
    arr = np.frombuffer(raw, dtype=dt, count=tri_count, offset=84)
    verts = np.ascontiguousarray(arr["v"].reshape(-1, 3), dtype=np.float32)
    faces = np.arange(tri_count * 3, dtype=np.uint32).reshape(-1, 3)
    return verts, faces


def _compute_vertex_normals(verts: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """为任意三角网格计算单位顶点法线（共享顶点平滑、STL 独立顶点精确面法线）。"""
    if verts.shape[0] == 0 or faces.shape[0] == 0:
        return np.zeros_like(verts, dtype=np.float32)
    v = verts.astype(np.float64, copy=False)
    v0 = v[faces[:, 0]]
    v1 = v[faces[:, 1]]
    v2 = v[faces[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    vnorm = np.zeros_like(v, dtype=np.float64)
    np.add.at(vnorm, faces[:, 0], fn)
    np.add.at(vnorm, faces[:, 1], fn)
    np.add.at(vnorm, faces[:, 2], fn)
    lens = np.linalg.norm(vnorm, axis=1, keepdims=True)
    bad = lens[:, 0] < 1e-12
    vnorm = np.divide(vnorm, np.where(lens < 1e-12, 1.0, lens))
    if np.any(bad):
        vnorm[bad] = np.array([0.0, 0.0, 1.0])
    return np.ascontiguousarray(vnorm, dtype=np.float32)


def _compute_crease_normals(
    verts: np.ndarray,
    faces: np.ndarray,
    angle_deg: float = 50.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """按特征角（默认 50°，与固定腕部/VR 的 VTK vtkPolyDataNormals 一致）计算平滑法线并去重顶点。"""
    if verts.shape[0] == 0 or faces.shape[0] == 0:
        return (
            np.ascontiguousarray(verts, dtype=np.float32),
            np.zeros_like(verts, dtype=np.float32),
            np.ascontiguousarray(faces, dtype=np.uint32),
        )
    m = faces.shape[0]
    c_verts = np.ascontiguousarray(verts[faces.reshape(-1)], dtype=np.float32)
    v0 = c_verts[0::3].astype(np.float64)
    v1 = c_verts[1::3].astype(np.float64)
    v2 = c_verts[2::3].astype(np.float64)
    fn_raw = np.cross(v1 - v0, v2 - v0)
    flens = np.linalg.norm(fn_raw, axis=1, keepdims=True)
    fn_unit = np.divide(fn_raw, np.where(flens < 1e-15, 1.0, flens))

    q = np.ascontiguousarray(np.round(c_verts.astype(np.float64) * 1e5).astype(np.int64))
    q_view = q.view(np.dtype((np.void, q.shape[1] * q.dtype.itemsize))).ravel()
    _, vid = np.unique(q_view, return_inverse=True)
    order = np.argsort(vid, kind="mergesort")
    vid_s = vid[order]
    face_s = order // 3

    splits = np.flatnonzero(np.diff(vid_s)) + 1
    starts = np.concatenate(([0], splits))
    ends = np.concatenate((splits, [len(vid_s)]))
    counts = ends - starts
    cos_thr = math.cos(math.radians(angle_deg))
    out_n = np.empty((3 * m, 3), dtype=np.float64)

    single = starts[counts == 1]
    if single.size:
        out_n[order[single]] = fn_unit[face_s[single]]

    fn_s = fn_unit[face_s]
    fnr_s = fn_raw[face_s]
    for deg in range(2, 13):
        grp = starts[counts == deg]
        if grp.size == 0:
            continue
        idx = grp[:, None] + np.arange(deg)[None, :]
        u = fn_s[idx]
        w = fnr_s[idx]
        dots = np.einsum("gik,gjk->gij", u, u)
        acc = np.einsum("gij,gjk->gik", (dots >= cos_thr).astype(np.float64), w)
        alens = np.linalg.norm(acc, axis=2, keepdims=True)
        acc = np.where(alens < 1e-15, u, acc / np.where(alens < 1e-15, 1.0, alens))
        out_n[order[idx.ravel()]] = acc.reshape(-1, 3)

    for b in np.flatnonzero(counts > 12):
        s0, s1 = int(starts[b]), int(ends[b])
        u = fn_s[s0:s1]
        w = fnr_s[s0:s1]
        acc = ((u @ u.T) >= cos_thr).astype(np.float64) @ w
        alens = np.linalg.norm(acc, axis=1, keepdims=True)
        acc = np.where(alens < 1e-15, u, acc / np.where(alens < 1e-15, 1.0, alens))
        out_n[order[s0:s1]] = acc

    out_n32 = np.ascontiguousarray(out_n, dtype=np.float32)
    # 合并相同 (位置, 法线) 顶点以大幅缩小 GLB 体积并加速浏览器加载
    qn = np.ascontiguousarray(np.round(out_n * 1e3).astype(np.int64))
    key6 = np.ascontiguousarray(np.hstack([q, qn]))
    key6_view = key6.view(np.dtype((np.void, key6.shape[1] * key6.dtype.itemsize))).ravel()
    _, uniq_idx, inv_idx = np.unique(key6_view, return_index=True, return_inverse=True)
    return (
        np.ascontiguousarray(c_verts[uniq_idx], dtype=np.float32),
        np.ascontiguousarray(out_n32[uniq_idx], dtype=np.float32),
        np.ascontiguousarray(inv_idx.reshape(m, 3), dtype=np.uint32),
    )


def _load_glb_primitives(path: Path, *, rx90: bool = True, mirror_x: bool = False) -> list[tuple[np.ndarray, np.ndarray, np.ndarray, tuple[float, float, float, float, float, float]]]:
    """读取单部件 GLB 网格、顶点法线与官方 PBR 材质参数，并可选从 glTF Y-up 转至 MJCF Z-up。"""
    raw = path.read_bytes()
    if len(raw) < 28 or raw[:4] != b"glTF":
        return []
    jlen = struct.unpack_from("<I", raw, 12)[0]
    g = json.loads(raw[20:20 + jlen].decode("utf-8"))
    boff = 20 + jlen + 8
    accessors = g.get("accessors", [])
    bvs = g.get("bufferViews", [])
    mats = g.get("materials", [])
    comp_dtype = {5120: "<i1", 5121: "<u1", 5122: "<i2", 5123: "<u2", 5125: "<u4", 5126: "<f4"}
    type_cnt = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}

    def read_acc(idx: int) -> np.ndarray:
        acc = accessors[idx]
        bv = bvs[acc["bufferView"]]
        stride = bv.get("byteStride", 0)
        off = boff + bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        dt = np.dtype(comp_dtype[acc["componentType"]])
        nc = type_cnt[acc["type"]]
        cnt = int(acc["count"])
        if stride and stride != dt.itemsize * nc:
            out = np.empty((cnt, nc), dtype=dt)
            for i in range(cnt):
                out[i] = np.frombuffer(raw, dtype=dt, count=nc, offset=off + i * stride)
            return out if nc > 1 else out.reshape(-1)
        arr = np.frombuffer(raw, dtype=dt, count=cnt * nc, offset=off)
        return arr.reshape(cnt, nc).copy() if nc > 1 else arr.copy()

    out = []
    for mesh in g.get("meshes", []):
        for prim in mesh.get("primitives", []):
            attrs = prim.get("attributes", {})
            if "POSITION" not in attrs:
                continue
            verts = read_acc(attrs["POSITION"]).astype(np.float32)
            if "indices" in prim:
                faces = read_acc(prim["indices"]).astype(np.uint32).reshape(-1, 3)
            else:
                faces = np.arange(verts.shape[0], dtype=np.uint32).reshape(-1, 3)
            if "NORMAL" in attrs:
                norms = read_acc(attrs["NORMAL"]).astype(np.float32)
            else:
                norms = _compute_vertex_normals(verts, faces)
            if rx90:
                verts = np.ascontiguousarray(np.column_stack([verts[:, 0], -verts[:, 2], verts[:, 1]]), dtype=np.float32)
                norms = np.ascontiguousarray(np.column_stack([norms[:, 0], -norms[:, 2], norms[:, 1]]), dtype=np.float32)
            if mirror_x:
                verts[:, 0] = -verts[:, 0]
                norms[:, 0] = -norms[:, 0]
                faces = np.ascontiguousarray(faces[:, [0, 2, 1]], dtype=np.uint32)
            pbr = {}
            if "material" in prim and 0 <= prim["material"] < len(mats):
                pbr = mats[prim["material"]].get("pbrMetallicRoughness", {})
            base = pbr.get("baseColorFactor", [0.72, 0.74, 0.78, 1.0])
            r, gg, b, a = [float(x) for x in (list(base) + [1.0, 1.0, 1.0, 1.0])[:4]]
            # 适当提亮纯黑橡胶与纯黑外壳在暗色舞台下的可读轮廓
            if r < 0.03 and gg < 0.03 and b < 0.03:
                r, gg, b = 0.08, 0.095, 0.115
            elif r < 0.08 and gg < 0.08 and b < 0.08:
                r, gg, b = 0.12, 0.14, 0.17
            metal = float(pbr.get("metallicFactor", 0.5))
            rough = float(pbr.get("roughnessFactor", 0.4))
            out.append((verts, norms, faces, (r, gg, b, a, metal, rough)))
    return out


_WUJI_RENDER_FILES: dict[str, tuple[str, ...]] = {
    "wrist": ("wrist_render.glb",),
    "thumb_proximal": ("thumb_proximal_render.glb",),
    "thumb_proximal_abd": ("thumb_proximal_abd_render.glb",),
    "thumb_middle": ("thumb_middle_render.glb",),
    "thumb_distal": ("thumb_distal_render.glb", "thumb_nail_render.glb", "thumb_pad_render.glb"),
    "index_finger_proximal": ("index_finger_proximal_render.glb",),
    "index_finger_proximal_abd": ("index_finger_proximal_abd_render.glb",),
    "index_finger_middle": ("index_finger_middle_render.glb",),
    "index_finger_distal": ("index_finger_distal_render.glb", "index_finger_nail_render.glb", "index_finger_pad_render.glb"),
    "middle_finger_proximal": ("index_finger_proximal_render.glb",),
    "middle_finger_proximal_abd": ("index_finger_proximal_abd_render.glb",),
    "middle_finger_middle": ("index_finger_middle_render.glb",),
    "middle_finger_distal": ("index_finger_distal_render.glb", "index_finger_nail_render.glb", "index_finger_pad_render.glb"),
    "ring_finger_proximal": ("index_finger_proximal_render.glb",),
    "ring_finger_proximal_abd": ("index_finger_proximal_abd_render.glb",),
    "ring_finger_middle": ("index_finger_middle_render.glb",),
    "ring_finger_distal": ("index_finger_distal_render.glb", "index_finger_nail_render.glb", "index_finger_pad_render.glb"),
    "pinky_proximal": ("index_finger_proximal_render.glb",),
    "pinky_proximal_abd": ("pinky_proximal_abd_render.glb",),
    "pinky_middle": ("pinky_middle_render.glb",),
    "pinky_distal": ("index_finger_distal_render.glb", "index_finger_nail_render.glb", "index_finger_pad_render.glb"),
}


def _style_material(rgba: tuple[float, float, float, float], bname: str, gname: str) -> tuple[float, float, float, float, float, float]:
    """按部件类别补全真实工业 PBR 配色与金属/粗糙度（MotorHand、Sharpa WaveSE、WujiHand2 降级回退）。"""
    r, g, b, a = [float(x) for x in rgba]
    low = f"{bname} {gname}".lower()
    if bname.startswith("sharpa_"):
        if "elastomer" in low or "pad" in low:
            # 触觉硅胶指腹：深海青灰哑光硅胶（受力时高光显眼）
            return (0.16, 0.58, 0.68, 1.0, 0.06, 0.72)
        if "_vl" in low:
            # 关节连杆/铰链座：深枪灰阳极铝，凸显 22-DOF 关节层次
            return (0.20, 0.25, 0.31, 1.0, 0.78, 0.30)
        if "c_mc" in low:
            # 掌心主壳：磨砂珍珠银白
            return (0.87, 0.90, 0.94, 1.0, 0.38, 0.34)
        # 指节外壳：亮钛银铝
        return (0.82, 0.86, 0.91, 1.0, 0.50, 0.30)
    if bname.startswith("wuji_"):
        if "wrist" in low:
            return (0.18, 0.21, 0.25, 1.0, 0.65, 0.42)
        if "distal" in low:
            return (0.76, 0.79, 0.83, 1.0, 0.82, 0.28)
        return (0.72, 0.75, 0.79, 1.0, 0.85, 0.34)
    # MotorHand 12-DOF / 16-DOF 外骨骼手套 PBR 金属材质
    if r > 0.70 and g > 0.50 and b < 0.45:
        # 阳极香槟金电机/驱动连杆
        return (0.85, 0.67, 0.30, a, 0.74, 0.28)
    if r < 0.35 and g < 0.38 and b < 0.42:
        # 曜石炭黑电机壳与指套
        return (0.17, 0.21, 0.26, a, 0.28, 0.50)
    if "mount_link" in low and any(f in low for f in ("index", "middle", "ring", "pinky")):
        # 16-DOF 四指侧摆基座：钛青金属点缀
        return (0.28, 0.72, 0.86, a, 0.58, 0.32)
    # 阳极氧化银灰蓝结构件
    return (0.68, 0.78, 0.86, a, 0.60, 0.34)


def _write_glb(out_path: Path, body_primitives: list[tuple[str, list[tuple[np.ndarray, np.ndarray, np.ndarray, tuple[float, float, float, float, float, float]]]]]) -> None:
    """将按 body 分组的网格原语（含平滑法线与 PBR 材质）写出为二进制 glTF 2.0 (.glb)。"""
    bin_chunks = bytearray()
    buffer_views = []
    accessors = []
    materials = []
    mat_index: dict[tuple, int] = {}
    meshes = []
    nodes = []

    def append_bytes(data_bytes: bytes, target: int | None = None) -> int:
        while len(bin_chunks) % 4:
            bin_chunks.append(0)
        offset = len(bin_chunks)
        bin_chunks.extend(data_bytes)
        bv = {"buffer": 0, "byteOffset": offset, "byteLength": len(data_bytes)}
        if target is not None:
            bv["target"] = target
        idx = len(buffer_views)
        buffer_views.append(bv)
        return idx

    def get_material(mat_spec: tuple[float, float, float, float, float, float]) -> int:
        r, g, b, a, metal, rough = [float(x) for x in mat_spec]
        key = (round(r, 3), round(g, 3), round(b, 3), round(a, 3), round(metal, 3), round(rough, 3))
        if key not in mat_index:
            mat_index[key] = len(materials)
            mat = {
                "pbrMetallicRoughness": {
                    "baseColorFactor": [r, g, b, a],
                    "metallicFactor": metal,
                    "roughnessFactor": rough,
                },
                "doubleSided": True,
            }
            if a < 0.99:
                mat["alphaMode"] = "BLEND"
            materials.append(mat)
        return mat_index[key]

    for bname, prim_specs in body_primitives:
        primitives = []
        for verts_body, norms_body, faces, mat_spec in prim_specs:
            if verts_body.shape[0] == 0 or faces.shape[0] == 0:
                continue
            v_min = verts_body.min(axis=0).tolist()
            v_max = verts_body.max(axis=0).tolist()
            pos_bv = append_bytes(np.ascontiguousarray(verts_body, dtype=np.float32).tobytes(), 34962)
            pos_acc = len(accessors)
            accessors.append({
                "bufferView": pos_bv,
                "componentType": 5126,
                "count": int(verts_body.shape[0]),
                "type": "VEC3",
                "min": v_min,
                "max": v_max,
            })
            norm_bv = append_bytes(np.ascontiguousarray(norms_body, dtype=np.float32).tobytes(), 34962)
            norm_acc = len(accessors)
            accessors.append({
                "bufferView": norm_bv,
                "componentType": 5126,
                "count": int(norms_body.shape[0]),
                "type": "VEC3",
            })
            idx_flat = np.ascontiguousarray(faces.reshape(-1), dtype=np.uint32)
            idx_bv = append_bytes(idx_flat.tobytes(), 34963)
            idx_acc = len(accessors)
            accessors.append({
                "bufferView": idx_bv,
                "componentType": 5125,
                "count": int(idx_flat.size),
                "type": "SCALAR",
            })
            primitives.append({
                "attributes": {"POSITION": pos_acc, "NORMAL": norm_acc},
                "indices": idx_acc,
                "material": get_material(mat_spec),
            })
        if not primitives:
            continue
        mesh_idx = len(meshes)
        meshes.append({"name": bname, "primitives": primitives})
        nodes.append({"name": f"body__{bname}", "mesh": mesh_idx})

    while len(bin_chunks) % 4:
        bin_chunks.append(0)

    gltf = {
        "asset": {"version": "2.0", "generator": "superdex-sharpa-fk-worker"},
        "scene": 0,
        "scenes": [{"nodes": list(range(len(nodes)))}],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"byteLength": len(bin_chunks)}],
    }
    json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    while len(json_bytes) % 4:
        json_bytes += b" "

    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_chunks)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tmp = out_path.with_suffix(".tmp")
    with tmp.open("wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total_len))
        f.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        f.write(json_bytes)
        f.write(struct.pack("<II", len(bin_chunks), 0x004E4942))
        f.write(bin_chunks)
    tmp.replace(out_path)


def _extract_mujoco_body_primitives(
    model,
    *,
    hand: str = "right",
    glove_cad_by_stem: dict | None = None,
    glove_has_explicit: bool = True,
) -> tuple[list[int], list[tuple[str, list]]]:
    body_geoms: dict[int, list[int]] = {}
    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        if model.geom_group[g] == 3:
            continue
        if model.geom_rgba[g][3] <= 0.01:
            continue
        bid = int(model.geom_bodyid[g])
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or f"body_{bid}"
        if bname.startswith("wuji_") and model.geom_group[g] == 2:
            # WujiHand2 MJCF 的 group=2 为紫色半透明碰撞凸包，3D 可视化只导出 group=1 精细外观网格
            continue
        body_geoms.setdefault(bid, []).append(g)

    wuji_render_dir = ROOT / "assets/bots/hands/wuji_hand2_beta1" / hand / "render"
    body_ids = sorted(body_geoms.keys())
    out = []
    for bid in body_ids:
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or f"body_{bid}"
        prims = []
        # 优先使用 WujiHand2 官方高精多材质 PBR 渲染资产（含拉丝铝合金、曜石掌壳、不锈钢指甲、哑光黑胶指腹）
        if bname.startswith("wuji_") and wuji_render_dir.is_dir():
            suffix = bname[len("wuji_"):]
            if suffix.startswith(("r_", "l_")):
                suffix = suffix[2:]
            glb_names = _WUJI_RENDER_FILES.get(suffix)
            if glb_names:
                mirror_x = (hand == "left" and suffix == "wrist")
                loaded = []
                for gfn in glb_names:
                    gp = wuji_render_dir / gfn
                    if gp.is_file():
                        loaded.extend(_load_glb_primitives(gp, rx90=True, mirror_x=mirror_x))
                if loaded:
                    out.append((bname, loaded))
                    continue

        for g in body_geoms[bid]:
            mid = int(model.geom_dataid[g])
            if mid < 0:
                continue
            v_adr = int(model.mesh_vertadr[mid])
            v_num = int(model.mesh_vertnum[mid])
            f_adr = int(model.mesh_faceadr[mid])
            f_num = int(model.mesh_facenum[mid])
            if v_num <= 0 or f_num <= 0:
                continue
            verts = np.array(model.mesh_vert[v_adr:v_adr + v_num], dtype=np.float64)
            faces = np.array(model.mesh_face[f_adr:f_adr + f_num], dtype=np.uint32)
            gpos = np.asarray(model.geom_pos[g], dtype=np.float64)
            gquat = np.asarray(model.geom_quat[g], dtype=np.float64)
            rmat = np.empty(9, dtype=np.float64)
            mujoco.mju_quat2Mat(rmat, gquat)
            R = rmat.reshape(3, 3)
            verts_body = (verts @ R.T + gpos).astype(np.float32)
            verts_body, norms_body, faces = _compute_crease_normals(verts_body, faces, 50.0)
            gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            rgba = tuple(float(x) for x in model.geom_rgba[g])
            if bname.startswith("glove_"):
                mname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, mid) or ""
                stem = mname[len("glove_"):] if mname.startswith("glove_") else mname
                comp = (glove_cad_by_stem or {}).get(stem)
                mat_spec = motorhand_material_spec(
                    comp,
                    link_name=bname[len("glove_"):],
                    has_explicit_motor_parts=glove_has_explicit,
                )
            else:
                mat_spec = _style_material(rgba, bname, gname)
            prims.append((verts_body, norms_body, faces, mat_spec))
        if prims:
            out.append((bname, prims))
    return body_ids, out


def _load_dexterous_hand_spec(robot: str, hand: str):
    """按灵巧手类型加载 MuJoCo MjSpec，并将其统一旋转平移到与 MotorHand 并排对齐的竖直坐标系。"""
    if robot == "wuji":
        xml_path = SHARPA_ROOT / "assets/wuji-hand2/body/mjcf" / f"{hand}.xml"
        prefix = "wuji_"
        hand_spec = mujoco.MjSpec.from_file(str(xml_path))
        orig = hand_spec.compile()
        orig_data = mujoco.MjData(orig)
        mujoco.mj_forward(orig, orig_data)
        # WujiHand2 MJCF 局部坐标：手指朝 -Z，大拇指在 +X，右手掌心曲屈朝 +Y（左手朝 -Y）。
        # 旋转后与 Sharpa 世界系完全一致：指尖朝 +Z，掌心曲屈朝 +X，右手大拇指朝 +Y（左手朝 -Y）。
        if hand == "left":
            rot = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=float)
            local_ball = np.array([0.0, -0.055, -0.105], dtype=float)
            wrist_name = "l_wrist"
        else:
            rot = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=float)
            local_ball = np.array([0.0, 0.055, -0.105], dtype=float)
            wrist_name = "r_wrist"
        hand_quat = np.empty(4, dtype=float)
        mujoco.mju_mat2Quat(hand_quat, rot.ravel())
        wrist_id = orig.body(wrist_name).id
        hand_pos = np.array([0.0, 0.15, 0.10], dtype=float) - rot @ orig_data.xpos[wrist_id]
        object_pos = (hand_pos + rot @ local_ball).tolist()
        object_radius = 0.032
        return hand_spec, orig, prefix, hand_pos, hand_quat.tolist(), object_pos, object_radius

    xml_path = SHARPA_ROOT / "assets/sharpa-hand" / f"{hand}.xml"
    prefix = "sharpa_"
    hand_spec = mujoco.MjSpec.from_file(str(xml_path))
    orig = hand_spec.compile()
    orig_data = mujoco.MjData(orig)
    mujoco.mj_forward(orig, orig_data)
    palm_id = orig.body(f"{hand}_hand_C_MC").id
    hand_pos = np.array([0.0, 0.15, 0.12], dtype=float) - orig_data.xpos[palm_id]
    hand_quat = [1.0, 0.0, 0.0, 0.0]
    object_pos = (hand_pos + np.array([0.065, 0.0, 0.14], dtype=float)).tolist()
    object_radius = 0.035
    return hand_spec, orig, prefix, hand_pos, hand_quat, object_pos, object_radius


def _mujoco_body_poses(model, data, body_ids: list[int]) -> dict[str, list[float]]:
    out = {}
    for bid in body_ids:
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or f"body_{bid}"
        pos = data.xpos[bid]
        w, x, y, z = data.xquat[bid]
        out[bname] = [
            round(float(pos[0]), 5), round(float(pos[1]), 5), round(float(pos[2]), 5),
            round(float(x), 5), round(float(y), 5), round(float(z), 5), round(float(w), 5),
        ]
    return out


class CombinedScene12:
    """12-DOF MotorHand (VE40/VE33 MuJoCo 闭链) + 灵巧手 (Sharpa WaveSE / WujiHand2) 并排场景。"""

    def __init__(self, hand: str, glb_out: Path, robot: str = "sharpa"):
        side = "L" if hand == "left" else "R"
        ve40_dir = ROOT / "assets/hand_motor_ve40" / f"hand_motor_ve40_{side}"
        ve40_targets = SHARPA_ROOT / "assets/hand_motor_ve40" / f"hand_motor_ve40_{side}" / "config/retarget_targets.json"
        if (ve40_dir / "hand_closed_chain.xml").is_file() and ve40_targets.is_file():
            glove_dir = ve40_dir
            targets_path = ve40_targets
        else:
            glove_dir = ROOT / "assets/hand_motor_ve33" / f"hand_motor_ve33_{side}"
            targets_path = SHARPA_ROOT / "assets/hand_motor_ve33" / f"hand_motor_ve33_{side}" / "config/retarget_targets.json"

        targets = json.loads(targets_path.read_text(encoding="utf-8"))
        rotation = np.asarray(targets["canonical_to_model"], dtype=float).T
        wrist = targets["sites"][0]
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, rotation.ravel())
        glove_pos = np.array([0.0, -0.15, 0.12]) - rotation @ np.asarray(wrist["local_xyz_m"], dtype=float)

        hand_spec, orig, prefix, hand_pos, hand_quat, object_pos, object_radius = _load_dexterous_hand_spec(robot, hand)

        spec = mujoco.MjSpec.from_string("<mujoco><worldbody/></mujoco>")
        glove_spec = mujoco.MjSpec.from_file(str(glove_dir / "hand_closed_chain.xml"))
        for child, pfx, pos, orientation in (
            (glove_spec, "glove_", glove_pos, quat),
            (hand_spec, prefix, hand_pos, hand_quat),
        ):
            child.option.timestep = spec.option.timestep
            child.option.gravity[:] = spec.option.gravity
            child.option.integrator = spec.option.integrator
            for geom in child.geoms:
                geom.contype = geom.conaffinity = 0
            mount = spec.worldbody.add_frame(pos=pos, quat=orientation)
            spec.attach(child, prefix=pfx, frame=mount)

        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)

        closure = yaml.safe_load((glove_dir / "config/loop_closures.yaml").read_text(encoding="utf-8"))
        tree_names = closure["independent"] + closure["dependent"]
        self.glove_idx = np.array([int(self.model.joint("glove_" + n).qposadr[0]) for n in tree_names], dtype=int)
        self.sharpa_by_name = {}
        self.sharpa_idx = np.empty(orig.nq, dtype=int)
        for j in range(orig.njnt):
            jname = orig.joint(j).name
            addr = int(self.model.joint(prefix + jname).qposadr[0])
            self.sharpa_by_name[jname] = addr
            self.sharpa_idx[orig.jnt_qposadr[j]] = addr

        _, glove_cad_by_stem, glove_has_explicit = load_cad_components(glove_dir)
        self.object_pos = object_pos
        self.object_radius = object_radius
        self.body_ids, body_prims = _extract_mujoco_body_primitives(
            self.model,
            hand=hand,
            glove_cad_by_stem=glove_cad_by_stem,
            glove_has_explicit=glove_has_explicit,
        )
        _write_glb(glb_out, body_prims)

    def bodies(self) -> dict[str, list[float]]:
        return _mujoco_body_poses(self.model, self.data, self.body_ids)

    def step(self, req: dict) -> dict[str, list[float]]:
        tree = req.get("glove_tree_rad")
        if isinstance(tree, list) and len(tree) == len(self.glove_idx):
            self.data.qpos[self.glove_idx] = tree
        qpos = req.get("qpos")
        if req.get("simulated") and isinstance(qpos, list) and len(qpos) == len(self.sharpa_idx):
            self.data.qpos[self.sharpa_idx] = qpos
        else:
            names = req.get("joint_names")
            pos = req.get("position_rad")
            if isinstance(names, list) and isinstance(pos, list) and len(names) == len(pos):
                for n, v in zip(names, pos):
                    addr = self.sharpa_by_name.get(n)
                    if addr is not None:
                        self.data.qpos[addr] = v
        mujoco.mj_forward(self.model, self.data)
        return self.bodies()


class CombinedScene16:
    """16-DOF MotorHand (Pinocchio 80-树关节 + STL) + 灵巧手 (Sharpa WaveSE / WujiHand2) 并排场景。"""

    def __init__(self, hand: str, glb_out: Path, robot: str = "sharpa"):
        import pinocchio as pin
        self._pin = pin

        side = "L" if hand == "left" else "R"
        glove_dir = ROOT / f"assets/hand_motor_16dof_{side}"
        urdf_path = glove_dir / "hand_tree_only.urdf"
        targets_path = SHARPA_ROOT / "assets/hand_motor_16dof" / f"hand_motor_16dof_{side}" / "config/retarget_targets.json"
        if not urdf_path.is_file():
            raise FileNotFoundError(f"缺少 16-DOF URDF: {urdf_path}")

        targets = json.loads(targets_path.read_text(encoding="utf-8"))
        self.glove_rot = np.asarray(targets["canonical_to_model"], dtype=float).T
        wrist = targets["sites"][0]
        self.glove_pos = np.array([0.0, -0.15, 0.12]) - self.glove_rot @ np.asarray(wrist["local_xyz_m"], dtype=float)
        self.glove_quat_wxyz = np.empty(4)
        mujoco.mju_mat2Quat(self.glove_quat_wxyz, self.glove_rot.ravel())

        # Pinocchio 16-DOF 运动学模型（注意 continuous 关节 nq==2 使用 [cos, sin]）
        self.pin_model = pin.buildModelFromUrdf(str(urdf_path))
        self.pin_data = self.pin_model.createData()
        closure = yaml.safe_load((glove_dir / "config/loop_closures.yaml").read_text(encoding="utf-8"))
        tree_names = closure["independent"] + closure["dependent"]
        self.pin_joints: list[tuple[int, int]] = []
        for n in tree_names:
            jid = self.pin_model.getJointId(n)
            j = self.pin_model.joints[jid]
            self.pin_joints.append((int(j.idx_q), int(j.nq)))

        # 解析 16-DOF URDF visual STL 网格并生成 glove_<link> 原语（与固定腕部/VR 共用统一 CAD 材质与 50° 法线）
        glove_cad_by_mesh, _, glove_has_explicit = load_cad_components(glove_dir)
        urdf_root = ElementTree.parse(urdf_path).getroot()
        glove_prims: list[tuple[str, list]] = []
        self.glove_frames: list[tuple[str, int]] = []
        for link_el in urdf_root.findall("link"):
            lname = link_el.attrib["name"]
            if not self.pin_model.existFrame(lname):
                continue
            prims = []
            for vis in link_el.findall("visual"):
                mesh_el = vis.find("geometry/mesh")
                if mesh_el is None:
                    continue
                mesh_file = (glove_dir / mesh_el.attrib["filename"]).resolve()
                if not mesh_file.is_file():
                    continue
                verts, faces = _load_binary_stl(mesh_file)
                if verts.shape[0] == 0:
                    continue
                scale_str = mesh_el.get("scale")
                if scale_str:
                    scale = np.fromstring(scale_str, sep=" ", dtype=np.float64)
                    verts = (verts.astype(np.float64) * scale).astype(np.float32)
                orig_el = vis.find("origin")
                if orig_el is not None:
                    xyz = np.fromstring(orig_el.get("xyz", "0 0 0"), sep=" ", dtype=np.float64)
                    rpy = np.fromstring(orig_el.get("rpy", "0 0 0"), sep=" ", dtype=np.float64)
                    R = _rpy_to_mat(rpy)
                    verts = (verts.astype(np.float64) @ R.T + xyz).astype(np.float32)
                verts, norms, faces = _compute_crease_normals(verts, faces, 50.0)
                mat_spec = motorhand_material_spec(
                    glove_cad_by_mesh.get(mesh_file.name),
                    link_name=lname,
                    has_explicit_motor_parts=glove_has_explicit,
                )
                prims.append((verts, norms, faces, mat_spec))
            if prims:
                bname = f"glove_{lname}"
                glove_prims.append((bname, prims))
                self.glove_frames.append((bname, int(self.pin_model.getFrameId(lname))))

        # 灵巧手 (MuJoCo: Sharpa WaveSE / WujiHand2)
        hand_spec, orig, prefix, hand_pos, hand_quat, object_pos, object_radius = _load_dexterous_hand_spec(robot, hand)

        spec = mujoco.MjSpec.from_string("<mujoco><worldbody/></mujoco>")
        hand_spec.option.timestep = spec.option.timestep
        hand_spec.option.gravity[:] = spec.option.gravity
        hand_spec.option.integrator = spec.option.integrator
        for geom in hand_spec.geoms:
            geom.contype = geom.conaffinity = 0
        mount = spec.worldbody.add_frame(pos=hand_pos, quat=hand_quat)
        spec.attach(hand_spec, prefix=prefix, frame=mount)

        self.sharpa_model = spec.compile()
        self.sharpa_data = mujoco.MjData(self.sharpa_model)
        mujoco.mj_forward(self.sharpa_model, self.sharpa_data)
        self.sharpa_by_name = {}
        self.sharpa_idx = np.empty(orig.nq, dtype=int)
        for j in range(orig.njnt):
            jname = orig.joint(j).name
            addr = int(self.sharpa_model.joint(prefix + jname).qposadr[0])
            self.sharpa_by_name[jname] = addr
            self.sharpa_idx[orig.jnt_qposadr[j]] = addr

        self.object_pos = object_pos
        self.object_radius = object_radius
        self.sharpa_body_ids, sharpa_prims = _extract_mujoco_body_primitives(self.sharpa_model, hand=hand)
        _write_glb(glb_out, glove_prims + sharpa_prims)

        # 初始零位 FK
        q0 = pin.neutral(self.pin_model)
        pin.framesForwardKinematics(self.pin_model, self.pin_data, q0)

    def bodies(self) -> dict[str, list[float]]:
        out = _mujoco_body_poses(self.sharpa_model, self.sharpa_data, self.sharpa_body_ids)
        quat = np.empty(4)
        for bname, fid in self.glove_frames:
            omf = self.pin_data.oMf[fid]
            wpos = self.glove_pos + self.glove_rot @ omf.translation
            wrot = self.glove_rot @ omf.rotation
            mujoco.mju_mat2Quat(quat, np.ascontiguousarray(wrot).ravel())
            w, x, y, z = quat
            out[bname] = [
                round(float(wpos[0]), 5), round(float(wpos[1]), 5), round(float(wpos[2]), 5),
                round(float(x), 5), round(float(y), 5), round(float(z), 5), round(float(w), 5),
            ]
        return out

    def step(self, req: dict) -> dict[str, list[float]]:
        tree = req.get("glove_tree_rad")
        if isinstance(tree, list) and len(tree) == len(self.pin_joints):
            q = self._pin.neutral(self.pin_model)
            for (idx, nq), val in zip(self.pin_joints, tree):
                v = float(val)
                if nq == 2:
                    q[idx] = math.cos(v)
                    q[idx + 1] = math.sin(v)
                else:
                    q[idx] = v
            self._pin.framesForwardKinematics(self.pin_model, self.pin_data, q)
        qpos = req.get("qpos")
        if req.get("simulated") and isinstance(qpos, list) and len(qpos) == len(self.sharpa_idx):
            self.sharpa_data.qpos[self.sharpa_idx] = qpos
        else:
            names = req.get("joint_names")
            pos = req.get("position_rad")
            if isinstance(names, list) and isinstance(pos, list) and len(names) == len(pos):
                for n, v in zip(names, pos):
                    addr = self.sharpa_by_name.get(n)
                    if addr is not None:
                        self.sharpa_data.qpos[addr] = v
        mujoco.mj_forward(self.sharpa_model, self.sharpa_data)
        return self.bodies()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", choices=("sharpa", "wuji"), default="sharpa")
    parser.add_argument("--hand", choices=("right", "left"), default="right")
    parser.add_argument("--glove-model", choices=("12dof", "16dof"), default="12dof")
    parser.add_argument("--glb-out", type=Path, required=True)
    args = parser.parse_args()

    scene = (
        CombinedScene16(args.hand, args.glb_out, robot=args.robot)
        if args.glove_model == "16dof"
        else CombinedScene12(args.hand, args.glb_out, robot=args.robot)
    )
    ready = {
        "ready": True,
        "robot": args.robot,
        "hand": args.hand,
        "glove_model": args.glove_model,
        "glb_path": str(args.glb_out),
        "object_pos": scene.object_pos,
        "object_radius": scene.object_radius,
        "bodies": scene.bodies(),
    }
    sys.stdout.write(json.dumps(ready, separators=(",", ":")) + "\n")
    sys.stdout.flush()

    for line in sys.stdin:
        text = line.strip()
        if not text:
            continue
        try:
            req = json.loads(text)
            resp = {"bodies": scene.step(req)}
        except Exception as exc:
            resp = {"error": str(exc)}
        sys.stdout.write(json.dumps(resp, separators=(",", ":")) + "\n")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
