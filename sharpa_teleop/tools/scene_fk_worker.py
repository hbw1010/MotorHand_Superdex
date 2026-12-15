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

from motorhand.materials import (
    LOGO_WHITE,
    load_cad_components,
    motorhand_material_spec,
    shell_logo_face_mask,
)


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


def _cylinder_mesh(
    radius: float,
    half_length: float,
    gpos: np.ndarray,
    R: np.ndarray,
    segments: int = 28,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """生成 MuJoCo mjGEOM_CYLINDER 的封闭三角网格（带分离侧壁/端盖法线）并变换到 body 坐标系。"""
    ang = np.linspace(0.0, 2.0 * math.pi, segments, endpoint=False, dtype=np.float64)
    ca = np.cos(ang)
    sa = np.sin(ang)

    # 侧壁顶点（平滑径向法线）
    side_bot = np.column_stack([radius * ca, radius * sa, np.full(segments, -half_length)])
    side_top = np.column_stack([radius * ca, radius * sa, np.full(segments, half_length)])
    side_n = np.column_stack([ca, sa, np.zeros(segments)])

    # 上下端盖（独立顶点，避免法线越过 90° 棱边）
    top_center = np.array([[0.0, 0.0, half_length]], dtype=np.float64)
    bot_center = np.array([[0.0, 0.0, -half_length]], dtype=np.float64)
    top_n = np.tile(np.array([[0.0, 0.0, 1.0]], dtype=np.float64), (segments + 1, 1))
    bot_n = np.tile(np.array([[0.0, 0.0, -1.0]], dtype=np.float64), (segments + 1, 1))

    verts = np.vstack([side_bot, side_top, top_center, side_top, bot_center, side_bot])
    norms = np.vstack([side_n, side_n, top_n, bot_n])

    faces = []
    # 侧壁
    for i in range(segments):
        j = (i + 1) % segments
        faces.append((i, j, segments + j))
        faces.append((i, segments + j, segments + i))
    # 顶盖 (+Z)
    tc = 2 * segments
    tr = tc + 1
    for i in range(segments):
        j = (i + 1) % segments
        faces.append((tc, tr + i, tr + j))
    # 底盖 (-Z)
    bc = tr + segments
    br = bc + 1
    for i in range(segments):
        j = (i + 1) % segments
        faces.append((bc, br + j, br + i))

    verts_body = np.ascontiguousarray(verts @ R.T + gpos, dtype=np.float32)
    norms_body = np.ascontiguousarray(norms @ R.T, dtype=np.float32)
    faces_arr = np.asarray(faces, dtype=np.uint32)
    return verts_body, norms_body, faces_arr


def _style_material(
    rgba: tuple[float, float, float, float],
    bname: str,
    gname: str,
    matname: str = "",
) -> tuple[float, float, float, float, float, float]:
    """按灵巧手部件类别与官方材质名补全 PBR 配色与金属/粗糙度（Sharpa WaveSE 与 WujiHand 2.2）。"""
    r, g, b, a = [float(x) for x in rgba]
    low = f"{bname} {gname}".lower()
    mlow = matname.lower()
    if bname.startswith("sharpa_"):
        if "elastomer" in low or "pad" in low:
            # WaveSE 触觉硅胶指腹：哑光深炭灰弹性体硅胶（告别原 URDF 调试绿与青蓝偏色）
            return (0.16, 0.17, 0.19, 1.0, 0.02, 0.88)
        if "_vl" in low:
            # 22-DOF 关节铰链座：深钛灰阳极金属，与哑光黑外壳形成清晰机械层次
            return (0.18, 0.20, 0.23, 1.0, 0.85, 0.30)
        if "c_mc" in low or "_mc" in low:
            # WaveSE 掌心与掌骨主壳：曜石哑光黑（带柔和倒角微反光，暗背景仍清晰可读）
            return (0.055, 0.060, 0.068, 1.0, 0.18, 0.62)
        # WaveSE 指节外壳（PP / MP / DP）：哑光炭黑工程外壳
        return (0.072, 0.078, 0.088, 1.0, 0.22, 0.54)
    if bname.startswith("wuji_"):
        if "soft_rubber" in mlow or low.endswith("_cover") or "_cover " in low:
            # Wuji Hand 2.2 掌心/指腹软垫（线性 RGB）：哑光炭黑硅胶弹性体，贴合真实软垫质感且缝隙轮廓清晰
            return (0.024, 0.026, 0.030, 1.0, 0.0, 0.88)
        if "visual_black_shell" in mlow or "visual_cylinder" in low:
            # Wuji Hand 2.2 指节软垫黑色固定套环（线性 RGB）：哑光曜石黑包裹壳
            return (0.014, 0.016, 0.019, 1.0, 0.08, 0.68)
        if "sensor_pad" in mlow or "sensor_frame" in low:
            # Wuji Hand 2.2 指尖触觉传感垫（线性 RGB）：缎面黑硅胶触觉指尖
            return (0.020, 0.022, 0.026, 1.0, 0.04, 0.62)
        if "matte_black" in mlow or "wrist" in low or "mount" in low:
            # Wuji Hand 2.2 腕部法兰与掌体主壳（线性 RGB）：哑光黑阳极铝合金主壳
            return (0.016, 0.018, 0.022, 1.0, 0.25, 0.48)
        # Wuji Hand 2.2 金属指节（metal_silver）：拉丝银灰铝合金
        return (0.74, 0.77, 0.81, 1.0, 0.88, 0.26)
    return (r, g, b, a, 0.45, 0.40)


def _write_glb(
    out_path: Path,
    body_primitives: list[tuple[str, list[tuple[np.ndarray, np.ndarray, np.ndarray, tuple[float, float, float, float, float, float]]]]],
    *,
    child_primitives: dict[str, list[tuple[str, list[tuple[np.ndarray, np.ndarray, np.ndarray, tuple[float, float, float, float, float, float]]]]]] | None = None,
) -> None:
    """将按 body 分组的网格原语（含平滑法线、PBR 材质与可选子节点）写出为二进制 glTF 2.0 (.glb)。"""
    bin_chunks = bytearray()
    buffer_views = []
    accessors = []
    materials = []
    mat_index: dict[tuple, int] = {}
    meshes = []
    nodes = []
    root_nodes = []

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

    def build_primitives(prim_specs):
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
        return primitives

    for bname, prim_specs in body_primitives:
        primitives = build_primitives(prim_specs)
        if not primitives:
            continue
        mesh_idx = len(meshes)
        meshes.append({"name": bname, "primitives": primitives})
        parent_idx = len(nodes)
        parent_node: dict = {"name": f"body__{bname}", "mesh": mesh_idx}
        nodes.append(parent_node)
        root_nodes.append(parent_idx)

        child_ids = []
        for cname, cprims in (child_primitives or {}).get(bname, ()):
            c_primitives = build_primitives(cprims)
            if not c_primitives:
                continue
            cmesh_idx = len(meshes)
            meshes.append({"name": cname, "primitives": c_primitives})
            cnode_idx = len(nodes)
            nodes.append({"name": cname, "mesh": cmesh_idx})
            child_ids.append(cnode_idx)
        if child_ids:
            parent_node["children"] = child_ids

    while len(bin_chunks) % 4:
        bin_chunks.append(0)

    gltf = {
        "asset": {"version": "2.0", "generator": "superdex-sharpa-fk-worker"},
        "scene": 0,
        "scenes": [{"nodes": root_nodes}],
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
) -> tuple[list[int], list[tuple[str, list]], dict[str, list[tuple[str, list]]]]:
    body_geoms: dict[int, list[int]] = {}
    for g in range(model.ngeom):
        gtype = int(model.geom_type[g])
        if gtype not in (int(mujoco.mjtGeom.mjGEOM_MESH), int(mujoco.mjtGeom.mjGEOM_CYLINDER)):
            continue
        if model.geom_group[g] == 3:
            continue
        if model.geom_rgba[g][3] <= 0.01:
            continue
        bid = int(model.geom_bodyid[g])
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or f"body_{bid}"
        if gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER) and not bname.startswith("wuji_"):
            continue
        if bname.startswith("wuji_") and model.geom_group[g] == 2:
            # WujiHand2 MJCF 的 group=2 为紫色半透明碰撞凸包，3D 可视化只导出 group=1 精细外观网格
            continue
        body_geoms.setdefault(bid, []).append(g)

    body_ids = sorted(body_geoms.keys())
    out = []
    child_prims: dict[str, list[tuple[str, list]]] = {}
    for bid in body_ids:
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or f"body_{bid}"
        prims = []
        softpad_prims = []

        for g in body_geoms[bid]:
            gtype = int(model.geom_type[g])
            gpos = np.asarray(model.geom_pos[g], dtype=np.float64)
            gquat = np.asarray(model.geom_quat[g], dtype=np.float64)
            rmat = np.empty(9, dtype=np.float64)
            mujoco.mju_quat2Mat(rmat, gquat)
            R = rmat.reshape(3, 3)

            gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            matid = int(model.geom_matid[g])
            matname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MATERIAL, matid) or "" if matid >= 0 else ""
            rgba = tuple(float(x) for x in model.geom_rgba[g])

            if gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
                radius = float(model.geom_size[g][0])
                half_length = float(model.geom_size[g][1])
                if radius <= 0.0 or half_length <= 0.0:
                    continue
                verts_body, norms_body, faces = _cylinder_mesh(radius, half_length, gpos, R)
                mat_spec = _style_material(rgba, bname, gname, matname)
                if bname.startswith("wuji_") and "visual_cylinder" in gname.lower():
                    softpad_prims.append((verts_body, norms_body, faces, mat_spec))
                else:
                    prims.append((verts_body, norms_body, faces, mat_spec))
                continue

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
            verts_body = (verts @ R.T + gpos).astype(np.float32)
            verts_body, norms_body, faces = _compute_crease_normals(verts_body, faces, 50.0)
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
                mat_spec = _style_material(rgba, bname, gname, matname)
            prims.append((verts_body, norms_body, faces, mat_spec))
        if prims:
            out.append((bname, prims))
            if softpad_prims:
                child_prims[bname] = [(f"softpad__{bname}", softpad_prims)]
    return body_ids, out, child_prims


def _load_dexterous_hand_spec(robot: str, hand: str):
    """按灵巧手类型加载 MuJoCo MjSpec，并将其统一旋转平移到与 MotorHand 并排对齐的竖直坐标系。"""
    if robot == "wuji":
        cover_xml = SHARPA_ROOT / "assets/wuji-hand2/body/mjcf" / f"{hand}_with_cover.xml"
        xml_path = cover_xml if cover_xml.is_file() else (SHARPA_ROOT / "assets/wuji-hand2/body/mjcf" / f"{hand}.xml")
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

    if robot != "sharpa":
        raise ValueError(f"不支持的灵巧手型号: {robot}")
    xml_path = SHARPA_ROOT / "assets/sharpa-hand" / f"{hand}.xml"
    prefix = "sharpa_"
    hand_spec = mujoco.MjSpec.from_file(str(xml_path))
    orig = hand_spec.compile()
    orig_data = mujoco.MjData(orig)
    mujoco.mj_forward(orig, orig_data)
    palm_id = orig.body(f"{hand}_hand_C_MC").id
    hand_pos = np.array([0.0, 0.15, 0.12], dtype=float) - orig_data.xpos[palm_id]
    hand_quat = [1.0, 0.0, 0.0, 0.0]
    # 仿真球挂在手掌下，先从掌系变换到模型世界，再加视窗的整体平移。
    object_pos = (hand_pos + orig_data.xpos[palm_id] +
                  orig_data.xmat[palm_id].reshape(3, 3) @ np.array([0.065, 0.0, 0.14])).tolist()
    object_radius = 0.035
    return hand_spec, orig, prefix, hand_pos, hand_quat, object_pos, object_radius


def _index_dexterous_joints(model, orig, prefix: str) -> tuple[dict[str, int], np.ndarray]:
    """建立灵巧手关节名与 qpos 数组索引映射，供 12-DOF/16-DOF 场景共用。"""
    by_name: dict[str, int] = {}
    qpos_idx = np.empty(orig.nq, dtype=int)
    for j in range(orig.njnt):
        jname = orig.joint(j).name
        addr = int(model.joint(prefix + jname).qposadr[0])
        by_name[jname] = addr
        qpos_idx[orig.jnt_qposadr[j]] = addr
    return by_name, qpos_idx


def _apply_dexterous_qpos(data, req: dict, qpos_idx: np.ndarray, by_name: dict[str, int]) -> None:
    """将遥测帧中的灵巧手关节角写入 MuJoCo qpos。"""
    qpos = req.get("qpos")
    if req.get("simulated") and isinstance(qpos, list) and len(qpos) == len(qpos_idx):
        data.qpos[qpos_idx] = qpos
        return
    names = req.get("joint_names")
    pos = req.get("position_rad")
    if isinstance(names, list) and isinstance(pos, list) and len(names) == len(pos):
        for n, v in zip(names, pos):
            addr = by_name.get(n)
            if addr is not None:
                data.qpos[addr] = v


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
    """12-DOF MotorHand (VE40/VE33 MuJoCo 闭链) + WujiHand2 并排场景。"""

    def __init__(self, hand: str, glb_out: Path, robot: str = "wuji"):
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
        self.sharpa_by_name, self.sharpa_idx = _index_dexterous_joints(self.model, orig, prefix)

        _, glove_cad_by_stem, glove_has_explicit = load_cad_components(glove_dir)
        self.object_pos = object_pos
        self.object_radius = object_radius
        self.body_ids, body_prims, child_prims = _extract_mujoco_body_primitives(
            self.model,
            hand=hand,
            glove_cad_by_stem=glove_cad_by_stem,
            glove_has_explicit=glove_has_explicit,
        )
        _write_glb(glb_out, body_prims, child_primitives=child_prims)

    def bodies(self) -> dict[str, list[float]]:
        return _mujoco_body_poses(self.model, self.data, self.body_ids)

    def step(self, req: dict) -> dict[str, list[float]]:
        tree = req.get("glove_tree_rad")
        if isinstance(tree, list) and len(tree) == len(self.glove_idx):
            self.data.qpos[self.glove_idx] = tree
        _apply_dexterous_qpos(self.data, req, self.sharpa_idx, self.sharpa_by_name)
        mujoco.mj_forward(self.model, self.data)
        return self.bodies()


class CombinedScene16:
    """16-DOF MotorHand (Pinocchio 80-树关节 + STL) + WujiHand2 并排场景。"""

    def __init__(self, hand: str, glb_out: Path, robot: str = "wuji"):
        import pinocchio as pin
        self._pin = pin

        side = "L" if hand == "left" else "R"
        shell_dir = ROOT / f"assets/hand_motor_16dof_shell_{side}"
        glove_dir = shell_dir if shell_dir.is_dir() else ROOT / f"assets/hand_motor_16dof_{side}"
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
                comp = glove_cad_by_mesh.get(mesh_file.name)
                logo_mask = shell_logo_face_mask(verts, faces, comp)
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
                mat_spec = motorhand_material_spec(
                    comp,
                    link_name=lname,
                    has_explicit_motor_parts=glove_has_explicit,
                )
                if logo_mask is not None and not logo_mask.all():
                    b_v, b_n, b_f = _compute_crease_normals(verts, faces[~logo_mask], 50.0)
                    l_v, l_n, l_f = _compute_crease_normals(verts, faces[logo_mask], 50.0)
                    prims.append((b_v, b_n, b_f, mat_spec))
                    prims.append((l_v, l_n, l_f, LOGO_WHITE))
                else:
                    v_out, n_out, f_out = _compute_crease_normals(verts, faces, 50.0)
                    prims.append((v_out, n_out, f_out, mat_spec))
            if prims:
                bname = f"glove_{lname}"
                glove_prims.append((bname, prims))
                self.glove_frames.append((bname, int(self.pin_model.getFrameId(lname))))

        # WujiHand2 (MuJoCo)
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
        self.sharpa_by_name, self.sharpa_idx = _index_dexterous_joints(self.sharpa_model, orig, prefix)

        self.object_pos = object_pos
        self.object_radius = object_radius
        self.sharpa_body_ids, sharpa_prims, sharpa_children = _extract_mujoco_body_primitives(self.sharpa_model, hand=hand)
        _write_glb(glb_out, glove_prims + sharpa_prims, child_primitives=sharpa_children)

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
        _apply_dexterous_qpos(self.sharpa_data, req, self.sharpa_idx, self.sharpa_by_name)
        mujoco.mj_forward(self.sharpa_model, self.sharpa_data)
        return self.bodies()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", choices=("sharpa", "wuji"), default="wuji")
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
