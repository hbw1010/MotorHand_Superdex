"""生成 6 孔圆角木质「形状配对板（shape_board）」物理 SDF (.mochi.h5)、渲染模型 (.glb) 与 prefab。

规格：
- 方形木板：276 × 276 × 34 mm，四角 18 mm 倒圆角 + 顶部四边 4 mm 圆弧倒角，复刻 pegboard 天然胶合木板贴图，
  6 个凹槽内壁与槽底加深木色，形成清晰立体对比；
- 6 种互不重复配色的木质积木（高 46 mm，插到底后露出顶面 24 mm 便于拔出）：
    1. triangle（三角形 · 朱红）
    2. square（正方形 · 翠绿）
    3. cylinder（圆柱 · 钴蓝，直径 44 mm × 高 46 mm）
    4. diamond（菱形 · 明黄）
    5. cross（梅花十字 · 紫罗兰）
    6. star（五角星 · 活力橙）
- 宽容插孔：凹槽直壁单边间隙 4.5 mm（双边 +9 mm）+ 顶部 3 mm × 45° 导向倒角（槽口双边 +15 mm）。
"""

from __future__ import annotations

import io
import json
from pathlib import Path
import struct

import h5py
import numpy as np
from PIL import Image
from skimage.measure import find_contours
import trimesh
from trimesh.visual.material import PBRMaterial
import vtk

ROOT = Path(__file__).resolve().parents[1]
SHAPE_BOX_DIR = ROOT / "assets/prefabs/shape_box"
PEGBOARD_GLB = ROOT / "assets/prefabs/functional_dexterity_test/render/pegboard.glb"
OUT_DIR = ROOT / "assets/prefabs/shape_board"

BOARD_SIZE_M = 0.276       # 方形板边长 276 mm
BOARD_HEIGHT_M = 0.034     # 板厚 34 mm
CORNER_RADIUS_M = 0.018    # 四角 18 mm 倒圆角
TOP_EDGE_FILLET_M = 0.004  # 顶部四边 4 mm 倒圆角
BOT_EDGE_BEVEL_M = 0.0015  # 底部 1.5 mm 微倒角
SOCKET_DEPTH_M = 0.022     # 凹槽深 22 mm（底板实心厚 12 mm）
FLOOR_Z_M = BOARD_HEIGHT_M - SOCKET_DEPTH_M
CHAMFER_M = 0.003          # 凹槽顶部 3 mm × 45° 导向倒角
CLEARANCE_M = 0.0045       # 凹槽直壁单边间隙 4.5 mm（双边 +9.0 mm；倒角口部双边 +15.0 mm）
BLOCK_SCALE = 1.15         # 5 种官方积木放大倍率（高 40*1.15 = 46 mm）
CYLINDER_RADIUS_M = 0.022  # 圆柱半径 22 mm（直径 44 mm）
CYLINDER_HEIGHT_M = 0.046  # 圆柱高 46 mm（与其余 5 块等高）
CYLINDER_BEVEL_M = 0.0015  # 圆柱上下端面 1.5 mm 倒角
SDF_VOXEL_M = 0.0020       # 板体 2.0 mm 体素分辨率
SDF_PAD_M = 0.005          # 5 mm 外包围盒裕度

# 6 个凹槽布局（前排 x = -58 mm 靠近用户，后排 x = +58 mm；左/中/右 y = +82 / 0 / -82 mm）
SOCKETS: tuple[tuple[str, float, float], ...] = (
    ("triangle", -0.058, +0.082),
    ("square",   -0.058,  0.000),
    ("cylinder", -0.058, -0.082),
    ("diamond",  +0.058, +0.082),
    ("cross",    +0.058,  0.000),
    ("star",     +0.058, -0.082),
)

# 6 个物块互不相同的漆木配色（红、绿、蓝、黄、紫、橙）
BLOCK_COLORS_RGB: dict[str, tuple[int, int, int]] = {
    "triangle": (216, 66, 58),    # 朱红
    "square":   (48, 170, 88),    # 翠绿
    "cylinder": (44, 128, 226),   # 钴蓝
    "diamond":  (236, 192, 42),   # 明黄
    "cross":    (146, 82, 214),   # 紫罗兰
    "star":     (238, 124, 38),   # 活力橙
}

# Rx(+90°)：将 shape_box 积木原始挤出轴 (+Y) 竖直朝上 (+Z)
UPRIGHT_QUAT_XYZW = [0.7071067811865476, 0.0, 0.0, 0.7071067811865476]


def _rounded_square_loop(half_size: float, radius: float, segs_per_corner: int = 12) -> np.ndarray:
    """生成带四角倒圆角的方形逆时针 (CCW) 闭合 2D 轮廓。"""
    r = max(1e-5, min(radius, half_size - 1e-4))
    inner = half_size - r
    corners = [
        (+inner, -inner, -0.5 * np.pi, 0.0),
        (+inner, +inner, 0.0, +0.5 * np.pi),
        (-inner, +inner, +0.5 * np.pi, np.pi),
        (-inner, -inner, np.pi, 1.5 * np.pi),
    ]
    pts = []
    for cx, cy, a0, a1 in corners:
        ang = np.linspace(a0, a1, segs_per_corner, endpoint=False)
        pts.append(np.column_stack([cx + r * np.cos(ang), cy + r * np.sin(ang)]))
    return np.vstack(pts)


def _circle_loop(radius: float, n_samples: int = 96) -> np.ndarray:
    ang = np.linspace(0.0, 2.0 * np.pi, n_samples, endpoint=False)
    return np.column_stack([radius * np.cos(ang), radius * np.sin(ang)])


def _extract_block_polygon_2d(name: str, scale: float) -> tuple[np.ndarray, np.ndarray]:
    """提取积木竖直放置后的精确 2D 闭合外轮廓与原始 XY 中心。"""
    if name == "cylinder":
        return _circle_loop(CYLINDER_RADIUS_M, n_samples=96), np.zeros(2, dtype=np.float64)
    h5_path = SHAPE_BOX_DIR / "collision" / f"{name}.mochi.h5"
    with h5py.File(h5_path, "r") as f:
        verts = f["mesh/coordinates"][:].astype(np.float64)
        faces = f["mesh/connectivity"][:]
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    sec = mesh.section(plane_origin=[0.0, 0.020, 0.0], plane_normal=[0.0, 1.0, 0.0])
    loop = sec.discrete[0]
    pts = np.column_stack([loop[:, 0], -loop[:, 2]]) * float(scale)
    if np.linalg.norm(pts[0] - pts[-1]) < 1e-9:
        pts = pts[:-1]
    ctr = 0.5 * (pts.min(axis=0) + pts.max(axis=0))
    pts = pts - ctr
    area2 = np.sum(pts[:, 0] * np.roll(pts[:, 1], -1) - np.roll(pts[:, 0], -1) * pts[:, 1])
    if area2 < 0:
        pts = pts[::-1].copy()
    return pts, ctr


def _signed_distance_2d(poly: np.ndarray, grid_x: np.ndarray, grid_y: np.ndarray) -> np.ndarray:
    """向量化计算点集到 2D 闭合多边形的有符号距离（内部 < 0，外部 > 0）。"""
    px = grid_x.ravel()
    py = grid_y.ravel()
    n = len(poly)
    ax = poly[:, 0]
    ay = poly[:, 1]
    bx = np.roll(ax, -1)
    by = np.roll(ay, -1)
    abx = bx - ax
    aby = by - ay
    ab2 = np.maximum(abx * abx + aby * aby, 1e-18)

    min_d2 = np.full(px.shape, np.inf, dtype=np.float64)
    inside = np.zeros(px.shape, dtype=bool)
    for i in range(n):
        apx = px - ax[i]
        apy = py - ay[i]
        t = np.clip((apx * abx[i] + apy * aby[i]) / ab2[i], 0.0, 1.0)
        dx = apx - t * abx[i]
        dy = apy - t * aby[i]
        d2 = dx * dx + dy * dy
        min_d2 = np.minimum(min_d2, d2)
        cond = (ay[i] > py) != (by[i] > py)
        if np.any(cond):
            x_int = ax[i] + (py[cond] - ay[i]) * (bx[i] - ax[i]) / (by[i] - ay[i])
            inside[cond] ^= px[cond] < x_int

    dist = np.sqrt(min_d2)
    dist[inside] = -dist[inside]
    return dist.reshape(grid_x.shape)


def _extract_offset_contour(name: str, poly: np.ndarray, offset_m: float, n_samples: int = 96) -> np.ndarray:
    """提取无自交的等距外扩轮廓（圆柱解析圆，其余用 0.25 mm 精确 2D SDF 等值线）。"""
    if name == "cylinder":
        return _circle_loop(CYLINDER_RADIUS_M + offset_m, n_samples=n_samples)
    pad = offset_m + 0.008
    lo = poly.min(axis=0) - pad
    hi = poly.max(axis=0) + pad
    step = 0.00025
    xs = np.arange(lo[0], hi[0] + step, step)
    ys = np.arange(lo[1], hi[1] + step, step)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    d2 = _signed_distance_2d(poly, gx, gy)
    contours = find_contours(d2, level=offset_m)
    if not contours:
        raise RuntimeError(f"无法提取 {name} 外扩轮廓")
    raw = max(contours, key=len)
    pts = np.column_stack([lo[0] + raw[:, 0] * step, lo[1] + raw[:, 1] * step])
    if np.linalg.norm(pts[0] - pts[-1]) < 1e-9:
        pts = pts[:-1]
    area2 = np.sum(pts[:, 0] * np.roll(pts[:, 1], -1) - np.roll(pts[:, 0], -1) * pts[:, 1])
    if area2 < 0:
        pts = pts[::-1].copy()
    closed = np.vstack([pts, pts[0]])
    seg_len = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    targets = np.linspace(0.0, cum[-1], n_samples, endpoint=False)
    resampled = np.column_stack([
        np.interp(targets, cum, closed[:, 0]),
        np.interp(targets, cum, closed[:, 1]),
    ])
    start = int(np.argmin(np.abs(np.arctan2(resampled[:, 1], resampled[:, 0]))))
    return np.roll(resampled, -start, axis=0)


def _vtk_triangulate_2d(outer_ccw: np.ndarray, holes_cw: list[np.ndarray], z_val: float,
                        flip_normal: bool = False) -> tuple[np.ndarray, np.ndarray]:
    vtk_pts = vtk.vtkPoints()
    vtk_pts.SetDataTypeToDouble()
    vtk_lines = vtk.vtkCellArray()
    pt_idx = 0
    for loop in [outer_ccw] + holes_cw:
        start = pt_idx
        n = len(loop)
        for p in loop:
            vtk_pts.InsertNextPoint(float(p[0]), float(p[1]), float(z_val))
            pt_idx += 1
        for i in range(n):
            line = vtk.vtkLine()
            line.GetPointIds().SetId(0, start + i)
            line.GetPointIds().SetId(1, start + (i + 1) % n)
            vtk_lines.InsertNextCell(line)

    polydata = vtk.vtkPolyData()
    polydata.SetPoints(vtk_pts)
    polydata.SetLines(vtk_lines)

    tri_filter = vtk.vtkContourTriangulator()
    tri_filter.SetInputData(polydata)
    tri_filter.Update()
    out = tri_filter.GetOutput()

    n_pts = out.GetNumberOfPoints()
    verts = np.array([out.GetPoint(i) for i in range(n_pts)], dtype=np.float64)
    polys = out.GetPolys()
    polys.InitTraversal()
    id_list = vtk.vtkIdList()
    faces = []
    while polys.GetNextCell(id_list):
        if id_list.GetNumberOfIds() == 3:
            a, b, c = id_list.GetId(0), id_list.GetId(1), id_list.GetId(2)
            e1 = verts[b] - verts[a]
            e2 = verts[c] - verts[a]
            nz = e1[0] * e2[1] - e1[1] * e2[0]
            if (nz < 0) != flip_normal:
                b, c = c, b
            faces.append([a, b, c])
    if not faces:
        raise RuntimeError("vtkContourTriangulator 未生成三角形")
    return verts, np.array(faces, dtype=np.int32)


def _strip_between_loops(loop_a: np.ndarray, z_a: float, loop_b: np.ndarray, z_b: float,
                         inward: bool) -> tuple[np.ndarray, np.ndarray]:
    n = len(loop_a)
    assert len(loop_b) == n
    verts = np.vstack([
        np.column_stack([loop_a, np.full(n, z_a)]),
        np.column_stack([loop_b, np.full(n, z_b)]),
    ])
    faces = []
    for i in range(n):
        j = (i + 1) % n
        a0, a1, b0, b1 = i, j, n + i, n + j
        if inward:
            faces.append([a0, b0, b1])
            faces.append([a0, b1, a1])
        else:
            faces.append([a0, b1, b0])
            faces.append([a0, a1, b1])
    return verts, np.array(faces, dtype=np.int32)


def _extract_glb_basecolor_texture(glb_path: Path, size: int = 512) -> Image.Image:
    """按 glTF 材质的 pbrMetallicRoughness.baseColorTexture 索引准确提取底色贴图（避免误取法线贴图）。"""
    raw = glb_path.read_bytes()
    jlen = struct.unpack_from("<I", raw, 12)[0]
    gltf = json.loads(raw[20:20 + jlen].decode("utf-8"))
    bin_off = 20 + jlen + 8
    img_idx = 0
    mats = gltf.get("materials", [])
    if mats:
        tex_ref = mats[0].get("pbrMetallicRoughness", {}).get("baseColorTexture")
        if tex_ref is not None:
            tex_idx = tex_ref.get("index", 0)
            textures = gltf.get("textures", [])
            if tex_idx < len(textures):
                img_idx = textures[tex_idx].get("source", 0)
    images = gltf.get("images", [])
    if img_idx < len(images):
        bv = gltf["bufferViews"][images[img_idx]["bufferView"]]
        start = bin_off + bv.get("byteOffset", 0)
        end = start + bv["byteLength"]
        return Image.open(io.BytesIO(raw[start:end])).convert("RGB").resize((size, size), Image.Resampling.LANCZOS)
    return Image.new("RGB", (size, size), (196, 158, 118))


def _make_painted_wood_texture(base_wood: Image.Image, rgb: tuple[int, int, int]) -> Image.Image:
    """保留天然木纹明暗细节，柔和叠加上漆颜色，呈现真实蒙特梭利木质彩色积木质感。"""
    gray = np.asarray(base_wood.convert("L"), dtype=np.float32) / 255.0
    # 将木纹灰度映射到 [0.82, 1.12] 柔和明暗变化，使木纹可见但色彩明亮饱满
    mean_g = float(np.mean(gray)) or 0.5
    grain = np.clip(1.0 + (gray - mean_g) * 0.85, 0.80, 1.14)
    col = np.array(rgb, dtype=np.float32)[None, None, :] * grain[:, :, None]
    return Image.fromarray(np.clip(col, 0, 255).astype(np.uint8), mode="RGB")


def _to_gltf_yup(v: np.ndarray) -> np.ndarray:
    """Mochi Z-up (x, y, z) -> glTF Y-up (x, +z, -y)，与 TabletopSceneView Rx(+90°) 互逆。"""
    return np.column_stack([v[:, 0], v[:, 2], -v[:, 1]])


def _make_uv_mesh(verts: np.ndarray, faces: np.ndarray, uv_scale: float, material: PBRMaterial) -> trimesh.Trimesh:
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    fn = mesh.face_normals
    v_exp = verts[faces.ravel()]
    f_exp = np.arange(len(v_exp), dtype=np.int32).reshape(-1, 3)
    uv = np.zeros((len(v_exp), 2), dtype=np.float32)
    for fi in range(len(faces)):
        n = np.abs(fn[fi])
        pts = verts[faces[fi]]
        if n[1] >= n[0] and n[1] >= n[2]:
            # glTF Y-up 顶/底面使用 (x, z)
            uv_tri = pts[:, [0, 2]]
        elif n[0] >= n[2]:
            uv_tri = pts[:, [2, 1]]
        else:
            uv_tri = pts[:, [0, 1]]
        uv[3 * fi:3 * fi + 3] = (uv_tri / uv_scale).astype(np.float32)
    return trimesh.Trimesh(
        vertices=v_exp,
        faces=f_exp,
        visual=trimesh.visual.TextureVisuals(uv=uv, material=material),
        process=False,
    )


def _merge_parts(parts: list[tuple[np.ndarray, np.ndarray]]) -> tuple[np.ndarray, np.ndarray]:
    vs, fs = [], []
    off = 0
    for v, f in parts:
        vs.append(v)
        fs.append(f + off)
        off += len(v)
    return np.vstack(vs), np.vstack(fs)


def _build_cylinder_block(wood_tex: Image.Image, rgb: tuple[int, int, int]) -> None:
    """生成带上下 1.5 mm 倒角的实心圆柱积木（collision/cylinder.mochi.h5 + render/cylinder.glb）。"""
    r = CYLINDER_RADIUS_M
    h = CYLINDER_HEIGHT_M
    b = CYLINDER_BEVEL_M
    n = 64
    loop_full = _circle_loop(r, n_samples=n)
    loop_bevel = _circle_loop(r - b, n_samples=n)

    parts = [
        _vtk_triangulate_2d(loop_bevel, [], 0.0, flip_normal=True),
        _strip_between_loops(loop_bevel, 0.0, loop_full, b, inward=False),
        _strip_between_loops(loop_full, b, loop_full, h - b, inward=False),
        _strip_between_loops(loop_full, h - b, loop_bevel, h, inward=False),
        _vtk_triangulate_2d(loop_bevel, [], h, flip_normal=False),
    ]
    all_v, all_f = _merge_parts(parts)
    col_mesh = trimesh.Trimesh(vertices=all_v, faces=all_f, process=True)
    col_mesh.fix_normals()
    if col_mesh.volume < 0:
        col_mesh.invert()
    assert col_mesh.is_watertight, "圆柱积木网格不是水密流形！"

    # 精确解析圆柱 SDF（含上下端面微倒角），体素 1.5 mm
    pad = 0.004
    voxel = 0.0015
    cmin = np.array([-r, -r, 0.0], dtype=np.float32)
    cmax = np.array([+r, +r, h], dtype=np.float32)
    gmin = (cmin - pad).astype(np.float32)
    gmax = (cmax + pad).astype(np.float32)
    xs = np.linspace(gmin[0], gmax[0], int(round((gmax[0] - gmin[0]) / voxel)) + 1)
    ys = np.linspace(gmin[1], gmax[1], int(round((gmax[1] - gmin[1]) / voxel)) + 1)
    zs = np.linspace(gmin[2], gmax[2], int(round((gmax[2] - gmin[2]) / voxel)) + 1)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    dr = np.sqrt(gx * gx + gy * gy) - r
    dz = np.abs(zs - 0.5 * h) - 0.5 * h
    d_out = np.sqrt(np.maximum(dr[:, :, None], 0.0) ** 2 + np.maximum(dz[None, None, :], 0.0) ** 2)
    d_in = np.minimum(np.maximum(dr[:, :, None], dz[None, None, :]), 0.0)
    sdf = (d_out + d_in).astype(np.float32)

    h5_out = OUT_DIR / "collision/cylinder.mochi.h5"
    with h5py.File(h5_out, "w") as f:
        gm = f.create_group("mesh")
        gm.create_dataset("coordinates", data=col_mesh.vertices.astype(np.float32))
        gm.create_dataset("connectivity", data=col_mesh.faces.astype(np.int32))
        gs = f.create_group("sdf")
        ds = gs.create_dataset("grid", data=sdf)
        ds.attrs["collider_min"] = cmin
        ds.attrs["collider_max"] = cmax
        ds.attrs["grid_min"] = gmin
        ds.attrs["grid_max"] = gmax

    painted = _make_painted_wood_texture(wood_tex, rgb)
    mat = PBRMaterial(
        name="ShapeWoodCylinder",
        baseColorTexture=painted,
        metallicFactor=0.0,
        roughnessFactor=0.55,
    )
    vis_mesh = _make_uv_mesh(_to_gltf_yup(all_v), all_f, uv_scale=0.12, material=mat)
    glb_out = OUT_DIR / "render/cylinder.glb"
    glb_out.write_bytes(trimesh.Scene([vis_mesh]).export(file_type="glb"))
    print(f"Built cylinder block: verts={len(col_mesh.vertices)}, watertight={col_mesh.is_watertight}, glb={glb_out.stat().st_size/1024:.1f} KB")


def _export_recolored_block_glb(name: str, wood_tex: Image.Image, rgb: tuple[int, int, int]) -> None:
    """保留官方积木网格与 UV，重新赋予互不相同的漆木纹理，输出到 shape_board/render/<name>.glb。"""
    src_glb = SHAPE_BOX_DIR / "render" / f"{name}.glb"
    loaded = trimesh.load(src_glb)
    painted = _make_painted_wood_texture(wood_tex, rgb)
    mat = PBRMaterial(
        name=f"ShapeWood_{name}",
        baseColorTexture=painted,
        metallicFactor=0.0,
        roughnessFactor=0.55,
    )
    if isinstance(loaded, trimesh.Scene):
        for geom in loaded.geometry.values():
            if hasattr(geom, "visual") and hasattr(geom.visual, "uv") and geom.visual.uv is not None:
                geom.visual = trimesh.visual.TextureVisuals(uv=geom.visual.uv, material=mat)
            else:
                geom.visual = trimesh.visual.TextureVisuals(material=mat)
        scene = loaded
    else:
        if hasattr(loaded.visual, "uv") and loaded.visual.uv is not None:
            loaded.visual = trimesh.visual.TextureVisuals(uv=loaded.visual.uv, material=mat)
        scene = trimesh.Scene([loaded])
    out_glb = OUT_DIR / "render" / f"{name}.glb"
    out_glb.write_bytes(scene.export(file_type="glb"))


def build_shape_board() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    (OUT_DIR / "collision").mkdir(exist_ok=True)
    (OUT_DIR / "render").mkdir(exist_ok=True)

    # 1. 提取 pegboard 官方真实木纹贴图（baseColorTexture，绝不误取法线图）
    wood_raw = _extract_glb_basecolor_texture(PEGBOARD_GLB, size=512)
    wood_board = Image.fromarray(
        np.clip(np.asarray(wood_raw, dtype=np.float32) * np.array([1.14, 1.10, 1.04]), 0, 255).astype(np.uint8),
        mode="RGB",
    )
    wood_pocket = Image.fromarray(
        np.clip(np.asarray(wood_raw, dtype=np.float32) * np.array([0.66, 0.60, 0.53]), 0, 255).astype(np.uint8),
        mode="RGB",
    )
    # 用于给 6 个彩色漆木积木叠底纹的细木纹
    block_wood_grain = _extract_glb_basecolor_texture(SHAPE_BOX_DIR / "render/shape_box_body.glb", size=256)

    # 2. 构建 6 个独立配色积木 GLB（其中 cylinder 同步构建独立碰撞 SDF）
    _build_cylinder_block(block_wood_grain, BLOCK_COLORS_RGB["cylinder"])
    for name, _, _ in SOCKETS:
        if name != "cylinder":
            _export_recolored_block_glb(name, block_wood_grain, BLOCK_COLORS_RGB[name])

    # 3. 提取 6 个凹槽轮廓
    half = 0.5 * BOARD_SIZE_M
    socket_infos = []
    for name, sx, sy in SOCKETS:
        poly_block, block_ctr = _extract_block_polygon_2d(name, BLOCK_SCALE)
        inner_loop = _extract_offset_contour(name, poly_block, CLEARANCE_M, n_samples=96)
        chamfer_loop = _extract_offset_contour(name, poly_block, CLEARANCE_M + CHAMFER_M, n_samples=96)
        socket_infos.append({
            "name": name,
            "cx": sx,
            "cy": sy,
            "block_poly": poly_block,
            "block_ctr": block_ctr,
            "inner_world": inner_loop + np.array([sx, sy]),
            "chamfer_world": chamfer_loop + np.array([sx, sy]),
        })

    # 4. 构建四角 18 mm 倒圆角 + 顶部四边 4 mm 圆弧倒角的水密木板网格
    r_c = CORNER_RADIUS_M
    r_top = TOP_EDGE_FILLET_M
    r_bot = BOT_EDGE_BEVEL_M
    # 沿 Z 方向的外围截面环（所有环点数一致，无缝拼接为光滑圆角四壁 + 圆弧顶边 + 底部微倒角）
    # 底部微倒角 -> 竖直圆角四壁 -> 顶部 4 段四分之一圆弧倒圆角
    top_angles = np.linspace(0.0, 0.5 * np.pi, 5)  # 0°, 22.5°, 45°, 67.5°, 90°
    profile_rings: list[tuple[float, float]] = [
        (r_bot, 0.0),
        (0.0, r_bot),
    ]
    for a in top_angles:
        inset = r_top * (1.0 - np.cos(a))
        z_ring = (BOARD_HEIGHT_M - r_top) + r_top * np.sin(a)
        profile_rings.append((float(inset), float(z_ring)))

    ring_loops = [
        _rounded_square_loop(half - inset, max(0.002, r_c - inset), segs_per_corner=12)
        for inset, _ in profile_rings
    ]

    body_parts: list[tuple[np.ndarray, np.ndarray]] = []
    pocket_parts: list[tuple[np.ndarray, np.ndarray]] = []

    # 顶面（最内侧圆角顶环，带 6 个顺时针倒角凹槽孔）
    top_holes_cw = [info["chamfer_world"][::-1] for info in socket_infos]
    body_parts.append(_vtk_triangulate_2d(ring_loops[-1], top_holes_cw, BOARD_HEIGHT_M, flip_normal=False))
    # 底面（最底微倒角环，法向朝 -Z）
    body_parts.append(_vtk_triangulate_2d(ring_loops[0], [], 0.0, flip_normal=True))
    # 四边倒圆角外立面与顶部圆弧倒角带
    for k in range(len(profile_rings) - 1):
        body_parts.append(_strip_between_loops(
            ring_loops[k], profile_rings[k][1],
            ring_loops[k + 1], profile_rings[k + 1][1],
            inward=False,
        ))

    # 6 个凹槽：底面 + 直壁 + 顶部 3 mm × 45° 导向倒角
    chamfer_z0 = BOARD_HEIGHT_M - CHAMFER_M
    for info in socket_infos:
        iw = info["inner_world"]
        cw = info["chamfer_world"]
        pocket_parts.append(_vtk_triangulate_2d(iw, [], FLOOR_Z_M, flip_normal=False))
        pocket_parts.append(_strip_between_loops(iw, FLOOR_Z_M, iw, chamfer_z0, inward=True))
        pocket_parts.append(_strip_between_loops(iw, chamfer_z0, cw, BOARD_HEIGHT_M, inward=True))

    all_v, all_f = _merge_parts(body_parts + pocket_parts)
    col_mesh = trimesh.Trimesh(vertices=all_v, faces=all_f, process=True)
    col_mesh.fix_normals()
    if col_mesh.volume < 0:
        col_mesh.invert()
    print(f"Rounded wood board mesh: verts={len(col_mesh.vertices)}, faces={len(col_mesh.faces)}, "
          f"watertight={col_mesh.is_watertight}, volume={col_mesh.volume*1e6:.1f} cm^3")
    assert col_mesh.is_watertight, "生成的圆角木板网格不是水密流形！"

    # 5. 精确解析 3D CSG SDF（四角 18 mm 圆角 + 顶部 4 mm 圆弧边 + 6 个带倒角凹槽）
    cmin = np.array([-half, -half, 0.0], dtype=np.float32)
    cmax = np.array([+half, +half, BOARD_HEIGHT_M], dtype=np.float32)
    gmin = (cmin - SDF_PAD_M).astype(np.float32)
    gmax = (cmax + SDF_PAD_M).astype(np.float32)
    nx = int(round((gmax[0] - gmin[0]) / SDF_VOXEL_M)) + 1
    ny = int(round((gmax[1] - gmin[1]) / SDF_VOXEL_M)) + 1
    nz = int(round((gmax[2] - gmin[2]) / SDF_VOXEL_M)) + 1
    xs = np.linspace(gmin[0], gmax[0], nx, dtype=np.float64)
    ys = np.linspace(gmin[1], gmax[1], ny, dtype=np.float64)
    zs = np.linspace(gmin[2], gmax[2], nz, dtype=np.float64)
    gx2, gy2 = np.meshgrid(xs, ys, indexing="ij")

    # 2D 圆角方形精确 SDF
    inner_xy = half - r_c
    qx_r = np.abs(gx2) - inner_xy
    qy_r = np.abs(gy2) - inner_xy
    d_xy = (
        np.sqrt(np.maximum(qx_r, 0.0) ** 2 + np.maximum(qy_r, 0.0) ** 2)
        + np.minimum(np.maximum(qx_r, qy_r), 0.0)
        - r_c
    )
    # 沿 Z 叠加上下边界（顶边 4 mm 圆弧倒角）
    # 顶边圆弧：以 (d_xy + r_top, z - (H - r_top)) 做 2D 偏移 - r_top
    d_xy_in = d_xy[:, :, None] + r_top
    z_top_in = zs[None, None, :] - (BOARD_HEIGHT_M - r_top)
    d_top_rounded = (
        np.sqrt(np.maximum(d_xy_in, 0.0) ** 2 + np.maximum(z_top_in, 0.0) ** 2)
        + np.minimum(np.maximum(d_xy_in, z_top_in), 0.0)
        - r_top
    )
    # 下半区 z <= BOARD_HEIGHT_M - r_top 与底面 z >= 0 结合
    d_bottom = -zs[None, None, :]
    d_side_and_bot = (
        np.sqrt(np.maximum(d_xy[:, :, None], 0.0) ** 2 + np.maximum(d_bottom, 0.0) ** 2)
        + np.minimum(np.maximum(d_xy[:, :, None], d_bottom), 0.0)
    )
    sdf_grid = np.where(zs[None, None, :] >= (BOARD_HEIGHT_M - r_top), d_top_rounded, d_side_and_bot)

    # 6 个带倒角凹槽 CSG 差集
    chamfer_extra = np.maximum(0.0, zs - chamfer_z0)
    inv_sqrt2 = 1.0 / np.sqrt(2.0)
    for info in socket_infos:
        if info["name"] == "cylinder":
            d2 = np.sqrt((gx2 - info["cx"]) ** 2 + (gy2 - info["cy"]) ** 2) - CYLINDER_RADIUS_M
        else:
            d2 = _signed_distance_2d(info["block_poly"], gx2 - info["cx"], gy2 - info["cy"])
        d_wall_straight = d2[:, :, None] - CLEARANCE_M
        d_wall_chamfer = (d2[:, :, None] - CLEARANCE_M - chamfer_extra[None, None, :]) * inv_sqrt2
        d_side = np.where(
            zs[None, None, :] <= chamfer_z0,
            d_wall_straight,
            np.minimum(d_wall_straight, d_wall_chamfer),
        )
        d_floor = (FLOOR_Z_M - zs)[None, None, :]
        d_pocket = (
            np.sqrt(np.maximum(d_side, 0.0) ** 2 + np.maximum(d_floor, 0.0) ** 2)
            + np.minimum(np.maximum(d_side, d_floor), 0.0)
        )
        sdf_grid = np.maximum(sdf_grid, -d_pocket)

    sdf_f32 = sdf_grid.astype(np.float32)
    h5_out = OUT_DIR / "collision/shape_board.mochi.h5"
    with h5py.File(h5_out, "w") as f:
        gm = f.create_group("mesh")
        gm.create_dataset("coordinates", data=col_mesh.vertices.astype(np.float32))
        gm.create_dataset("connectivity", data=col_mesh.faces.astype(np.int32))
        gs = f.create_group("sdf")
        ds = gs.create_dataset("grid", data=sdf_f32)
        ds.attrs["collider_min"] = cmin
        ds.attrs["collider_max"] = cmax
        ds.attrs["grid_min"] = gmin
        ds.attrs["grid_max"] = gmax
    print(f"Wrote SDF H5: {h5_out}  grid={sdf_f32.shape}  range=[{sdf_f32.min():.4f}, {sdf_f32.max():.4f}]")

    # 6. 导出天然木板材质 GLB（双色木纹：温润原木板面 + 深色铣削木槽）
    mat_board = PBRMaterial(
        name="ShapeBoardWoodPlank",
        baseColorTexture=wood_board,
        metallicFactor=0.0,
        roughnessFactor=0.68,
    )
    mat_pocket = PBRMaterial(
        name="ShapeBoardWoodPocket",
        baseColorTexture=wood_pocket,
        metallicFactor=0.0,
        roughnessFactor=0.78,
    )
    body_v, body_f = _merge_parts(body_parts)
    pocket_v, pocket_f = _merge_parts(pocket_parts)
    body_mesh = _make_uv_mesh(_to_gltf_yup(body_v), body_f, uv_scale=0.26, material=mat_board)
    pocket_mesh = _make_uv_mesh(_to_gltf_yup(pocket_v), pocket_f, uv_scale=0.20, material=mat_pocket)
    glb_out = OUT_DIR / "render/shape_board.glb"
    glb_out.write_bytes(trimesh.Scene([body_mesh, pocket_mesh]).export(file_type="glb"))
    print(f"Wrote wood board GLB: {glb_out} ({glb_out.stat().st_size / 1024:.1f} KB)")

    # 7. 生成 shape_board.mochi_prefab（静态圆角木板 + 6 枚独立配色积木）
    orig_prefab = json.loads((SHAPE_BOX_DIR / "shape_box.mochi_prefab").read_text(encoding="utf-8"))
    orig_actors = {a["name"]: a for a in orig_prefab["actors"]["rigid"]}
    default_contact = {
        "penaltyCoefficient": 1.0e12,
        "penaltySmoothingHalfDistance": 1.0e-4,
        "penaltyThresholdDefault": 1.0e-4,
        "penaltyThresholdExtraPadding": 1.0e-4,
    }
    rigid_actors = [
        {
            "boundaryElementType": "P1Q1",
            "colliderType": "SDF",
            "contact": default_contact,
            "isStatic": True,
            "hasGravity": False,
            "name": "ShapeBoard",
            "renderModel": "./render/shape_board.glb",
            "shape": "./collision/shape_board.mochi.h5",
            "translation": [0.0, 0.0, 0.0],
        }
    ]
    for info in socket_infos:
        name = info["name"]
        cx, cy = info["cx"], info["cy"]
        bctr = info["block_ctr"]
        if name == "cylinder":
            rigid_actors.append({
                "boundaryElementType": "P1Q1",
                "colliderType": "SDF",
                "contact": default_contact,
                "mass": 0.048,
                "name": "cylinder",
                "renderModel": "./render/cylinder.glb",
                "renderModelScale": [1.0, 1.0, 1.0],
                "scale": [1.0, 1.0, 1.0],
                "shape": "./collision/cylinder.mochi.h5",
                "translation": [round(float(cx), 6), round(float(cy), 6), round(FLOOR_Z_M + 0.004, 6)],
            })
        else:
            src = orig_actors[name]
            rigid_actors.append({
                "boundaryElementType": src.get("boundaryElementType", "P1Q1"),
                "colliderType": src.get("colliderType", "SDF"),
                "contact": src.get("contact", default_contact),
                "mass": float(src.get("mass", 0.03)) * (BLOCK_SCALE ** 3),
                "name": name,
                "renderModel": f"./render/{name}.glb",
                "renderModelScale": [BLOCK_SCALE, BLOCK_SCALE, BLOCK_SCALE],
                "rotation": UPRIGHT_QUAT_XYZW,
                "scale": [BLOCK_SCALE, BLOCK_SCALE, BLOCK_SCALE],
                "shape": f"../shape_box/collision/{name}.mochi.h5",
                "translation": [round(float(cx - bctr[0]), 6), round(float(cy - bctr[1]), 6), round(FLOOR_Z_M + 0.004, 6)],
            })

    prefab_out = OUT_DIR / "shape_board.mochi_prefab"
    prefab_out.write_text(json.dumps({"actors": {"rigid": rigid_actors}}, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote prefab: {prefab_out} (1 rounded wood board + {len(socket_infos)} uniquely colored blocks)")


if __name__ == "__main__":
    build_shape_board()
