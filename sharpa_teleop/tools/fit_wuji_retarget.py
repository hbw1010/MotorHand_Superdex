#!/usr/bin/env python3
"""针对 12-DOF (VE40) 与 16-DOF 手套闭链模型联合拟合 WujiHand2 (20-DOF) 对指与手掌伸直重定向参数。"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
from scipy.optimize import least_squares
import yaml

ROOT = Path(__file__).resolve().parents[2]
SHARPA_ROOT = ROOT / "sharpa_teleop"
PIXI_PY = SHARPA_ROOT / ".pixi/envs/default/bin/python"
PROBE_BIN = SHARPA_ROOT / ".cache/sharpa-control/wuji_retarget_probe"
WUJI_CFG_DIR = SHARPA_ROOT / "config/retargeting/wuji"
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
TASK_INDICES = np.array([[4 * f + 2 + j for j in range(3)] for f in range(5)])
# WujiHand2 20-DOF 语义序：0..3 thumb, 4..7 index(mcp_flex,mcp_abd,pip,dip), 8..11 middle, 12..15 ring, 16..19 pinky
WUJI_AA_IDX = (5, 9, 13, 17)

sys.path.insert(0, str(ROOT / "tools"))
from motorhand.hand_profiles import get_hand_runtime


WORKER_CODE = r"""
import json, math, sys, numpy as np, mujoco, pinocchio as pin
from pathlib import Path

root = Path(sys.argv[1])
glove_model = sys.argv[2]
sharpa_root = root / "sharpa_teleop"
if glove_model == "16dof":
    g_urdf = sharpa_root / "assets/hand_motor_16dof/hand_motor_16dof_R/hand_tree_only.urdf"
    rt_path = sharpa_root / "assets/hand_motor_16dof/hand_motor_16dof_R/config/retarget_targets.json"
else:
    g_urdf = sharpa_root / "assets/hand_motor_ve40/hand_motor_ve40_R/hand_tree_only.urdf"
    rt_path = sharpa_root / "assets/hand_motor_ve40/hand_motor_ve40_R/config/retarget_targets.json"

pad_urdf = sharpa_root / "assets/wuji-hand2/body/urdf/right_pad.urdf"
wuji_xml = sharpa_root / "assets/wuji-hand2/body/mjcf/right.xml"

mg = pin.buildModelFromUrdf(str(g_urdf))
dg = mg.createData()
rtg = json.loads(rt_path.read_text(encoding="utf-8"))
Rg = np.asarray(rtg["canonical_to_model"], float)
jnames = json.loads(sys.stdin.readline())
j_idx = [(mg.joints[mg.getJointId(n)].idx_q, mg.joints[mg.getJointId(n)].nq) for n in jnames]
site_meta = [
    (mg.getFrameId(s["link"]), np.asarray(s["local_xyz_m"], float))
    for s in sorted(rtg["sites"], key=lambda x: x["index"])
]

wm = pin.buildModelFromUrdf(str(pad_urdf))
wd = wm.createData()
WUJI_FINGERS = ("thumb", "index_finger", "middle_finger", "ring_finger", "pinky")
WUJI_JOINTS = ["r_thumb_cmc_flex", "r_thumb_cmc_abd", "r_thumb_mcp", "r_thumb_ip"]
for fn in WUJI_FINGERS[1:]:
    for suf in ("mcp_flex", "mcp_abd", "pip", "dip"):
        WUJI_JOINTS.append(f"r_{fn}_{suf}")
w_jidx = np.array([wm.joints[wm.getJointId(n)].idx_q for n in WUJI_JOINTS])
w_fnames = ["r_wrist"]
for fn in WUJI_FINGERS:
    w_fnames += [f"r_{fn}_proximal_abd", f"r_{fn}_pad_pip", f"r_{fn}_pad_dip", f"r_{fn}_pad_tip"]
w_fids = [wm.getFrameId(n) for n in w_fnames]
w_lo = wm.lowerPositionLimit[w_jidx]
w_hi = wm.upperPositionLimit[w_jidx]

mw = mujoco.MjModel.from_xml_path(str(wuji_xml))
mw.opt.gravity[:] = 0.0
dw = mujoco.MjData(mw)
wa_idx = []
for jn in WUJI_JOINTS:
    jid = mujoco.mj_name2id(mw, mujoco.mjtObj.mjOBJ_JOINT, jn)
    aid = next(a for a in range(mw.nu) if mw.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT and mw.actuator_trnid[a, 0] == jid)
    wa_idx.append(aid)

# 收集每指远端碰撞网格顶点（用于精确计算指尖物理表面间隙）
distal_verts = {}
short_map = {"thumb": "r_thumb_distal", "index": "r_index_finger_distal", "middle": "r_middle_finger_distal",
             "ring": "r_ring_finger_distal", "pinky": "r_pinky_distal"}
for key, bname in short_map.items():
    bid = mujoco.mj_name2id(mw, mujoco.mjtObj.mjOBJ_BODY, bname)
    gid = next(g for g in range(mw.ngeom) if mw.geom_bodyid[g] == bid and mw.geom_group[g] == 2)
    mid = mw.geom_dataid[gid]
    v0, nv = mw.mesh_vertadr[mid], mw.mesh_vertnum[mid]
    step = max(1, nv // 80)
    distal_verts[key] = (gid, mw.mesh_vert[v0:v0 + nv:step])

sys.stdout.write("READY\n")
sys.stdout.flush()

for line in sys.stdin:
    req = json.loads(line)
    cmd = req.get("cmd", "glove")
    if cmd == "glove":
        q = pin.neutral(mg)
        for (idx, nq), val in zip(j_idx, req["tree"]):
            if nq == 2:
                q[idx] = math.cos(val)
                q[idx + 1] = math.sin(val)
            else:
                q[idx] = val
        pin.framesForwardKinematics(mg, dg, q)
        pts = np.array([dg.oMf[fid].translation + dg.oMf[fid].rotation @ loc for fid, loc in site_meta])
        pts[1] = 0.5 * (pts[0] + pts[2])
        canon = (pts - pts[0]) @ Rg
        sys.stdout.write(json.dumps({"points_m": canon.tolist()}) + "\n")
    elif cmd == "wuji_fk":
        q20 = np.clip(np.asarray(req["q20"], float), w_lo, w_hi)
        q = np.zeros(20)
        q[w_jidx] = q20
        pin.framesForwardKinematics(wm, wd, q)
        raw = np.array([wd.oMf[f].translation for f in w_fids])
        raw -= raw[0]
        # URDF (x, y, z) -> Canonical (-y, x, z)
        canon = np.stack([-raw[:, 1], raw[:, 0], raw[:, 2]], axis=1)
        sys.stdout.write(json.dumps({"physical_points_m": canon.tolist()}) + "\n")
    elif cmd == "wuji_sim_contact":
        results = []
        for item in req["items"]:
            mujoco.mj_resetData(mw, dw)
            for a, val in zip(wa_idx, item["q20"]):
                dw.ctrl[a] = val
            for _ in range(250):
                mujoco.mj_step(mw, dw)
            mujoco.mj_forward(mw, dw)
            gt, vt0 = distal_verts["thumb"]
            vt = vt0 @ dw.geom_xmat[gt].reshape(3, 3).T + dw.geom_xpos[gt]
            gf, vf0 = distal_verts[item["finger"]]
            vf = vf0 @ dw.geom_xmat[gf].reshape(3, 3).T + dw.geom_xpos[gf]
            surf_gap = float(np.min(np.linalg.norm(vt[:, None, :] - vf[None, :, :], axis=-1)) * 1000.0)
            touching = False
            f_tag = "r_pinky" if item["finger"] == "pinky" else f"r_{item['finger']}_finger"
            for c in range(dw.ncon):
                con = dw.contact[c]
                b1 = mw.body(mw.geom_bodyid[con.geom1]).name
                b2 = mw.body(mw.geom_bodyid[con.geom2]).name
                if (b1.startswith("r_thumb") and b2.startswith(f_tag)) or (b2.startswith("r_thumb") and b1.startswith(f_tag)):
                    touching = True
                    break
            results.append({"surf_gap_mm": surf_gap, "contact": touching})
        sys.stdout.write(json.dumps({"results": results}) + "\n")
    sys.stdout.flush()
"""


class GloveWujiEvaluator:
    def __init__(self, glove_model: str):
        self.glove_model = glove_model
        rt = get_hand_runtime(glove_model)
        self.dof = rt.spec.dof
        self.mapping = rt.load_mapping()
        self.kin = rt.create_kinematics(self.mapping)
        self.proc = subprocess.Popen(
            [str(PIXI_PY), "-c", WORKER_CODE, str(ROOT), glove_model],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
        )
        self.proc.stdin.write(json.dumps(list(self.kin.joint_names)) + "\n")
        self.proc.stdin.flush()
        ready = self.proc.stdout.readline().strip()
        if ready != "READY":
            raise RuntimeError(f"Worker failed ({glove_model}): {ready}")
        lo, hi = np.array([m.model_rad_limits() for m in self.mapping.motors]).T
        self.lo = lo
        self.hi = hi

    def eval_glove(self, motors):
        tree = list(self.kin.native.solve([float(x) for x in motors], 0))
        self.proc.stdin.write(json.dumps({"cmd": "glove", "tree": tree}) + "\n")
        self.proc.stdin.flush()
        return np.asarray(json.loads(self.proc.stdout.readline())["points_m"], float)

    def wuji_physical_points(self, q20):
        self.proc.stdin.write(json.dumps({"cmd": "wuji_fk", "q20": list(map(float, q20))}) + "\n")
        self.proc.stdin.flush()
        return np.asarray(json.loads(self.proc.stdout.readline())["physical_points_m"], float)

    def wuji_sim_contacts(self, items):
        self.proc.stdin.write(json.dumps({"cmd": "wuji_sim_contact", "items": items}) + "\n")
        self.proc.stdin.flush()
        return json.loads(self.proc.stdout.readline())["results"]

    def close(self):
        if self.proc.poll() is None:
            self.proc.stdin.close()
            self.proc.wait(timeout=5)


def build_probe_input(seq_frames: list[dict]) -> str:
    lines = []
    prev_seq = None
    for row in seq_frames:
        item = {"points_m": row["points_m"]}
        if row["sequence"] != prev_seq:
            item["reset"] = True
            prev_seq = row["sequence"]
        lines.append(json.dumps(item))
    return "\n".join(lines) + "\n"


def run_probe_raw(cfg: dict, probe_stdin: str, hand: str = "right") -> list[dict]:
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", dir=str(WUJI_CFG_DIR), delete=False) as tf:
        yaml.safe_dump(cfg, tf, sort_keys=False, allow_unicode=True)
        cfg_path = Path(tf.name)
    try:
        res = subprocess.run(
            [str(PROBE_BIN), "--hand", hand, "--config", str(cfg_path), "--root", str(SHARPA_ROOT)],
            input=probe_stdin, text=True, capture_output=True, check=True,
        )
        outs = [json.loads(line) for line in res.stdout.splitlines() if line.strip()]
        if any("error" in o for o in outs):
            raise RuntimeError(f"probe error: {[o for o in outs if 'error' in o][:2]}")
        return outs
    finally:
        cfg_path.unlink(missing_ok=True)


def compute_segment_scales(g0: np.ndarray, r0: np.ndarray, axis: np.ndarray, offset: np.ndarray) -> dict[str, list[float]]:
    r0_task = (r0 - offset) / axis
    r0_task[0] = 0.0
    seg_scales = {}
    for fi, fname in enumerate(FINGERS):
        vals = []
        for j in range(3):
            ti = int(TASK_INDICES[fi, j])
            gv = g0[ti]
            rv = r0_task[ti]
            vals.append(round(float(np.dot(gv, rv) / np.dot(gv, gv)), 6))
        seg_scales[fname] = vals
    return seg_scales


def build_pinch_benchmark(ev: GloveWujiEvaluator) -> list[dict]:
    """构建手套四指真实对指基准（网格搜索拇指初值 + 最小二乘精确贴合）。"""
    thumb_grid = []
    for m0 in np.linspace(max(ev.lo[0], -0.4), min(ev.hi[0], 1.55), 11):
        for m1 in np.linspace(max(ev.lo[1], -1.6), min(ev.hi[1], 1.65), 13):
            for m2 in (0.0, 0.45, 0.9, 1.3):
                for m3 in (0.0, 0.5, 1.0):
                    m = np.zeros(ev.dof)
                    m[0], m[1], m[2], m[3] = m0, m1, m2, m3
                    try:
                        pts = ev.eval_glove(m)
                        thumb_grid.append((pts[4] * 1000.0, [m0, m1, m2, m3]))
                    except Exception:
                        pass
    t_arr = np.array([x[0] for x in thumb_grid])

    bench = []
    for fi, fname in enumerate(("index", "middle", "ring", "pinky")):
        ti = (fi + 2) * 4
        for fmcp, fpip, tag in ((0.90, 0.85, "mid"), (1.15, 0.80, "low"), (0.85, 1.15, "curl")):
            m = np.zeros(ev.dof)
            m[4 + 2 * fi] = fmcp
            m[5 + 2 * fi] = fpip
            try:
                fpts = ev.eval_glove(m)
            except Exception:
                continue
            ft = fpts[ti] * 1000.0
            bi = int(np.argmin(np.linalg.norm(t_arr - ft, axis=1)))
            tm = thumb_grid[bi][1]
            active = np.array([0, 1, 2, 3, 4 + 2 * fi, 5 + 2 * fi])
            alo = ev.lo[active].copy()
            ahi = ev.hi[active].copy()
            alo[4], ahi[4] = max(alo[4], fmcp - 0.25), min(ahi[4], fmcp + 0.25)
            alo[5], ahi[5] = max(alo[5], fpip - 0.25), min(ahi[5], fpip + 0.25)
            x0 = np.clip(tm + [fmcp, fpip], alo + 0.01, ahi - 0.01)

            def resid(x):
                mm = np.zeros(ev.dof)
                mm[active] = x
                try:
                    pts = ev.eval_glove(mm)
                    return (pts[4] - pts[ti]) * 1000.0
                except Exception:
                    return np.full(3, 1e4)

            sol = least_squares(resid, x0, bounds=(alo, ahi), max_nfev=80)
            mm = np.zeros(ev.dof)
            mm[active] = sol.x
            pts = ev.eval_glove(mm)
            gap_mm = float(np.linalg.norm(pts[4] - pts[ti]) * 1000.0)
            if gap_mm <= 16.0:
                bench.append({
                    "name": f"{fname}_{tag}",
                    "finger": fname,
                    "tip_i": ti,
                    "motor_rad": mm.tolist(),
                    "glove_site_mm": gap_mm,
                })
    return bench


def mirror_right_to_left(right_cfg: dict, is_16dof: bool) -> dict:
    left = copy.deepcopy(right_cfg)
    left["optimizer"]["urdf_path"] = "../../../assets/wuji-hand2/body/urdf/left_pad.urdf"
    left["optimizer"]["link_naming"]["prefix"] = "l_"
    if "geometry" in left and "wrist_offset_m" in left["geometry"]:
        ox, oy, oz = left["geometry"]["wrist_offset_m"]
        left["geometry"]["wrist_offset_m"] = [ox, -oy, oz]
    if "thumb_offset_cm" in left["retarget"]:
        tx, ty, tz = left["retarget"]["thumb_offset_cm"]
        left["retarget"]["thumb_offset_cm"] = [tx, -ty, tz]
    if is_16dof:
        left["retarget"]["fixed_joints"] = {}
        left["retarget"]["allow_free_finger_aa"] = True
    else:
        left["retarget"]["fixed_joints"] = {
            "l_index_finger_mcp_abd": 0.0,
            "l_middle_finger_mcp_abd": 0.0,
            "l_ring_finger_mcp_abd": 0.0,
            "l_pinky_mcp_abd": 0.0,
        }
        left["retarget"]["allow_free_finger_aa"] = False
    return left


def fit_for_model(glove_model: str, apply: bool) -> dict:
    is_16 = (glove_model == "16dof")
    out_right = WUJI_CFG_DIR / ("right_16dof.yaml" if is_16 else "right.yaml")
    out_left = WUJI_CFG_DIR / ("left_16dof.yaml" if is_16 else "left.yaml")
    orig_cfg = yaml.safe_load(out_right.read_text(encoding="utf-8"))

    ev = GloveWujiEvaluator(glove_model)
    try:
        g0 = ev.eval_glove(np.zeros(ev.dof))
        r0 = ev.wuji_physical_points(np.zeros(20))
        bench = build_pinch_benchmark(ev)
        print(f"\n================ [{glove_model}] WujiHand2 拟合开始 ================")
        print(f"对指基准数: {len(bench)} (手套端 gap 均值 {np.mean([b['glove_site_mm'] for b in bench]):.2f} mm)")

        seq_frames = [{"sequence": "open", "points_m": g0.tolist()}]
        end_idx = {}
        for b in bench:
            mt = np.asarray(b["motor_rad"])
            for frac in (0.0, 0.45, 0.80, 1.0):
                idx = len(seq_frames)
                seq_frames.append({"sequence": b["name"], "points_m": ev.eval_glove(mt * frac).tolist()})
                if frac == 1.0:
                    end_idx[b["name"]] = idx

        abd_idx = {}
        if is_16:
            for sign_name, sgn in (("abd_pos", 1.0), ("abd_neg", -1.0)):
                m = np.zeros(ev.dof)
                m[12:16] = sgn * np.array([0.25, 0.20, 0.20, 0.25])
                abd_idx[sign_name] = len(seq_frames)
                seq_frames.append({"sequence": sign_name, "points_m": ev.eval_glove(m).tolist()})

        sine_start = len(seq_frames)
        for fi in range(60):
            m = np.zeros(ev.dof)
            for j in range(12):
                m[j] = 0.22 * (0.5 + 0.5 * math.sin(fi * 0.14 + j * 0.2))
            if is_16:
                for j in range(12, 16):
                    m[j] = 0.22 * math.sin(fi * 0.14 + (j - 12) * 0.5)
            seq_frames.append({"sequence": "sine60", "points_m": ev.eval_glove(m).tolist()})

        probe_stdin = build_probe_input(seq_frames)

        def eval_cfg(cfg):
            outs = run_probe_raw(cfg, probe_stdin)
            q_open = np.asarray(outs[0]["q_rad"], float)
            open_rms_deg = float(math.degrees(np.sqrt(np.mean(q_open ** 2))))
            open_max_deg = float(math.degrees(np.max(np.abs(q_open))))
            open_aa_max_deg = float(math.degrees(np.max(np.abs(q_open[list(WUJI_AA_IDX)]))))
            pad_gaps = []
            for b in bench:
                phys = np.asarray(outs[end_idx[b["name"]]]["physical_points_m"])
                pad_gaps.append(float(np.linalg.norm(phys[4] - phys[b["tip_i"]]) * 1000.0))
            aa_span_deg = 0.0
            q_pos = np.zeros(4)
            q_neg = np.zeros(4)
            if is_16:
                q_pos = np.asarray(outs[abd_idx["abd_pos"]]["q_rad"], float)[list(WUJI_AA_IDX)]
                q_neg = np.asarray(outs[abd_idx["abd_neg"]]["q_rad"], float)[list(WUJI_AA_IDX)]
                aa_span_deg = float(math.degrees(np.mean(np.abs(q_pos - q_neg))))
            sine_qs = np.array([o["q_rad"] for o in outs[sine_start:]])
            max_step = float(np.max(np.abs(np.diff(sine_qs, axis=0))))
            score = (
                3.0 * float(np.mean(pad_gaps))
                + 1.6 * float(np.max(pad_gaps))
                + 1.2 * open_max_deg
                + 2.0 * open_rms_deg
                + (1.5 * open_aa_max_deg + max(0.0, 12.0 - aa_span_deg) * 1.5 if is_16 else 0.0)
                + max(0.0, max_step - 0.14) * 200.0
            )
            return {
                "score": score, "cfg": cfg, "outs": outs,
                "open_rms_deg": open_rms_deg, "open_max_deg": open_max_deg, "open_aa_max_deg": open_aa_max_deg,
                "pad_gaps": pad_gaps, "aa_span_deg": aa_span_deg, "max_step": max_step,
                "q_pos_aa_deg": np.degrees(q_pos).tolist(), "q_neg_aa_deg": np.degrees(q_neg).tolist(),
            }

        # 先测原始基线（优化前）
        before = eval_cfg(orig_cfg)
        before_sim = ev.wuji_sim_contacts([{"finger": b["finger"], "q20": before["outs"][end_idx[b["name"]]]["q_rad"]} for b in bench])
        print(f"【优化前】伸直零位 RMS={before['open_rms_deg']:.2f}°, max={before['open_max_deg']:.2f}° | "
              f"对指 pad_gap 均值={np.mean(before['pad_gaps']):.2f} mm, 最大={np.max(before['pad_gaps']):.2f} mm | "
              f"物理接触={sum(1 for r in before_sim if r['contact'])}/{len(before_sim)}"
              + (f" | 侧摆跨度={before['aa_span_deg']:.2f}°" if is_16 else ""))

        # 掌宽线性尺度初值（MCP 四指 Y 向拟合）
        palm = [5, 9, 13, 17]
        y_scale, y_off = np.linalg.lstsq(np.c_[g0[palm, 1], np.ones(4)], r0[palm, 1], rcond=None)[0]
        # Z 向（掌长）粗估
        z_scale0, z_off0 = np.linalg.lstsq(np.c_[g0[palm, 2], np.ones(4)], r0[palm, 2], rcond=None)[0]
        print(f"初始几何拟合: y_scale={y_scale:.4f}, y_off={y_off:.4f}, z_scale0={z_scale0:.4f}, z_off0={z_off0:.4f}")

        # 构造优化后模板（与 Sharpa 对指架构对齐）
        base_cfg = {
            "geometry": {"task_axis_scale": [1.0, float(y_scale), 1.0], "wrist_offset_m": [0.0, float(y_off), 0.0]},
            "optimizer": copy.deepcopy(orig_cfg["optimizer"]),
            "retarget": {
                "huber_delta": 2.0,
                "huber_delta_dir": 0.5,
                "norm_delta": 0.35,
                "w_pos": 6.0,
                "w_dir": 0.3,
                "w_full_hand": 1.5,
                "scaling": 1.0,
                "fixed_joints": {} if is_16 else {
                    "r_index_finger_mcp_abd": 0.0,
                    "r_middle_finger_mcp_abd": 0.0,
                    "r_ring_finger_mcp_abd": 0.0,
                    "r_pinky_mcp_abd": 0.0,
                },
                "allow_free_finger_aa": bool(is_16),
                "thumb_skip_pip": False,
                "w_hyper": 1.0,
                "soft_min": 0.0,
                "w_couple": 0.1,
                "couple_ratio": 0.7,
                "lp_alpha": 0.2,
                "segment_scaling": {},
                "pinch_thresholds": {
                    "index": {"d1": 1.6, "d2": 3.6},
                    "middle": {"d1": 1.6, "d2": 3.6},
                    "ring": {"d1": 1.6, "d2": 3.6},
                    "pinky": {"d1": 1.6, "d2": 3.6},
                },
                "pinch_weight_max": 0.92,
                "w_tip_scale": 3.5,
                "pinch_close_gain": 1.0,
                "thumb_offset_cm": [0.0, 0.0, 0.0],
                "mediapipe_rotation": {"x": 0.0, "y": 0.0, "z": 0.0},
                "wrist_offset_cm": [0.0, 0.0, 0.0],
            },
            "wuji_glove": {"device_name": "glove"},
        }

        # 阶段一：几何轴比例 + 腕偏移 + scaling 粗搜
        candidates = []
        for x_scale in (0.94, 1.00, 1.06):
            for z_scale in (0.92, 0.98, 1.04):
                for z_off in (-0.015, 0.0, 0.015):
                    for x_off in (-0.006, 0.0, 0.006):
                        axis = np.array([x_scale, float(y_scale), z_scale])
                        offset = np.array([x_off, float(y_off), z_off])
                        segs = compute_segment_scales(g0, r0, axis, offset)
                        for scaling in (0.98, 1.03, 1.08):
                            cfg = copy.deepcopy(base_cfg)
                            cfg["geometry"]["task_axis_scale"] = [round(float(v), 6) for v in axis]
                            cfg["geometry"]["wrist_offset_m"] = [round(float(v), 6) for v in offset]
                            cfg["retarget"]["scaling"] = scaling
                            cfg["retarget"]["segment_scaling"] = segs
                            candidates.append(cfg)

        with ThreadPoolExecutor(max_workers=6) as ex:
            results = list(ex.map(eval_cfg, candidates))
        results.sort(key=lambda r: r["score"])
        best = results[0]

        # 阶段二：精细微调 thumb_offset_cm、w_tip_scale、w_pos、pinch_thresholds、thumb_skip_pip
        fine = []
        for tz in (-0.30, 0.0, 0.30, 0.60, 0.90):
            for ty in (-0.40, -0.15, 0.10, 0.35):
                for tx in (-0.40, -0.10, 0.20, 0.50):
                    for w_tip in (2.5, 4.0):
                        cfg = copy.deepcopy(best["cfg"])
                        cfg["retarget"]["thumb_offset_cm"] = [tx, ty, tz]
                        cfg["retarget"]["w_tip_scale"] = w_tip
                        fine.append(cfg)

        with ThreadPoolExecutor(max_workers=6) as ex:
            fine_results = list(ex.map(eval_cfg, fine))
        fine_results.sort(key=lambda r: r["score"])
        best = fine_results[0]

        # 阶段三：精修 w_pos / pinch_weight_max / thumb_skip_pip / d2
        fine2 = []
        for w_pos in (5.0, 6.5, 8.0):
            for pwm in (0.90, 0.95):
                for skip_pip in (False, True):
                    for d2_val in (3.6, 4.2):
                        cfg = copy.deepcopy(best["cfg"])
                        cfg["retarget"]["w_pos"] = w_pos
                        cfg["retarget"]["pinch_weight_max"] = pwm
                        cfg["retarget"]["thumb_skip_pip"] = skip_pip
                        for fn in ("index", "middle", "ring", "pinky"):
                            cfg["retarget"]["pinch_thresholds"][fn] = {"d1": 1.6, "d2": d2_val}
                        fine2.append(cfg)

        with ThreadPoolExecutor(max_workers=6) as ex:
            fine2_results = list(ex.map(eval_cfg, fine2))
        fine2_results.sort(key=lambda r: r["score"])
        best = fine2_results[0]

        sim_res = ev.wuji_sim_contacts([{"finger": b["finger"], "q20": best["outs"][end_idx[b["name"]]]["q_rad"]} for b in bench])
        n_contact = sum(1 for r in sim_res if r["contact"])

        print(f"【优化后】伸直零位 RMS={best['open_rms_deg']:.2f}°, max={best['open_max_deg']:.2f}°"
              + (f", 四指AA最大={best['open_aa_max_deg']:.2f}°, 侧摆跨度={best['aa_span_deg']:.2f}°" if is_16 else ""))
        print(f"  对指 pad_gap 均值={np.mean(best['pad_gaps']):.2f} mm, 最大={np.max(best['pad_gaps']):.2f} mm | "
              f"MuJoCo物理接触={n_contact}/{len(sim_res)} | 最大帧跳变={best['max_step']:.4f} rad")
        for b, gap, sr in zip(bench, best["pad_gaps"], sim_res):
            print(f"    {b['name']:12s}: pad_gap={gap:5.2f} mm | surf_gap={sr['surf_gap_mm']:4.2f} mm | contact={sr['contact']}")

        if apply:
            header_r = (
                f"# sharpa_teleop/tools/fit_wuji_retarget.py 针对 {'hand_motor_16dof_R' if is_16 else 'hand_motor_ve40_R'} 联合拟合生成。\n"
                f"# 同时优化：手掌伸直零位平整、四指同步对指闭合(w_tip_scale + pinch_close_gain + thumb_offset_cm)"
                + ("与全 20 轴四指侧摆自由度。\n" if is_16 else "。\n")
            )
            out_right.write_text(header_r + yaml.safe_dump(best["cfg"], sort_keys=False, allow_unicode=True), encoding="utf-8")
            left_cfg = mirror_right_to_left(best["cfg"], is_16)
            header_l = f"# 由 {out_right.name} 镜像生成（左手 WujiHand2 重定向配置）。\n"
            out_left.write_text(header_l + yaml.safe_dump(left_cfg, sort_keys=False, allow_unicode=True), encoding="utf-8")
            print(f"已写入: {out_right} 与 {out_left}")
        return {"before": before, "after": best, "before_sim": before_sim, "after_sim": sim_res}
    finally:
        ev.close()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--models", nargs="+", choices=("12dof", "16dof"), default=["16dof", "12dof"])
    parser.add_argument("--apply", action="store_true", help="将拟合结果写入 config/retargeting/wuji/*.yaml")
    args = parser.parse_args()
    for m in args.models:
        fit_for_model(m, apply=args.apply)


if __name__ == "__main__":
    main()
