#!/usr/bin/env python3
"""联合优化 Sharpa WaveSE 与 WujiHand2 (12-DOF & 16-DOF) 的指腹对指腹姿态与柔顺无吸附闭合曲线。"""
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
import yaml

ROOT = Path(__file__).resolve().parents[2]
SHARPA_ROOT = ROOT / "sharpa_teleop"
PIXI_PY = SHARPA_ROOT / ".pixi/envs/default/bin/python"

sys.path.insert(0, str(SHARPA_ROOT / "tools"))
import fit_wuji_retarget as fwr


PAD_WORKER = r"""
import json, sys, numpy as np, pinocchio as pin
robot = sys.argv[1]
if robot == "sharpa":
    urdf = "sharpa_teleop/assets/sharpa-hand/wave_01/right_sharpa_wave/right_sharpa_wave_pad.urdf"
    pfx = "right_"
    fnames = ["thumb", "index", "middle", "ring", "pinky"]
    joints = ["thumb_CMC_FE","thumb_CMC_AA","thumb_MCP_FE","thumb_MCP_AA","thumb_IP",
              "index_MCP_FE","index_MCP_AA","index_PIP","index_DIP",
              "middle_MCP_FE","middle_MCP_AA","middle_PIP","middle_DIP",
              "ring_MCP_FE","ring_MCP_AA","ring_PIP","ring_DIP",
              "pinky_CMC","pinky_MCP_FE","pinky_MCP_AA","pinky_PIP","pinky_DIP"]
    to_c = lambda v: v
    lat_axis = np.array([0., 0., 1.])
else:
    urdf = "sharpa_teleop/assets/wuji-hand2/body/urdf/right_pad.urdf"
    pfx = "r_"
    fnames = ["thumb", "index_finger", "middle_finger", "ring_finger", "pinky"]
    joints = ["thumb_cmc_flex","thumb_cmc_abd","thumb_mcp","thumb_ip",
              "index_finger_mcp_flex","index_finger_mcp_abd","index_finger_pip","index_finger_dip",
              "middle_finger_mcp_flex","middle_finger_mcp_abd","middle_finger_pip","middle_finger_dip",
              "ring_finger_mcp_flex","ring_finger_mcp_abd","ring_finger_pip","ring_finger_dip",
              "pinky_mcp_flex","pinky_mcp_abd","pinky_pip","pinky_dip"]
    to_c = lambda v: np.array([-v[1], v[0], v[2]])
    lat_axis = np.array([1., 0., 0.])

m = pin.buildModelFromUrdf(urdf)
d = m.createData()
jidx = [m.joints[m.getJointId(pfx + j)].idx_q for j in joints]
fids = [m.getFrameId(f"{pfx}{fn}_pad_tip") for fn in fnames]
dids = [m.getFrameId(f"{pfx}{fn}_pad_dip") for fn in fnames]
pjs = [m.frames[fid].parentJoint for fid in fids]
sys.stdout.write("READY\n")
sys.stdout.flush()
for line in sys.stdin:
    req = json.loads(line)
    res = []
    for item in req["items"]:
        q = np.zeros(m.nq)
        for idx, val in zip(jidx, item["q"]):
            q[idx] = val
        pin.framesForwardKinematics(m, d, q)
        fi = item["fi"]
        nt = to_c(d.oMi[pjs[0]].rotation @ np.array([0., 1., 0.]))
        nf = to_c(d.oMi[pjs[fi]].rotation @ np.array([0., 1., 0.]))
        pt = to_c(d.oMf[fids[0]].translation)
        ptd = to_c(d.oMf[dids[0]].translation)
        tdir = pt - ptd
        tdir /= (np.linalg.norm(tdir) + 1e-9)
        fl = to_c(d.oMi[pjs[fi]].rotation @ lat_axis)
        res.append({
            "pad_dot": float(np.dot(nt, nf)),
            "side_poke": abs(float(np.dot(tdir, fl))),
            "nt_z": float(nt[2]),
        })
    sys.stdout.write(json.dumps(res) + "\n")
    sys.stdout.flush()
"""


def mirror_sharpa_left(right_cfg: dict) -> dict:
    left_path = SHARPA_ROOT / "config/retargeting/sharpa/left.yaml"
    left = yaml.safe_load(left_path.read_text(encoding="utf-8"))
    for key in (
        "w_pos", "w_dir", "w_full_hand", "w_pad_oppose",
        "pinch_weight_max", "pinch_close_gain", "pinch_thresholds",
    ):
        if key in right_cfg["retarget"]:
            left["retarget"][key] = copy.deepcopy(right_cfg["retarget"][key])
    return left


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--apply", action="store_true", help="将优化结果写回 Sharpa 和 Wuji YAML 配置")
    args = parser.parse_args()

    fmap = {"index": 1, "middle": 2, "ring": 3, "pinky": 4}
    fracs = (0.0, 0.5, 0.7, 0.8, 0.9, 1.0)

    for glove_model in ("16dof", "12dof"):
        is_16 = (glove_model == "16dof")
        suffix = "_16dof" if is_16 else ""
        ev = fwr.GloveWujiEvaluator(glove_model)
        try:
            g0 = ev.eval_glove(np.zeros(ev.dof))
            bench = fwr.build_pinch_benchmark(ev)
            seq_frames = [{"sequence": "open", "points_m": g0.tolist()}]
            approach_idx = {}
            for b in bench:
                mt = np.asarray(b["motor_rad"])
                idxs = []
                for f in fracs:
                    idxs.append(len(seq_frames))
                    seq_frames.append({"sequence": b["name"], "points_m": ev.eval_glove(mt * f).tolist()})
                approach_idx[b["name"]] = idxs
            probe_stdin = fwr.build_probe_input(seq_frames)

            for robot, probe_bin, cfg_path in [
                ("sharpa", SHARPA_ROOT / ".cache/sharpa-control/sharpa_retarget_probe",
                 SHARPA_ROOT / f"config/retargeting/sharpa/right{suffix}.yaml"),
                ("wuji", SHARPA_ROOT / ".cache/sharpa-control/wuji_retarget_probe",
                 SHARPA_ROOT / f"config/retargeting/wuji/right{suffix}.yaml"),
            ]:
                base_cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))

                def run_probe(cfg: dict):
                    with tempfile.NamedTemporaryFile("w", suffix=".yaml", dir=str(cfg_path.parent), delete=False) as tf:
                        yaml.safe_dump(cfg, tf, sort_keys=False, allow_unicode=True)
                        tmp = Path(tf.name)
                    try:
                        r = subprocess.run(
                            [str(probe_bin), "--hand", "right", "--config", str(tmp), "--root", str(SHARPA_ROOT)],
                            input=probe_stdin, text=True, capture_output=True, check=True,
                        )
                        return [json.loads(l) for l in r.stdout.splitlines() if l.strip()]
                    finally:
                        tmp.unlink(missing_ok=True)

                cands = [base_cfg]
                for w_pos in (3.5, 4.5):
                    for w_dir in (6.0, 10.0):
                        for w_opp in (2.5, 5.0, 8.0):
                            for pwm in (0.65, 0.72):
                                for gain in (0.25, 0.40):
                                    for d1, d2 in ((0.7, 2.5), (0.9, 2.7)):
                                        c = copy.deepcopy(base_cfg)
                                        c["retarget"]["w_pos"] = w_pos
                                        c["retarget"]["w_dir"] = w_dir
                                        c["retarget"]["w_full_hand"] = 2.0
                                        c["retarget"]["w_pad_oppose"] = w_opp
                                        c["retarget"]["pinch_weight_max"] = pwm
                                        c["retarget"]["pinch_close_gain"] = gain
                                        for fn in ("index", "middle", "ring", "pinky"):
                                            c["retarget"]["pinch_thresholds"][fn] = {"d1": d1, "d2": d2}
                                        cands.append(c)

                with ThreadPoolExecutor(max_workers=6) as ex:
                    all_outs = list(ex.map(run_probe, cands))

                pw = subprocess.Popen(
                    [str(PIXI_PY), "-c", PAD_WORKER, robot],
                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                )
                assert pw.stdout.readline().strip() == "READY"
                try:
                    scored = []
                    for cfg, outs in zip(cands, all_outs):
                        q_open = np.asarray(outs[0]["q_rad"], float)
                        open_rms = float(math.degrees(np.sqrt(np.mean(q_open ** 2))))
                        end_gaps, mid90_gaps, snap_jumps = [], [], []
                        pad_items = []
                        per_finger = {}
                        for b in bench:
                            idxs = approach_idx[b["name"]]
                            ti = b["tip_i"]
                            gaps = [
                                float(np.linalg.norm(
                                    np.array(outs[k]["physical_points_m"])[4] - np.array(outs[k]["physical_points_m"])[ti]
                                ) * 1000.0)
                                for k in idxs
                            ]
                            end_gaps.append(gaps[-1])
                            mid90_gaps.append(gaps[-2])
                            # 在手套间距 ~19mm 时禁止提前吸附到 <10mm，同时限制单步跳变
                            snap_jumps.append(max(0.0, 10.0 - gaps[-2]) + max(0.0, (gaps[-3] - gaps[-2]) - 16.0))
                            pad_items.append({"fi": fmap[b["finger"]], "q": outs[idxs[-1]]["q_rad"]})
                            per_finger.setdefault(b["finger"], []).append(gaps)
                        pw.stdin.write(json.dumps({"items": pad_items}) + "\n")
                        pw.stdin.flush()
                        pm = json.loads(pw.stdout.readline())
                        imr = [m for b, m in zip(bench, pm) if b["finger"] in ("index", "middle", "ring")]
                        side_mean = float(np.mean([m["side_poke"] for m in imr]))
                        pad_dot_mean = float(np.mean([m["pad_dot"] for m in imr]))
                        gap_imr = float(np.mean([g for b, g in zip(bench, end_gaps) if b["finger"] in ("index", "middle", "ring")]))
                        gap_all = float(np.mean(end_gaps))
                        mid90_mean = float(np.mean(mid90_gaps))
                        snap_pen = float(np.mean(snap_jumps))
                        score = (
                            1.8 * gap_imr + 0.6 * gap_all
                            + 32.0 * side_mean
                            + 16.0 * (1.0 + pad_dot_mean)
                            + 4.0 * snap_pen
                            + 1.0 * open_rms
                        )
                        scored.append({
                            "score": score, "cfg": cfg,
                            "gap_imr": gap_imr, "gap_all": gap_all, "mid90": mid90_mean,
                            "side": side_mean, "pad_dot": pad_dot_mean, "open_rms": open_rms,
                            "snap_pen": snap_pen, "pm": pm,
                        })
                finally:
                    pw.stdin.close()
                    pw.wait(timeout=5)

                before = scored[0]
                best = min(scored[1:], key=lambda x: x["score"])
                print(f"\n=== [{glove_model}] {robot.upper()} ({cfg_path.name}) ===")
                print(f"  BEFORE: gap_imr={before['gap_imr']:4.1f}mm gap_all={before['gap_all']:4.1f}mm "
                      f"mid90(glove~19mm)={before['mid90']:4.1f}mm | side_poke={before['side']:.2f} "
                      f"pad_dot={before['pad_dot']:+.2f} open_rms={before['open_rms']:.1f}°")
                print(f"  AFTER : gap_imr={best['gap_imr']:4.1f}mm gap_all={best['gap_all']:4.1f}mm "
                      f"mid90(glove~19mm)={best['mid90']:4.1f}mm | side_poke={best['side']:.2f} "
                      f"pad_dot={best['pad_dot']:+.2f} open_rms={best['open_rms']:.1f}°")
                rt = best["cfg"]["retarget"]
                print(f"  PARAMS: w_pos={rt['w_pos']} w_dir={rt['w_dir']} w_opp={rt['w_pad_oppose']} "
                      f"pwm={rt['pinch_weight_max']} gain={rt['pinch_close_gain']} "
                      f"d1={rt['pinch_thresholds']['index']['d1']} d2={rt['pinch_thresholds']['index']['d2']}")

                if args.apply:
                    hdr = f"# 由 tune_pinch_opposition.py 优化：指腹法向对置(w_pad_oppose + w_dir)与柔顺无吸附对指闭合。\n"
                    cfg_path.write_text(hdr + yaml.safe_dump(best["cfg"], sort_keys=False, allow_unicode=True), encoding="utf-8")
                    if robot == "wuji":
                        left_path = SHARPA_ROOT / f"config/retargeting/wuji/left{suffix}.yaml"
                        left_cfg = fwr.mirror_right_to_left(best["cfg"], is_16)
                        left_path.write_text(
                            f"# 由 {cfg_path.name} 镜像生成（左手 WujiHand2 重定向配置）。\n"
                            + yaml.safe_dump(left_cfg, sort_keys=False, allow_unicode=True),
                            encoding="utf-8",
                        )
                    elif not is_16:
                        left_path = SHARPA_ROOT / "config/retargeting/sharpa/left.yaml"
                        left_cfg = mirror_sharpa_left(best["cfg"])
                        left_path.write_text(
                            hdr + yaml.safe_dump(left_cfg, sort_keys=False, allow_unicode=True),
                            encoding="utf-8",
                        )
        finally:
            ev.close()


if __name__ == "__main__":
    main()
