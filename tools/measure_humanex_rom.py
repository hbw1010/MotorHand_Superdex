#!/usr/bin/env python3
"""HUMANEX 16-DOF 关节自由度与活动范围（ROM）实测与闭链解剖角换算工具。

支持两种实测模式：
- manual（推荐）：全程零力矩只读采集（默认 45 s），由操作员穿戴或手动逐指活动至机械/穿戴极限，
  可测全 16/16 轴（包含 J01，因为 J01 编码器正常），零碰撞风险；
- auto：手套架空悬放后，逐轴施加超温和软限流（0.35 A / ±1.3 N·m）低速探边并自动回位（跳过异常轴）。

采集结束后自动通过 assets/hand_motor_16dof_shell_R 闭链求解器（ClosureSolver）
将 16 轴电机实测行程换算为 CMC / MCP / PIP / 联动 DIP / IP 解剖关节活动范围，并与手册 05/08 页对照。
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SHIM_16_PATH = ROOT / "hardware/encos_g4_gateway_16dof/build/libg4_shim_16dof.so"
MODEL_DIR = ROOT / "assets/hand_motor_16dof_shell_R"
MAPPING_PATH = ROOT / "hardware/encos_g4_gateway_16dof/config/right_sim_mapping_16dof.json"

sys.path.insert(0, str(MODEL_DIR / "scripts"))
from solve_closed_chain import ClosureSolver

# 手册 05/08 页标称解剖总活动范围（deg）
BROCHURE_ROM: dict[str, float] = {
    "thumb_cmc_flex_joint": 80.0,
    "thumb_cmc_abd_joint": 80.0,
    "thumb_mcp_joint": 100.0,
    "thumb_ip_joint": 75.0,
    "index_mcp_flex_joint": 100.0,
    "index_mcp_abd_joint": 45.0,
    "index_pip_joint": 90.0,
    "index_dip_joint": 60.0,
    "middle_mcp_flex_joint": 100.0,
    "middle_mcp_abd_joint": 30.0,
    "middle_pip_joint": 90.0,
    "middle_dip_joint": 60.0,
    "ring_mcp_flex_joint": 100.0,
    "ring_mcp_abd_joint": 30.0,
    "ring_pip_joint": 90.0,
    "ring_dip_joint": 60.0,
    "pinky_mcp_flex_joint": 100.0,
    "pinky_mcp_abd_joint": 30.0,
    "pinky_pip_joint": 90.0,
    "pinky_dip_joint": 60.0,
}


class G4Joint(ctypes.Structure):
    _fields_ = [
        ("bus", ctypes.c_uint32),
        ("id", ctypes.c_uint32),
        ("valid", ctypes.c_uint32),
        ("error", ctypes.c_uint32),
        ("angle_deg", ctypes.c_float),
        ("current_a", ctypes.c_float),
        ("temp_c", ctypes.c_float),
        ("speed_rpm", ctypes.c_float),
        ("hz", ctypes.c_float),
        ("samples", ctypes.c_uint64),
        ("received_ns", ctypes.c_int64),
        ("board_timestamp_us", ctypes.c_uint32),
        ("max_board_gap_us", ctypes.c_uint32),
        ("max_host_gap_us", ctypes.c_uint32),
        ("tx_failures", ctypes.c_uint32),
    ]


def load_shim() -> ctypes.CDLL:
    lib = ctypes.CDLL(str(SHIM_16_PATH))
    lib.g4_16dof_joint_size.restype = ctypes.c_uint32
    assert lib.g4_16dof_joint_size() == ctypes.sizeof(G4Joint)
    lib.g4_16dof_open.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_uint]
    lib.g4_16dof_open.restype = ctypes.c_void_p
    lib.g4_16dof_open_reader.argtypes = [ctypes.c_char_p]
    lib.g4_16dof_open_reader.restype = ctypes.c_void_p
    lib.g4_16dof_close.argtypes = [ctypes.c_void_p]
    lib.g4_16dof_now_ns.restype = ctypes.c_int64
    lib.g4_16dof_snapshots.argtypes = [ctypes.c_void_p, ctypes.POINTER(G4Joint), ctypes.c_int]
    lib.g4_16dof_snapshots.restype = ctypes.c_int
    lib.g4_16dof_set_mit.argtypes = [
        ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_int64,
    ]
    lib.g4_16dof_set_servo.argtypes = [
        ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_int64,
    ]
    lib.g4_16dof_set_disabled_mask.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    lib.g4_16dof_release.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32]
    return lib


def compute_anatomical_rom(motor_spans_deg: dict[int, dict]) -> list[dict]:
    """用闭链求解器在每个轴的实测电机跨度上计算对应解剖关节活动范围（含 PIP 联动 DIP）。"""
    jspace = json.loads((MODEL_DIR / "config/joint_space.json").read_text(encoding="utf-8"))
    mapping = json.loads(MAPPING_PATH.read_text(encoding="utf-8"))["motors"]
    solver = ClosureSolver(str(MODEL_DIR / "hand_tree_only.urdf"), str(MODEL_DIR / "config/loop_closures.yaml"))

    rows: list[dict] = []
    for idx, item in enumerate(jspace["independent"], 1):
        mot = item["motor"]
        an_name = item["name"]
        ax_j = item["axis_joint"]
        label = item["label"]
        sign = float(mapping[str(idx)]["sign"])
        rec = motor_spans_deg.get(idx)
        if not rec:
            continue
        span_deg = float(rec["span_deg"])
        # 在 CAD 闭链中以 0° 为伸展/中位基准按实测跨度做单轴推进，求闭链真实解剖跨度：
        # 侧摆按 ±span/2 对称扫；屈伸按 0 -> +span 或 0 -> -span（沿允许屈曲方向）扫
        is_abd = an_name.endswith("_abd_joint")
        solver.reset()
        q0 = solver.solve({})
        a0 = math.degrees(q0.get(ax_j, 0.0))

        def sweep_motor(target_deg: float) -> dict | None:
            solver.reset()
            q = solver.solve({})
            steps = max(1, int(math.ceil(abs(target_deg) / 2.0)))
            last_ok = q
            for k in range(1, steps + 1):
                val = math.radians(target_deg * k / steps)
                try:
                    last_ok = solver.solve({mot: val})
                except Exception:
                    break
            return last_ok

        if is_abd:
            half = span_deg / 2.0
            qp = sweep_motor(+half)
            qm = sweep_motor(-half)
            anat_span = abs(math.degrees(qp.get(ax_j, 0.0)) - math.degrees(qm.get(ax_j, 0.0)))
            dip_span = None
        else:
            # 测试正负两侧哪侧是解剖屈曲增大方向（对 pinky_pip 是 +deg，其余 pip 多为 -deg，mcp 多为 +deg）
            qp = sweep_motor(+min(span_deg, 130.0))
            qm = sweep_motor(-min(span_deg, 130.0))
            sp_p = abs(math.degrees(qp.get(ax_j, 0.0)) - a0)
            sp_m = abs(math.degrees(qm.get(ax_j, 0.0)) - a0)
            # 优先使用实测符号方向，若该方向被闭链分支截断则取有效分支
            chosen = qp if sp_p >= sp_m else qm
            anat_span = max(sp_p, sp_m)
            dip_span = None
            if an_name.endswith("_pip_joint"):
                dip_item = next(d for d in jspace["dependent"] if d["name"] == an_name.replace("_pip_joint", "_dip_joint"))
                dip_ax = dip_item["axis_joint"]
                dip_span = abs(math.degrees(chosen.get(dip_ax, 0.0)) - math.degrees(q0.get(dip_ax, 0.0)))

        brochure = BROCHURE_ROM.get(an_name)
        row = {
            "id": idx,
            "joint": an_name,
            "label": label,
            "motor_min_deg": round(rec["min_deg"], 2),
            "motor_max_deg": round(rec["max_deg"], 2),
            "motor_span_deg": round(span_deg, 2),
            "anatomical_span_deg": round(anat_span, 1),
            "brochure_deg": brochure,
            "ratio_anat_per_motor": round(anat_span / span_deg, 3) if span_deg > 1.0 else None,
        }
        if dip_span is not None:
            dip_name = an_name.replace("_pip_joint", "_dip_joint")
            row["linked_dip_span_deg"] = round(dip_span, 1)
            row["linked_dip_brochure_deg"] = BROCHURE_ROM.get(dip_name)
        rows.append(row)
    return rows


def run_manual(port: str, duration_s: float, wait_timeout_s: float = 180.0) -> dict[int, dict]:
    lib = load_shim()
    h = lib.g4_16dof_open_reader(port.encode("utf-8"))
    if not h:
        raise RuntimeError(f"无法打开 16-DOF 网关 {port}")
    buf = (G4Joint * 48)()
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            n = lib.g4_16dof_snapshots(h, buf, 48)
            if sum(1 for i in range(n) if buf[i].valid and 1 <= buf[i].id <= 16) >= 16:
                break
            time.sleep(0.05)
        time.sleep(0.3)
        # 采集静止基线，等待任意关节活动 >= 5° 再开始计时
        base: dict[int, float] = {}
        n = lib.g4_16dof_snapshots(h, buf, 48)
        for i in range(n):
            j = buf[i]
            if j.valid and 1 <= j.id <= 16:
                base[int(j.id)] = float(j.angle_deg)
        mins = dict(base)
        maxs = dict(base)
        print(f"=== 零力矩只读 ROM 采集就绪：检测到任意关节活动 ≥ 5° 即自动开始 {duration_s:.0f}s 计时 ===")
        t_wait = time.monotonic()
        started = False
        while time.monotonic() - t_wait < wait_timeout_s:
            n = lib.g4_16dof_snapshots(h, buf, 48)
            for i in range(n):
                j = buf[i]
                if j.valid and 1 <= j.id <= 16:
                    jid = int(j.id)
                    a = float(j.angle_deg)
                    mins[jid] = min(mins.get(jid, a), a)
                    maxs[jid] = max(maxs.get(jid, a), a)
                    if abs(a - base.get(jid, a)) >= 5.0:
                        started = True
            if started:
                break
            time.sleep(0.01)
        if not started:
            print("  [超时] 3 分钟内未检测到关节活动，已结束等待。")
            return {jid: {"min_deg": mins[jid], "max_deg": maxs[jid], "span_deg": maxs[jid] - mins[jid]} for jid in sorted(mins)}

        print(f"=== 检测到手套活动！正式开始 {duration_s:.0f}s 采集（请依次掰完 5 指屈伸与侧摆极限） ===")
        t_start = time.monotonic()
        last_print = 0.0
        while True:
            now = time.monotonic()
            el = now - t_start
            if el >= duration_s:
                break
            n = lib.g4_16dof_snapshots(h, buf, 48)
            for i in range(n):
                j = buf[i]
                if j.valid and 1 <= j.id <= 16:
                    jid = int(j.id)
                    a = float(j.angle_deg)
                    mins[jid] = a if jid not in mins else min(mins[jid], a)
                    maxs[jid] = a if jid not in maxs else max(maxs[jid], a)
            if el - last_print >= 5.0:
                last_print = el
                moved = sum(1 for k in mins if maxs[k] - mins[k] >= 10.0)
                print(f"  [{el:4.1f}s / {duration_s:.0f}s] 已记录明显活动轴数(≥10°): {moved}/16")
            time.sleep(0.008)
        return {
            jid: {"min_deg": mins[jid], "max_deg": maxs[jid], "span_deg": maxs[jid] - mins[jid]}
            for jid in sorted(mins)
        }
    finally:
        lib.g4_16dof_close(h)


def run_auto(port: str, current_a: float = 0.35, torque_nm: float = 1.4, max_sweep_deg: float = 115.0) -> dict[int, dict]:
    """逐轴超温和软堵转自动探边（仅在手套架空悬放时使用，自动隔离故障轴）。"""
    lib = load_shim()
    h = lib.g4_16dof_open(port.encode("utf-8"), 921600, 150)
    if not h:
        raise RuntimeError(f"无法打开 16-DOF 网关 {port}")
    buf = (G4Joint * 48)()

    def read_all():
        n = lib.g4_16dof_snapshots(h, buf, 48)
        return {int(buf[i].id): buf[i] for i in range(n) if buf[i].valid and 1 <= buf[i].id <= 16}

    try:
        time.sleep(0.8)
        snaps = read_all()
        routes = {jid: int(s.bus) for jid, s in snaps.items()}
        # 探测温度与错误码
        tp = time.monotonic()
        while time.monotonic() - tp < 0.35:
            dl = lib.g4_16dof_now_ns() + 180_000_000
            for jid, bus in routes.items():
                lib.g4_16dof_set_mit(h, bus, jid, 0, 0, 0, 0, 0, dl)
            time.sleep(0.02)
        for jid, bus in routes.items():
            lib.g4_16dof_release(h, bus, jid)
        time.sleep(0.06)
        snaps = read_all()
        disabled = {jid for jid, s in snaps.items() if s.error != 0 or s.temp_c >= 55.0 or s.temp_c <= 5.0}
        if disabled:
            mask = 0
            for jid in disabled:
                mask |= 1 << (jid - 1)
            lib.g4_16dof_set_disabled_mask(h, mask)
        print(f"[AUTO-ROM] 在线 {len(routes)}/16，隔离异常轴: {sorted(disabled)}")
        start_deg = {jid: float(s.angle_deg) for jid, s in snaps.items()}
        out: dict[int, dict] = {}

        for jid in range(1, 17):
            if jid in disabled or jid not in routes:
                out[jid] = {"min_deg": start_deg.get(jid, 0.0), "max_deg": start_deg.get(jid, 0.0), "span_deg": 0.0, "skipped": True}
                print(f"  J{jid:02d} SKIPPED (fault/offline)")
                continue
            bus = routes[jid]
            q0 = start_deg[jid]
            # 侧摆轴限幅小些（±35°），屈伸轴最多扫 ±max_sweep_deg
            lim = 35.0 if jid >= 13 else max_sweep_deg
            extrema = [q0, q0]
            for sign in (+1.0, -1.0):
                # 用温和伺服限流（0.35 A, 25 rpm）向 +lim / -lim 缓慢推进，检测到堵转（0.25 s 内变化 < 0.8°）立即停止
                target = q0 + sign * lim
                hist: list[tuple[float, float]] = []
                ts = time.monotonic()
                while time.monotonic() - ts < 3.2:
                    s = read_all()[jid]
                    if s.error != 0 or s.temp_c >= 55.0:
                        break
                    a = float(s.angle_deg)
                    extrema[0] = min(extrema[0], a)
                    extrema[1] = max(extrema[1], a)
                    now = time.monotonic()
                    hist.append((now, a))
                    recent = [ang for tm, ang in hist if now - tm <= 0.28]
                    if (now - ts) >= 0.45 and len(recent) >= 8 and (max(recent) - min(recent)) < 0.7:
                        break
                    if abs(a - target) < 1.0:
                        break
                    dl = lib.g4_16dof_now_ns() + 180_000_000
                    lib.g4_16dof_set_servo(h, bus, jid, target, 25.0, current_a, dl)
                    time.sleep(0.015)
                lib.g4_16dof_release(h, bus, jid)
                time.sleep(0.06)
            # 柔和回初始位
            tr = time.monotonic()
            while time.monotonic() - tr < 1.2:
                s = read_all()[jid]
                if abs(float(s.angle_deg) - q0) < 0.8:
                    break
                dl = lib.g4_16dof_now_ns() + 180_000_000
                lib.g4_16dof_set_servo(h, bus, jid, q0, 30.0, current_a, dl)
                time.sleep(0.015)
            lib.g4_16dof_release(h, bus, jid)
            time.sleep(0.06)
            out[jid] = {"min_deg": extrema[0], "max_deg": extrema[1], "span_deg": extrema[1] - extrema[0]}
            print(f"  J{jid:02d} | min={extrema[0]:+7.2f}° max={extrema[1]:+7.2f}° | span={extrema[1]-extrema[0]:6.2f}°")
        return out
    finally:
        lib.g4_16dof_close(h)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--mode", choices=("manual", "auto"), default="manual")
    ap.add_argument("--duration", type=float, default=45.0)
    ap.add_argument("--current", type=float, default=0.35)
    ap.add_argument("--out-json", default="")
    args = ap.parse_args()

    raw = run_manual(args.port, args.duration) if args.mode == "manual" else run_auto(args.port, current_a=args.current)
    rows = compute_anatomical_rom(raw)
    print("\n=== 16-DOF 实测 ROM 与闭链解剖角换算对照表（vs 手册 05/08） ===")
    for r in rows:
        dip = ""
        if "linked_dip_span_deg" in r:
            dip = f" | 联动DIP={r['linked_dip_span_deg']:5.1f}° (手册 {r['linked_dip_brochure_deg']:.0f}°)"
        print(
            f"J{r['id']:02d} {r['label']:12s} | 电机行程={r['motor_span_deg']:6.1f}° [{r['motor_min_deg']:+6.1f},{r['motor_max_deg']:+6.1f}]"
            f" | 解剖角={r['anatomical_span_deg']:5.1f}° (手册 {r['brochure_deg']:.0f}°){dip}"
        )
    if args.out_json:
        Path(args.out_json).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out_json).write_text(json.dumps({"mode": args.mode, "raw": raw, "rows": rows}, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
