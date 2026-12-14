#!/usr/bin/env python3
"""分指逐步 16-DOF ROM 零力矩采集工具（每步仅聚焦当前手指，自动换算闭链解剖角并累加保存）。"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import measure_humanex_rom as rom

FINGER_AXES: dict[str, list[int]] = {
    "thumb":  [1, 2, 3, 4],
    "index":  [5, 6, 13],
    "middle": [7, 8, 14],
    "ring":   [9, 10, 15],
    "pinky":  [11, 12, 16],
}


def capture_finger(port: str, finger: str, duration_s: float, wait_s: float = 90.0) -> dict[int, dict]:
    axes = FINGER_AXES[finger]
    lib = rom.load_shim()
    h = lib.g4_16dof_open_reader(port.encode("utf-8"))
    if not h:
        raise RuntimeError(f"无法打开 16-DOF 网关 {port}")
    buf = (rom.G4Joint * 48)()
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            n = lib.g4_16dof_snapshots(h, buf, 48)
            if sum(1 for i in range(n) if buf[i].valid and 1 <= buf[i].id <= 16) >= 16:
                break
            time.sleep(0.05)
        time.sleep(0.25)

        base: dict[int, float] = {}
        n = lib.g4_16dof_snapshots(h, buf, 48)
        for i in range(n):
            j = buf[i]
            if j.valid and int(j.id) in axes:
                base[int(j.id)] = float(j.angle_deg)
        mins, maxs = dict(base), dict(base)

        print(f"[{finger.upper()}] 零力矩就绪（轴 {axes}）：检测到当前手指任一轴活动 ≥ 3° 即开始 {duration_s:.0f}s 采集...")
        tw = time.monotonic()
        started = False
        while time.monotonic() - tw < wait_s:
            n = lib.g4_16dof_snapshots(h, buf, 48)
            for i in range(n):
                j = buf[i]
                jid = int(j.id)
                if j.valid and jid in axes:
                    a = float(j.angle_deg)
                    mins[jid] = min(mins[jid], a)
                    maxs[jid] = max(maxs[jid], a)
                    if abs(a - base[jid]) >= 3.0:
                        started = True
            if started:
                break
            time.sleep(0.01)

        if not started:
            print("  [超时] 未检测到活动。")
        else:
            print(f"[{finger.upper()}] 检测到活动！正在采集 {duration_s:.0f}s ...")
            ts = time.monotonic()
            while time.monotonic() - ts < duration_s:
                n = lib.g4_16dof_snapshots(h, buf, 48)
                for i in range(n):
                    j = buf[i]
                    jid = int(j.id)
                    if j.valid and jid in axes:
                        a = float(j.angle_deg)
                        mins[jid] = min(mins[jid], a)
                        maxs[jid] = max(maxs[jid], a)
                time.sleep(0.008)

        return {
            jid: {"min_deg": mins[jid], "max_deg": maxs[jid], "span_deg": maxs[jid] - mins[jid]}
            for jid in axes
        }
    finally:
        lib.g4_16dof_close(h)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--finger", required=True, choices=tuple(FINGER_AXES))
    ap.add_argument("--duration", type=float, default=12.0)
    ap.add_argument("--store", required=True)
    args = ap.parse_args()

    store_path = Path(args.store)
    data = json.loads(store_path.read_text(encoding="utf-8")) if store_path.is_file() else {"raw": {}}
    raw = {int(k): v for k, v in data.get("raw", {}).items()}
    step_raw = capture_finger(args.port, args.finger, args.duration)
    raw.update(step_raw)

    rows = rom.compute_anatomical_rom(raw)
    step_rows = [r for r in rows if r["id"] in FINGER_AXES[args.finger]]
    print(f"\n=== {args.finger.upper()} 实测结果（vs 手册 05/08） ===")
    for r in step_rows:
        dip = ""
        if "linked_dip_span_deg" in r:
            dip = f" | 联动DIP={r['linked_dip_span_deg']:5.1f}° (手册 {r['linked_dip_brochure_deg']:.0f}°)"
        print(
            f"J{r['id']:02d} {r['label']:12s} | 电机行程={r['motor_span_deg']:6.1f}° [{r['motor_min_deg']:+6.1f},{r['motor_max_deg']:+6.1f}]"
            f" | 闭链解剖角={r['anatomical_span_deg']:5.1f}° (手册 {r['brochure_deg']:.0f}°){dip}"
        )

    store_path.parent.mkdir(parents=True, exist_ok=True)
    store_path.write_text(json.dumps({"raw": {str(k): v for k, v in sorted(raw.items())}, "rows": rows}, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
