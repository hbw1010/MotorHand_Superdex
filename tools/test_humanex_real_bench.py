#!/usr/bin/env python3
"""HUMANEX 16-DOF 实机安全场景基准测试（零猛撞、软限幅、看门狗保护）。

实测内容：
1. 16 轴真实 MIT 闭环控制通信性能（100 Hz 默认力控 & 150 Hz 上限，各 8 s，含实时相电流与线圈温度）；
2. 单轴安全小幅阶跃机电响应时间（指令发出 -> 电流/力矩建立与运动起动，代表轴 J05/J06/J07/J13）；
3. 单轴 20 次微幅（6°）伺服往返重复定位精度（±3σ 与极差，含角度与指尖等效 mm）；
4. 宿主通信中断 200 ms 看门狗自动软卸力保护实测验证。

安全护栏：
- 所有指令严格相对各轴上电初始角（start_deg），绝不盲发 0°；
- 任意轴位移超过 ±18°、线圈温度 ≥ 55℃ 或出现电机错误码立即全轴软卸力中止；
- 每次命令均附带 220 ms C++ 底层看门狗截止时间，异常退出自动失能。
"""
from __future__ import annotations

import argparse
import ctypes
import math
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SHIM_16_PATH = ROOT / "hardware/encos_g4_gateway_16dof/build/libg4_shim_16dof.so"

# 各测试代表轴的安全内收方向（远离零位硬限位，仅做 4°~6° 微幅运动）
# J05/J07 屈伸为 +deg，J06 屈伸为 -deg，J13 侧摆为 ±deg
SAFE_TEST_AXES: list[tuple[int, str, float, float]] = [
    (5, "J05 食指MCP屈伸", +1.0, 0.085),   # 约 85 mm 等效指尖力臂
    (6, "J06 食指PIP/DIP", -1.0, 0.045),   # 约 45 mm 远端力臂
    (7, "J07 中指MCP屈伸", +1.0, 0.095),   # 约 95 mm 等效指尖力臂
    (13, "J13 食指侧摆",   -1.0, 0.085),   # 约 85 mm 侧摆力臂
]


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
    lib.g4_16dof_close.argtypes = [ctypes.c_void_p]
    lib.g4_16dof_now_ns.restype = ctypes.c_int64
    lib.g4_16dof_transport_lost.argtypes = [ctypes.c_void_p]
    lib.g4_16dof_transport_lost.restype = ctypes.c_int
    lib.g4_16dof_snapshots.argtypes = [ctypes.c_void_p, ctypes.POINTER(G4Joint), ctypes.c_int]
    lib.g4_16dof_snapshots.restype = ctypes.c_int
    lib.g4_16dof_set_mit.argtypes = [
        ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_int64,
    ]
    lib.g4_16dof_set_mit_batch.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(ctypes.c_float), ctypes.c_int, ctypes.c_int64
    ]
    lib.g4_16dof_set_mit_batch.restype = ctypes.c_int
    lib.g4_16dof_set_servo.argtypes = [
        ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_int64,
    ]
    lib.g4_16dof_set_disabled_mask.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    lib.g4_16dof_release.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32]
    lib.g4_16dof_release_count.argtypes = [ctypes.c_void_p]
    lib.g4_16dof_release_count.restype = ctypes.c_uint64
    return lib


class SafeBench:
    def __init__(self, lib: ctypes.CDLL, port: str, hz: int = 150):
        self.lib = lib
        self.h = lib.g4_16dof_open(port.encode("utf-8"), 921600, hz)
        if not self.h:
            raise RuntimeError(f"无法打开 16-DOF 网关 {port}")
        self._buf = (G4Joint * 48)()
        time.sleep(0.5)
        self.start_deg: dict[int, float] = {}
        self.disabled_ids: set[int] = set()
        snap = self.read_map()
        if len(snap) < 16:
            self.close()
            raise RuntimeError(f"仅发现 {len(snap)}/16 轴在线，为安全起见中止实机测试")
        # 零力矩探测 1 帧 Type-1 状态以提前发现带固件报警的轴并自动禁用出力
        probe = (ctypes.c_float * (16 * 5))()
        for mid, j in snap.items():
            self.start_deg[mid] = float(j.angle_deg)
            probe[(mid - 1) * 5] = float(j.angle_deg)
        lib.g4_16dof_set_mit_batch(self.h, probe, 16, lib.g4_16dof_now_ns() + 80_000_000)
        time.sleep(0.04)
        snap = self.read_map()
        mask = 0
        for mid, j in snap.items():
            if j.error != 0 or j.temp_c >= 55.0:
                self.disabled_ids.add(mid)
                mask |= (1 << (mid - 1))
                print(f"  [安全预检] J{mid:02d} 检测到预存报警/高温 (err={j.error}, temp={j.temp_c:.1f}℃)，已自动禁用该轴出力")
        if mask:
            lib.g4_16dof_set_disabled_mask(self.h, mask)
        self.release_all()

    def read_map(self) -> dict[int, G4Joint]:
        n = self.lib.g4_16dof_snapshots(self.h, self._buf, 48)
        out: dict[int, G4Joint] = {}
        for i in range(n):
            j = self._buf[i]
            if 1 <= j.id <= 16 and j.valid:
                out[int(j.id)] = G4Joint.from_buffer_copy(j)
        return out

    def check_safety(self, snap: dict[int, G4Joint]) -> None:
        if self.lib.g4_16dof_transport_lost(self.h):
            raise RuntimeError("串口通信断开，安全中止")
        for mid, j in snap.items():
            if mid in self.disabled_ids:
                continue
            if j.error != 0:
                raise RuntimeError(f"J{mid:02d} 运行中出现新错误码 {j.error}")
            if j.temp_c >= 55.0:
                raise RuntimeError(f"J{mid:02d} 线圈温度 {j.temp_c:.1f}℃ >= 55℃，安全中止")
            if mid in self.start_deg and abs(float(j.angle_deg) - self.start_deg[mid]) > 18.0:
                raise RuntimeError(
                    f"J{mid:02d} 位移超出安全保护窗（Δ={abs(j.angle_deg - self.start_deg[mid]):.1f}° > 18°）"
                )

    def release_all(self) -> None:
        if not self.h:
            return
        for mid in range(1, 17):
            self.lib.g4_16dof_release(self.h, 0, mid)
        time.sleep(0.08)

    def close(self) -> None:
        if self.h:
            try:
                self.release_all()
            finally:
                self.lib.g4_16dof_close(self.h)
                self.h = None


def test_mit_closed_loop(port: str, control_hz: int, duration_s: float) -> None:
    """Test 1: 真实 16 轴同步 MIT 闭环通信频率、帧间隔抖动、相电流与线圈温度。"""
    lib = load_shim()
    bench = SafeBench(lib, port, hz=150)
    try:
        snap0 = bench.read_map()
        start_samples = {mid: int(j.samples) for mid, j in snap0.items()}
        last_rx = {mid: int(j.received_ns) for mid, j in snap0.items()}
        gaps_ms: list[float] = []
        currents_abs: list[float] = []
        temps: dict[int, float] = {}

        cmds = (ctypes.c_float * (16 * 5))()
        for mid in range(1, 17):
            off = (mid - 1) * 5
            cmds[off + 0] = bench.start_deg[mid]
            cmds[off + 1] = 15.0  # 柔顺保持刚度 Kp=15（零位不猛动）
            cmds[off + 2] = 0.5   # 阻尼 Kd=0.5
            cmds[off + 3] = 0.0
            cmds[off + 4] = 0.0

        dt = 1.0 / float(control_hz)
        t0 = time.perf_counter()
        next_tick = t0
        tx_ok = 0
        tx_total = 0
        while True:
            now = time.perf_counter()
            if now - t0 >= duration_s:
                break
            if now >= next_tick:
                deadline_ns = lib.g4_16dof_now_ns() + 220_000_000
                rc = lib.g4_16dof_set_mit_batch(bench.h, cmds, 16, deadline_ns)
                tx_total += 1
                if rc > 0:
                    tx_ok += 1
                next_tick += dt
            snap = bench.read_map()
            bench.check_safety(snap)
            for mid, j in snap.items():
                rx = int(j.received_ns)
                if rx > last_rx[mid]:
                    gaps_ms.append((rx - last_rx[mid]) / 1e6)
                    last_rx[mid] = rx
                if math.isfinite(j.current_a):
                    currents_abs.append(abs(float(j.current_a)))
                if j.temp_c > 1.0:
                    temps[mid] = float(j.temp_c)
            time.sleep(0.001)

        elapsed = time.perf_counter() - t0
        snap1 = bench.read_map()
        bench.release_all()

        hz_vals = [(int(snap1[m].samples) - start_samples[m]) / elapsed for m in range(1, 17)]
        g = np.asarray(gaps_ms, dtype=float)
        c = np.asarray(currents_abs, dtype=float)
        tx_fail = sum(int(snap1[m].tx_failures) for m in range(1, 17))
        max_board = max(snap1[m].max_board_gap_us for m in range(1, 17)) / 1e3
        t_vals = [temps[m] for m in sorted(temps)]

        print(f"\n=== Test 1: 真实 16 轴同步 MIT 力控闭环 ({control_hz} Hz 指令 / 150 Hz 底层, {elapsed:.2f}s) ===")
        print(f"  批指令提交成功: {tx_ok}/{tx_total} | tx_failures={tx_fail}")
        print(f"  16 轴实测回报频率: min={min(hz_vals):.2f} Hz, mean={sum(hz_vals)/len(hz_vals):.2f} Hz, max={max(hz_vals):.2f} Hz")
        print(f"  全轴反馈帧间隔: mean={g.mean():.2f} ms, P95={np.percentile(g,95):.2f} ms, P99={np.percentile(g,99):.2f} ms, max={g.max():.2f} ms (板端Max={max_board:.2f} ms)")
        print(f"  空载柔顺保持相电流 |I|: mean={c.mean():.4f} A, P95={np.percentile(c,95):.4f} A")
        if t_vals:
            print(f"  16 轴实时线圈温度: min={min(t_vals):.1f}℃, mean={sum(t_vals)/len(t_vals):.1f}℃, max={max(t_vals):.1f}℃")
    finally:
        bench.close()


def test_step_response_and_repeatability(port: str, repeats: int = 15) -> None:
    """Test 2 & 3: 单轴安全小幅 MIT 阶跃机电响应时间 + 20 次微幅伺服往返重复定位精度。"""
    lib = load_shim()
    bench = SafeBench(lib, port, hz=150)
    try:
        print(f"\n=== Test 2: 真实机电阶跃响应与相电流响应（每轴 {repeats} 次安全微阶跃，Δ=4° / Kp=30）===")
        for mid, label, sign, lever_m in SAFE_TEST_AXES:
            base = bench.start_deg[mid]
            target = base + sign * 4.0
            cur_rise_ms: list[float] = []
            mot_onset_ms: list[float] = []
            peak_curs: list[float] = []

            for _ in range(repeats):
                # 先柔顺回到基准角并稳态 160 ms
                t_settle = time.perf_counter() + 0.18
                while time.perf_counter() < t_settle:
                    dl = lib.g4_16dof_now_ns() + 220_000_000
                    lib.g4_16dof_set_mit(bench.h, 0, mid, base, 25.0, 0.6, 0.0, 0.0, dl)
                    bench.check_safety(bench.read_map())
                    time.sleep(0.004)

                snap_pre = bench.read_map()[mid]
                ang0 = float(snap_pre.angle_deg)
                cur0 = float(snap_pre.current_a)

                # 下发 4° 安全阻抗阶跃（等效瞬时目标力矩 ~2.1 N·m，低速柔顺不撞限位）
                t_step = time.perf_counter()
                dl = lib.g4_16dof_now_ns() + 220_000_000
                lib.g4_16dof_set_mit(bench.h, 0, mid, target, 30.0, 0.6, 0.0, 0.0, dl)

                trace: list[tuple[float, float, float]] = []
                while time.perf_counter() - t_step < 0.14:
                    dl = lib.g4_16dof_now_ns() + 220_000_000
                    lib.g4_16dof_set_mit(bench.h, 0, mid, target, 30.0, 0.6, 0.0, 0.0, dl)
                    snap = bench.read_map()
                    bench.check_safety(snap)
                    j = snap[mid]
                    trace.append(((time.perf_counter() - t_step) * 1000.0, float(j.current_a) - cur0, float(j.angle_deg) - ang0))
                    time.sleep(0.001)

                # 计算电流达到峰值的上升时间（t_90）与机械运动起动时间（位移达 0.3°）
                if trace:
                    abs_i = [abs(x[1]) for x in trace]
                    imax = max(abs_i)
                    peak_curs.append(imax)
                    if imax >= 0.03:
                        for dt_ms, di, _ in trace:
                            if abs(di) >= 0.9 * imax:
                                cur_rise_ms.append(dt_ms)
                                break
                    for dt_ms, _, da in trace:
                        if abs(da) >= 0.3:
                            mot_onset_ms.append(dt_ms)
                            break

            # 归位并释放
            t_back = time.perf_counter() + 0.25
            while time.perf_counter() < t_back:
                dl = lib.g4_16dof_now_ns() + 220_000_000
                lib.g4_16dof_set_mit(bench.h, 0, mid, base, 25.0, 0.6, 0.0, 0.0, dl)
                time.sleep(0.004)
            lib.g4_16dof_release(bench.h, 0, mid)
            time.sleep(0.06)

            cr = np.asarray(cur_rise_ms, dtype=float)
            mo = np.asarray(mot_onset_ms, dtype=float)
            pk = np.asarray(peak_curs, dtype=float)
            cr_s = f"mean={cr.mean():.2f} ms, P95={np.percentile(cr,95):.2f} ms" if cr.size else "N/A"
            mo_s = f"mean={mo.mean():.2f} ms, P95={np.percentile(mo,95):.2f} ms" if mo.size else "N/A"
            pk_cv = (pk.std() / pk.mean() * 100.0) if (pk.size and pk.mean() > 1e-4) else float("nan")
            print(f"  {label:14s}: 电流建立 t90 [{cr_s}] | 机械起动(0.3°) [{mo_s}] | 峰值电流 {pk.mean():.3f}±{pk.std():.3f} A (CV={pk_cv:.1f}%)")

        print("\n=== Test 3: 真实微幅伺服重复定位精度（20 次往返 Δ=6°, spd=35 rpm, 限流 0.5 A）===")
        for mid, label, sign, lever_m in SAFE_TEST_AXES:
            base = bench.start_deg[mid]
            target = base + sign * 6.0
            pos_target: list[float] = []
            pos_home: list[float] = []
            for _ in range(20):
                # 去目标点
                t_end = time.perf_counter() + 0.26
                while time.perf_counter() < t_end:
                    dl = lib.g4_16dof_now_ns() + 220_000_000
                    lib.g4_16dof_set_servo(bench.h, 0, mid, target, 35.0, 0.5, dl)
                    bench.check_safety(bench.read_map())
                    time.sleep(0.005)
                pos_target.append(float(bench.read_map()[mid].angle_deg))
                # 回起点
                t_end = time.perf_counter() + 0.26
                while time.perf_counter() < t_end:
                    dl = lib.g4_16dof_now_ns() + 220_000_000
                    lib.g4_16dof_set_servo(bench.h, 0, mid, base, 35.0, 0.5, dl)
                    bench.check_safety(bench.read_map())
                    time.sleep(0.005)
                pos_home.append(float(bench.read_map()[mid].angle_deg))

            lib.g4_16dof_release(bench.h, 0, mid)
            time.sleep(0.06)

            pt = np.asarray(pos_target, dtype=float)
            ph = np.asarray(pos_home, dtype=float)
            sigma3_deg = float(max(pt.std(ddof=1), ph.std(ddof=1)) * 3.0)
            span_deg = float(max(pt.max() - pt.min(), ph.max() - ph.min()))
            err_mean_deg = float(abs(pt.mean() - target))
            tip_mm = math.radians(sigma3_deg) * lever_m * 1000.0
            print(
                f"  {label:14s}: 重复性 ±3σ = ±{sigma3_deg:.3f}° (等效指尖 ±{tip_mm:.3f} mm) | "
                f"20次极差 = {span_deg:.3f}° | 目标稳态偏差 = {err_mean_deg:.3f}°"
            )

        print("\n=== Test 4: 通信中断看门狗自动软卸力保护实测（设定 TTL = 200 ms）===")
        rel0 = int(lib.g4_16dof_release_count(bench.h))
        t_arm = time.perf_counter()
        dl = lib.g4_16dof_now_ns() + 200_000_000
        lib.g4_16dof_set_mit(bench.h, 0, 5, bench.start_deg[5], 15.0, 0.5, 0.0, 0.0, dl)
        # 故意不再续约，等待 C++ 看门狗自动软卸力
        disarm_ms = None
        while time.perf_counter() - t_arm < 0.6:
            if int(lib.g4_16dof_release_count(bench.h)) > rel0:
                disarm_ms = (time.perf_counter() - t_arm) * 1000.0
                break
            time.sleep(0.001)
        snap_end = bench.read_map()
        temps_end = [float(j.temp_c) for j in snap_end.values() if j.temp_c > 1.0]
        print(f"  看门狗自动软卸力触发耗时: {disarm_ms:.1f} ms (目标 200 ms, release_count {rel0} -> {int(lib.g4_16dof_release_count(bench.h))})")
        if temps_end:
            print(f"  全测试结束后线圈温度: min={min(temps_end):.1f}℃, mean={sum(temps_end)/len(temps_end):.1f}℃, max={max(temps_end):.1f}℃")
    finally:
        bench.close()


def main() -> int:
    parser = argparse.ArgumentParser(description="HUMANEX 16-DOF 实机安全场景综合测试")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    args = parser.parse_args()

    test_mit_closed_loop(args.port, control_hz=100, duration_s=8.0)
    test_mit_closed_loop(args.port, control_hz=150, duration_s=8.0)
    test_step_response_and_repeatability(args.port, repeats=15)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
