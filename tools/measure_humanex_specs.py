#!/usr/bin/env python3
"""HUMANEX 16-DOF 力反馈手套只读实机规格测量工具（零出力、安全只读）。

测量项目（对应产品手册 05/07/08 页待补充实测指标）：
1. 实际通信频率、各轴采样抖动（P50/P95/P99/Max）与丢包统计（经 libg4_shim_16dof.so 150 Hz 满载只读轮询）；
2. 单轴问答 RTT 与全 16 轴三路 CAN 并发往返时延（GW02 32B 原生帧直接实测）；
3. 可选交互式 16 轴机械/穿戴活动范围（ROM）极值采集（--rom-s 30）。
"""
from __future__ import annotations

import argparse
import ctypes
import math
import os
from pathlib import Path
import select
import struct
import sys
import termios
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SHIM_16_PATH = ROOT / "hardware/encos_g4_gateway_16dof/build/libg4_shim_16dof.so"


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


def _load_shim() -> ctypes.CDLL:
    lib = ctypes.CDLL(str(SHIM_16_PATH))
    lib.g4_16dof_joint_size.restype = ctypes.c_uint32
    assert lib.g4_16dof_joint_size() == ctypes.sizeof(G4Joint), "G4Joint ABI mismatch"
    lib.g4_16dof_open_reader.argtypes = [ctypes.c_char_p]
    lib.g4_16dof_open_reader.restype = ctypes.c_void_p
    lib.g4_16dof_close.argtypes = [ctypes.c_void_p]
    lib.g4_16dof_snapshots.argtypes = [ctypes.c_void_p, ctypes.POINTER(G4Joint), ctypes.c_int]
    lib.g4_16dof_snapshots.restype = ctypes.c_int
    lib.g4_16dof_now_ns.restype = ctypes.c_int64
    return lib


def _crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def _build_gw_frame(kind: int, *, seq: int, bus: int = 0, length: int = 0,
                    can_id: int = 0, data: bytes = b"", aux: int = 0) -> bytes:
    payload = (data + b"\x00" * 8)[:8]
    body = struct.pack(
        "<BBBBHBBHHI8sIH",
        0xA5, 0x5A, 1, kind, seq & 0xFFFF, bus, length, can_id, 0, 0, payload, aux, 0,
    )
    return body + struct.pack("<H", _crc16_ccitt(body))


def _open_serial(port: str) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)) | termios.CS8 | termios.CLOCAL | termios.CREAD
    attrs[3] = 0
    attrs[4] = termios.B921600
    attrs[5] = termios.B921600
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def _write_all(fd: int, data: bytes) -> None:
    view = memoryview(data)
    sent = 0
    while sent < len(data):
        try:
            n = os.write(fd, view[sent:])
            sent += n
        except BlockingIOError:
            select.select([], [fd], [], 0.05)


def measure_streaming_rate(port: str, duration_s: float) -> dict[int, int]:
    """通过官方 C 驱动（150 Hz 只读模式）连续测量 16 轴实际通信频率与间隔抖动。"""
    lib = _load_shim()
    handle = lib.g4_16dof_open_reader(port.encode("utf-8"))
    if not handle:
        raise RuntimeError(f"无法打开 16-DOF 网关 {port}")
    buf = (G4Joint * 48)()
    try:
        # 预热 0.6s 等待 16 轴拓扑收敛
        time.sleep(0.6)
        n0 = lib.g4_16dof_snapshots(handle, buf, 48)
        t_start = time.perf_counter()
        start_samples: dict[int, int] = {}
        bus_map: dict[int, int] = {}
        last_rx_ns: dict[int, int] = {}
        gaps_ms: dict[int, list[float]] = {i: [] for i in range(1, 17)}
        ages_ms: list[float] = []
        for i in range(n0):
            j = buf[i]
            if 1 <= j.id <= 16 and j.valid:
                start_samples[j.id] = int(j.samples)
                bus_map[j.id] = int(j.bus)
                last_rx_ns[j.id] = int(j.received_ns)

        end_t = t_start + duration_s
        while time.perf_counter() < end_t:
            now_ns = lib.g4_16dof_now_ns()
            n = lib.g4_16dof_snapshots(handle, buf, 48)
            for i in range(n):
                j = buf[i]
                if 1 <= j.id <= 16 and j.valid:
                    bus_map[j.id] = int(j.bus)
                    rx = int(j.received_ns)
                    prev = last_rx_ns.get(j.id)
                    if prev is not None and rx > prev:
                        gaps_ms[j.id].append((rx - prev) / 1e6)
                    if rx > 0:
                        last_rx_ns[j.id] = rx
                        if now_ns >= rx:
                            ages_ms.append((now_ns - rx) / 1e6)
            time.sleep(0.001)

        elapsed = time.perf_counter() - t_start
        n1 = lib.g4_16dof_snapshots(handle, buf, 48)
        final: dict[int, G4Joint] = {}
        for i in range(n1):
            j = buf[i]
            if 1 <= j.id <= 16:
                final[j.id] = G4Joint.from_buffer_copy(j)

        print(f"\n=== 1. 实机 150 Hz 满载通信频率测试（时长 {elapsed:.2f}s，纯只读零出力）===")
        hz_list = []
        all_gaps: list[float] = []
        tx_fail_total = 0
        for mid in range(1, 17):
            j = final.get(mid)
            if j is None or not j.valid:
                print(f"  J{mid:02d}: OFFLINE")
                continue
            ds = int(j.samples) - start_samples.get(mid, 0)
            meas_hz = ds / elapsed
            hz_list.append(meas_hz)
            tx_fail_total += int(j.tx_failures)
            g = np.asarray(gaps_ms[mid], dtype=float)
            all_gaps.extend(gaps_ms[mid])
            p95 = float(np.percentile(g, 95)) if g.size else float("nan")
            p99 = float(np.percentile(g, 99)) if g.size else float("nan")
            gmax = float(g.max()) if g.size else float("nan")
            print(
                f"  J{mid:02d} (CAN{j.bus}): 实测={meas_hz:6.2f} Hz (驱动报 {j.hz:5.1f} Hz) | "
                f"间隔 P95={p95:5.2f} ms P99={p99:5.2f} ms Max={gmax:5.2f} ms | "
                f"板端MaxGap={j.max_board_gap_us/1e3:5.2f} ms | 温度={j.temp_c:4.1f}℃ | 角度={j.angle_deg:+7.2f}°"
            )
        if hz_list:
            ag = np.asarray(all_gaps, dtype=float)
            aa = np.asarray(ages_ms, dtype=float)
            print(
                f"\n  [汇总] 在线轴={len(hz_list)}/16 | 16轴实测频率: "
                f"min={min(hz_list):.2f} Hz, mean={sum(hz_list)/len(hz_list):.2f} Hz, max={max(hz_list):.2f} Hz"
            )
            if ag.size:
                print(
                    f"  [间隔] 全轴帧间隔: mean={ag.mean():.2f} ms, "
                    f"P95={np.percentile(ag, 95):.2f} ms, P99={np.percentile(ag, 99):.2f} ms, max={ag.max():.2f} ms"
                )
            if aa.size:
                print(
                    f"  [新鲜度] 快照采样年龄: mean={aa.mean():.2f} ms, P95={np.percentile(aa, 95):.2f} ms | tx_failures={tx_fail_total}"
                )
        return bus_map
    finally:
        lib.g4_16dof_close(handle)


def measure_rtt(port: str, bus_map: dict[int, int], batches: int) -> None:
    """直接经 GW02 32B 线协议测单轴问答 RTT 与全 16 轴并发往返 RTT（纯只读查询 0xE0 0x01）。"""
    ids = sorted(mid for mid in range(1, 17) if mid in bus_map)
    if not ids:
        print("\n=== 2. RTT 测试跳过（无在线电机）===")
        return
    fd = _open_serial(port)
    seq = 0
    rx_buf = bytearray()

    def recv_frames(timeout_s: float) -> list[tuple[int, int]]:
        out: list[tuple[int, int]] = []
        r, _, _ = select.select([fd], [], [], max(0.0, timeout_s))
        if not r:
            return out
        try:
            chunk = os.read(fd, 8192)
        except BlockingIOError:
            return out
        if not chunk:
            return out
        rx_buf.extend(chunk)
        while len(rx_buf) >= 32:
            if rx_buf[0] != 0xA5 or rx_buf[1] != 0x5A or rx_buf[2] != 1:
                del rx_buf[0]
                continue
            crc_recv = struct.unpack_from("<H", rx_buf, 30)[0]
            if _crc16_ccitt(bytes(rx_buf[:30])) != crc_recv:
                del rx_buf[0]
                continue
            kind = rx_buf[3]
            bus = rx_buf[6]
            can_id = struct.unpack_from("<H", rx_buf, 8)[0]
            del rx_buf[:32]
            if kind == 0x90:
                out.append((bus, can_id))
        return out

    try:
        # 关闭板端周期轮询
        seq += 1
        _write_all(fd, _build_gw_frame(3, seq=seq, aux=2))
        time.sleep(0.05)
        while recv_frames(0.01):
            pass

        # A) 单轴问答 RTT（对每轴测 10 次）
        single_rtts: list[float] = []
        single_sent = 0
        for mid in ids:
            bus = bus_map[mid]
            for _ in range(10):
                seq += 1
                frame = _build_gw_frame(2, seq=seq, bus=bus, length=2, can_id=mid, data=bytes([0xE0, 0x01]), aux=10)
                t0 = time.perf_counter()
                _write_all(fd, frame)
                single_sent += 1
                deadline = t0 + 0.03
                while time.perf_counter() < deadline:
                    got = recv_frames(deadline - time.perf_counter())
                    if any(cid == mid for _, cid in got):
                        single_rtts.append((time.perf_counter() - t0) * 1000.0)
                        break

        # B) 全 16 轴并发批次 RTT（一次批发出全部在线轴，记录首帧到齐与全 16 轴收齐耗时）
        batch_full_rtts: list[float] = []
        batch_first_rtts: list[float] = []
        total_sent = 0
        total_recv = 0
        for _ in range(batches):
            pkt = bytearray()
            for mid in ids:
                seq += 1
                pkt.extend(_build_gw_frame(2, seq=seq, bus=bus_map[mid], length=2, can_id=mid, data=bytes([0xE0, 0x01]), aux=10))
            seen: set[int] = set()
            t0 = time.perf_counter()
            _write_all(fd, bytes(pkt))
            total_sent += len(ids)
            deadline = t0 + 0.03
            first_t = None
            while len(seen) < len(ids) and time.perf_counter() < deadline:
                got = recv_frames(deadline - time.perf_counter())
                if got:
                    now = time.perf_counter()
                    for _, cid in got:
                        if cid in bus_map:
                            seen.add(cid)
                    if first_t is None and seen:
                        first_t = (now - t0) * 1000.0
            total_recv += len(seen)
            if first_t is not None:
                batch_first_rtts.append(first_t)
            if len(seen) == len(ids):
                batch_full_rtts.append((time.perf_counter() - t0) * 1000.0)

        print(f"\n=== 2. 端到端通信往返时延 RTT 实测（单轴 {single_sent} 次 + 全 {len(ids)} 轴并发 {batches} 轮）===")
        if single_rtts:
            s = np.asarray(single_rtts)
            print(
                f"  单轴问答 RTT ({len(s)}/{single_sent}): "
                f"min={s.min():.2f} ms, mean={s.mean():.2f} ms, P95={np.percentile(s, 95):.2f} ms, P99={np.percentile(s, 99):.2f} ms, max={s.max():.2f} ms"
            )
        if batch_full_rtts:
            b = np.asarray(batch_full_rtts)
            f = np.asarray(batch_first_rtts)
            loss = (1.0 - total_recv / max(1, total_sent)) * 100.0
            print(
                f"  全 {len(ids)} 轴并发全收齐 RTT ({len(b)}/{batches} 轮全齐, 总帧收发 {total_recv}/{total_sent}, 丢包率 {loss:.3f}%):\n"
                f"    首帧返回: mean={f.mean():.2f} ms, P95={np.percentile(f, 95):.2f} ms\n"
                f"    16轴全齐: min={b.min():.2f} ms, mean={b.mean():.2f} ms, P95={np.percentile(b, 95):.2f} ms, P99={np.percentile(b, 99):.2f} ms, max={b.max():.2f} ms"
            )
    finally:
        os.close(fd)


def measure_rom(port: str, duration_s: float) -> None:
    """交互式只读 16 轴极值采集：在指定时间内手工逐指活动到机械极限并打印每轴行程。"""
    lib = _load_shim()
    handle = lib.g4_16dof_open_reader(port.encode("utf-8"))
    if not handle:
        raise RuntimeError(f"无法打开 16-DOF 网关 {port}")
    buf = (G4Joint * 48)()
    try:
        time.sleep(0.5)
        mins: dict[int, float] = {}
        maxs: dict[int, float] = {}
        print(f"\n=== 3. 16 轴实测可动行程采集（{duration_s:.0f}s，请逐指缓慢屈伸与侧摆至极限）===")
        end_t = time.perf_counter() + duration_s
        while time.perf_counter() < end_t:
            n = lib.g4_16dof_snapshots(handle, buf, 48)
            for i in range(n):
                j = buf[i]
                if 1 <= j.id <= 16 and j.valid and math.isfinite(j.angle_deg):
                    ang = float(j.angle_deg)
                    mins[j.id] = min(mins.get(j.id, ang), ang)
                    maxs[j.id] = max(maxs.get(j.id, ang), ang)
            time.sleep(0.01)
        for mid in range(1, 17):
            if mid in mins:
                print(f"  J{mid:02d}: min={mins[mid]:+7.2f}°  max={maxs[mid]:+7.2f}°  span={maxs[mid]-mins[mid]:6.2f}°")
    finally:
        lib.g4_16dof_close(handle)


def main() -> int:
    parser = argparse.ArgumentParser(description="HUMANEX 16-DOF 通信频率、RTT 与 ROM 只读实测脚本")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--rate-s", type=float, default=15.0, help="150 Hz 满载频率测试时长（秒）")
    parser.add_argument("--rtt-batches", type=int, default=200, help="全 16 轴并发 RTT 测频轮数")
    parser.add_argument("--rom-s", type=float, default=0.0, help="可选：交互式 16 轴 ROM 采集时长（秒，0 表示跳过）")
    args = parser.parse_args()

    bus_map = measure_streaming_rate(args.port, args.rate_s)
    if args.rtt_batches > 0:
        measure_rtt(args.port, bus_map, args.rtt_batches)
    if args.rom_s > 0:
        measure_rom(args.port, args.rom_s)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
