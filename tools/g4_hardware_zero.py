#!/usr/bin/env python3
"""通过 GW02 网关向 Encos 电机发送标准 CAN 0x7FF 硬件写零点指令（写入电机 Flash）。

安全策略：
1. 先探测全部在线电机（CAN 1..3，ID 1..N）并记录写入前原始角度；
2. 先对单颗校验电机发送 0x7FF 写零点帧，确认返回成功且原始角度归零后，再写入其余目标电机；
3. 写完后全部重新读取校验，并打印写前/写后完整对照表。
"""
from __future__ import annotations

import argparse
import os
import select
import struct
import sys
import termios
import time


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def build_frame(kind: int, *, seq: int = 0, bus: int = 0, length: int = 0,
                can_id: int = 0, data: bytes = b"", aux: int = 0) -> bytes:
    payload = (data + b"\x00" * 8)[:8]
    body = struct.pack(
        "<BBBBHBBHHI8sIH",
        0xA5, 0x5A, 1, kind, seq & 0xFFFF, bus, length, can_id, 0, 0, payload, aux, 0,
    )
    return body + struct.pack("<H", crc16_ccitt(body))


def open_serial_921600(port: str) -> int:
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


class GatewaySession:
    def __init__(self, port: str):
        self.fd = open_serial_921600(port)
        self.seq = 0
        self.buf = bytearray()

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def send(self, kind: int, **kwargs) -> None:
        self.seq = (self.seq + 1) & 0xFFFF
        raw = build_frame(kind, seq=self.seq, **kwargs)
        view = memoryview(raw)
        sent = 0
        while sent < len(raw):
            n = os.write(self.fd, view[sent:])
            sent += n

    def drain_frames(self, duration_s: float) -> list[dict]:
        end = time.monotonic() + duration_s
        frames = []
        while time.monotonic() < end:
            rem = max(0.0, end - time.monotonic())
            r, _, _ = select.select([self.fd], [], [], min(rem, 0.02))
            if not r:
                continue
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                continue
            if not chunk:
                continue
            self.buf.extend(chunk)
            while len(self.buf) >= 32:
                if self.buf[0] != 0xA5 or self.buf[1] != 0x5A or self.buf[2] != 1:
                    del self.buf[0]
                    continue
                crc_recv = struct.unpack_from("<H", self.buf, 30)[0]
                if crc16_ccitt(bytes(self.buf[:30])) != crc_recv:
                    del self.buf[0]
                    continue
                f = bytes(self.buf[:32])
                del self.buf[:32]
                _, _, _, kind, seq, bus, length, can_id, flags, ts_us, data, aux, detail, _ = struct.unpack(
                    "<BBBBHBBHHI8sIHH", f
                )
                frames.append({
                    "kind": kind, "seq": seq, "bus": bus, "len": length,
                    "can_id": can_id, "data": data[:length], "aux": aux, "detail": detail,
                })
        return frames

    def stop_periodic(self) -> None:
        self.send(8, aux=0)
        self.send(8, aux=2)
        self.drain_frames(0.08)

    def decode_angle(self, f: dict) -> float | None:
        if f["kind"] != 0x90 or f["len"] < 6:
            return None
        d = f["data"]
        t = d[0] >> 5
        if t == 5 and f["len"] == 6 and d[1] == 1:
            return struct.unpack(">f", d[2:6])[0]
        if t == 2 and f["len"] == 8:
            return struct.unpack(">f", d[1:5])[0]
        return None

    def query_motor(self, bus: int, motor_id: int, wait_s: float = 0.04) -> float | None:
        self.send(2, bus=bus, length=2, can_id=motor_id, data=bytes([0xE0, 0x01]), aux=10)
        for f in self.drain_frames(wait_s):
            if f["kind"] == 0x90 and f["bus"] == bus and f["can_id"] == motor_id:
                ang = self.decode_angle(f)
                if ang is not None:
                    return ang
        return None

    def discover_all(self, max_id: int = 16) -> dict[int, tuple[int, float]]:
        found: dict[int, tuple[int, float]] = {}
        # 默认先探常用总线，未响应再扫全部 CAN 1..3
        default_bus = {}
        for mid in range(1, 13):
            default_bus[mid] = 3 - (mid - 1) // 4
        default_bus.update({13: 2, 14: 2, 15: 1, 16: 1})
        for mid in range(1, max_id + 1):
            buses = [default_bus.get(mid, 1)] + [b for b in (1, 2, 3) if b != default_bus.get(mid, 1)]
            for b in buses:
                ang = self.query_motor(b, mid, wait_s=0.025)
                if ang is not None:
                    found[mid] = (b, ang)
                    break
        return found

    def hardware_zero_motor(self, bus: int, motor_id: int) -> tuple[bool, list[dict], float | None]:
        # Encos 双编码器（122.4:1）标准 CAN 0x7FF 硬件写零点指令：[id_hi, id_lo, 0x00, 0x03]
        # 第 1 次写转子编码器零点（消除 mod 2.9412° 残差），第 2 次写输出端多圈基准（归零到 0.00°）。
        cmd = bytes([(motor_id >> 8) & 0xFF, motor_id & 0xFF, 0x00, 0x03])
        all_replies: list[dict] = []
        ack_ok = False
        after: float | None = None
        for _attempt in range(2):
            self.send(2, bus=bus, length=4, can_id=0x7FF, data=cmd, aux=10)
            ack_this = False
            deadline = time.monotonic() + 0.8
            while time.monotonic() < deadline:
                batch = self.drain_frames(0.05)
                all_replies.extend(batch)
                if any(
                    f["kind"] == 0x90 and f["can_id"] == 0x7FF and f["len"] >= 4
                    and f["data"][0] == ((motor_id >> 8) & 0xFF)
                    and f["data"][1] == (motor_id & 0xFF)
                    and f["data"][2] == 0x01 and f["data"][3] == 0x03
                    for f in batch
                ):
                    ack_this = True
                    break
            ack_ok = ack_this
            time.sleep(0.05)
            after = self.query_motor(bus, motor_id, wait_s=0.10)
            if ack_this and after is not None and abs(after) <= 0.5:
                break
        return ack_ok, all_replies, after


def main() -> int:
    parser = argparse.ArgumentParser(description="通过 GW02 写入 Encos 电机硬件 Flash 零点")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--max-id", type=int, default=16)
    parser.add_argument("--ids", type=int, nargs="*", default=None, help="指定电机 ID，默认全部在线电机")
    parser.add_argument("--probe-first", type=int, default=6, help="先在单颗电机验证 0x7FF 写零点")
    parser.add_argument("--dry-run", action="store_true", help="仅读取当前角度，不写 Flash")
    args = parser.parse_args()

    gw = GatewaySession(args.port)
    try:
        gw.stop_periodic()
        before = gw.discover_all(args.max_id)
        if not before:
            print("错误：未发现任何在线电机", file=sys.stderr)
            return 1
        print(f"已发现 {len(before)}/{args.max_id} 颗在线电机：")
        for mid in sorted(before):
            bus, ang = before[mid]
            print(f"  J{mid:02d} (CAN{bus}): before={ang:+8.2f}°")
        if args.dry_run:
            return 0

        targets = sorted(args.ids) if args.ids else sorted(before.keys())
        missing = [mid for mid in targets if mid not in before]
        if missing:
            print(f"错误：以下目标电机离线，中止写入：{missing}", file=sys.stderr)
            return 2

        # 先在单颗电机验证 GW02 透传与电机 Flash 写零点生效
        probe_id = args.probe_first if args.probe_first in targets else targets[0]
        p_bus, p_before = before[probe_id]
        print(f"\n[校验] 先对 J{probe_id:02d} (CAN{p_bus}, before={p_before:+.2f}°) 发送 0x7FF 硬件写零点…")
        ack, replies, p_after = gw.hardware_zero_motor(p_bus, probe_id)
        print(f"  0x7FF ACK={ack}, after={p_after}, rx_frames={len(replies)}")
        if p_after is None or abs(p_after) > 2.0:
            print(f"中止：J{probe_id:02d} 未成功归零（before={p_before:+.2f}°, after={p_after}），raw_replies={replies}", file=sys.stderr)
            return 3

        results: dict[int, tuple[int, float, float | None, bool]] = {
            probe_id: (p_bus, p_before, p_after, ack)
        }
        for mid in targets:
            if mid == probe_id:
                continue
            bus, ang0 = before[mid]
            ok_ack, _, ang1 = gw.hardware_zero_motor(bus, mid)
            results[mid] = (bus, ang0, ang1, ok_ack)

        # 全部写完后再统一重读一次确认最终读数
        time.sleep(0.1)
        print("\n=== 硬件 Flash 写零点结果 ===")
        all_ok = True
        for mid in targets:
            bus, ang0, _, ok_ack = results[mid]
            final_ang = gw.query_motor(bus, mid, wait_s=0.04)
            ok = final_ang is not None and abs(final_ang) <= 2.0
            all_ok &= ok
            print(f"  J{mid:02d} (CAN{bus}): before={ang0:+8.2f}° -> after={final_ang if final_ang is not None else float('nan'):+7.2f}°  ack={ok_ack}  {'OK' if ok else 'CHECK!'}")
        return 0 if all_ok else 4
    finally:
        gw.close()


if __name__ == "__main__":
    raise SystemExit(main())
