"""16-DOF G4 网关驱动（encos_g4_gateway_16dof / libg4_shim_16dof.so）伪串口单元测试。

验证 v0.5.0 协议与 Linux 实时优化：
1. 16 轴 ABI（g4_16dof_axis_count == 16）与 <=150 Hz 串口带宽上限钳位；
2. 全 16 轴分布在 CAN 1..3（永不发出 bus > 3）且支持任意非默认 CAN 1..3 拓扑动态发现；
3. g4_16dof_renew_mit_batch 16 轴批量下发（正常续期、过期拒绝、轴数错误拒绝）；
4. 伪串口断开时 g4_16dof_transport_lost 及时置位。
"""
from __future__ import annotations

import ctypes
import errno
import math
import os
from pathlib import Path
import pty
import select
import struct
import sys
import termios
import threading
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from motorhand.g4_types import G4Joint

LIB16_PATH = ROOT / "hardware/encos_g4_gateway_16dof/build/libg4_shim_16dof.so"


def _crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def _build_rx_frame(bus: int, motor_id: int, angle_deg: float, cur_a: float = 0.0, ts_us: int = 1000) -> bytes:
    """构造 32 字节 GatewayWireFrame (kind=0x90, type=2 位置+电流反馈负载)。"""
    cur_i16 = max(-32768, min(32767, int(round(cur_a * 100.0))))
    payload = bytearray(8)
    payload[0] = (2 << 5) | 0  # type=2, err=0
    struct.pack_into(">f", payload, 1, float(angle_deg))
    struct.pack_into(">h", payload, 5, cur_i16)
    payload[7] = 65  # motor temp
    frame = bytearray(32)
    # header[2], version, kind, sequence(H), bus(B), len(B), can_id(H), flags(H), ts(I), data[8], aux(I), detail(H), crc(H)
    struct.pack_into(
        "<BBBBHBBHHI8sIH",
        frame,
        0,
        0xA5, 0x5A, 1, 0x90,
        0,
        bus, 8,
        motor_id, 0,
        ts_us & 0xFFFFFFFF,
        bytes(payload),
        0, 0,
    )
    struct.pack_into("<H", frame, 30, _crc16(bytes(frame[:30])))
    return bytes(frame)


class FakeGateway16:
    """在 PTY 上模拟 16 轴 GW02 网关，刻意采用与默认不同的 CAN 1..3 拓扑测试自动发现。"""

    def __init__(self, topology: dict[int, int], angles_deg: dict[int, float] | None = None):
        self.topology = dict(topology)
        self.angles_deg = dict(angles_deg) if angles_deg is not None else {}
        self.master_fd, self.slave_fd = pty.openpty()
        attrs = termios.tcgetattr(self.slave_fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB)) | termios.CS8 | termios.CLOCAL | termios.CREAD
        attrs[3] = 0
        termios.tcsetattr(self.slave_fd, termios.TCSANOW, attrs)
        self.slave_path = os.ttyname(self.slave_fd)
        self.stop_event = threading.Event()
        self.seen_buses: set[int] = set()
        self.seen_poll_controls: list[int] = []
        self.mit_frames: dict[int, int] = {}
        self.servo_frames: dict[int, list[tuple[float, float, float]]] = {}
        self.follow_servo = False
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        buf = bytearray()
        while not self.stop_event.is_set():
            r, _, _ = select.select([self.master_fd], [], [], 0.02)
            if not r:
                continue
            try:
                chunk = os.read(self.master_fd, 4096)
            except OSError as exc:
                if exc.errno in (errno.EIO, errno.EBADF):
                    break
                continue
            if not chunk:
                break
            buf.extend(chunk)
            while len(buf) >= 32:
                idx = buf.find(b"\xA5\x5A")
                if idx < 0:
                    buf.clear()
                    break
                if idx > 0:
                    del buf[:idx]
                if len(buf) < 32:
                    break
                pkt = bytes(buf[:32])
                del buf[:32]
                if pkt[2] != 1:
                    continue
                crc_got = struct.unpack_from("<H", pkt, 30)[0]
                if _crc16(pkt[:30]) != crc_got:
                    continue
                kind = pkt[3]
                bus = pkt[6]
                length = pkt[7]
                can_id = struct.unpack_from("<H", pkt, 8)[0]
                payload = pkt[16:24]
                aux = struct.unpack_from("<I", pkt, 24)[0]
                if kind == 8:  # GW_POLL_CONTROL
                    with self._lock:
                        self.seen_poll_controls.append(aux)
                    continue
                if kind != 2:  # GW_CAN_TX
                    continue
                with self._lock:
                    self.seen_buses.add(bus)
                    if length == 8 and (payload[0] >> 5) == 0:  # MIT frame
                        self.mit_frames[can_id] = self.mit_frames.get(can_id, 0) + 1
                    elif length == 8:
                        w = int.from_bytes(payload, "big")
                        if (w >> 61) == 1 and (w & 3) == 2:
                            pos_deg = struct.unpack(">f", ((w >> 29) & 0xFFFFFFFF).to_bytes(4, "big"))[0]
                            spd = ((w >> 14) & 0x7FFF) / 10.0
                            cur = ((w >> 2) & 0xFFF) / 10.0
                            self.servo_frames.setdefault(can_id, []).append((pos_deg, spd, cur))
                            if self.follow_servo and self.topology.get(can_id) == bus:
                                self.angles_deg[can_id] = pos_deg
                expected_bus = self.topology.get(can_id)
                if expected_bus == bus:
                    with self._lock:
                        angle_deg = self.angles_deg.get(can_id, (can_id - 8.5) * 3.0)
                    ts_us = int(time.monotonic() * 1_000_000) & 0xFFFFFFFF
                    reply = _build_rx_frame(bus, can_id, angle_deg, ts_us=ts_us)
                    try:
                        os.write(self.master_fd, reply)
                    except OSError:
                        break

    def disconnect_master(self) -> None:
        self.stop_event.set()
        self._thread.join(timeout=1.5)
        for fd_attr in ("master_fd", "slave_fd"):
            fd = getattr(self, fd_attr, None)
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
                setattr(self, fd_attr, None)


class G4Gateway16DofPtyTest(unittest.TestCase):
    def setUp(self) -> None:
        self.assertTrue(LIB16_PATH.is_file(), f"缺少 16-DOF shim: {LIB16_PATH}")
        self.lib = ctypes.CDLL(str(LIB16_PATH))
        self.lib.g4_16dof_joint_size.restype = ctypes.c_size_t
        self.lib.g4_16dof_axis_count.restype = ctypes.c_int
        self.lib.g4_16dof_open.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_uint]
        self.lib.g4_16dof_open.restype = ctypes.c_void_p
        self.lib.g4_16dof_open_reader.argtypes = [ctypes.c_char_p]
        self.lib.g4_16dof_open_reader.restype = ctypes.c_void_p
        self.lib.g4_16dof_close.argtypes = [ctypes.c_void_p]
        self.lib.g4_16dof_close.restype = None
        self.lib.g4_16dof_target_hz.argtypes = [ctypes.c_void_p]
        self.lib.g4_16dof_target_hz.restype = ctypes.c_uint
        self.lib.g4_16dof_snapshots_with_current_time.argtypes = [
            ctypes.c_void_p, ctypes.POINTER(G4Joint), ctypes.POINTER(ctypes.c_int64), ctypes.c_int,
        ]
        self.lib.g4_16dof_snapshots_with_current_time.restype = ctypes.c_int
        self.lib.g4_16dof_renew_mit_batch.argtypes = [
            ctypes.c_void_p, ctypes.POINTER(ctypes.c_float), ctypes.c_int, ctypes.c_int64, ctypes.c_int64,
        ]
        self.lib.g4_16dof_renew_mit_batch.restype = ctypes.c_int
        self.lib.g4_16dof_transport_lost.argtypes = [ctypes.c_void_p]
        self.lib.g4_16dof_transport_lost.restype = ctypes.c_int

    def test_16dof_cap_150hz_dynamic_can1_3_discovery_mit_batch_and_hotplug(self) -> None:
        self.assertEqual(self.lib.g4_16dof_joint_size(), ctypes.sizeof(G4Joint))
        self.assertEqual(self.lib.g4_16dof_axis_count(), 16)

        # 刻意采用非默认 CAN 1..3 拓扑（把 1..4 放到 CAN1，5..10 放到 CAN3，11..16 放到 CAN2）
        topology = {mid: (1 if mid <= 4 else (3 if mid <= 10 else 2)) for mid in range(1, 17)}
        fake = FakeGateway16(topology)
        handle = None
        try:
            # 请求 200 Hz，16-DOF v0.5.0 驱动必须自动钳位到 150 Hz
            handle = self.lib.g4_16dof_open(fake.slave_path.encode(), 921600, 200)
            self.assertTrue(handle)
            self.assertEqual(self.lib.g4_16dof_target_hz(handle), 150)

            buf = (G4Joint * 16)()
            times = (ctypes.c_int64 * 16)()
            deadline = time.monotonic() + 3.0
            online = 0
            while time.monotonic() < deadline:
                n = self.lib.g4_16dof_snapshots_with_current_time(handle, buf, times, 16)
                online = sum(1 for i in range(n) if buf[i].valid)
                if online == 16:
                    break
                time.sleep(0.02)
            self.assertEqual(online, 16, "非默认 CAN 1..3 拓扑下应自动发现全部 16 轴")

            with fake._lock:
                self.assertTrue(fake.seen_buses.issubset({1, 2, 3}), f"16-DOF 仅允许 CAN 1..3，实际 {fake.seen_buses}")
                self.assertIn(0, fake.seen_poll_controls, "应下发 PollControl(0) 停用 MCU 12 槽周期轮询")
                self.assertIn(2, fake.seen_poll_controls, "应下发 PollControl(2) 切到主机直发模式")

            for i in range(16):
                mid = buf[i].id
                self.assertEqual(buf[i].bus, topology[mid])
                expected_deg = (mid - 8.5) * 3.0
                self.assertAlmostEqual(buf[i].angle_deg, expected_deg, delta=0.15)
                self.assertGreater(times[i], 0)

            # 测试 16 轴 MIT 批量续期：正常通过、过期拒绝(0)、轴数错误拒绝(-1)
            cmds = (ctypes.c_float * (16 * 5))()
            for i in range(16):
                cmds[i * 5 + 0] = 0.0
                cmds[i * 5 + 1] = 0.0
                cmds[i * 5 + 2] = 0.0
                cmds[i * 5 + 3] = 0.0
                cmds[i * 5 + 4] = 0.05
            now_ns = time.monotonic_ns()
            first_deadline = now_ns + 150_000_000
            second_deadline = now_ns + 300_000_000
            self.assertEqual(self.lib.g4_16dof_renew_mit_batch(handle, cmds, 12, first_deadline, 0), -1)
            self.assertEqual(self.lib.g4_16dof_renew_mit_batch(handle, cmds, 16, now_ns - 1_000_000, 0), 0)
            self.assertEqual(self.lib.g4_16dof_renew_mit_batch(handle, cmds, 16, first_deadline, now_ns + 999), 0)
            self.assertEqual(self.lib.g4_16dof_renew_mit_batch(handle, cmds, 16, first_deadline, 0), 1)
            self.assertEqual(self.lib.g4_16dof_renew_mit_batch(handle, cmds, 16, second_deadline, first_deadline), 1)
            time.sleep(0.08)
            with fake._lock:
                self.assertGreaterEqual(len(fake.mit_frames), 16, f"应向全部 16 轴发出 MIT 帧，实际 {len(fake.mit_frames)}")

            # 断开伪串口，transport_lost 应置位
            self.assertEqual(self.lib.g4_16dof_transport_lost(handle), 0)
            fake.disconnect_master()
            lost_deadline = time.monotonic() + 2.0
            while time.monotonic() < lost_deadline and self.lib.g4_16dof_transport_lost(handle) == 0:
                time.sleep(0.02)
            self.assertEqual(self.lib.g4_16dof_transport_lost(handle), 1)
        finally:
            if handle:
                self.lib.g4_16dof_close(handle)
            fake.disconnect_master()

    def test_python_open_reader_16dof_and_load_zero_fallback(self) -> None:
        import json
        import tempfile
        import ve33_g4_view as view
        from motorhand.hand_profiles import get_hand_runtime

        rt = get_hand_runtime("16dof")
        mp = rt.load_mapping()
        axes = {m.motor_id: (m.model_joint, m) for m in mp.motors}

        # 标零缓存映射签名变更时应优雅降级为 None，而非抛异常阻断启动
        with tempfile.TemporaryDirectory() as td:
            zpath = Path(td) / "zero.json"
            bad_axes = view.mapping_identity(axes)
            bad_axes["13"][1] = -bad_axes["13"][1]
            zpath.write_text(json.dumps({"hand": "right", "axes": bad_axes, "zero_deg": {str(i): 0.0 for i in range(1, 17)}}))
            self.assertIsNone(view.load_zero(zpath, axes))

        # Python 回退读卡器 open_reader(..., hand_model="16dof") 应能读齐 16 轴
        topology = {mid: (3 if mid <= 4 else (2 if mid <= 8 or mid in (13, 14) else 1)) for mid in range(1, 17)}
        fake = FakeGateway16(topology)
        try:
            with view.open_reader(fake.slave_path, feedback_capable=False, hand_model="16dof") as read:
                deadline = time.monotonic() + 2.0
                snaps = {}
                while time.monotonic() < deadline:
                    snaps = read()
                    if len(snaps) == 16 and all(j.valid for j in snaps.values()):
                        break
                    time.sleep(0.02)
                self.assertEqual(len(snaps), 16)
        finally:
            fake.disconnect_master()

    def test_feedback_control_16dof_optional_local_impedance_kp(self) -> None:
        from motorhand.hand_profiles import get_hand_runtime

        rt = get_hand_runtime("16dof")
        mp = rt.load_mapping()
        axes = {m.motor_id: (m.model_joint, m) for m in mp.motors}
        ctrl = rt.create_feedback_control(axes)
        ctrl.set_local_impedance(10.0, 20.0)

        q = [0.2] * 16
        enc = [0.2] * 16
        reaction = [0.0] * 16
        reaction[4] = -1.2  # 食指 MCP 接触受阻
        sim = [0.2] * 16
        sim[4] = 0.14       # 仿真表面落后编码器 0.06 rad（接触压入）
        sampled = [0.2] * 16
        zero16 = [0.0] * 16

        t0 = 1_000_000_000
        st = None
        for k in range(30):
            now = t0 + k * 10_000_000
            stamps = [now - 2_000_000] * 16
            frame = [float(now - 3_000_000), float(now - 1_000_000), 1.0,
                     *reaction, *zero16, *sim, *sampled, *enc, 0.0]
            st = ctrl.step(now, q, enc, stamps, frame, True, 0)
            if st.need_send:
                ctrl.accepted()
        self.assertTrue(st.active)
        self.assertGreater(st.motor_kp[4], 1.0, "接触轴应输出驱动侧本地 Kp")
        self.assertEqual(st.motor_kp[0], 0.0, "自由空间轴本地 Kp 应为 0")
        self.assertAlmostEqual(st.motor_target_rad[4], 0.14, delta=1e-6)

    def test_native_loop_16dof_power_on_120deg_zero_unwrap(self) -> None:
        import tempfile
        from motorhand.hand_profiles import get_hand_runtime

        rt = get_hand_runtime("16dof")
        mp = rt.load_mapping()
        axes = {m.motor_id: (m.model_joint, m) for m in mp.motors}
        kin = rt.create_kinematics(mp)
        ctrl = rt.create_feedback_control(axes, "nominal-fingers")

        # 模拟上次保存的零位与真实物理姿态（J1/J2/J4/J8/J13 上电跳变 k×120°）
        saved_zero = [47.8, -47.9, -15.4, -35.5, -38.1, 2.3, -34.0, -35.0,
                      -30.1, -38.5, -34.1, 53.1, 53.9, -57.4, -54.3, -59.1]
        expected_k = [-1, 2, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0]
        true_model_deg = [5.0, 22.0, 10.0, 64.0, 15.0, 0.0, 10.0, 52.0,
                          12.0, 0.0, 10.0, 32.0, 0.5, 0.2, 0.1, -1.0]
        angles_deg = {}
        for i, m in enumerate(mp.motors):
            ratio = m.sign * m.scale
            angles_deg[m.motor_id] = saved_zero[i] + expected_k[i] * 120.0 + true_model_deg[i] / ratio

        topology = {mid: (3 if mid <= 4 else (2 if mid <= 8 or mid in (13, 14) else 1)) for mid in range(1, 17)}
        fake = FakeGateway16(topology, angles_deg=angles_deg)
        try:
            with tempfile.TemporaryDirectory() as td:
                link = rt.create_shared_link(Path(td) / "unwrap16.shm", len(kin.joint_names))
                loop = rt.create_native_loop(
                    kin, ctrl, link, fake.slave_path, axes, preserve_zero_on_reconnect=True
                )
                try:
                    loop.start(saved_zero)
                    deadline = time.monotonic() + 3.0
                    sample = None
                    while time.monotonic() < deadline:
                        batch = loop.samples(0, True)
                        if batch and batch[-1]["axis_status"].count(1) == 16:
                            sample = batch[-1]
                            break
                        time.sleep(0.02)
                    self.assertIsNotNone(sample, "16-DOF NativeLoop 未采齐在线帧")
                    self.assertEqual(list(sample["zero_unwrap_steps"]), expected_k)
                    for i in range(16):
                        self.assertAlmostEqual(
                            math.degrees(sample["encoder"][i]), true_model_deg[i], delta=0.05,
                            msg=f"J{i+1} 解卷绕还原角度误差超限",
                        )

                    # 模拟不断 USB、仅 24V 电源开关瞬时重启导致 J1(+120°), J2(-120°), J4(+120°) 跳变
                    with fake._lock:
                        fake.angles_deg[1] += 120.0
                        fake.angles_deg[2] -= 120.0
                        fake.angles_deg[4] += 120.0
                    expected_k2 = list(expected_k)
                    expected_k2[0] += 1
                    expected_k2[1] -= 1
                    expected_k2[3] += 1
                    deadline2 = time.monotonic() + 2.0
                    sample2 = None
                    while time.monotonic() < deadline2:
                        batch = loop.samples(0, True)
                        if batch and list(batch[-1]["zero_unwrap_steps"]) == expected_k2:
                            sample2 = batch[-1]
                            break
                        time.sleep(0.02)
                    self.assertIsNotNone(sample2, "不断 USB 仅 24V 重启的 ±120° 跳变未自动纠偏")
                    for i in range(16):
                        self.assertAlmostEqual(
                            math.degrees(sample2["encoder"][i]), true_model_deg[i], delta=0.05,
                            msg=f"24V 重启后 J{i+1} 还原角度误差超限",
                        )
                finally:
                    loop.close()
        finally:
            fake.disconnect_master()

    def test_native_loop_16dof_stop_feedback_servo_homes_within_2s(self) -> None:
        """验证停止力反馈后在 2s 内平滑伺服回零并自动卸力，且支持二次停止急停与区间外 120° 自愈。"""
        import tempfile

        sys.path.insert(0, str(ROOT / "tools"))
        from motorhand.hand_profiles import get_hand_runtime

        rt = get_hand_runtime("16dof")
        mp = rt.load_mapping()
        axes = {m.motor_id: (m.model_joint, m) for m in mp.motors}
        kin = rt.create_kinematics(mp)
        ctrl = rt.create_feedback_control(axes, "nominal-fingers")

        zero_deg = [0.0] * 16
        # 初始手指弯曲 45°（侧摆 10°）
        init_angles = {}
        for i, m in enumerate(mp.motors):
            sgn = m.sign * m.scale
            init_angles[m.motor_id] = (45.0 if i < 12 else 10.0) / sgn
        topology = {mid: (3 if mid <= 4 else (2 if mid <= 8 or mid in (13, 14) else 1)) for mid in range(1, 17)}
        fake = FakeGateway16(topology, angles_deg=init_angles)
        fake.follow_servo = True
        try:
            with tempfile.TemporaryDirectory() as td:
                link = rt.create_shared_link(Path(td) / "stophome16.shm", len(kin.joint_names))
                cfg = dict(rt.load_feedback_config())
                cfg["stop_home_duration_s"] = 0.8  # 加速单测验证平滑轨迹与超时卸力
                loop = rt.create_native_loop(
                    kin, ctrl, link, fake.slave_path, axes,
                    preserve_zero_on_reconnect=True, config=cfg,
                )
                try:
                    loop.start(zero_deg)
                    deadline = time.monotonic() + 3.0
                    while time.monotonic() < deadline:
                        batch = loop.samples(0, True)
                        if batch and batch[-1]["axis_status"].count(1) == 16:
                            break
                        time.sleep(0.02)
                    # 先启用力反馈再手动停止 -> 应自动进入伺服回零
                    link.command(True, 0, -1.0)
                    time.sleep(0.08)
                    with fake._lock:
                        fake.servo_frames.clear()
                    t_stop = time.monotonic()
                    link.command(False, 0, -1.0)
                    saw_homing = False
                    finished_at = None
                    while time.monotonic() - t_stop < 2.5:
                        batch = loop.samples(0, True)
                        if batch:
                            sh = bool(batch[-1].get("servo_homing"))
                            if sh:
                                saw_homing = True
                            elif saw_homing:
                                finished_at = time.monotonic() - t_stop
                                break
                        time.sleep(0.02)
                    self.assertTrue(saw_homing, "停止力反馈后未进入自动伺服回零状态")
                    self.assertIsNotNone(finished_at, "自动伺服回零未按期完成并卸力")
                    self.assertLessEqual(finished_at, 1.3, f"伺服回零耗时过长: {finished_at:.2f}s")
                    with fake._lock:
                        self.assertEqual(len(fake.servo_frames), 16, "未向全部 16 轴下发伺服回零指令")
                        for mid in range(1, 17):
                            self.assertAlmostEqual(fake.angles_deg[mid], 0.0, delta=2.5, msg=f"J{mid} 未回到零位")
                            # 验证平滑渐变（多步伺服目标而非单步突变）
                            self.assertGreaterEqual(len(fake.servo_frames[mid]), 5)
                            self.assertLessEqual(fake.servo_frames[mid][-1][2], 1.25)

                    # 回归验证：人手连续平滑握拳使 PIP 轴（J06/J08）弯到 120° 再松开，绝不应误触发 120° 自愈
                    for deg in list(range(0, 125, 10)) + list(range(110, -1, -10)):
                        with fake._lock:
                            fake.angles_deg[6] = -float(deg)
                            fake.angles_deg[8] = -float(deg)
                        time.sleep(0.025)
                    batch_smooth = loop.samples(0, True)
                    self.assertTrue(batch_smooth)
                    self.assertEqual(batch_smooth[-1]["zero_unwrap_steps"][5], 0, "J06 正常深握不应误触发 120° 解卷绕")
                    self.assertEqual(batch_smooth[-1]["zero_unwrap_steps"][7], 0, "J08 正常深握不应误触发 120° 解卷绕")

                    # 验证区间外 ±120° 零漏检自愈：即使分两步各跳 60° 避开单拍 85° 检测，
                    # J08（130° 行程，正向跳 +120° 落到 -120° 行程外）与 J12（90° 行程，负向跳 -120° 落到 +120° 行程外）均能自愈
                    with fake._lock:
                        fake.angles_deg[8] += 60.0
                        fake.angles_deg[12] -= 60.0
                    time.sleep(0.06)
                    with fake._lock:
                        fake.angles_deg[8] += 60.0   # 总跳变 +120°，enc=-120° 处于 [0°, 130°] 行程外
                        fake.angles_deg[12] -= 60.0  # 总跳变 -120°，enc=+120° 处于 [0°, 90°] 行程外
                    deadline_heal = time.monotonic() + 1.5
                    healed = False
                    while time.monotonic() < deadline_heal:
                        batch = loop.samples(0, True)
                        if batch and batch[-1]["zero_unwrap_steps"][7] == 1 and batch[-1]["zero_unwrap_steps"][11] == -1:
                            healed = True
                            break
                        time.sleep(0.02)
                    self.assertTrue(healed, "J08(+120°)/J12(-120°) 区间外卡死未能触发区间外自愈")

                    # 验证伺服回零期间二次停止（disarm）立即急停中断
                    with fake._lock:
                        fake.follow_servo = False
                        fake.angles_deg[5] = 60.0
                    link.command(True, 0, -1.0)
                    time.sleep(0.08)
                    link.command(False, 0, -1.0)
                    wait_start = time.monotonic()
                    while time.monotonic() - wait_start < 0.4:
                        batch = loop.samples(0, True)
                        if batch and batch[-1].get("servo_homing"):
                            break
                        time.sleep(0.01)
                    t_abort = time.monotonic()
                    link.disarm()
                    aborted = False
                    while time.monotonic() - t_abort < 0.3:
                        batch = loop.samples(0, True)
                        if batch and not batch[-1].get("servo_homing"):
                            aborted = True
                            break
                        time.sleep(0.01)
                    self.assertTrue(aborted, "二次停止急停未能立即中断伺服回零")

                    # 验证关闭力反馈待机状态下，直接点击全局「手动伺服回零」也能在 2s 内平滑回零并卸力
                    with fake._lock:
                        fake.follow_servo = True
                        fake.servo_frames.clear()
                        fake.angles_deg[5] = 40.0
                    t_manual = time.monotonic()
                    link.request_servo_home()
                    saw_manual = False
                    manual_done = False
                    while time.monotonic() - t_manual < 2.0:
                        batch = loop.samples(0, True)
                        if batch:
                            sh = bool(batch[-1].get("servo_homing"))
                            if sh:
                                saw_manual = True
                            elif saw_manual:
                                manual_done = True
                                break
                        time.sleep(0.02)
                    self.assertTrue(saw_manual and manual_done, "手动伺服回零按钮未能触发并完成回零")
                    with fake._lock:
                        self.assertAlmostEqual(fake.angles_deg[5], 0.0, delta=2.5)
                finally:
                    loop.close()
        finally:
            fake.disconnect_master()


if __name__ == "__main__":
    unittest.main()
