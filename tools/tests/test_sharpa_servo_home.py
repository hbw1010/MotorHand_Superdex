"""双端回零离线回归。替身进程只读写临时目录并监听回环 UDP。"""
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import signal
import sys
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ve33_sharpa_service as service

_FAKE_BINARY = r'''#!/usr/bin/env python3
import json, pathlib, signal, socket, sys, time
base = pathlib.Path(__file__).parent
mode = sys.argv[1]
def arg(key):
    return sys.argv[sys.argv.index(key) + 1]
(base/"argv").write_text(json.dumps(sys.argv[1:]))
if mode == "inspect":
    print((base/"identity").read_text())
    sys.exit(0)
result = (base/"result").read_text()
def reject(code=20):
    print("Sharpa启动预检未通过，本次未使能或回零，Sharpa SDK报告报警: code=1281(0x0501), joints=[3]", flush=True)
    sys.exit(code)
if result in ("preflight", "unknown-error"):
    reject(20 if result == "preflight" else 1)
if result == "preflight-after-start":
    print("MOTORHAND_DUAL_HOME_STARTED", flush=True)
    reject()
if result == "preflight-on-abort":
    signal.signal(signal.SIGTERM, lambda *_: reject())
    (base/"ready").touch()
    time.sleep(10)
if mode != "servo-home":
    signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", int(arg("--control-port"))))
        s.settimeout(5)
        real = "--simulation" not in sys.argv and not mode.startswith("sim")
        if real:
            frame = json.loads((base/"identity").read_text())
            frame.update(enabled=True, simulated=False, glove_model=arg("--glove-model"))
            packet = json.dumps(frame).encode()
            receiver = ("127.0.0.1", int(arg("--curves-port")))
            s.sendto(packet, receiver)
        (base/"ready").touch()
        if result == "preflight-after-frame":
            time.sleep(.15)
            reject()
        # 与真实控制器一样持续发送状态，过期反馈用例单独固定首帧。
        if real and not (base/"single-frame").exists():
            s.settimeout(.02)
            deadline = time.monotonic() + 10
            while True:
                try:
                    command = s.recv(256)
                    break
                except socket.timeout:
                    if time.monotonic() >= deadline:
                        raise
                    s.sendto(packet, receiver)
        else:
            command = s.recv(256)
        (base/"command").write_bytes(command)
        if command != b"servo_home":
            sys.exit(0)
        if (base/"ignore-home").exists():
            time.sleep(20)
        print("MOTORHAND_DUAL_HOME_STARTED", flush=True)
(base/"homing").touch()
result = (base/"result").read_text()
if result == "wait":
    time.sleep(20)
if result != "missing":
    print("MOTORHAND_DUAL_HOME_OK", flush=True)
sys.exit(1 if result == "error" else 0)
'''


class ServoHomeTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.binary = self.root / "test-controller"
        self.binary.write_text(_FAKE_BINARY)
        self.binary.chmod(0o700)
        (self.root / "result").write_text("ok")
        self.zero = self.root / "zero.json"
        self.zero.write_text(json.dumps({"zero_deg": {str(i): i * 0.5 for i in range(1, 17)}}))
        paths = patch.multiple(service, SHARPA_ROOT=self.root, RECORDINGS_DIR=self.root / "recordings")
        paths.start()
        self.addCleanup(paths.stop)
        network = patch.object(service, "_ensure_sharpa_subnet", return_value=True)
        network.start()
        self.addCleanup(network.stop)
        ports = patch.object(service.SharpaManager, "_auto_connect_glove_port", return_value="test-glove")
        ports.start()
        self.addCleanup(ports.stop)
        self.mgr = service.SharpaManager(robot="sharpa", hand_model="16dof", glove_port="test-glove",
                                         zero_path=self.zero, binary_override=self.binary)
        self.addCleanup(self.mgr.stop)

    def inspect(self, robot="sharpa"):
        identity = dict(robot=robot, serial="test-right", firmware="3.0.10", hand="right",
                        enabled=False, fault=False, position_rad=[0.] * service.ROBOT_META[robot]["dof"])
        (self.root / "identity").write_text(json.dumps(identity))
        self.mgr.inspect(identity["serial"], firmware=identity["firmware"], hand="right", robot=robot,
                         pn=service.ROBOT_META[robot]["expected_pn_right"])

    def request(self, **kwargs):
        st = self.mgr.status()
        payload = dict(action="servo_home", execute=True, target="dual", robot=st["robot"],
                       hand=st["hand"], serial=st["serial"], glove_model=st["hand_model"],
                       glove_port=st["glove_port"], pid=st["pid"])
        payload.update(kwargs)
        return self.mgr.servo_home(payload)

    def wait_until(self, predicate):
        deadline = time.monotonic() + 3.
        while not predicate() and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertTrue(predicate())

    def test_unverified_or_stale_identity_cannot_move_robot(self):
        self.assertEqual(self.mgr.status()["servo_home_target"], "glove")
        with patch.object(self.mgr, "_servo_home_glove", return_value={"ok": True}) as home:
            self.assertTrue(self.mgr.servo_home({"action": "servo_home"})["ok"])
            home.assert_called_once()
        self.inspect()
        self.assertEqual(self.mgr.status()["servo_home_target"], "dual")
        for change in ({"serial": "other"}, {"robot": "wuji"}, {"hand": "left"},
                       {"glove_model": "12dof"}, {"execute": False}, {"execute": "true"},
                       {"target": "glove"}, {"glove_port": "other"}, {"pid": 12345}):
            with self.assertRaises(ValueError):
                self.request(**change)
        with self.assertRaises(ValueError):
            self.mgr.servo_home({"action": "servo_home"})
        self.assertFalse((self.root / "homing").exists())

    def test_idle_uses_verified_device_and_saved_zero(self):
        for robot in ("sharpa", "wuji"):
            with self.subTest(robot=robot):
                self.inspect(robot)
                result = self.request()
                self.assertEqual(result["mode"], "dual")
                self.assertIn("灵巧手已失能，手套已卸力", result["message"])
                args = json.loads((self.root / "argv").read_text())
                self.assertEqual(args[0], "servo-home")
                self.assertIn("--execute", args)
                for option, value in (("--serial", "test-right"), ("--approved-firmware", "3.0.10"),
                                      ("--hand", "right"), ("--glove-model", "16dof")):
                    self.assertEqual(args[args.index(option) + 1], value)
                self.assertEqual("--expected-pn" in args, robot == "sharpa")
                mapping = json.loads(Path(args[args.index("--mapping") + 1]).read_text())
                self.assertEqual(mapping["motors"]["16"]["zero_deg"], 8.)
                self.assertFalse(self.mgr.status()["servo_home_busy"])

    def test_missing_calibration_is_not_silently_replaced(self):
        self.inspect()
        self.zero.write_text('{"zero_deg":{"1":1.0}}')
        with self.assertRaises((RuntimeError, ValueError)):
            self.request()
        self.assertFalse((self.root / "homing").exists())

    def test_live_session_uses_existing_process_and_ack(self):
        self.inspect()
        self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.wait_until(lambda: self.mgr.status()["frame"] is not None)
        self.assertEqual(self.request()["mode"], "dual")
        self.assertEqual((self.root / "command").read_text(), "servo_home")
        self.assertEqual(json.loads((self.root / "argv").read_text())[0], "force-linear")
        self.assertFalse(self.mgr.is_running())
        self.assertFalse(self.mgr.status()["frame"]["enabled"])

    def test_live_session_requires_complete_calibration(self):
        self.inspect()
        self.zero.write_text('{"zero_deg":{"1":1.0}}')
        with self.assertRaises(ValueError):
            self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.assertFalse(self.mgr.is_running())

    def test_sharpa_preflight_preserves_alarm_without_uncertain_stop(self):
        self.inspect()
        (self.root / "result").write_text("preflight")
        self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.wait_until(lambda: self.mgr.status()["last_error"] is not None)
        st = self.mgr.status()
        self.assertEqual(st["exit_code"], 20)
        self.assertIn("0x0501", st["last_error"])
        self.assertIn("joints=[3]", st["last_error"])
        self.assertNotIn("卸力", st["last_error"])
        self.assertFalse(st["device_connected"])
        self.assertEqual(st["servo_home_target"], "blocked")
        self.mgr.stop()
        self.assertNotIn(service.UNCONFIRMED_STOP, self.mgr.status()["last_error"])

    def test_only_current_idle_preflight_request_gets_error_flag(self):
        self.inspect()
        (self.root / "result").write_text("preflight")
        with self.assertRaisesRegex(RuntimeError, "0x0501") as rejected:
            self.request()
        st = self.mgr.status()
        reply = service._control_error_reply(rejected.exception, st)
        self.assertIs(reply["preflight_rejected"], True)
        self.assertNotIn(service.UNCONFIRMED_STOP, reply["error"])
        self.assertNotIn("preflight_rejected", service._control_error_reply(ValueError("另一次请求"), st))

    def test_ordinary_exit_or_started_output_remains_unconfirmed(self):
        for robot, outcome in (("sharpa", "unknown-error"), ("sharpa", "preflight-after-start"),
                               ("wuji", "preflight")):
            with self.subTest(robot=robot, outcome=outcome):
                self.inspect(robot)
                (self.root / "result").write_text(outcome)
                with self.assertRaisesRegex(RuntimeError, service.UNCONFIRMED_STOP) as failed:
                    self.request()
                reply = service._control_error_reply(failed.exception, self.mgr.status())
                self.assertNotIn("preflight_rejected", reply)

    def test_active_frame_and_emergency_override_preflight_code(self):
        for result in ("preflight-after-frame", "preflight-on-abort"):
            with self.subTest(result=result):
                self.inspect()
                (self.root / "ready").unlink(missing_ok=True)
                (self.root / "result").write_text(result)
                self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
                self.wait_until((self.root / "ready").exists)
                if result == "preflight-on-abort":
                    self.mgr.stop(emergency=True)
                else:
                    self.wait_until(lambda: self.mgr.status()["last_error"] is not None)
                    self.mgr.stop()
                self.assertEqual(self.mgr.status()["exit_code"], 20)
                self.assertIn(service.UNCONFIRMED_STOP, self.mgr.status()["last_error"])

    def test_lost_home_request_stops_teleop(self):
        self.inspect()
        (self.root / "ignore-home").touch()
        self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.wait_until(lambda: self.mgr.status()["frame"] is not None)
        with self.assertRaisesRegex(RuntimeError, "未确认"):
            self.request()
        self.assertFalse(self.mgr.is_running())
        self.assertFalse((self.root / "homing").exists())

    def test_send_failure_stops_teleop(self):
        self.inspect()
        self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.wait_until(lambda: self.mgr.status()["frame"] is not None)
        with patch.object(service.socket, "socket", side_effect=OSError("发送失败")):
            with self.assertRaisesRegex(RuntimeError, "未确认"):
                self.request()
        self.assertFalse(self.mgr.is_running())

    def test_missing_real_telemetry_requests_disable_without_homing(self):
        self.inspect()
        (self.root / "single-frame").touch()
        self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.wait_until((self.root / "ready").exists)
        self.wait_until(lambda: not self.mgr.is_running())
        self.assertIn("未确认", self.mgr.status()["last_error"])
        self.assertFalse((self.root / "command").exists())

    def test_stale_telemetry_or_fault_never_issues_home(self):
        self.inspect()
        (self.root / "single-frame").touch()
        self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.wait_until(lambda: self.mgr.status()["frame"] is not None)
        with self.mgr._lock:
            self.mgr._latest_frame_ts -= 5.
        with self.assertRaises(ValueError):
            self.request()
        with self.mgr._lock:
            self.mgr._latest_frame_ts = time.monotonic()
            self.mgr._latest_frame["fault"] = True
        with self.assertRaises(ValueError):
            self.request()
        self.mgr.stop()
        self.assertFalse((self.root / "homing").exists())

    def test_teleop_simulation_keeps_glove_only_and_never_reopens_robot(self):
        self.inspect()
        self.mgr.start(dict(mode="sim-teleop"))
        self.wait_until((self.root / "ready").exists)
        self.assertEqual(self.mgr.status()["servo_home_target"], "glove")
        self.assertEqual(self.request(target="glove")["mode"], "session_stop")
        self.assertFalse((self.root / "homing").exists())
        self.assertEqual(json.loads((self.root / "argv").read_text())[0], "sim-teleop")

    def test_idle_home_timeout_stops_controller(self):
        self.inspect()
        (self.root / "result").write_text("wait")
        with patch.object(service, "DUAL_HOME_TIMEOUT_S", .2):
            with self.assertRaisesRegex(RuntimeError, "超时.*失能.*未确认.*现场检查"):
                self.request()
        self.assertFalse(self.mgr.is_running())
        self.assertFalse(self.mgr.status()["servo_home_busy"])

    def test_wrong_inspected_serial_or_simulated_identity_is_rejected(self):
        self.inspect()
        with self.assertRaisesRegex(RuntimeError, "身份"):
            self.mgr.inspect("another", hand="right")
        identity = json.loads((self.root / "identity").read_text())
        identity["serial"] = "SIM-SHARPA-RIGHT"
        (self.root / "identity").write_text(json.dumps(identity))
        with self.assertRaisesRegex(RuntimeError, "身份"):
            self.mgr.inspect(identity["serial"], hand="right")
        self.assertNotEqual(self.mgr.status()["servo_home_target"], "dual")
        self.assertFalse((self.root / "homing").exists())

    def test_simulation_never_uses_last_hardware_identity(self):
        self.inspect()
        trajectory = self.root / "motion.jsonl"
        trajectory.touch()
        self.mgr.start(dict(mode="takeover", trajectory=str(trajectory), simulation=True, fake_glove=True))
        self.assertTrue(self.mgr.status()["running_simulated"])
        self.assertNotEqual(self.mgr.status()["servo_home_target"], "dual")
        with self.assertRaises(ValueError):
            self.request()
        self.assertFalse((self.root / "homing").exists())
        self.mgr.stop()
        self.assertNotEqual(self.mgr.status()["servo_home_target"], "dual")

    def test_dual_requires_both_marker_and_exit_zero(self):
        self.inspect()
        self.assertTrue(self.request()["ok"])
        for outcome in ("missing", "error"):
            with self.subTest(outcome=outcome):
                self.inspect()
                (self.root / "result").write_text(outcome)
                with self.assertRaisesRegex(RuntimeError, "失能.*未确认.*现场检查"):
                    self.request()
                st = self.mgr.status()
                self.assertFalse(st["servo_home_busy"])
                self.assertTrue(st["last_error"])
                self.assertEqual(st["servo_home_target"], "blocked")

    def test_stop_interrupts_home_and_repeat_is_rejected(self):
        self.inspect()
        (self.root / "result").write_text("wait")
        with ThreadPoolExecutor(max_workers=1) as pool:
            first = pool.submit(self.request)
            self.wait_until((self.root / "homing").exists)
            self.assertTrue(self.mgr.status()["servo_home_busy"])
            with self.assertRaises(ValueError):
                self.request()
            with self.assertRaises(ValueError):
                self.mgr.start(dict(mode="sim"))
            self.mgr.stop()
            with self.assertRaises(RuntimeError):
                first.result(timeout=2)
        self.assertFalse(self.mgr.status()["servo_home_busy"])
        self.assertFalse(self.mgr.is_running())

    def test_emergency_stops_without_sending_normal_stop_first(self):
        self.inspect()
        self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.wait_until((self.root / "ready").exists)
        proc = self.mgr._proc
        with patch.object(proc, "send_signal", wraps=proc.send_signal) as send, \
                patch.object(service.socket, "socket") as udp:
            self.mgr.stop(emergency=True)
            send.assert_called_once_with(signal.SIGTERM)
            udp.assert_not_called()
        self.assertFalse((self.root / "command").exists())
        self.assertIn(service.UNCONFIRMED_STOP, self.mgr.status()["last_error"])

    def test_normal_stop_keeps_graceful_path(self):
        self.inspect()
        self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.wait_until((self.root / "ready").exists)
        proc = self.mgr._proc
        with patch.object(proc, "send_signal", wraps=proc.send_signal) as send, \
                patch.object(service.socket, "socket") as udp:
            self.mgr.stop()
            send.assert_called_once_with(signal.SIGINT)
            udp.return_value.__enter__.return_value.sendto.assert_called_once()
        self.assertEqual(proc.returncode, 0)

    def test_emergency_can_interrupt_pending_normal_stop(self):
        self.inspect()
        self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.wait_until((self.root / "ready").exists)
        proc = self.mgr._proc
        with patch.object(self.mgr, "_stopping", True), patch.object(service.socket, "socket") as udp:
            self.mgr.stop(emergency=True)
            self.assertEqual(proc.wait(timeout=1.), -signal.SIGTERM)
            udp.assert_not_called()

    def test_stop_during_live_home_never_sends_graceful_stop(self):
        self.inspect()
        self.mgr.start(dict(mode="force-linear", serial="test-right", execute=True))
        self.wait_until(lambda: self.mgr.status()["frame"] is not None)
        (self.root / "result").write_text("wait")
        proc = self.mgr._proc
        with ThreadPoolExecutor(max_workers=1) as pool:
            first = pool.submit(self.request)
            self.wait_until((self.root / "homing").exists)
            with patch.object(proc, "send_signal", wraps=proc.send_signal) as send, \
                    patch.object(service.socket, "socket") as udp:
                self.mgr.stop()
                send.assert_called_once_with(signal.SIGTERM)
                udp.assert_not_called()
            with self.assertRaisesRegex(RuntimeError, "失能.*未确认"):
                first.result(timeout=2)


if __name__ == "__main__":
    unittest.main()
