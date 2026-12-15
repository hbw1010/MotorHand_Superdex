"""第三页演示回归。所有设备、轨迹导出、UDP 和子进程均由替身提供。"""
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ve33_sharpa_service as service


class SharpaDemoWebTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.zero = self.root / "zero.json"
        self.zero.write_text(json.dumps({"zero_deg": {str(i): 0. for i in range(1, 17)}}))
        self.export = Mock(side_effect=lambda path, **kw: path.write_text("模拟轨迹"))
        self.mock(patch.object(service, "export_sharpa_demo_jsonl", self.export))
        self.mock(patch.multiple(service, SHARPA_ROOT=self.root, RECORDINGS_DIR=self.root))
        self.mock(patch.object(service, "_ensure_sharpa_subnet", side_effect=AssertionError("禁止配置现场网络")))
        self.mock(patch.object(service.SharpaManager, "_auto_connect_glove_port", side_effect=AssertionError("禁止扫描串口")))
        self.mock(patch.object(service.threading, "Thread"))
        self.mock(patch.object(service, "_free_udp_port", return_value=50000))
        self.sock = self.mock(patch.object(service.socket, "socket")).return_value
        self.proc = Mock(pid=77)
        self.proc.poll.return_value = None
        self.spawn = self.mock(patch.object(service.subprocess, "Popen", return_value=self.proc))
        self.mgr = service.SharpaManager(hand_model="16dof", robot="sharpa", glove_port="mock-port",
                                         zero_path=self.zero, binary_override=self.root / "controller")
        self.mgr.list_recordings = lambda: []
        self.real = dict(robot="sharpa", simulation=False, execute=True, hand="right", serial="TEST-SN",
                         firmware="3.0.10", pn="WaveSE-R-01", glove_model="16dof", glove_port="mock-port")

    def mock(self, p):
        self.addCleanup(p.stop)
        return p.start()

    def verified(self):
        info = dict(robot="sharpa", hand="right", serial="TEST-SN", firmware="3.0.10",
                    enabled=False, fault=False, position_rad=[0.] * 22)
        self.mgr._last_inspect = info
        self.mgr._apply_inspect_preview(info, robot="sharpa", hand="right", pn="WaveSE-R-01")

    def test_sharpa_sim_is_pure_even_when_port_exists(self):
        self.verified()
        with patch.dict(os.environ, {"MOTORHAND_GLOVE_PORT": "must-not-use"}):
            st = self.mgr.start_demo(robot="sharpa", simulation=True, fake_glove=False, execute=True)
        cmd = self.spawn.call_args.args[0]
        self.assertTrue(st["demo_running"] and st["demo_simulated"])
        self.assertIs(st["sharpa_demo_supported"], True)
        self.assertEqual(st["robot"], "sharpa")
        self.assertEqual(st["demo_stage"], "1/4 张手展开")
        self.assertNotIn("MOTORHAND_GLOVE_PORT", self.spawn.call_args.kwargs["env"])
        for opt in ("--simulation", "--fake-glove", "--loop"):
            self.assertIn(opt, cmd)
        for opt in ("--with-object", "--execute", "--serial", "--expected-pn", "--approved-firmware"):
            self.assertNotIn(opt, cmd)
        bridge = Mock()
        bridge.snapshot.side_effect = lambda **state: state
        self.mgr.attach_scene_bridge(bridge)
        scene = self.mgr.scene_snapshot()
        self.assertTrue(scene["demo_mode"] and scene["simulated"])
        self.assertFalse(scene["show_object"])
        self.assertEqual(cmd[1], "takeover")
        self.assertEqual(cmd[cmd.index("--glove-model") + 1], "16dof")
        self.assertIn("sharpa-demo", cmd[cmd.index("--trajectory") + 1])
        self.export.assert_called_once()
        self.assertFalse(st["sharpa_demo_real_ready"])

    def test_repeated_start_and_switch_do_not_replace_a_sharpa_demo(self):
        self.mgr.start_demo(robot="sharpa")
        with patch.object(self.mgr, "stop", side_effect=AssertionError("不得隐式中断演示")):
            for start in (
                    lambda: self.mgr.start_demo(robot="sharpa", replace_running=True),
                    lambda: self.mgr.start(dict(robot="wuji", mode="sim", replace_running=True)),
                    lambda: self.mgr.start(dict(robot="sharpa", mode="sim-teleop", replace_running=True)),
                    lambda: self.mgr.set_robot("wuji"), lambda: self.mgr.set_hand_model("12dof")):
                with self.assertRaises(ValueError):
                    start()
        self.export.assert_called_once()
        self.spawn.assert_called_once()
        self.assertEqual(self.mgr.status()["pid"], 77)

    def test_hardware_demo_requires_confirmed_matching_identity(self):
        with self.assertRaises(ValueError):
            self.mgr.start_demo(**self.real)
        self.verified()
        for changes in (dict(robot="wuji"), dict(robot=None), dict(hand="left"), dict(serial="other"),
                        dict(serial=""), dict(pn="WaveSE-L-01"), dict(firmware="old"),
                        dict(execute="true"), dict(execute=False), dict(simulation="false"),
                        dict(glove_model="12dof"), dict(glove_port="other"), dict(fake_glove=True)):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.mgr.start_demo(**{**self.real, **changes})
        for field, value in (("_last_error", "失能未确认"), ("_home_fault", True),
                             ("_discovering", True), ("_hand", "left"), ("_device_connected", False)):
            with patch.object(self.mgr, field, value), self.assertRaises(ValueError):
                self.mgr.start_demo(**self.real)
        self.spawn.assert_not_called()
        self.assertTrue(self.mgr.status()["sharpa_demo_real_ready"])
        self.mgr.start_demo(**self.real)
        cmd = self.spawn.call_args.args[0]
        for opt in ("--execute", "--serial", "--expected-pn", "--approved-firmware", "--loop"):
            self.assertIn(opt, cmd)
        self.assertNotIn("--simulation", cmd)
        self.assertNotIn("--fake-glove", cmd)
        self.assertEqual(self.spawn.call_args.kwargs["env"]["MOTORHAND_GLOVE_PORT"], "mock-port")
        with self.assertRaises(ValueError):
            self.mgr.send_demo_axes(None, robot="sharpa", pid=77, gesture="grip")
        self.sock.__enter__.return_value.sendto.assert_not_called()

    def test_sharpa_requires_right_16_and_no_wuji_home_commands(self):
        for changes in (dict(robot="wuji"), dict(hand="left"), dict(glove_model="12dof")):
            with self.assertRaises(ValueError):
                self.mgr.start_demo(**{"robot": "sharpa", "simulation": True, **changes})
        with patch.object(self.mgr, "_hand_model", "12dof"), self.assertRaises(ValueError):
            self.mgr.start_demo(robot="sharpa")
        self.mgr.start_demo(robot="sharpa")
        for command in ("home_takeover", "home_stop", "home_hold"):
            with self.assertRaises(ValueError):
                self.mgr.send_control(command)
        self.sock.__enter__.return_value.sendto.assert_not_called()

    def test_virtual_input_uses_first_takeover_frame_and_stays_in_this_process(self):
        self.mgr.start_demo(robot="sharpa")
        anchor = [.1] * 12 + [0.] * 4
        def telemetry(taken, axes):
            frame = dict(robot="sharpa", simulated=True, hand="right", glove_model="16dof",
                         takeover=taken, can_takeover=True, glove_motor_rad=axes, playback_position_s=11.)
            self.sock.recvfrom.side_effect = [(json.dumps(frame).encode(), None), OSError()]
            self.mgr._rx_loop(self.sock)
        def move(gesture, pid=77, robot="sharpa"):
            return self.mgr.send_demo_axes(None, pid=pid, robot=robot, gesture=gesture)
        telemetry(False, anchor)
        with self.assertRaises(ValueError):
            move("grip")
        telemetry(True, anchor)
        self.assertEqual(self.mgr.status()["demo_stage"], "3/4 合拢抓握")
        telemetry(True, [.2] * 12 + [0.] * 4)
        with self.assertRaises(ValueError):
            move("grip", pid=88)
        with self.assertRaises(ValueError):
            move("grip", robot="wuji")
        with self.assertRaises(ValueError):
            self.mgr.send_demo_axes([0.] * 16)
        sent = self.sock.__enter__.return_value.sendto
        sent.assert_not_called()
        with patch.object(service.time, "sleep"):
            for gesture in ("index", "grip", "restore"):
                expected = anchor.copy()
                if gesture == "index":
                    expected[4] = .15
                if gesture == "grip":
                    expected[4:12] = [.92, 1.15] * 4
                sent.reset_mock()
                move(gesture)
                self.assertGreater(sent.call_count, 1)
                actual = list(map(float, sent.call_args.args[0].decode().split()[1:]))
                self.assertEqual(actual, expected)
        telemetry(False, anchor)
        self.assertFalse(self.mgr.status()["demo_virtual_input_ready"])
        with self.assertRaises(ValueError):
            move("restore")

    def test_pause_resume_require_current_demo_and_fresh_ack(self):
        self.mgr.start_demo(robot="sharpa")
        self.mgr._latest_frame = dict(takeover=False, can_takeover=True, playback_paused=False)
        self.mgr._latest_frame_ts = service.time.monotonic()
        for robot, pid in (("wuji", 77), ("sharpa", 88)):
            with self.assertRaises(ValueError):
                self.mgr.send_control("pause", expected_robot=robot, expected_pid=pid)
        sent = self.sock.__enter__.return_value.sendto
        sent.assert_not_called()
        for command in ("pause", "resume"):
            def reply(*_):
                self.mgr._latest_frame = dict(takeover=False, can_takeover=True, playback_paused=command == "pause")
                self.mgr._latest_frame_ts = service.time.monotonic()
            sent.side_effect = reply
            status = self.mgr.send_control(command, expected_robot="sharpa", expected_pid=77)
            self.assertEqual(status["playback_paused"], command == "pause")
        self.assertEqual([call.args[0] for call in sent.call_args_list], [b"pause", b"resume"])

    def test_stop_demo_only_stops_the_selected_session_without_forcing_an_emergency(self):
        self.mgr.start_demo(robot="sharpa")
        with patch.object(self.mgr, "stop", return_value={"running": False}) as stop:
            for robot, pid in (("wuji", 77), ("sharpa", 88), (None, None)):
                with self.assertRaises(ValueError):
                    self.mgr.stop_demo(robot=robot, pid=pid)
            stop.assert_not_called()
            self.assertFalse(self.mgr.stop_demo(robot="sharpa", pid=77)["running"])
            stop.assert_called_once_with()
            self.mgr._demo_session = False
            with self.assertRaises(ValueError):
                self.mgr.stop_demo(robot="sharpa", pid=77)

    def test_virtual_gesture_stops_as_soon_as_control_changes(self):
        self.mgr.start_demo(robot="sharpa")
        self.mgr._latest_frame = dict(robot="sharpa", simulated=True, hand="right", glove_model="16dof",
                                      takeover=True, can_takeover=True, glove_motor_rad=[0.] * 16)
        self.mgr._latest_frame_ts = service.time.monotonic()
        self.mgr._demo_takeover_anchor = [0.] * 16
        def interrupt(_):
            self.mgr._latest_frame["takeover"] = False
        with patch.object(service.time, "sleep", side_effect=interrupt), self.assertRaisesRegex(RuntimeError, "已停止"):
            self.mgr.send_demo_axes(None, robot="sharpa", pid=77, gesture="grip")
        self.sock.__enter__.return_value.sendto.assert_called_once()

    def test_wuji_demo_keeps_its_own_generator(self):
        self.mgr.set_robot("wuji")
        with patch.object(service, "export_wuji_demo_jsonl", side_effect=lambda path, **kw: path.touch()) as wuji:
            st = self.mgr.start_demo(robot="wuji", simulation=True)
        wuji.assert_called_once()
        self.export.assert_not_called()
        self.assertEqual(st["robot"], "wuji")
        self.assertNotIn("--with-object", self.spawn.call_args.args[0])
        with self.assertRaises(ValueError):
            self.mgr.send_control("pause", expected_robot="sharpa", expected_pid=77)
        self.sock.__enter__.return_value.sendto.assert_not_called()


if __name__ == "__main__":
    unittest.main()
