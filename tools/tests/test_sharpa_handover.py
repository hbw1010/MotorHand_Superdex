"""交还控制的状态和回执测试。使用模拟时钟、进程与 UDP，不启动服务。"""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ve33_sharpa_service as service


class HandoverTest(unittest.TestCase):
    def setUp(self):
        self.manager = service.SharpaManager(robot="sharpa", hand_model="16dof")
        self.manager.list_recordings = lambda: []
        self.manager._proc = Mock(pid=45)
        self.manager._proc.poll.return_value = None
        self.manager._mode = "takeover"
        self.manager._control_port = 50000
        self.now = 5.
        self.packet(takeover=True)
        self.sent = []
        self.following = []
        udp = patch.object(service.socket, "socket")
        udp.start().return_value.__enter__.return_value.sendto.side_effect = lambda msg, addr: self.sent.append(msg)
        clock = patch.object(service.time, "monotonic", side_effect=lambda: self.now)
        sleep = patch.object(service.time, "sleep", side_effect=self.advance)
        clock.start()
        sleep.start()
        for obj in (udp, clock, sleep):
            self.addCleanup(obj.stop)

    def packet(self, **fields):
        self.manager._latest_frame = {"can_takeover": True, **fields}
        self.manager._latest_frame_ts = self.now

    def advance(self, seconds):
        self.now += seconds
        if self.following:
            self.packet(**self.following.pop(0))

    def test_web_starts_on_configured_robot_without_scanning_other_models(self):
        self.assertEqual(service.load_web_config()["default_robot"], "sharpa")
        with patch.object(service, "WEB_CONFIG_PATH", Path(__file__).with_suffix(".missing")):
            self.assertEqual(service.load_web_config()["default_robot"], "sharpa")

        # 只执行启动时的机型分派，替换服务、场景、设备发现和硬件连接。
        class Server:
            def __init__(self, *_):
                pass

            def server_close(self):
                pass

        direct = SimpleNamespace(RLock=threading.RLock, Event=threading.Event,
                                 Thread=lambda target, **kw: SimpleNamespace(start=target))
        for robot in ("sharpa", "wuji"):
            stop = Mock()
            stop.is_set.side_effect = [False, True]
            with self.subTest(robot=robot), patch.object(service, "threading", direct), \
                    patch.object(service, "ThreadingHTTPServer", Server), \
                    patch.object(service, "load_web_config", return_value={"default_robot": robot}), \
                    patch.object(service, "SharpaSceneBridge") as bridge, \
                    patch.object(service.SharpaManager, "list_recordings", return_value=[]), \
                    patch.object(service.SharpaManager, "discover", autospec=True) as discover:
                service.run_sharpa_web_host(0, object(), None, None, stop)
                self.assertEqual(bridge.call_args.kwargs["robot"], robot)
                self.assertEqual(discover.call_args.args[0]._robot, robot)
                self.assertEqual(discover.call_args.kwargs, {"robot": robot, "auto_connect": True})

    def test_denial_is_a_new_ack_not_a_retry(self):
        self.following.append(dict(takeover=True, handover_blocked=True, handover_reason="grasp_conflict",
                                   protected_fingers=[True, False, True, False, False]))
        st = self.manager.send_control("replay")
        self.assertTrue(st["takeover"])
        self.assertTrue(st["handover_blocked"])
        self.assertEqual(st["handover_reason"], "grasp_conflict")
        self.assertEqual(st["protected_fingers"], [True, False, True, False, False])
        self.assertLess(self.now, 5.1)
        self.assertEqual(self.sent, [b"replay"])
        self.assertTrue(self.manager.status()["handover_blocked"])
        self.following.append(dict(takeover=False, handover_blending=True))
        st = self.manager.send_control("replay")
        self.assertFalse(st["takeover"])
        self.assertTrue(st["handover_blending"])
        self.assertFalse(st["handover_blocked"])
        self.assertEqual(st["handover_reason"], "")
        self.assertEqual(self.sent, [b"replay", b"replay"])

    def test_stale_denial_cannot_ack_a_new_request(self):
        self.packet(takeover=True, handover_blocked=True, handover_reason="pose_mismatch")
        with self.assertRaisesRegex(RuntimeError, "未确认"):
            self.manager.send_control("replay")
        self.assertEqual(self.sent, [b"replay"])
        self.assertGreaterEqual(self.now, 5.35)

    def test_repeated_old_denial_does_not_hide_new_transition(self):
        denied = dict(takeover=True, handover_blocked=True, handover_reason="grasp_conflict")
        self.packet(**denied)
        self.following.extend([denied, dict(takeover=False, handover_blending=True)])
        st = self.manager.set_takeover(False, pid=45, robot="sharpa")
        self.assertTrue(st["handover_blending"])
        self.assertFalse(st["handover_blocked"])
        self.assertEqual(self.sent, [b"replay"])

    def test_scene_and_control_status_agree_on_interrupted_grasp(self):
        self.manager._scene_bridge = Mock()
        self.manager._scene_bridge.snapshot.return_value = {"ready": True}
        self.packet(takeover=True, handover_blocked=True, handover_reason="contact_lost",
                    protected_fingers=[True, True, False, False, False])
        scene = self.manager.scene_snapshot()
        st = self.manager.status()
        for key in ("takeover", "handover_blocked", "handover_reason", "handover_blending", "protected_fingers"):
            self.assertEqual(scene[key], st[key])

    def test_stopped_proc_and_stale_or_invalid_frames_cannot_trigger_a_switch(self):
        self.packet(takeover=True, handover_blocked=True, handover_reason="contact_lost",
                    protected_fingers=[True, "bad", 0, None, False])
        self.assertEqual(self.manager.status()["protected_fingers"], [False] * 5)
        self.now += 1
        self.assertFalse(self.manager.status()["can_takeover"])
        with self.assertRaises(ValueError):
            self.manager.send_control("replay")
        self.manager._proc.poll.return_value = 0
        st = self.manager.status()
        self.assertFalse(st["takeover"])
        self.assertFalse(st["handover_blocked"])
        self.assertFalse(st["handover_blending"])
        self.assertEqual(st["handover_reason"], "")
        self.assertEqual(self.sent, [])

    def test_explicit_request_is_idempotent_and_rejects_replaced_process(self):
        self.assertTrue(self.manager.set_takeover(True, pid=45, robot="sharpa")["takeover"])
        with self.assertRaises(ValueError):
            self.manager.set_takeover(False, pid=45, robot="wuji")
        for value, pid in ((False, 99), ("false", 45), (None, 45)):
            with self.assertRaises(ValueError):
                self.manager.set_takeover(value, pid=pid, robot="sharpa")
        self.assertEqual(self.sent, [])

    def test_demo_pause_guard_allows_manual_retake_during_blend(self):
        self.manager._demo_session = True
        self.packet(takeover=False)
        with self.assertRaisesRegex(ValueError, "暂停演示"):
            self.manager.send_control("takeover")
        self.packet(takeover=False, handover_blending=True)
        self.following.append(dict(takeover=True))
        self.assertTrue(self.manager.set_takeover(True, pid=45, robot="sharpa")["takeover"])
        self.assertEqual(self.sent, [b"takeover"])


if __name__ == "__main__":
    unittest.main()
