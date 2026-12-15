"""在临时目录验证无球的 Sharpa 四段循环演示，仅使用仿真手和虚拟手套。"""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[2]
TELEOP = ROOT / "sharpa_teleop"
sys.path.insert(0, str(ROOT / "tools"))
from sharpa_demo import export_sharpa_demo_jsonl, sample_sharpa_demo_cycle, sharpa_demo_stage_for_position
import ve33_sharpa_service as service


def controller_binary():
    binary = TELEOP / ".cache/sharpa-control/motorhand_sharpa"
    if not binary.is_file():
        binary = TELEOP / ".cache/sharpa-sim-control/motorhand_sharpa"
    if not binary.is_file():
        raise FileNotFoundError("请先在 sharpa_teleop 下执行 pixi run build-sim")
    return binary


def max_change(current, reference):
    return max(abs(a - b) for a, b in zip(current, reference, strict=True))


def check_no_object(test, frame):
    test.assertEqual(frame.get("handover_mode"), "demo", "内置演示应直接交还给轨迹")
    test.assertFalse(any(frame["held_fingers"]))
    test.assertEqual(frame["contact_count"], 0)
    test.assertEqual(frame["load_nm"], [0.] * 22)
    test.assertFalse(any(frame["protected_fingers"]))


class SharpaDemoSimTest(unittest.TestCase):
    def setUp(self):
        binary = controller_binary()
        tmp = tempfile.TemporaryDirectory(prefix="sharpa-demo-")
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        for name in ("assets", "config"):
            (root / name).symlink_to(TELEOP / name, target_is_directory=True)
        motion = root / "recordings/sharpa-demo-4actions-right.jsonl"
        export_sharpa_demo_jsonl(motion, hand="right", rate_hz=100)
        self.duration = json.loads(motion.read_text(encoding="utf-8").splitlines()[-1])["t_ns"] / 1e9
        self.stages = []
        self.labels = {}
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(self.rx.close)
        self.rx.bind(("127.0.0.1", 0))
        self.rx.settimeout(4.)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserve:
            reserve.bind(("127.0.0.1", 0))
            self.control = reserve.getsockname()
        mapping = ROOT / "hardware/encos_g4_gateway_16dof/config/right_sim_mapping_16dof.json"
        self.proc = subprocess.Popen(
            [binary, "takeover", "--simulation", "--fake-glove", "--no-object", "--loop",
             "--root", root, "--mapping", mapping, "--trajectory", motion,
             "--hand", "right", "--glove-model", "16dof", "--feedback-mode", "linear",
             "--rate", "50", "--duration", str(self.duration + 15.),
             "--curves-port", str(self.rx.getsockname()[1]), "--control-port", str(self.control[1])],
            cwd=root, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, env=dict(os.environ, MOTORHAND_GLOVE_PORT=str(root / "no-real-glove"),
                                OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1"),
        )
        self.addCleanup(self.close_controller)
        first = self.frame()
        self.assertEqual(Path(first["scene_path"]), root / ".cache" / f"sharpa-scene-{self.proc.pid}.xml")
        self.assertNotIn("teleop_locked_object", Path(first["scene_path"]).read_text(encoding="utf-8"))
        self.assertEqual(first["glove_model"], "16dof")
        self.assertFalse(first["takeover"] or first["playback_paused"])

    def close_controller(self):
        if self.proc.poll() is None:
            self.proc.terminate()
        try:
            log, _ = self.proc.communicate(timeout=4)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.communicate()
            self.fail("离线演示未能按时退出")
        self.assertEqual(self.proc.returncode, 0, log[-1200:])

    def frame(self):
        frame = json.loads(self.rx.recv(65535))
        self.assertTrue(frame["simulated"] and frame["enabled"] and not frame["fault"])
        check_no_object(self, frame)
        self.assertTrue(frame["playback_loop"])
        self.assertFalse(frame.get("handover_replanning"), "预设演示交还不能等待线上推理回包")
        self.assertAlmostEqual(frame["playback_duration_s"], self.duration, places=6)
        position = frame["playback_position_s"]
        self.assertTrue(0. <= position < self.duration)
        index, label = sharpa_demo_stage_for_position(position)
        self.assertIn(index, (1, 2, 3, 4))
        self.assertTrue(label)
        self.assertEqual(self.labels.setdefault(index, label), label)
        if not self.stages or index != self.stages[-1]:
            self.stages.append(index)
        return frame

    def until(self, condition, timeout=2.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            frame = self.frame()
            if condition(frame):
                return frame
        self.fail(f"演示没有按预期推进，已观察到阶段 {self.stages}")

    def send(self, command):
        self.rx.sendto(command.encode("ascii"), self.control)

    def assert_pose(self, frame, anchor):
        self.assertLessEqual(max_change(frame["hand_target_rad"], anchor["hand_target_rad"]), 1e-6)
        self.assertLess(max_change(frame["glove_motor_rad"], anchor["glove_motor_rad"]), .01,
                        "未注入人工动作时，虚拟手套不应跳到独立的演示手势")

    def assert_hold(self, frame, anchor):
        self.assertAlmostEqual(frame["playback_position_s"], anchor["playback_position_s"], places=6)
        self.assert_pose(frame, anchor)

    def pause(self):
        self.send("pause")
        paused = self.until(lambda f: f["playback_paused"])
        for _ in range(15):
            frame = self.frame()
            self.assertTrue(frame["playback_paused"] and not frame["takeover"])
            self.assert_hold(frame, paused)
        return frame

    def test_playback_clock_advances_without_an_extra_transition_delay(self):
        # Wuji 在首个有效逆解后即推进播放，手和手套的过渡只由控制会话负责。
        first = self.until(lambda f: f["inverse_fresh"])
        later = self.until(lambda f: f["hand_submit_ns"] - first["hand_submit_ns"] > 160_000_000)
        self.assertGreater(later["playback_position_s"] - first["playback_position_s"], .1,
                           "播放时钟和底层会话各等待了一次过渡")

    def test_four_stages_pause_takeover_resume_and_loop(self):
        # 第一段验证普通暂停、保持和继续播放，无需接管或回零。
        self.until(lambda f: f["playback_position_s"] >= 1.3 and f["inverse_fresh"], timeout=5.)
        paused = self.pause()
        self.assertEqual(self.stages, [1])
        self.send("resume")
        self.until(lambda f: not f["playback_paused"] and
                   f["playback_position_s"] > paused["playback_position_s"] + .1)

        # 第四段在空手合拢停顿时接管，整个测试不发送任何 axes 指令。
        self.until(lambda f: self.stages[-1] == 4 and f["playback_position_s"] >= 14.5,
                   timeout=self.duration + 2.)
        anchor = self.pause()
        self.assertEqual(self.stages, [1, 2, 3, 4])
        self.assertTrue(all(anchor["hand_target_rad"][i] > .6 for i in (5, 9, 13, 18)))
        self.assertGreater(anchor["glove_motor_rad"][4], .1, "演示中虚拟手套没有跟随握持动作")
        self.send("takeover")
        taken = self.until(lambda f: f["takeover"])
        self.assert_hold(taken, anchor)
        for _ in range(35):
            frame = self.frame()
            self.assertTrue(frame["takeover"])
            self.assert_hold(frame, anchor)
        self.assertTrue(frame["force_commanded"])

        self.send("replay")
        first = self.until(lambda f: not f["takeover"] or f["handover_blocked"])
        self.assertFalse(first["handover_blocked"], first["handover_reason"])
        self.assertTrue(first["handover_blending"])
        self.assert_pose(first, anchor)
        blending_position = first["playback_position_s"]
        for _ in range(90):
            frame = self.frame()
            self.assertFalse(frame["takeover"] or frame["handover_blocked"])
            self.assert_pose(frame, anchor)
            if not frame["handover_blending"]:
                break
            self.assertGreaterEqual(frame["playback_position_s"], blending_position)
            blending_position = frame["playback_position_s"]
        self.assertFalse(frame["handover_blending"])
        self.assertGreater(blending_position - anchor["playback_position_s"], .3, "过渡期间演示时钟被错误冻结")
        self.assertGreaterEqual(frame["hand_submit_ns"] - first["hand_submit_ns"], 495_000_000)
        resumed = self.until(lambda f: f["playback_position_s"] > frame["playback_position_s"] + .1)
        self.assertFalse(resumed["playback_paused"] or resumed["takeover"])
        self.assertTrue(resumed["inverse_fresh"])
        self.assertLessEqual(max_change(resumed["hand_target_rad"], anchor["hand_target_rad"]), 1e-6)
        self.until(lambda f: f["playback_position_s"] >= self.duration - .12, timeout=self.duration)
        wrapped = self.until(lambda f: f["playback_position_s"] < .12)
        self.assertEqual(self.stages, [1, 2, 3, 4, 1])
        self.assertEqual(len(set(self.labels.values())), 4)
        self.assertFalse(wrapped["playback_paused"] or wrapped["takeover"])
        self.assertLess(max(map(abs, wrapped["hand_target_rad"])), .01, "进入下一轮前手指应已松开")


class SharpaDemoHandoverTest(unittest.TestCase):
    """通过真实管理器和原生仿真进程验证网页手势路径，不创建 HTTP 服务。"""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="sharpa-handover-")
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        for name in ("assets", "config"):
            (root / name).symlink_to(TELEOP / name, target_is_directory=True)
        paths = patch.multiple(service, SHARPA_ROOT=root, RECORDINGS_DIR=root / "recordings")
        paths.start()
        self.addCleanup(paths.stop)
        self.manager = service.SharpaManager(
            robot="sharpa", hand_model="16dof", zero_path=root / "virtual-zero",
            binary_override=controller_binary(),
        )
        self.addCleanup(self.manager.stop)
        spawn = subprocess.Popen

        def offline_process(command, **kwargs):
            for flag in ("--simulation", "--fake-glove", "--loop"):
                self.assertIn(flag, command)
            self.assertNotIn("--with-object", command)
            self.assertNotIn("--execute", command)
            return spawn(command, **kwargs)

        with patch.object(service.subprocess, "Popen", side_effect=offline_process):
            status = self.manager.start_demo(robot="sharpa", hand="right", simulation=True,
                                             fake_glove=True, replace_running=False)
        self.identity = dict(robot="sharpa", pid=status["pid"])

    def wait_for(self, condition, timeout=4.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self.manager.status()
            self.assertTrue(status["running"] and status["demo_simulated"], status["logs"][-4:])
            frame = status["frame"]
            if frame:
                self.assertTrue(frame["simulated"] and frame["enabled"] and not frame["fault"])
                check_no_object(self, frame)
                if condition(status, frame):
                    return frame
            time.sleep(.015)
        self.fail(f'等待演示状态超时，交还原因 {status["handover_reason"]}，日志 {status["logs"][-3:]}')

    def take_over(self):
        paused = self.manager.send_control("pause", expected_robot="sharpa", expected_pid=self.identity["pid"])
        self.assertTrue(paused["playback_paused"])
        self.assertEqual(paused["demo_stage_index"], 1)
        self.wait_for(lambda s, f: s["playback_paused"] and
                      f["hand_submit_ns"] - paused["frame"]["hand_submit_ns"] >= 300_000_000)
        self.manager.set_takeover(True, **self.identity)
        anchor = self.wait_for(lambda s, f: s["demo_virtual_input_ready"])
        self.assertEqual(anchor["hand_target_rad"], paused["frame"]["hand_target_rad"])
        return anchor

    def start_return(self, manual):
        first = self.manager.set_takeover(False, **self.identity)
        self.assertFalse(first["takeover"] or first["handover_blocked"], first["handover_reason"])
        self.assertTrue(first["handover_blending"])
        self.assertEqual(first["frame"]["playback_position_s"], manual["playback_position_s"])
        self.assertEqual(first["frame"]["hand_target_rad"], manual["hand_target_rad"])
        return first["frame"]

    def test_smooth_return_to_moving_trajectory_can_be_interrupted(self):
        self.wait_for(lambda s, f: s["can_takeover"] and f["playback_position_s"] >= 1.25, timeout=6.)
        anchor = self.take_over()
        position = anchor["playback_position_s"]
        goal = anchor["hand_target_rad"]
        self.manager.send_demo_axes(None, gesture="grip", **self.identity)
        grip = self.wait_for(lambda s, f: max_change(f["glove_motor_rad"][4:12], [.92, 1.15] * 4) < .002)
        manual = self.wait_for(lambda s, f: f["hand_submit_ns"] - grip["hand_submit_ns"] >= 350_000_000)
        distance = max_change(manual["hand_target_rad"], goal)
        self.assertGreater(distance, .8, "须覆盖 500 ms 不足以按 3 rad/s 完成五次过渡的大偏差")

        # 无需先把手套恢复到暂停位。交还已开始，用户仍可从过渡中的最新姿态再次接管。
        self.start_return(manual)
        moving = self.wait_for(lambda s, f: s["handover_blending"]
                               and max_change(f["hand_target_rad"], goal) < distance * .9, timeout=1.5)
        self.assertGreater(moving["playback_position_s"], position, "交还时应边播边回正")
        self.assertGreater(max_change(moving["hand_target_rad"], goal), .5 * distance)
        second = self.manager.set_takeover(True, **self.identity)
        self.assertTrue(second["takeover"])
        self.assertFalse(second["handover_blending"])
        self.assertGreaterEqual(second["frame"]["playback_position_s"], moving["playback_position_s"])
        self.assertLess(max_change(second["frame"]["hand_target_rad"], moving["hand_target_rad"]), .12)
        held = self.wait_for(lambda s, f: s["demo_virtual_input_ready"] and
                             f["hand_submit_ns"] - second["frame"]["hand_submit_ns"] >= 200_000_000)
        self.assertEqual(held["hand_target_rad"], second["frame"]["hand_target_rad"])
        self.assertEqual(held["playback_position_s"], second["frame"]["playback_position_s"])

        first = self.start_return(held)
        initial = first["hand_target_rad"]
        distance = max_change(initial, sample_sharpa_demo_cycle(first["playback_position_s"]))
        frames = [first]

        def finished(status, frame):
            self.assertFalse(status["takeover"] or status["handover_blocked"] or status["playback_paused"])
            self.assertGreaterEqual(frame["playback_position_s"], frames[-1]["playback_position_s"])
            if frame["hand_submit_ns"] > frames[-1]["hand_submit_ns"]:
                frames.append(frame)
            return not status["handover_blending"]

        done = self.wait_for(finished)
        elapsed = (done["hand_submit_ns"] - first["hand_submit_ns"]) * 1e-9
        # 五次平滑曲线最大斜率为 1.875；大角差应按限速延长过渡，而非突然追赶。
        self.assertGreaterEqual(elapsed, max(.5, 1.875 * distance / 3.) - .005)
        self.assertGreater(frames[-2]["playback_position_s"] - first["playback_position_s"], .3)
        self.assertTrue(any(.25 * distance < max_change(f["hand_target_rad"], initial) < .75 * distance
                            for f in frames), "缺少过渡中间姿态")
        for previous, current in zip(frames, frames[1:]):
            a, b = previous["hand_target_rad"], current["hand_target_rad"]
            dt = (current["hand_submit_ns"] - previous["hand_submit_ns"]) * 1e-9
            self.assertLessEqual(max_change(a, b), 3. * dt + .002, "交还目标变化超过限速")
        resumed = self.wait_for(lambda s, f: f["playback_position_s"] > done["playback_position_s"] + .25)
        self.assertTrue(resumed["inverse_fresh"])
        for frame in (done, resumed):
            expected = sample_sharpa_demo_cycle(frame["playback_position_s"])
            self.assertLess(max_change(frame["hand_target_rad"], expected), .0003,
                            "回正后应对齐当前播放时刻，无人工偏移残留")
        # 第二段食指屈曲平台的原始绝对目标是 0.58 rad，不叠加前两次接管的偏移。
        curled = self.wait_for(lambda s, f: f["playback_position_s"] >= 3.80)
        self.assertFalse(curled["takeover"] or curled["handover_blocked"])
        self.assertAlmostEqual(curled["hand_target_rad"][5], .58, delta=.005)


if __name__ == "__main__":
    unittest.main()
