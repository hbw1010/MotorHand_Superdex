"""离线运行 Sharpa 控制器，检查接管和交还期间的接触连续性。

原生闭环场景中球固定在手掌坐标系。另将控制输出离线重放到带重力的自由球场景。
"""
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[2]
TELEOP = ROOT / "sharpa_teleop"
CONTROLLER = TELEOP / ".cache/sharpa-control/motorhand_sharpa"
if not CONTROLLER.is_file():
    CONTROLLER = TELEOP / ".cache/sharpa-sim-control/motorhand_sharpa"
MAPPING = ROOT / "hardware/encos_g4_gateway_16dof/config/right_sim_mapping_16dof.json"


class SharpaHandoverSimTest(unittest.TestCase):
    def start_replay(self, grip):
        self.assertTrue(CONTROLLER.is_file(), "请先在 sharpa_teleop 下执行 pixi run build-sim")
        tmp = tempfile.TemporaryDirectory(prefix="sharpa-handover-")
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        for name in ("assets", "config"):
            (root / name).symlink_to(TELEOP / name, target_is_directory=True)
        joints = ET.parse(root / "assets/sharpa-hand/right.xml").findall(".//worldbody//joint")
        names = [joint.attrib["name"] for joint in joints]
        self.assertEqual(len(names), 22)
        self.assertEqual(names[5], "right_index_MCP_FE")
        trajectory = root / "grip.jsonl"
        with trajectory.open("w", encoding="utf-8") as output:
            header = dict(schema_version=2, robot="sharpa", hand="right",
                          position_unit="rad", joint_names=names)
            print(json.dumps(header), file=output)
            # 从张手过渡到固定姿态，确保接管时自动目标不会继续变化。
            for stamp, value in ((0, 0.), (1_400_000_000, grip), (14_000_000_000, grip)):
                target = [0.] * 22
                for i in (5, 9, 13, 18):
                    target[i:i+4] = [value, 0., 1.1 * value, .8 * value]
                print(json.dumps(dict(t_ns=stamp, target_rad=target)), file=output)

        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(self.rx.close)
        self.rx.bind(("127.0.0.1", 0))
        self.rx.settimeout(4.)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserved:
            reserved.bind(("127.0.0.1", 0))
            self.control = reserved.getsockname()
        # 只使用虚拟手套与仿真手，不附加真机执行许可，也不复用 Web 服务端口。
        self.proc = subprocess.Popen(
            [CONTROLLER, "takeover", "--simulation", "--fake-glove", "--with-object",
             "--root", root, "--mapping", MAPPING, "--trajectory", trajectory,
             "--hand", "right", "--glove-model", "16dof", "--feedback-mode", "linear",
             "--rate", "50", "--duration", "12", "--curves-port", str(self.rx.getsockname()[1]),
             "--control-port", str(self.control[1])],
            cwd=root, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, env=dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
                                MOTORHAND_GLOVE_PORT=str(root / "no-real-glove")),
        )
        self.addCleanup(self.close_replay)
        first = self.frame()
        self.scene = root / ".cache" / f"sharpa-scene-{self.proc.pid}.xml"
        self.assertEqual(Path(first["scene_path"]), self.scene)
        self.assertEqual(first["glove_model"], "16dof")
        self.assertFalse(first["takeover"])
        for _ in range(200):
            frame = self.frame()
            if frame["inverse_fresh"] and abs(frame["hand_target_rad"][5] - grip) < 1e-6:
                break
        else:
            self.fail("自动轨迹未到达预设手形")
        for _ in range(30):
            frame = self.frame()
        self.assertIsNotNone(frame["glove_motor_target_rad"])
        self.assertGreater(frame["glove_motor_rad"][4], .05, "自动阶段手套未跟随食指")
        self.anchor = frame["hand_target_rad"]
        self.glove = frame["glove_motor_rad"]
        self.set_axes(self.glove)
        self.send("takeover")
        for _ in range(20):
            frame = self.frame()
            if frame["takeover"]:
                break
        self.assertTrue(frame["takeover"], "原生控制器未响应接管请求")
        self.assertEqual(frame["hand_target_rad"], self.anchor, "接管首帧丢失上次提交目标")
        had_contact = frame["contact_count"] > 0
        for _ in range(20):
            frame = self.frame()
            self.assertEqual(frame["hand_target_rad"], self.anchor, "无人工动作时发生漂移")
            self.assertEqual(frame["contact_count"] > 0, had_contact, "接管静止期接触状态改变")
        self.assertTrue(frame["force_commanded"])
        return frame

    def close_replay(self):
        if self.proc.poll() is None:
            self.proc.terminate()
        try:
            log, _ = self.proc.communicate(timeout=4)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.communicate()
            self.fail("离线控制器未能按时退出")
        self.assertEqual(self.proc.returncode, 0, log[-1000:])

    def frame(self):
        frame = json.loads(self.rx.recv(65535))
        self.assertTrue(frame["simulated"] and frame["enabled"] and not frame["fault"])
        self.assertEqual(frame.get("handover_mode"), "grasp", "普通持物回放必须保留接触保护")
        return frame

    def send(self, command):
        self.rx.sendto(command.encode("ascii"), self.control)

    def set_axes(self, axes):
        self.send("axes " + " ".join(map(str, axes)))

    def test_single_finger_takeover_and_compatible_resume(self):
        hold = self.start_replay(1.)
        self.assertGreater(hold["contact_count"], 0)
        frames = []
        for step in range(1, 31):
            axes = self.glove.copy()
            axes[4] += .05 * math.sin(2 * math.pi * step / 30)
            self.set_axes(axes)
            frames.append(self.frame())
        self.set_axes(self.glove)
        frames += [self.frame() for _ in range(15)]
        self.assertEqual(frames[-1]["glove_motor_rad"], self.glove)
        self.assertTrue(all(f["takeover"] and f["contact_count"] for f in frames))
        self.assertTrue(any(abs(f["hand_target_rad"][5] - self.anchor[5]) > .002 for f in frames),
                        "食指主动微调没有生效")
        for i in (*range(5), *range(9, 22)):
            drift = max(abs(f["hand_target_rad"][i] - self.anchor[i]) for f in frames)
            self.assertLessEqual(drift, 1e-6, f"食指微调导致其他关节 {i} 漂移")
        for actual, expected in zip(frames[-1]["hand_target_rad"], self.anchor):
            self.assertAlmostEqual(actual, expected, delta=.002, msg="手套回原位后抓握目标改变")
        self.send("replay")
        resumed = [self.frame() for _ in range(45)]
        self.assertTrue(all(f["contact_count"] for f in resumed))
        first = next((i for i, f in enumerate(resumed) if not f["takeover"]), None)
        self.assertIsNotNone(first, f'兼容目标未恢复自动控制，原因为 {resumed[-1].get("handover_reason")}')
        previous = resumed[first-1] if first else frames[-1]
        self.assertEqual(resumed[first]["hand_target_rad"], previous["hand_target_rad"])
        blending = [f for f in resumed if f["handover_blending"]]
        self.assertTrue(blending)
        self.assertGreater(blending[-1]["playback_position_s"] - blending[0]["playback_position_s"], .30,
                           "交还过渡期间回放时钟没有推进")
        self.assertFalse(resumed[-1]["handover_blending"] or resumed[-1]["takeover"])
        self.assertTrue(resumed[-1]["inverse_fresh"])

    def grasp_and_return(self, fingers):
        hold = self.start_replay(.15)
        self.assertEqual(hold["contact_count"], 0)
        closed = self.glove.copy()
        for i in fingers:
            closed[i:i+2] = [.92, 1.15]
        for step in range(1, 31):
            self.set_axes([a + (b-a) * step / 30 for a, b in zip(self.glove, closed)])
            self.assertTrue(self.frame()["takeover"])
        held = [self.frame() for _ in range(20)][-1]
        self.assertGreater(held["contact_count"], 0, "人工合拢未建立接触")
        self.send("replay")
        return held, [self.frame() for _ in range(65)]

    def test_new_contact_during_return_gives_control_back_to_operator(self):
        # 在此四指握姿下，小指悬空。回正时小指会扫到球，必须停止回正，不能继续追赶。
        held, frames = self.grasp_and_return((4, 6, 8, 10))
        self.assertFalse(held["protected_fingers"][4])
        blocked = next((i for i, f in enumerate(frames) if f["handover_blocked"]), None)
        self.assertIsNotNone(blocked, "回正中出现新的接触却未退回人工")
        self.assertTrue(any(f["handover_blending"] for f in frames[:blocked]))
        contact = frames[blocked]
        self.assertEqual(contact["handover_reason"], "grasp_conflict")
        self.assertTrue(contact["protected_fingers"][4])
        self.assertEqual(contact["hand_target_rad"], frames[blocked-1]["hand_target_rad"])
        self.assertTrue(all(f["takeover"] and f["handover_blocked"] and
                            f["playback_position_s"] == contact["playback_position_s"] and
                            f["hand_target_rad"] == contact["hand_target_rad"] for f in frames[blocked:]))
        self.assertTrue(all(f["contact_count"] for f in frames))
        # 这组握姿能在 32/38 mm 自由球上建立掌指支撑，用真实目标序列验证滑移。
        self.check_free_ball_replay(held, frames)

    def test_replan_keeps_new_grasp_and_resumes_without_opening(self):
        # 三指固定球只验证受保护与自由手指分开交还。即使小指另加 68% 行程，
        # 固定球有接触也不代表 32 mm 自由球能建立稳定预紧。
        held, resumed = self.grasp_and_return((4, 6, 8))
        self.assertTrue(all(held["protected_fingers"][1:4]))
        self.assertFalse(held["protected_fingers"][4])
        self.assertTrue(all(f["contact_count"] for f in resumed), "交还导致失去接触")
        self.assertFalse(any(f["handover_blocked"] for f in resumed), "不应要求恢复旧手势")
        self.assertTrue(any(f["handover_blending"] for f in resumed))
        self.assertFalse(resumed[-1]["takeover"] or resumed[-1]["handover_blending"])
        self.assertGreater(resumed[-1]["playback_position_s"], held["playback_position_s"] + .25)
        fingers = resumed[-1]["held_fingers"]
        self.assertTrue(all(fingers[1:4]))
        self.assertFalse(fingers[4])
        for finger, axes in enumerate((range(5), range(5, 9), range(9, 13), range(13, 17), range(17, 22))):
            for j in axes:
                if fingers[finger]:
                    self.assertTrue(all(f["hand_target_rad"][j] == held["hand_target_rad"][j] for f in resumed),
                                    "受保护手指的预紧目标被覆盖")
                else:
                    self.assertAlmostEqual(resumed[-1]["hand_target_rad"][j], self.anchor[j], delta=1e-5,
                                           msg="自由手指未回归期望轨迹")

    def check_free_ball_replay(self, held, resumed):
        # 使用本次原生输出做动力学对照，未将自由球的状态反馈给控制器。
        t0 = resumed[0]["hand_submit_ns"]
        samples = [(f["hand_submit_ns"] - t0, f["hand_target_rad"]) for f in resumed]
        self.assertGreaterEqual(samples[-1][0], 1_000_000_000)
        payload = dict(automatic=self.anchor, manual=held["hand_target_rad"], samples=samples)
        probe = Path(__file__).with_name("sharpa_free_grasp_probe.py")
        run = subprocess.run(
            [TELEOP / ".pixi/envs/default/bin/python", "-B", probe, self.scene],
            input=json.dumps(payload), text=True, capture_output=True, timeout=25,
            cwd=self.scene.parent, env=dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1"),
        )
        self.assertEqual(run.returncode, 0, run.stderr[-1500:])
        results = json.loads(run.stdout)
        for radius in ("32", "38"):
            with self.subTest(radius_mm=radius):
                current, legacy = results[radius]
                self.assertTrue(current["palm_supported"], current)
                self.assertGreaterEqual(current["min_surfaces"], 2, current)
                self.assertLess(current["peak_mm"], 8., current)
                self.assertGreater(legacy["final_mm"], 100., legacy)
                self.assertGreater(legacy["no_contact_ms"], 100., legacy)


if __name__ == "__main__":
    unittest.main()
