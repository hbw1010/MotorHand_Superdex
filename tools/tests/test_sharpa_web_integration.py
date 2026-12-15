"""验证 WujiHand2 独立控制引擎、运行期零位同步、UDP 实时接管与三标签 WebControl 切换。"""
import json
import multiprocessing as mp
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ve33_sharpa_service import (
    DEFAULT_MAPPING,
    RECORDINGS_DIR,
    SharpaManager,
    SharpaSceneBridge,
    build_runtime_mapping,
    extract_scene_forces,
    normalize_robot,
    resolve_robot_binary,
)
from ve33_web_control import WebControl


class SharpaWebIntegrationTest(unittest.TestCase):
    def test_runtime_mapping_syncs_saved_zero_and_shifts_limits(self):
        with TemporaryDirectory() as tmp:
            zero_file = Path(tmp) / "zero.json"
            base = json.loads(DEFAULT_MAPPING.read_text(encoding="utf-8"))
            old_zero = float(base["motors"]["1"]["zero_deg"])
            old_min = float(base["motors"]["1"]["min_deg"])
            old_max = float(base["motors"]["1"]["max_deg"])
            zero_file.write_text(json.dumps({"zero_deg": {"1": old_zero + 15.0}}), encoding="utf-8")
            merged_path = build_runtime_mapping(zero_file)
            merged = json.loads(merged_path.read_text(encoding="utf-8"))
            self.assertAlmostEqual(merged["motors"]["1"]["zero_deg"], old_zero + 15.0, places=4)
            self.assertAlmostEqual(merged["motors"]["1"]["min_deg"], old_min + 15.0, places=4)
            self.assertAlmostEqual(merged["motors"]["1"]["max_deg"], old_max + 15.0, places=4)

    def test_web_control_three_tab_switching(self):
        ctx = mp.get_context("spawn")
        ctrl = WebControl(
            ctx, None, default_enabled=False, local_grasp=True, demo=False,
            switchable_tasks=("local_grasp", "tabletop", "sharpa_real"),
            initial_task="local_grasp",
        )
        ctrl.command({"action": "switch_task", "task": "sharpa_real"})
        self.assertEqual(ctrl.pending_task(), "sharpa_real")
        ctrl.commit_task("sharpa_real")
        self.assertEqual(ctrl.current_task(), "sharpa_real")
        self.assertFalse(ctrl.is_local_grasp())
        ctrl.command({"action": "switch_task", "task": "tabletop"})
        self.assertEqual(ctrl.pending_task(), "tabletop")
        ctrl.commit_task("tabletop")
        self.assertEqual(ctrl.current_task(), "tabletop")

    def test_sharpa_and_wuji_pipelines_both_enabled(self):
        self.assertEqual(normalize_robot("sharpa"), "sharpa")
        self.assertEqual(normalize_robot("wuji"), "wuji")
        mgr = SharpaManager(hand_model="16dof")
        st = mgr.status()
        self.assertEqual(st["robot"], "wuji")
        self.assertEqual(st["feedback_mode"], "linear")
        self.assertIn("linear", st["available_feedback_modes"])
        self.assertEqual([r["id"] for r in st["available_robots"]], ["wuji", "sharpa"])

        sharpa_bin = resolve_robot_binary("sharpa", simulation=True)
        self.assertIsNotNone(sharpa_bin, "sharpa_teleop 应已编译出独立的 motorhand_sharpa")

        bridge = SharpaSceneBridge(hand="right", glove_model="16dof", robot="sharpa")
        mgr.attach_scene_bridge(bridge)
        try:
            st_s = mgr.set_robot("sharpa")
            self.assertEqual(st_s["robot"], "sharpa")
            self.assertEqual(st_s["robot_dof"], 22)
            self.assertTrue(st_s["sim_binary_ready"])
            snap = mgr.scene_snapshot()
            self.assertTrue(snap["ready"])
            self.assertEqual(snap["robot"], "sharpa")
            # 原生仿真球在掌心局部坐标固定，FK 视窗还包含掌根自身的坐标偏移。
            palm = snap["bodies"]["sharpa_right_hand_C_MC"]
            for i, offset in enumerate((.065, 0., .14)):
                self.assertAlmostEqual(snap["object_pos"][i], palm[i] + offset, places=6)
            self.assertAlmostEqual(snap["object_radius"], .035)
            glb = bridge.glb_bytes("right", "16dof", "sharpa")
            self.assertIsNotNone(glb)
            self.assertGreater(len(glb), 100_000)

            mgr.start({
                "robot": "sharpa",
                "mode": "sim",
                "feedback_mode": "linear",
                "hand": "right",
                "glove_model": "16dof",
                "hardness": 1.0,
                "rate": 50,
                "with_object": True,
                "feedback": True,
            })
            deadline = time.monotonic() + 8.0
            frame = None
            while time.monotonic() < deadline:
                cur = mgr.status()
                if cur["frame"] is not None and len(cur["frame"].get("joint_names", [])) == 22:
                    frame = cur["frame"]
                    break
                time.sleep(0.05)
            self.assertIsNotNone(frame, f"未收到 Sharpa 仿真遥测帧，日志: {mgr.status()['logs']}")
            self.assertEqual(len(frame["position_rad"]), 22)
            self.assertEqual(len(frame["glove_motor_rad"]), 16)
            self.assertEqual(frame.get("feedback_mode"), "linear")
            self.assertEqual(frame.get("load_unit"), "newton_metre")
        finally:
            mgr.stop()
            bridge.close()

    def test_wuji_16dof_sim_record_takeover_and_scene(self):
        wuji_bin = resolve_robot_binary("wuji", simulation=True)
        self.assertIsNotNone(wuji_bin, "sharpa_teleop 应已编译出独立的 motorhand_wuji")

        rec_name = f"_unittest_wuji_takeover_{int(time.time() * 1000)}.jsonl"
        rec_path = RECORDINGS_DIR / rec_name
        mgr = SharpaManager(hand_model="16dof")
        bridge = SharpaSceneBridge(hand="right", glove_model="16dof", robot="wuji")
        mgr.attach_scene_bridge(bridge)
        try:
            # 1) 校验默认 WujiHand2 状态与 3D 场景
            st = mgr.status()
            self.assertEqual(st["robot"], "wuji")
            self.assertEqual(st["robot_dof"], 20)
            self.assertTrue(st["binary_ready"])
            snap = mgr.scene_snapshot()
            self.assertTrue(snap["ready"])
            self.assertEqual(snap["robot"], "wuji")
            self.assertIsInstance(snap["wuji_joint_forces"], dict)
            self.assertIsInstance(snap["glove_joint_forces"], dict)
            glb = bridge.glb_bytes("right", "16dof", "wuji")
            self.assertIsNotNone(glb)
            self.assertGreater(len(glb), 100_000)

            # 2) 启动 WujiHand2 + 16-DOF 离线仿真并录制 20 轴轨迹
            mgr.start({
                "robot": "wuji",
                "mode": "sim",
                "hand": "right",
                "glove_model": "16dof",
                "hardness": 1.0,
                "rate": 50,
                "record_output": True,
                "output_name": rec_name,
                "with_object": True,
            })
            deadline = time.monotonic() + 8.0
            frame = None
            while time.monotonic() < deadline:
                cur = mgr.status()
                if cur["frame"] is not None and len(cur["frame"].get("joint_names", [])) == 20:
                    frame = cur["frame"]
                    break
                time.sleep(0.05)
            self.assertIsNotNone(frame, f"未收到 WujiHand2 仿真遥测帧，日志: {mgr.status()['logs']}")
            self.assertEqual(frame.get("robot"), "wuji")
            self.assertEqual(len(frame["position_rad"]), 20)
            self.assertEqual(len(frame["glove_motor_rad"]), 16)

            # 3) 发送 16 轴手动演示指令（含 J13-J16 侧摆）
            mgr.send_demo_axes([0.3] * 12 + [0.2, 0.1, -0.1, -0.2], active=True)
            time.sleep(0.5)
            mgr.stop()
            self.assertTrue(rec_path.is_file() and rec_path.stat().st_size > 200)
            header = json.loads(rec_path.read_text(encoding="utf-8").splitlines()[0])
            self.assertEqual(header.get("robot"), "wuji")
            recs = {r["name"]: r for r in mgr.list_recordings()}
            self.assertEqual(recs[rec_name]["robot"], "wuji")

            # 4) 回放刚录制的 20 轴轨迹并验证 UDP 实时接管↔回放切换
            mgr.start({
                "robot": "wuji",
                "mode": "takeover",
                "simulation": True,
                "fake_glove": True,
                "hand": "right",
                "glove_model": "16dof",
                "hardness": 1.0,
                "rate": 50,
                "trajectory": str(rec_path),
            })
            deadline = time.monotonic() + 8.0
            cur = None
            while time.monotonic() < deadline:
                cur = mgr.status()
                if cur["running"] and cur["frame"] is not None:
                    break
                time.sleep(0.05)
            self.assertIsNotNone(cur)
            self.assertTrue(cur["running"], f"WujiHand2 takeover 启动失败，日志: {cur['logs']}")
            self.assertTrue(cur["can_takeover"])
            self.assertFalse(cur["takeover"])

            mgr.send_control("takeover")
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                cur = mgr.status()
                if cur["takeover"]:
                    break
                time.sleep(0.04)
            self.assertTrue(cur["takeover"], "WujiHand2 未能通过 UDP 切换至接管模式")

            mgr.send_control("replay")
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                cur = mgr.status()
                if not cur["takeover"]:
                    break
                time.sleep(0.04)
            self.assertFalse(cur["takeover"], "WujiHand2 未能通过 UDP 恢复轨迹回放模式")
        finally:
            mgr.stop()
            bridge.close()
            if rec_path.exists():
                rec_path.unlink()

    def test_extract_scene_forces_maps_wuji_contact_and_glove_impedance(self):
        wuji_names = [
            "r_thumb_cmc_flex", "r_thumb_cmc_abd", "r_thumb_mcp", "r_thumb_ip",
            "r_index_finger_mcp_flex", "r_index_finger_mcp_abd", "r_index_finger_pip", "r_index_finger_dip",
            "r_middle_finger_mcp_flex", "r_middle_finger_mcp_abd", "r_middle_finger_pip", "r_middle_finger_dip",
            "r_ring_finger_mcp_flex", "r_ring_finger_mcp_abd", "r_ring_finger_pip", "r_ring_finger_dip",
            "r_pinky_mcp_flex", "r_pinky_mcp_abd", "r_pinky_pip", "r_pinky_dip",
        ]
        glove_names = [
            "thumb_cmc_flex", "thumb_cmc_abd", "thumb_mcp", "thumb_ip",
            "index_mcp_flex", "index_pip", "middle_mcp_flex", "middle_pip",
            "ring_mcp_flex", "ring_pip", "pinky_mcp_flex", "pinky_pip",
            "index_mcp_abd", "middle_mcp_abd", "ring_mcp_abd", "pinky_mcp_abd",
        ]

        # 1) 自由运动时即使有静态电流与摩擦补偿 nominal_nm，也绝不误触发着色
        idle_frame = {
            "joint_names": wuji_names,
            "contact": [False] * 20,
            "filtered_load_nm": [0.22] * 20,
            "load_unit": "A",
            "feedback_mode": "driver-impedance",
            "glove_driver_kp": [0.0] * 16,
            "glove_driver_pd_nm": [0.0] * 16,
            "glove_nominal_nm": [0.45] * 16,
        }
        fingers, wuji_f, glove_f = extract_scene_forces(idle_frame, glove_names)
        self.assertEqual(fingers, [])
        self.assertEqual(wuji_f, {})
        self.assertEqual(glove_f, {})

        # 2) 实物 WujiHand2 食指指尖 (dip) 与拇指根部 (cmc_flex) 受力 + 手套侧摆阻抗反应
        contacts = [False] * 20
        contacts[0] = True   # r_thumb_cmc_flex
        contacts[7] = True   # r_index_finger_dip
        filtered = [0.05] * 20
        filtered[0] = 0.25
        filtered[7] = 0.50
        kp = [0.0] * 16
        pd = [0.0] * 16
        kp[12] = 60.0        # index_mcp_abd
        pd[12] = -1.6
        active_frame = {
            "joint_names": wuji_names,
            "contact": contacts,
            "filtered_load_nm": filtered,
            "load_unit": "A",
            "feedback_mode": "driver-impedance",
            "glove_driver_kp": kp,
            "glove_driver_pd_nm": pd,
        }
        fingers, wuji_f, glove_f = extract_scene_forces(active_frame, glove_names)
        self.assertEqual(fingers, ["index", "thumb"])
        self.assertGreater(wuji_f["thumb_cmc_flex"], 0.5)
        self.assertGreater(wuji_f["index_dip"], wuji_f["thumb_cmc_flex"])
        # MotorHand 同步高亮 thumb_cmc_flex、index_dip、耦合的 index_pip 以及阻抗激活的 index_mcp_abd
        self.assertAlmostEqual(glove_f["thumb_cmc_flex"], wuji_f["thumb_cmc_flex"], places=3)
        self.assertAlmostEqual(glove_f["index_dip"], wuji_f["index_dip"], places=3)
        self.assertGreater(glove_f["index_pip"], 0.5)
        self.assertGreater(glove_f["index_mcp_abd"], 0.7)
        self.assertNotIn("middle_pip", glove_f)

        # 3) 电流前馈模式 (feedback_mode="linear") 下无接触门控布尔量，按负载比例与前馈力矩同步高亮
        fracs = [0.0] * 20
        fracs[6] = 0.45      # r_index_finger_pip
        nom = [0.0] * 16
        nom[0] = 0.85        # thumb_cmc_flex
        linear_frame = {
            "robot": "sharpa",
            "joint_names": wuji_names,
            "contact": [False] * 20,
            "load_fraction": fracs,
            "feedback_mode": "linear",
            "glove_nominal_nm": nom,
        }
        lfingers, lwuji_f, lglove_f = extract_scene_forces(linear_frame, glove_names)
        self.assertEqual(lfingers, ["index", "thumb"])
        self.assertGreater(lwuji_f["index_pip"], 0.5)
        self.assertGreater(lglove_f["index_pip"], 0.5)
        self.assertGreater(lglove_f["thumb_cmc_flex"], 0.5)

    def test_third_tab_supports_wuji_and_sharpa_switcher(self):
        tools_dir = Path(__file__).resolve().parents[1]
        wrist_html = (tools_dir / "ve33_wrist.html").read_text(encoding="utf-8")
        sharpa_html = (tools_dir / "ve33_sharpa.html").read_text(encoding="utf-8")
        self.assertIn('data-task="sharpa_real"', wrist_html)
        self.assertIn('data-i18n="tab.sharpa_real"', wrist_html)
        self.assertIn('id="lang-toggle"', wrist_html)
        self.assertNotIn('sharpa真机力反馈', wrist_html)
        self.assertNotIn('hand-model-tabs', wrist_html)
        self.assertIn('data-task="sharpa_real"', sharpa_html)
        self.assertIn('data-i18n="tab.sharpa_real"', sharpa_html)
        self.assertIn('id="lang-toggle"', sharpa_html)
        self.assertNotIn('sharpa真机力反馈', sharpa_html)
        self.assertNotIn('hand-model-tabs', sharpa_html)
        self.assertIn('id="robot-tabs"', sharpa_html)
        self.assertIn('data-robot="wuji"', sharpa_html)
        self.assertIn('data-robot="sharpa"', sharpa_html)
        self.assertIn('WujiHand2', sharpa_html)
        self.assertIn('Sharpa WaveSE', sharpa_html)
        self.assertIn('id="feedback-mode-tabs"', sharpa_html)
        self.assertIn('data-fb-mode="linear"', sharpa_html)
        self.assertIn('src="/sharpa-control.js"', sharpa_html)
        self.assertIn('src="/sharpa-viewer.js"', sharpa_html)

    def test_motorhand_materials_three_tier_classification(self):
        from motorhand.materials import classify_motorhand_part, load_cad_components, shell_logo_face_mask
        import trimesh

        root = Path(__file__).resolve().parents[2]
        cases = [
            (root / "assets/hand_motor_ve40/hand_motor_ve40_R", 16),
            (root / "assets/hand_motor_16dof_R", 24),
            (root / "assets/hand_motor_16dof_shell_R", 24),
        ]
        for model_dir, expected_motor_parts in cases:
            by_mesh, _, has_explicit = load_cad_components(model_dir)
            self.assertTrue(has_explicit)
            cats = {m: classify_motorhand_part(c, has_explicit_motor_parts=has_explicit) for m, c in by_mesh.items()}
            self.assertEqual(sum(1 for k in cats.values() if k == "motor_silver"), expected_motor_parts)
            self.assertEqual(cats["thumb_cmc_abd_link.stl"], "nylon_black")
            self.assertEqual(cats["index_mcp_link.stl"], "nylon_black")
            self.assertEqual(cats["index_mcp_link_part_2.stl"], "motor_silver")
            self.assertEqual(cats["index_mcp_drive_link.stl"], "linkage_black_metal")
            if "base_link_part_8.stl" in cats:
                self.assertEqual(cats["base_link_part_8.stl"], "nylon_black")
                shell_mesh = trimesh.load(str(model_dir / "meshes/base_link_part_8.stl"), force="mesh")
                mask = shell_logo_face_mask(shell_mesh.vertices, shell_mesh.faces, by_mesh["base_link_part_8.stl"])
                self.assertIsNotNone(mask)
                self.assertGreater(int(mask.sum()), 2000)
                self.assertLess(int(mask.sum()), len(shell_mesh.faces))
                self.assertIsNone(shell_logo_face_mask(shell_mesh.vertices, shell_mesh.faces, by_mesh["base_link.stl"]))


if __name__ == "__main__":
    unittest.main()
