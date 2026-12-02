"""验证 Sharpa 独立控制引擎、运行期零位同步、UDP 实时接管与三标签 WebControl 切换。"""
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
    resolve_robot_binary,
    resolve_sharpa_binary,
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

    def test_sharpa_sim_record_and_live_udp_takeover_toggle(self):
        binary = resolve_sharpa_binary(simulation=True)
        self.assertIsNotNone(binary, "sharpa_teleop 应已编译出独立的 motorhand_sharpa")

        rec_name = f"_unittest_takeover_{int(time.time() * 1000)}.jsonl"
        rec_path = RECORDINGS_DIR / rec_name
        mgr = SharpaManager()
        try:
            # 1) 启动离线仿真并录制 22 轴轨迹
            mgr.start({
                "mode": "sim",
                "hand": "right",
                "hardness": 0.3,
                "rate": 50,
                "record_output": True,
                "output_name": rec_name,
                "with_object": True,
            })
            deadline = time.monotonic() + 8.0
            frame = None
            while time.monotonic() < deadline:
                st = mgr.status()
                if st["frame"] is not None and len(st["frame"].get("joint_names", [])) == 22:
                    frame = st["frame"]
                    break
                time.sleep(0.05)
            self.assertIsNotNone(frame, f"未收到 Sharpa 仿真遥测帧，日志: {mgr.status()['logs']}")
            self.assertEqual(len(frame["position_rad"]), 22)
            self.assertEqual(len(frame["glove_motor_rad"]), 12)
            time.sleep(0.8)
            mgr.stop()
            self.assertTrue(rec_path.is_file() and rec_path.stat().st_size > 200)

            # 2) 使用刚录制的轨迹启动 takeover（离线仿真+假手套），并通过 UDP 实时切换接管↔回放
            mgr.start({
                "mode": "takeover",
                "simulation": True,
                "fake_glove": True,
                "hand": "right",
                "hardness": 0.3,
                "rate": 50,
                "trajectory": str(rec_path),
            })
            deadline = time.monotonic() + 8.0
            st = None
            while time.monotonic() < deadline:
                st = mgr.status()
                if st["running"] and st["frame"] is not None:
                    break
                time.sleep(0.05)
            self.assertIsNotNone(st)
            self.assertTrue(st["running"], f"takeover 启动失败，日志: {st['logs']}")
            self.assertTrue(st["can_takeover"])
            self.assertFalse(st["takeover"])

            # 发送接管指令 -> 切换到人手实时接管
            mgr.send_control("takeover")
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                st = mgr.status()
                if st["takeover"]:
                    break
                time.sleep(0.04)
            self.assertTrue(st["takeover"], "未能通过 UDP 实时切换至人手接管模式")

            # 发送恢复回放指令 -> 切换回轨迹回放
            mgr.send_control("replay")
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                st = mgr.status()
                if not st["takeover"]:
                    break
                time.sleep(0.04)
            self.assertFalse(st["takeover"], "未能通过 UDP 恢复轨迹回放模式")
        finally:
            mgr.stop()
            if rec_path.exists():
                rec_path.unlink()

    def test_wuji_robot_switch_16dof_sim_record_takeover_and_scene(self):
        wuji_bin = resolve_robot_binary("wuji", simulation=True)
        self.assertIsNotNone(wuji_bin, "sharpa_teleop 应已编译出独立的 motorhand_wuji")

        rec_name = f"_unittest_wuji_takeover_{int(time.time() * 1000)}.jsonl"
        rec_path = RECORDINGS_DIR / rec_name
        mgr = SharpaManager(hand_model="16dof")
        bridge = SharpaSceneBridge(hand="right", glove_model="16dof", robot="sharpa")
        mgr.attach_scene_bridge(bridge)
        try:
            # 1) 从默认 sharpa 热切换到 wuji，校验状态与 3D 场景重载
            st = mgr.set_robot("wuji")
            self.assertEqual(st["robot"], "wuji")
            self.assertEqual(st["robot_dof"], 20)
            self.assertTrue(st["binary_ready"])
            snap = mgr.scene_snapshot()
            self.assertTrue(snap["ready"])
            self.assertEqual(snap["robot"], "wuji")
            glb = bridge.glb_bytes("right", "16dof", "wuji")
            self.assertIsNotNone(glb)
            self.assertGreater(len(glb), 100_000)

            # 2) 启动 WujiHand2 + 16-DOF 离线仿真并录制 20 轴轨迹
            mgr.start({
                "robot": "wuji",
                "mode": "sim",
                "hand": "right",
                "glove_model": "16dof",
                "hardness": 0.35,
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
                "hardness": 0.35,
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

    def test_third_tab_renamed_and_robot_selector_present(self):
        tools_dir = Path(__file__).resolve().parents[1]
        wrist_html = (tools_dir / "ve33_wrist.html").read_text(encoding="utf-8")
        sharpa_html = (tools_dir / "ve33_sharpa.html").read_text(encoding="utf-8")
        self.assertIn('>真机力反馈</button>', wrist_html)
        self.assertNotIn('sharpa真机力反馈', wrist_html)
        self.assertNotIn('hand-model-tabs', wrist_html)
        self.assertIn('>真机力反馈</button>', sharpa_html)
        self.assertNotIn('sharpa真机力反馈', sharpa_html)
        self.assertNotIn('hand-model-tabs', sharpa_html)
        self.assertIn('data-robot="wuji" aria-pressed="true"', sharpa_html)
        self.assertIn('data-robot="sharpa" aria-pressed="false"', sharpa_html)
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
