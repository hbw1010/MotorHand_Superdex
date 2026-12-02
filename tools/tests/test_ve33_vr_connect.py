"""验证 VR 头显连接后端（ADB USB/无线连接、USB VID 检测、局域网过滤与自签名 HTTPS WebXR 服务）。"""

import json
from pathlib import Path
import socket
import ssl
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ve33_quest import WristBridge, wrist_server
import ve33_vr


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


class Ve33VrConnectTest(unittest.TestCase):
    def test_lan_interface_filtering_prefers_wifi_and_skips_clash_tun(self):
        fake_ip_out = "\n".join([
            "1: lo    inet 127.0.0.1/8 scope host lo\\       valid_lft forever",
            "2: enp3s0    inet 192.168.1.10/24 brd 192.168.1.255 scope global enp3s0\\       valid_lft forever",
            "3: wlp4s0    inet 192.168.111.75/22 brd 192.168.111.255 scope global wlp4s0\\       valid_lft forever",
            "4: FlClash    inet 198.18.0.1/30 brd 198.18.0.3 scope global FlClash\\       valid_lft forever",
            "5: docker0    inet 172.17.0.1/16 brd 172.17.255.255 scope global docker0\\       valid_lft forever",
        ])
        fake_proc = subprocess.CompletedProcess(["ip"], 0, stdout=fake_ip_out, stderr="")
        with patch.object(ve33_vr.subprocess, "run", return_value=fake_proc):
            ifaces = ve33_vr.list_lan_interfaces()
        self.assertEqual([i["iface"] for i in ifaces], ["wlp4s0", "enp3s0"])
        self.assertEqual(ifaces[0]["kind"], "Wi-Fi")
        self.assertEqual(ifaces[0]["ip"], "192.168.111.75")

    def test_detect_usb_quest_devices_and_parse_adb_devices(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            qdev = root / "1-4"
            qdev.mkdir()
            (qdev / "idVendor").write_text("2833\n", encoding="utf-8")
            (qdev / "idProduct").write_text("0183\n", encoding="utf-8")
            (qdev / "product").write_text("Quest 3S\n", encoding="utf-8")
            (qdev / "serial").write_text("2G0YC1ZF810001\n", encoding="utf-8")
            other = root / "1-5"
            other.mkdir()
            (other / "idVendor").write_text("046d\n", encoding="utf-8")

            found = ve33_vr.detect_usb_quest_devices(root)
            self.assertEqual(len(found), 1)
            self.assertEqual(found[0]["product"], "Quest 3S")
            self.assertEqual(found[0]["serial"], "2G0YC1ZF810001")

        parsed = ve33_vr.parse_adb_devices_output(
            "List of devices attached\n"
            "2G0YC1ZF810001         device usb:1-4 product:eureka model:Quest_3 device:eureka\n"
            "192.168.111.88:5555    unauthorized\n"
        )
        self.assertEqual(len(parsed), 2)
        self.assertEqual(parsed[0]["transport"], "USB")
        self.assertEqual(parsed[0]["model"], "Quest 3")
        self.assertTrue(parsed[1]["is_wifi"])
        self.assertEqual(parsed[1]["state"], "unauthorized")

    def test_connect_vr_usb_runs_reverse_and_launches_quest_browser(self):
        calls = []

        def fake_adb_run(adb, adb_port, args, timeout=6.0):
            calls.append((adb, adb_port, args))
            return subprocess.CompletedProcess([adb, *args], 0, stdout="Starting: Intent\n", stderr="")

        fake_devs = [{"serial": "2G0YC1ZF810001", "state": "device", "model": "Quest 3",
                      "product": "eureka", "is_wifi": False, "transport": "USB"}]
        with patch.object(ve33_vr, "list_adb_devices", return_value=fake_devs), \
             patch.object(ve33_vr, "_adb_run", side_effect=fake_adb_run):
            res = ve33_vr.connect_vr_usb(8765, adb_bin="/usr/bin/adb")
        self.assertTrue(res["ok"])
        self.assertTrue(res["launched"])
        self.assertEqual(calls[0][2], ["-s", "2G0YC1ZF810001", "reverse", "tcp:8765", "tcp:8765"])
        self.assertIn("http://localhost:8765/", calls[1][2])
        self.assertIn("com.oculus.browser", calls[1][2])

    def test_connect_vr_usb_handles_missing_adb_and_unauthorized_device(self):
        with patch.object(ve33_vr, "find_adb", return_value=None):
            res = ve33_vr.connect_vr_usb(8765)
        self.assertFalse(res["ok"])
        self.assertEqual(res["code"], "no_adb")

        unauth = [{"serial": "2G0YC1ZF810001", "state": "unauthorized", "model": "",
                   "product": "", "is_wifi": False, "transport": "USB"}]
        with patch.object(ve33_vr, "list_adb_devices", return_value=unauth):
            res2 = ve33_vr.connect_vr_usb(8765, adb_bin="/usr/bin/adb")
        self.assertFalse(res2["ok"])
        self.assertEqual(res2["code"], "unauthorized")

    def test_wrist_server_https_and_vr_endpoints(self):
        http_port = _free_port()
        https_port = _free_port()
        while https_port == http_port:
            https_port = _free_port()
        bridge = WristBridge()
        bridge.publish_scene({"version": 1, "frame": 1, "scene_kind": "tabletop"})

        with TemporaryDirectory() as tmp:
            with patch.object(ve33_vr, "vr_cert_dir", return_value=Path(tmp)):
                with wrist_server(bridge, http_port, vr_https_port=https_port):
                    # 1) 本地 HTTP /api/v1/vr/status 返回 HTTPS 端口与局域网地址
                    with urlopen(f"http://127.0.0.1:{http_port}/api/v1/vr/status", timeout=4.0) as resp:
                        st = json.loads(resp.read().decode("utf-8"))
                    self.assertTrue(st["https_active"])
                    self.assertEqual(st["https_port"], https_port)
                    self.assertEqual(st["http_port"], http_port)
                    self.assertFalse(st["wrist_connected"])

                    # 2) 通过自签名 HTTPS 访问首页并提交 WebXR /api/v1/wrist（验证 Origin 放行与位姿接收）
                    tls_ctx = ssl.create_default_context()
                    tls_ctx.check_hostname = False
                    tls_ctx.verify_mode = ssl.CERT_NONE
                    with urlopen(f"https://127.0.0.1:{https_port}/", context=tls_ctx, timeout=4.0) as resp:
                        html = resp.read().decode("utf-8")
                    self.assertIn('id="connect-vr"', html)
                    self.assertIn('id="vr-connect-modal"', html)

                    wrist_req = Request(
                        f"https://127.0.0.1:{https_port}/api/v1/wrist",
                        data=json.dumps({
                            "space": "quest-https",
                            "seq": 1,
                            "pose": [0.1, 1.0, -0.4, 0.0, 0.0, 0.0, 1.0],
                            "align": True,
                        }).encode("utf-8"),
                        headers={
                            "Content-Type": "application/json",
                            "Origin": f"https://127.0.0.1:{https_port}",
                        },
                        method="POST",
                    )
                    with urlopen(wrist_req, context=tls_ctx, timeout=4.0) as resp:
                        self.assertEqual(resp.status, 204)

                    with urlopen(f"http://127.0.0.1:{http_port}/api/v1/vr/status", timeout=4.0) as resp:
                        st2 = json.loads(resp.read().decode("utf-8"))
                    self.assertTrue(st2["wrist_connected"])

                    # 3) 本地 POST /api/v1/vr/connect 调用 connect_vr_usb 并返回 JSON 结果
                    with patch.object(ve33_vr, "find_adb", return_value=None):
                        conn_req = Request(
                            f"http://127.0.0.1:{http_port}/api/v1/vr/connect",
                            data=json.dumps({"mode": "usb"}).encode("utf-8"),
                            headers={
                                "Content-Type": "application/json",
                                "Origin": f"http://127.0.0.1:{http_port}",
                            },
                            method="POST",
                        )
                        with urlopen(conn_req, timeout=4.0) as resp:
                            body = json.loads(resp.read().decode("utf-8"))
                    self.assertFalse(body["ok"])
                    self.assertEqual(body["code"], "no_adb")


if __name__ == "__main__":
    unittest.main()
