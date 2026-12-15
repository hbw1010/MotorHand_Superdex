"""真机力反馈（WujiHand2 / Sharpa WaveSE）遥操、力反馈与实时接管 Web 控制服务（完全独立于外部仓库）。"""
from __future__ import annotations

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from functools import wraps
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[1]
SHARPA_ROOT = ROOT / "sharpa_teleop"
WEB_CONFIG_PATH = SHARPA_ROOT / "config/web_config.json"
PIXI_PYTHON = SHARPA_ROOT / ".pixi/envs/default/bin/python"
FK_WORKER_SCRIPT = SHARPA_ROOT / "tools/scene_fk_worker.py"
DEFAULT_MAPPING = ROOT / "hardware/encos_g4_gateway_12dof/config/right_sim_mapping_12dof.json"
RECORDINGS_DIR = SHARPA_ROOT / "recordings"

from motorhand.hand_profiles import AVAILABLE_HAND_MODELS, get_hand_profile, get_hand_runtime
try:
    from wuji_demo import demo_stage_for_position, export_wuji_demo_jsonl
    from sharpa_demo import export_sharpa_demo_jsonl, sharpa_demo_stage_for_position
except ImportError:
    from tools.wuji_demo import demo_stage_for_position, export_wuji_demo_jsonl
    from tools.sharpa_demo import export_sharpa_demo_jsonl, sharpa_demo_stage_for_position

SHARPA_FINGER_PREFIXES = ("thumb", "index", "middle", "ring", "pinky")
AVAILABLE_ROBOTS = ("wuji", "sharpa")
ROBOT_META = {
    "wuji": {
        "id": "wuji",
        "label": "WujiHand2 (20-DOF)",
        "short_label": "WujiHand2",
        "dof": 20,
        "binary": "motorhand_wuji",
        "default_firmware": "",
        "expected_pn_right": "",
        "expected_pn_left": "",
        "has_clear_latch": False,
        "load_unit": "A",
        "serial_required": False,
        "serial_placeholder": "留空自动选单台设备，或手输 SN",
        "firmware_placeholder": "留空自动识别固件",
    },
    "sharpa": {
        "id": "sharpa",
        "label": "Sharpa WaveSE (22-DOF)",
        "short_label": "Sharpa WaveSE",
        "dof": 22,
        "binary": "motorhand_sharpa",
        "default_firmware": "3.0.10",
        "expected_pn_right": "WaveSE-R-01",
        "expected_pn_left": "WaveSE-L-01",
        "has_clear_latch": True,
        "load_unit": "N·m",
        "serial_required": True,
        "serial_placeholder": "点「自动识别」自动填入或手输 SN",
        "firmware_placeholder": "3.0.10",
    },
}


VALID_FEEDBACK_MODES = ("linear", "driver-impedance", "torque")


def normalize_robot(robot: str | None) -> str:
    value = str(robot or "wuji").strip().lower()
    if value in ("wuji", "wujihand", "wujihand2"):
        return "wuji"
    if value in ("sharpa", "wavese", "sharpa_wavese"):
        return "sharpa"
    raise ValueError(f"不支持的灵巧手型号: {robot}（当前支持 WujiHand2 / Sharpa WaveSE）")


def normalize_feedback_mode(mode: str | None) -> str:
    value = str(mode or "linear").strip().lower()
    if value in ("linear", "current", "current-feedforward", "force-linear"):
        return "linear"
    if value in ("driver-impedance", "impedance"):
        return "driver-impedance"
    if value == "torque":
        return "torque"
    raise ValueError(f"不支持的力反馈模式: {mode}（当前支持 linear / driver-impedance / torque）")


def _load_robot_joint_names(robot: str, hand: str = "right") -> list[str]:
    """从 URDF 提取灵巧手转动关节名列表，使只读连接 (inspect) 帧也能立即驱动 3D FK 与遥测表。"""
    from xml.etree import ElementTree as _ET

    r = normalize_robot(robot)
    side = "left" if hand == "left" else "right"
    if r == "sharpa":
        urdf = SHARPA_ROOT / "assets/sharpa-hand/wave_01" / f"{side}_sharpa_wave" / f"{side}_sharpa_wave.urdf"
    else:
        pad_urdf = SHARPA_ROOT / "assets/wuji-hand2/body/urdf" / f"{side}_pad.urdf"
        urdf = pad_urdf if pad_urdf.is_file() else (SHARPA_ROOT / "assets/wuji-hand2/body/urdf" / f"{side}.urdf")
    if not urdf.is_file():
        return []
    try:
        root = _ET.parse(urdf).getroot()
        return [
            str(j.attrib["name"])
            for j in root.findall("joint")
            if j.attrib.get("type") == "revolute" and j.attrib.get("name")
        ]
    except Exception:
        return []


def _ensure_sharpa_subnet(log_fn=None) -> bool:
    """确保插线的物理有线网口已挂载 Sharpa WaveSE 所需的 192.168.10.0/24 网段。"""
    try:
        addr_proc = subprocess.run(
            ["ip", "-4", "-o", "addr", "show"],
            capture_output=True, text=True, timeout=2, check=False,
        )
        if "192.168.10." in (addr_proc.stdout or ""):
            return True

        sys_net = Path("/sys/class/net")
        wired_nics: list[str] = []
        if sys_net.is_dir():
            for entry in sorted(sys_net.iterdir()):
                nic = entry.name
                if nic == "lo" or nic.startswith(("docker", "br-", "veth", "virbr", "tun", "tap", "wl")):
                    continue
                if (entry / "wireless").exists() or (entry / "bridge").exists():
                    continue
                carrier_file = entry / "carrier"
                try:
                    if carrier_file.is_file() and carrier_file.read_text(encoding="utf-8").strip() == "1":
                        wired_nics.append(nic)
                except OSError:
                    continue
        if not wired_nics:
            return False

        nm_list = subprocess.run(
            ["nmcli", "-t", "-f", "NAME,TYPE", "connection", "show"],
            capture_output=True, text=True, timeout=3, check=False,
        )
        if nm_list.returncode != 0:
            return False

        eth_profiles: list[str] = []
        for line in (nm_list.stdout or "").splitlines():
            if ":" not in line:
                continue
            name, ctype = line.rsplit(":", 1)
            if ctype.strip() == "802-3-ethernet" and name.strip():
                eth_profiles.append(name.strip())
        if "unitree_wuji" in eth_profiles:
            eth_profiles.remove("unitree_wuji")
            eth_profiles.insert(0, "unitree_wuji")

        matched_profile = ""
        for prof in eth_profiles:
            show_proc = subprocess.run(
                ["nmcli", "-g", "ipv4.addresses", "connection", "show", prof],
                capture_output=True, text=True, timeout=2, check=False,
            )
            if "192.168.10." in (show_proc.stdout or ""):
                matched_profile = prof
                break

        if not matched_profile:
            return False

        nic = wired_nics[0]
        up_proc = subprocess.run(
            ["nmcli", "connection", "up", matched_profile, "ifname", nic],
            capture_output=True, text=True, timeout=6, check=False,
        )
        if up_proc.returncode == 0:
            if callable(log_fn):
                log_fn(f"已自动切换有线网口 {nic} 至 {matched_profile} (192.168.10.0/24)")
            time.sleep(0.25)
            return True
    except Exception:
        pass
    return False


def _canonical_wuji_joint(name: str) -> str:
    """将 WujiHand2 / Sharpa 关节名归一化为与 MotorHand 一致的无左右前缀名称（如 r_index_finger_pip / right_index_PIP -> index_pip）。"""
    text = str(name or "").strip().lower()
    for pfx in ("right_", "left_", "r_", "l_"):
        if text.startswith(pfx):
            text = text[len(pfx):]
            break
    text = text.replace("_finger_", "_")
    if text == "thumb_cmc_fe":
        return "thumb_cmc_flex"
    if text == "thumb_cmc_aa":
        return "thumb_cmc_abd"
    if text in ("thumb_mcp_fe", "thumb_mcp_aa"):
        return "thumb_mcp"
    if text.endswith("_mcp_fe"):
        return text[:-7] + "_mcp_flex"
    if text.endswith("_mcp_aa"):
        return text[:-7] + "_mcp_abd"
    if text == "pinky_cmc":
        return "pinky_mcp_flex"
    return text


def _finger_of_joint(canonical_name: str) -> str | None:
    for prefix in SHARPA_FINGER_PREFIXES:
        if canonical_name == prefix or canonical_name.startswith(prefix + "_"):
            return prefix
    return None


def _finite_float(seq, idx: int) -> float | None:
    if not isinstance(seq, (list, tuple)) or idx >= len(seq):
        return None
    val = seq[idx]
    if val is None or isinstance(val, bool):
        return None
    try:
        f = float(val)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def extract_scene_forces(
    frame: dict | None,
    glove_joint_names: list[str] | tuple[str, ...] = (),
) -> tuple[list[str], dict[str, float], dict[str, float]]:
    """从遥测帧提取左右 3D 视口受力高亮强度（contact_fingers, wuji_joint_forces, glove_joint_forces）。"""
    if not isinstance(frame, dict):
        return [], {}, {}

    wuji_forces: dict[str, float] = {}
    glove_forces: dict[str, float] = {}
    fingers: set[str] = set()

    contacts = frame.get("contact") or []
    names = frame.get("joint_names") or []
    filtered_loads = frame.get("filtered_load_nm") or []
    raw_loads = frame.get("load_nm") or []
    load_fracs = frame.get("load_fraction") or []
    feedback_mode = str(frame.get("feedback_mode") or "")
    is_sim_nm = frame.get("load_unit") in ("newton_metre", "Nm") or frame.get("robot") == "sharpa"
    full_scale = 0.35 if is_sim_nm else 0.55

    for idx, (name, hit) in enumerate(zip(names, contacts)):
        if not hit:
            continue
        canon = _canonical_wuji_joint(name)
        finger = _finger_of_joint(canon)
        if finger:
            fingers.add(finger)
        load_val = _finite_float(filtered_loads, idx)
        if load_val is None:
            load_val = _finite_float(raw_loads, idx)
        frac_val = _finite_float(load_fracs, idx)
        load_norm = abs(load_val) / full_scale if load_val is not None else 0.0
        frac_norm = abs(frac_val) * 2.5 if frac_val is not None else 0.0
        norm = min(1.0, max(0.0, load_norm, frac_norm))
        intensity = round(min(1.0, max(0.38, 0.38 + 0.62 * norm)), 3)
        if intensity > wuji_forces.get(canon, 0.0):
            wuji_forces[canon] = intensity

    if feedback_mode == "linear" and not wuji_forces and names:
        for idx, name in enumerate(names):
            frac_val = _finite_float(load_fracs, idx)
            if frac_val is None or abs(frac_val) < 0.18:
                continue
            canon = _canonical_wuji_joint(name)
            finger = _finger_of_joint(canon)
            if finger:
                fingers.add(finger)
            norm = min(1.0, max(0.0, (abs(frac_val) - 0.15) / 0.65))
            intensity = round(min(1.0, max(0.38, 0.38 + 0.62 * norm)), 3)
            if intensity > wuji_forces.get(canon, 0.0):
                wuji_forces[canon] = intensity

    # 1) 将 WujiHand2 / Sharpa 实时受力关节映射到左侧 MotorHand 对应关节（含 PIP/DIP 耦合连杆）
    for canon, val in wuji_forces.items():
        if val > glove_forces.get(canon, 0.0):
            glove_forces[canon] = val
        if canon.endswith("_dip"):
            pip_key = canon[:-4] + "_pip"
            coupled = round(val * 0.85, 3)
            if coupled > glove_forces.get(pip_key, 0.0):
                glove_forces[pip_key] = coupled
        elif canon.endswith("_pip"):
            dip_key = canon[:-4] + "_dip"
            coupled = round(val * 0.7, 3)
            if coupled > glove_forces.get(dip_key, 0.0):
                glove_forces[dip_key] = coupled

    # 2) 融合 MotorHand 实际阻抗/电流前馈力矩输出（仅在真实接触阻抗 kp>0 或纯力矩/电流前馈模式下计入）
    glove_kp = frame.get("glove_driver_kp")
    glove_pd = frame.get("glove_driver_pd_nm")
    glove_nom = frame.get("glove_nominal_nm")

    def _apply_glove_joint(gjoint: str, level: float) -> None:
        val = round(min(1.0, max(0.0, level)), 3)
        if val <= 0.0:
            return
        if val > glove_forces.get(gjoint, 0.0):
            glove_forces[gjoint] = val
        if gjoint.endswith("_pip"):
            dip_key = gjoint[:-4] + "_dip"
            if val > glove_forces.get(dip_key, 0.0):
                glove_forces[dip_key] = val
        finger = _finger_of_joint(gjoint)
        if finger:
            fingers.add(finger)

    if isinstance(glove_kp, list) and glove_joint_names:
        for idx, gjoint in enumerate(glove_joint_names):
            kp = _finite_float(glove_kp, idx) or 0.0
            pd = abs(_finite_float(glove_pd, idx) or 0.0)
            if kp > 1e-6 or pd > 0.05:
                imp = min(1.0, max(0.42, 0.42 + 0.58 * min(1.0, pd / 2.5)))
                _apply_glove_joint(gjoint, imp)
    elif feedback_mode in ("torque", "linear") and isinstance(glove_nom, list) and glove_joint_names:
        for idx, gjoint in enumerate(glove_joint_names):
            nm = abs(_finite_float(glove_nom, idx) or 0.0)
            if nm > 0.15:
                imp = min(1.0, max(0.38, 0.38 + 0.62 * min(1.0, nm / 2.5)))
                _apply_glove_joint(gjoint, imp)

    return sorted(fingers), wuji_forces, glove_forces


class SharpaSceneBridge:
    """独立维护 MotorHand (12-DOF VE40 / 16-DOF) + WujiHand2 并排 3D GLB 与实时 FK 姿态。"""

    def __init__(self, hand: str = "right", glove_model: str = "12dof", robot: str = "wuji"):
        self._lock = threading.Lock()
        self._robot = normalize_robot(robot)
        self._hand = hand
        self._glove_model = get_hand_profile(glove_model).model_id
        self._proc: subprocess.Popen | None = None
        self._glb_path = SHARPA_ROOT / f".cache/{self._robot}_scene_{hand}_{self._glove_model}.glb"
        self._glb_bytes: bytes | None = None
        self._object_pos: list[float] = [0.065, 0.0, 0.26]
        self._object_radius: float = 0.035
        self._bodies: dict[str, list[float]] = {}
        self._seq: int = 0
        self._ready: bool = False
        self._last_fk_ts: float = 0.0
        self._error: str | None = None
        self._start_worker(hand, self._glove_model, self._robot)

    def _start_worker(self, hand: str, glove_model: str, robot: str | None = None) -> None:
        self.close()
        if not PIXI_PYTHON.is_file() or not FK_WORKER_SCRIPT.is_file():
            self._error = "缺少 sharpa_teleop/.pixi 或 scene_fk_worker.py"
            return
        self._robot = normalize_robot(robot or self._robot)
        self._hand = hand
        self._glove_model = get_hand_profile(glove_model).model_id
        self._glb_path = SHARPA_ROOT / f".cache/{self._robot}_scene_{hand}_{self._glove_model}.glb"
        try:
            proc = subprocess.Popen(
                [
                    str(PIXI_PYTHON), str(FK_WORKER_SCRIPT),
                    "--robot", self._robot,
                    "--hand", hand,
                    "--glove-model", self._glove_model,
                    "--glb-out", str(self._glb_path),
                ],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                text=True, bufsize=1,
            )
            line = proc.stdout.readline() if proc.stdout else ""
            if not line:
                proc.terminate()
                self._error = "3D FK 工作进程启动无响应"
                return
            info = json.loads(line)
            if not info.get("ready"):
                proc.terminate()
                self._error = "3D FK 工作进程初始化失败"
                return
            glb_bytes = self._glb_path.read_bytes()
            with self._lock:
                self._proc = proc
                self._glb_bytes = glb_bytes
                self._object_pos = info.get("object_pos", self._object_pos)
                self._object_radius = float(info.get("object_radius", 0.035))
                self._bodies = info.get("bodies", {})
                self._seq += 1
                self._ready = True
                self._error = None
        except (OSError, ValueError) as exc:
            self._error = str(exc)

    def ensure_hand(self, hand: str, glove_model: str | None = None, robot: str | None = None) -> None:
        target_robot = normalize_robot(robot) if robot else self._robot
        target_model = get_hand_profile(glove_model).model_id if glove_model else self._glove_model
        if hand in ("right", "left") and (
            hand != self._hand or target_model != self._glove_model or target_robot != self._robot
        ):
            self._start_worker(hand, target_model, target_robot)

    def update_from_frame(self, frame: dict) -> None:
        now = time.monotonic()
        with self._lock:
            if not self._ready or self._proc is None or self._proc.poll() is not None:
                return
            if now - self._last_fk_ts < 0.018:  # ~55 Hz 上限，保证双窗动画丝滑且不阻塞 UDP 接收
                return
            self._last_fk_ts = now
            proc = self._proc
        payload = {
            "glove_tree_rad": frame.get("glove_tree_rad"),
            "joint_names": frame.get("joint_names"),
            "position_rad": frame.get("position_rad"),
            "qpos": frame.get("qpos"),
            "simulated": bool(frame.get("simulated", False)),
        }
        try:
            assert proc.stdin is not None and proc.stdout is not None
            proc.stdin.write(json.dumps(payload, separators=(",", ":")) + "\n")
            proc.stdin.flush()
            resp_line = proc.stdout.readline()
            if not resp_line:
                return
            resp = json.loads(resp_line)
            bodies = resp.get("bodies")
            if isinstance(bodies, dict):
                with self._lock:
                    self._bodies = bodies
                    self._seq += 1
        except (OSError, ValueError):
            pass

    def glb_bytes(self, hand: str | None = None, glove_model: str | None = None,
                  robot: str | None = None) -> bytes | None:
        target_robot = normalize_robot(robot) if robot else self._robot
        target_hand = hand if hand in ("right", "left") else self._hand
        target_model = get_hand_profile(glove_model).model_id if glove_model else self._glove_model
        if target_hand != self._hand or target_model != self._glove_model or target_robot != self._robot:
            self._start_worker(target_hand, target_model, target_robot)
        with self._lock:
            return self._glb_bytes

    def snapshot(self, *, running: bool, simulated: bool, show_object: bool,
                 contact_fingers: list[str], wuji_joint_forces: dict[str, float] | None = None,
                 glove_joint_forces: dict[str, float] | None = None,
                 demo_mode: bool = False,
                 demo_stage: str = "", playback_paused: bool = False,
                 takeover: bool = False, homing_to_stop: bool = False,
                 homing_to_takeover: bool = False, homed_hold: bool = False) -> dict:
        with self._lock:
            return {
                "ready": self._ready,
                "error": self._error,
                "robot": self._robot,
                "robot_label": ROBOT_META[self._robot]["label"],
                "hand": self._hand,
                "glove_model": self._glove_model,
                "dof": get_hand_profile(self._glove_model).dof,
                "seq": self._seq,
                "running": running,
                "simulated": simulated,
                "demo_mode": demo_mode,
                "demo_stage": demo_stage,
                "playback_paused": playback_paused,
                "homing_to_stop": homing_to_stop,
                "homing_to_takeover": homing_to_takeover,
                "homed_hold": homed_hold,
                "takeover": takeover,
                "show_object": show_object,
                "object_pos": self._object_pos,
                "object_radius": self._object_radius,
                "contact_fingers": contact_fingers,
                "wuji_joint_forces": dict(wuji_joint_forces or {}),
                "glove_joint_forces": dict(glove_joint_forces or {}),
                "bodies": self._bodies,
            }

    def close(self) -> None:
        with self._lock:
            proc = self._proc
            self._proc = None
            self._ready = False
        if proc is not None:
            try:
                if proc.stdin:
                    proc.stdin.close()
                if proc.stdout:
                    proc.stdout.close()
                proc.terminate()
                proc.wait(timeout=2.0)
            except (OSError, subprocess.TimeoutExpired):
                try:
                    proc.kill()
                except OSError:
                    pass


def load_web_config() -> dict:
    """读取真机力反馈 Web 默认配置（sharpa_teleop/config/web_config.json）。"""
    defaults = {
        "default_robot": "sharpa",
        "default_mode": "force-linear",
        "default_feedback_mode": "linear",
        "default_hand": "right",
        "approved_firmware": "3.0.10",
        "expected_pn_right": "WaveSE-R-01",
        "expected_pn_left": "WaveSE-L-01",
        "default_hardness": 1.0,
        "default_rate_hz": 50,
        "skip_glove_home_default": True,
        "sim_with_object_default": False,
        "glove_driver": 2,
    }
    if WEB_CONFIG_PATH.is_file():
        try:
            loaded = json.loads(WEB_CONFIG_PATH.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                defaults.update(loaded)
        except (OSError, ValueError):
            pass
    return defaults

VALID_MODES = (
    "force-contact",
    "force-linear",
    "teleop",
    "takeover",
    "replay",
    "record",
    "sim-teleop",
    "sim",
)
SIM_MODES = {"sim", "sim-teleop"}
HARDWARE_OUTPUT_MODES = {"force-contact", "force-linear", "teleop", "takeover", "replay"}
DUAL_HOME_TIMEOUT_S = 10.0
DUAL_HOME_OK = "MOTORHAND_DUAL_HOME_OK"
UNCONFIRMED_STOP = "灵巧手失能和手套卸力未确认，请立即现场检查"
SHARPA_PREFLIGHT_EXIT = 20
SHARPA_PREFLIGHT_MESSAGE = "Sharpa启动预检未通过，本次未使能或回零"


def _handover_status(frame: dict | None) -> dict:
    """只读原生控制权和保护状态，不能用视图的接触高亮推断控制决策。"""
    frame = frame or {}
    taken = frame.get("takeover") is True
    blocked = taken and frame.get("handover_blocked") is True
    reason = frame.get("handover_reason")
    fingers = frame.get("protected_fingers")
    if not (isinstance(fingers, list) and len(fingers) == 5 and all(type(v) is bool for v in fingers)):
        fingers = [False] * 5
    return {
        "takeover": taken,
        "handover_blocked": blocked,
        "handover_reason": reason if blocked and isinstance(reason, str) else "",
        "handover_blending": frame.get("takeover") is False and frame.get("handover_blending") is True,
        "protected_fingers": list(fingers),
    }


class SharpaPreflightRejected(RuntimeError):
    """仅用于本次原生启动明确拒绝、尚未进入使能阶段的请求。"""


def _control_error_reply(error: Exception, status: dict) -> dict:
    reply = {"error": str(error), "status": status}
    if isinstance(error, SharpaPreflightRejected):
        reply["preflight_rejected"] = True
    return reply


def _exclusive_control(method):
    """串行化设备操作，状态轮询和急停不等待控制锁。"""
    @wraps(method)
    def guarded(self, *args, **kwargs):
        if not self._operation.acquire(blocking=False):
            raise ValueError("设备正在执行其他操作，请稍后重试")
        try:
            return method(self, *args, **kwargs)
        finally:
            self._operation.release()
    return guarded


def _extract_json_from_stdout(stdout: str, expect_type: type):
    """SDK 可能向 stdout 输出日志行，倒序提取真正的 JSON 结果行。"""
    for line in reversed(stdout.splitlines()):
        text = line.strip()
        if not text:
            continue
        if expect_type is list and not text.startswith("["):
            continue
        if expect_type is dict and not text.startswith("{"):
            continue
        try:
            obj = json.loads(text)
        except json.JSONDecodeError:
            continue
        if isinstance(obj, expect_type):
            return obj
    raise RuntimeError(f"未能从 motorhand_wuji 输出中解析有效 JSON：{stdout.strip()[-200:]}")


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def resolve_robot_binary(robot: str = "wuji", simulation: bool = False) -> Path | None:
    """按灵巧手型号解析原生控制二进制；优先含真实 SDK 的构建产物。"""
    bin_name = ROBOT_META[normalize_robot(robot)]["binary"]
    hw_bin = SHARPA_ROOT / ".cache/sharpa-control" / bin_name
    sim_bin = SHARPA_ROOT / ".cache/sharpa-sim-control" / bin_name
    if simulation:
        for cand in (hw_bin, sim_bin):
            if cand.is_file():
                return cand
        return None
    return hw_bin if hw_bin.is_file() else None


def resolve_sharpa_binary(simulation: bool = False) -> Path | None:
    """向后兼容别名：解析 Sharpa WaveSE 控制二进制。"""
    return resolve_robot_binary("sharpa", simulation=simulation)


def build_runtime_mapping(zero_path: Path | None, base_mapping: Path | None = None,
                          hand_model: str = "12dof", *, require_zero: bool = False) -> Path:
    """将当前标零文件中的 12/16 轴零偏同步叠加到对应型号映射文件，使 WujiHand2 链路复用同一套零位。"""
    spec = get_hand_profile(hand_model)
    source = base_mapping if base_mapping is not None else spec.mapping_path
    data = json.loads(source.read_text(encoding="utf-8"))
    if require_zero and (zero_path is None or not zero_path.is_file()):
        raise ValueError(f"未找到 {spec.label} 标零文件，禁止双端回零")
    if zero_path is not None and zero_path.is_file():
        try:
            saved = json.loads(zero_path.read_text(encoding="utf-8"))
            zero_deg = saved.get("zero_deg", {})
            motors = data.get("motors", {})
            if require_zero and (not isinstance(zero_deg, dict) or set(zero_deg) != set(motors)
                                 or len(motors) != spec.dof):
                raise ValueError("手套标零数据与当前型号的轴数或编号不符")
            for key, entry in motors.items():
                if key in zero_deg:
                    new_zero = float(zero_deg[key])
                    if require_zero and not math.isfinite(new_zero):
                        raise ValueError("手套标零角度非有限")
                    old_zero = float(entry["zero_deg"])
                    delta = new_zero - old_zero
                    entry["zero_deg"] = new_zero
                    entry["min_deg"] = float(entry["min_deg"]) + delta
                    entry["max_deg"] = float(entry["max_deg"]) + delta
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
            if require_zero:
                raise ValueError(f"无法使用当前手套标零文件：{exc}") from exc
    out = SHARPA_ROOT / f".cache/runtime_glove_mapping_{spec.model_id}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    tmp.replace(out)
    return out


class SharpaManager:
    """管理真机力反馈（WujiHand2）子进程、UDP 实时遥测与接管控制（并列支持 12-DOF 与 16-DOF）。"""

    def __init__(self, *, glove_port: str | None = None, zero_path: Path | None = None,
                 binary_override: Path | None = None, hand_model: str = "12dof",
                 robot: str = "wuji"):
        web_cfg = load_web_config()
        self.glove_port = glove_port or ""
        self.zero_path = zero_path
        self.binary_override = binary_override
        self._lock = threading.RLock()
        self._operation = threading.RLock()
        self._servo_home_busy = False
        self._servo_cancel = threading.Event()
        self._dual_home_ok = False
        self._dual_home_started = threading.Event()
        self._home_fault = False
        self._session_simulated = False
        self._session_fake_glove = False
        self._stopping = False
        self._robot: str = normalize_robot(robot)
        self._hand_model: str = get_hand_profile(hand_model).model_id
        self._proc: subprocess.Popen | None = None
        self._preflight_proc: subprocess.Popen | None = None
        self._mode: str = ""
        self._hand: str = "right"
        self._serial: str = ""
        self._pn: str = ""
        self._firmware: str = ""
        self._device_address: str = ""
        self._device_connected: bool = False
        self._has_scanned: bool = False
        self._discovering: bool = False
        self._feedback_mode: str = normalize_feedback_mode(web_cfg.get("default_feedback_mode", "linear"))
        self._on_glove_port_auto_connected = None
        self._telemetry_sock: socket.socket | None = None
        self._telemetry_thread: threading.Thread | None = None
        self._log_thread: threading.Thread | None = None
        self._control_port: int = 0
        self._stop_rx = threading.Event()
        self._latest_frame: dict | None = None
        self._latest_frame_ts: float = 0.0
        self._logs: deque[str] = deque(maxlen=80)
        self._discovered: list[dict] = []
        self._last_inspect: dict | None = None
        self._last_error: str | None = None
        self._exit_code: int | None = None
        self._active_output: str = ""
        self._with_object: bool = False
        self._demo_axes_active: bool = False
        self._demo_axes: list[float] = [0.0] * get_hand_profile(self._hand_model).dof
        self._glove_joint_names: list[str] = [m.joint for m in get_hand_runtime(self._hand_model).load_mapping().motors]
        self._demo_session: bool = False
        self._demo_takeover_anchor: list[float] | None = None
        self._demo_simulated: bool = False
        self._demo_stage: str = ""
        self._demo_stage_index: int = 0
        self._scene_bridge: SharpaSceneBridge | None = None

    def set_feedback_mode(self, feedback_mode: str) -> dict:
        mode = normalize_feedback_mode(feedback_mode)
        with self._lock:
            self._feedback_mode = mode
            if isinstance(self._latest_frame, dict) and not self.is_running():
                self._latest_frame["feedback_mode"] = mode
        label_cn = (
            "电流前馈 (MIT τ_ff)"
            if mode == "linear"
            else ("纯力矩接触" if mode == "torque" else "位置阻抗 (Pos+Kp+Kd)")
        )
        self._append_log(f"力反馈模式已切换为: {label_cn}")
        return self.status()

    def require_demo_stopped(self) -> None:
        with self._lock:
            if self._robot == "sharpa" and self._demo_session and self.is_running():
                raise ValueError("请先手动停止当前 Sharpa 演示，再启动或切换任务")

    @_exclusive_control
    def set_robot(self, robot: str) -> dict:
        self.require_demo_stopped()
        target = normalize_robot(robot)
        if self.is_running():
            self.stop()
        with self._lock:
            changed = target != self._robot
            self._robot = target
            if changed:
                self._discovered = []
                self._last_inspect = None
                self._serial = ""
                self._pn = ""
                self._firmware = ""
                self._device_address = ""
                self._device_connected = False
                self._latest_frame = None
                self._latest_frame_ts = 0.0
                self._last_error = None
                self._demo_axes_active = False
        if self._scene_bridge is not None:
            self._scene_bridge.ensure_hand(self._hand, self._hand_model, target)
        if changed:
            self._append_log(f"切换灵巧手目标: {ROBOT_META[target]['label']}")
        return self.status()

    @_exclusive_control
    def set_hand_model(self, hand_model: str) -> dict:
        self.require_demo_stopped()
        spec = get_hand_profile(hand_model)
        if self.is_running():
            self.stop()
        with self._lock:
            self._hand_model = spec.model_id
            self._demo_axes_active = False
            self._demo_axes = [0.0] * spec.dof
            self._glove_joint_names = [m.joint for m in get_hand_runtime(spec.model_id).load_mapping().motors]
            self._latest_frame = None
            self._latest_frame_ts = 0.0
            self._last_error = None
        if self._scene_bridge is not None:
            self._scene_bridge.ensure_hand(self._hand, spec.model_id, self._robot)
        return self.status()

    def attach_scene_bridge(self, bridge: SharpaSceneBridge) -> None:
        self._scene_bridge = bridge

    def _binary(self, simulation: bool = False, robot: str | None = None) -> Path:
        if self.binary_override is not None:
            return self.binary_override
        target = normalize_robot(robot or self._robot)
        path = resolve_robot_binary(target, simulation=simulation)
        if path is None:
            bin_name = ROBOT_META[target]["binary"]
            raise RuntimeError(f"未找到编译好的 {bin_name} 可执行文件，请先重新编译 sharpa_teleop")
        return path

    def _append_log(self, line: str) -> None:
        text = line.rstrip("\r\n")
        if not text:
            return
        stamp = datetime.now().strftime("%H:%M:%S")
        with self._lock:
            self._logs.append(f"[{stamp}] {text}")

    def list_recordings(self) -> list[dict]:
        RECORDINGS_DIR.mkdir(parents=True, exist_ok=True)
        items = []
        for p in sorted(RECORDINGS_DIR.glob("*.jsonl"), key=lambda x: x.stat().st_mtime, reverse=True):
            st = p.stat()
            rec_robot = "wuji" if p.name.lower().startswith("wuji") else "sharpa"
            try:
                with p.open("r", encoding="utf-8") as fh:
                    first = fh.readline().strip()
                if first:
                    hdr = json.loads(first)
                    if isinstance(hdr, dict) and hdr.get("robot"):
                        rec_robot = str(hdr["robot"]).strip().lower()
            except (OSError, ValueError):
                pass
            if rec_robot not in AVAILABLE_ROBOTS:
                continue
            items.append({
                "name": p.name,
                "path": str(p),
                "robot": rec_robot,
                "size_kb": round(st.st_size / 1024.0, 1),
                "mtime": datetime.fromtimestamp(st.st_mtime).strftime("%Y-%m-%d %H:%M:%S"),
            })
        return items

    def is_running(self) -> bool:
        with self._lock:
            return self._proc is not None and self._proc.poll() is None

    def _discover_single_robot(self, robot_id: str) -> list[dict]:
        meta = ROBOT_META[robot_id]
        binary = resolve_robot_binary(robot_id, simulation=False)
        if binary is None:
            return []
        proc = subprocess.run(
            [str(binary), "discover", "--root", str(SHARPA_ROOT)],
            capture_output=True, text=True, timeout=10, check=False,
        )
        if proc.returncode != 0:
            err = (proc.stderr or proc.stdout or f"{meta['short_label']} 设备发现失败").strip()
            raise RuntimeError(err)
        raw = _extract_json_from_stdout(proc.stdout, list)
        out = []
        for item in raw:
            if not isinstance(item, dict):
                continue
            entry = dict(item)
            entry["robot"] = robot_id
            entry["robot_label"] = meta["short_label"]
            entry.setdefault("address", "")
            entry.setdefault("hand", "right")
            entry.setdefault("firmware", meta["default_firmware"])
            out.append(entry)
        return out

    def _auto_connect_glove_port(self) -> str:
        """若当前尚未绑定 MotorHand 串口，自动检测并连接可读写 USB 串口。"""
        if self.glove_port and Path(self.glove_port).exists():
            return self.glove_port
        try:
            from motorhand.serial_ports import pick_default_motorhand_port

            cand = pick_default_motorhand_port() or ""
            if cand and Path(cand).exists() and os.access(cand, os.R_OK | os.W_OK):
                resolved = str(Path(cand).resolve())
                self.glove_port = resolved
                self._append_log(f"已自动连接 MotorHand 串口: {resolved}")
                cb = self._on_glove_port_auto_connected
                if callable(cb):
                    try:
                        cb(resolved)
                    except Exception:
                        pass
        except Exception:
            pass
        return self.glove_port

    def _apply_inspect_preview(self, data: dict, *, robot: str, hand: str, pn: str = "", address: str = "") -> None:
        """将只读连接 (inspect) 返回的真机姿态同步至状态缓存与 3D 视窗，实现自动连接即所见。"""
        joint_names = _load_robot_joint_names(robot, hand)
        pos = data.get("position_rad")
        load_unit = "newton_metre" if robot == "sharpa" else "ampere"
        preview_frame = {
            **data,
            "robot": robot,
            "hand": hand,
            "joint_names": joint_names if (isinstance(pos, list) and len(joint_names) == len(pos)) else [],
            "load_unit": load_unit,
            "feedback_mode": self._feedback_mode,
            "simulated": False,
        }
        with self._lock:
            self._device_connected = True
            self._home_fault = False
            self._hand = hand
            if data.get("serial"):
                self._serial = str(data["serial"])
            if data.get("firmware"):
                self._firmware = str(data["firmware"])
            if pn:
                self._pn = pn
            if address:
                self._device_address = address
            if not self.is_running():
                self._latest_frame = preview_frame
                self._latest_frame_ts = time.monotonic()
        if self._scene_bridge is not None and preview_frame["joint_names"]:
            self._scene_bridge.update_from_frame(preview_frame)

    @_exclusive_control
    def discover(self, robot: str | None = None, *, auto_connect: bool = True) -> list[dict]:
        if self.is_running():
            raise ValueError("控制会话运行期间不能执行设备发现，请先安全停止")

        with self._lock:
            self._discovering = True
            self._device_connected = False
            self._last_inspect = None
        try:
            if auto_connect:
                self._auto_connect_glove_port()

            mode = str(robot or "auto").strip().lower()
            if mode in ("auto", "all"):
                targets = [r for r in AVAILABLE_ROBOTS if resolve_robot_binary(r, simulation=False) is not None]
                if not targets:
                    raise RuntimeError("未找到 WujiHand2 或 Sharpa WaveSE 真机二进制产物")
            else:
                r = normalize_robot(mode)
                if r != self._robot:
                    self.set_robot(r)
                if resolve_robot_binary(r, simulation=False) is None:
                    raise RuntimeError(f"未找到 {ROBOT_META[r]['short_label']} 真机二进制产物 {ROBOT_META[r]['binary']}")
                targets = [r]

            if "sharpa" in targets:
                _ensure_sharpa_subnet(self._append_log)

            found: list[dict] = []
            errors: list[str] = []
            with ThreadPoolExecutor(max_workers=len(targets)) as pool:
                futs = {r: pool.submit(self._discover_single_robot, r) for r in targets}
                for r, fut in futs.items():
                    try:
                        found.extend(fut.result())
                    except Exception as exc:
                        errors.append(f"{ROBOT_META[r]['short_label']}: {exc}")

            if not found and errors:
                joined = "；".join(errors)
                with self._lock:
                    self._discovered = []
                    self._has_scanned = True
                    self._device_connected = False
                    self._last_error = joined
                self._append_log(f"discover 失败: {joined}")
                if len(targets) == 1:
                    raise RuntimeError(errors[0])
                return []

            with self._lock:
                self._discovered = found
                self._has_scanned = True
                self._last_error = None
                prev_serial = self._serial
                prev_robot = self._robot

            if not found:
                with self._lock:
                    self._device_connected = False
                self._append_log("自动扫描完成：未检测到在线真机灵巧手")
                return []

            picked = None
            if len(found) == 1:
                picked = found[0]
            else:
                for d in found:
                    if prev_serial and d.get("serial") == prev_serial:
                        picked = d
                        break
                if picked is None:
                    for d in found:
                        if d.get("robot") == prev_robot:
                            picked = d
                            break
                if picked is None:
                    picked = found[0]

            p_robot = normalize_robot(picked.get("robot") or prev_robot)
            p_hand = picked["hand"] if picked.get("hand") in ("right", "left") else self._hand
            p_serial = str(picked.get("serial") or "")
            p_pn = str(picked.get("pn") or "")
            p_fw = str(picked.get("firmware") or ROBOT_META[p_robot]["default_firmware"] or "")
            p_addr = str(picked.get("address") or "")

            if p_robot != self._robot:
                self.set_robot(p_robot)
            with self._lock:
                self._discovered = found
                self._has_scanned = True
                self._hand = p_hand
                self._serial = p_serial
                self._pn = p_pn
                self._firmware = p_fw
                self._device_address = p_addr
            if self._scene_bridge is not None:
                self._scene_bridge.glb_bytes(hand=p_hand, glove_model=self._hand_model, robot=p_robot)

            ip_tag = f" · {p_addr}" if p_addr else ""
            hand_cn = "左手" if p_hand == "left" else "右手"
            if len(found) == 1:
                self._append_log(f"自动识别到设备：{picked['robot_label']} {hand_cn} (SN={p_serial}{ip_tag})")
            else:
                self._append_log(f"自动扫描完成：发现 {len(found)} 台灵巧手，已选中 {picked['robot_label']} ({p_serial})")

            if auto_connect:
                try:
                    info = self.inspect(
                        p_serial,
                        hand=p_hand,
                        firmware=p_fw,
                        pn=p_pn,
                        robot=p_robot,
                        address=p_addr,
                    )
                    self._append_log(
                        f"已自动连接真机：{picked['robot_label']} {hand_cn} (SN={info.get('serial') or p_serial}{ip_tag}) · 力反馈默认电流前馈模式"
                    )
                except Exception as exc:
                    with self._lock:
                        self._device_connected = False
                        self._last_error = str(exc)
                    self._append_log(f"自动连接握手未通过: {exc}")
            return found
        finally:
            with self._lock:
                self._discovering = False

    @_exclusive_control
    def clear_link_latch(self, serial: str) -> dict:
        if self.is_running():
            raise ValueError("控制会话运行期间不能执行清除网线锁存，请先安全停止")
        if not ROBOT_META[self._robot]["has_clear_latch"]:
            raise ValueError(f"{ROBOT_META[self._robot]['short_label']} 无需清网线锁存（仅 Sharpa WaveSE 适用）")
        if not serial or not serial.strip():
            raise ValueError("请先填写或发现 Sharpa 序列号 (SN)")
        binary = self._binary(simulation=False)
        proc = subprocess.run(
            [str(binary), "clear-link-latch", "--root", str(SHARPA_ROOT), "--serial", serial.strip()],
            capture_output=True, text=True, timeout=12, check=False,
        )
        if proc.returncode != 0:
            err = (proc.stderr or proc.stdout or "清除网线锁存失败").strip()
            with self._lock:
                self._last_error = err
            self._append_log(f"clear-link-latch 失败: {err}")
            raise RuntimeError(err)
        data = _extract_json_from_stdout(proc.stdout, dict)
        with self._lock:
            self._last_error = None
        self._append_log(f"已清除网线锁存 (0x0907): {data}")
        return data

    @_exclusive_control
    def inspect(self, serial: str, *, hand: str = "right", firmware: str = "", pn: str = "",
                robot: str | None = None, address: str = "") -> dict:
        if self.is_running():
            raise ValueError("控制会话运行期间不能执行只读体检，请先安全停止")
        if robot and normalize_robot(robot) != self._robot:
            self.set_robot(robot)
        meta = ROBOT_META[self._robot]
        if meta["serial_required"] and (not serial or not serial.strip()):
            raise ValueError(f"请先填写或发现 {meta['short_label']} 序列号 (SN)")
        if hand not in ("right", "left"):
            raise ValueError("手侧必须为 right 或 left")
        with self._lock:
            self._device_connected = False
            self._last_inspect = None
        binary = self._binary(simulation=False)
        cmd = [str(binary), "inspect", "--root", str(SHARPA_ROOT), "--hand", hand]
        if serial and serial.strip():
            cmd += ["--serial", serial.strip()]
        if firmware and firmware.strip():
            cmd += ["--approved-firmware", firmware.strip()]
        if pn and pn.strip() and self._robot == "sharpa":
            cmd += ["--expected-pn", pn.strip()]
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=12, check=False)
        if proc.returncode != 0:
            err = (proc.stderr or proc.stdout or "只读体检失败").strip()
            with self._lock:
                self._device_connected = False
                self._last_error = err
            self._append_log(f"inspect 失败: {err}")
            raise RuntimeError(err)
        data = _extract_json_from_stdout(proc.stdout, dict)
        actual_serial = str(data.get("serial") or "").strip()
        if (data.get("robot") != self._robot or data.get("hand") != hand
                or not actual_serial or actual_serial.upper().startswith(("SIM-", "AUTO-"))
                or (serial and serial.strip() != actual_serial) or data.get("simulated")
                or not data.get("firmware") or (firmware and data.get("firmware") != firmware.strip())
                or data.get("fault") is not False):
            raise RuntimeError("真机体检身份不匹配或设备有故障，请重新识别")
        with self._lock:
            self._last_inspect = data
            self._last_error = None
        self._apply_inspect_preview(
            data,
            robot=self._robot,
            hand=hand,
            pn=pn.strip() if pn else self._pn,
            address=address.strip() if address else self._device_address,
        )
        self._append_log(f"连接校验通过 ({meta['short_label']}): {data.get('serial')} ({data.get('firmware')}) fault={data.get('fault')}")
        return data

    def _resolve_auto_device(self, hand: str, options: dict, meta: dict) -> tuple[str, str, dict]:
        """真机启动未指定 SN 时，优先匹配缓存或现场扫描的唯一在线灵巧手。"""
        with self._lock:
            cached = [d for d in self._discovered if d.get("robot", self._robot) == self._robot]
        if not cached:
            try:
                cached = self.discover(robot=self._robot, auto_connect=False)
            except Exception:
                cached = []
        by_hand = [d for d in cached if d.get("hand") == hand]
        pool = by_hand if by_hand else cached
        if len(pool) == 1:
            picked = pool[0]
            serial = str(picked.get("serial") or "").strip()
            resolved_hand = picked["hand"] if picked.get("hand") in ("right", "left") else hand
            resolved_opts = dict(options)
            if not str(resolved_opts.get("firmware", "")).strip() and picked.get("firmware"):
                resolved_opts["firmware"] = str(picked["firmware"])
            if not str(resolved_opts.get("pn", "")).strip() and picked.get("pn"):
                resolved_opts["pn"] = str(picked["pn"])
            return serial, resolved_hand, resolved_opts
        if meta["serial_required"]:
            if len(pool) > 1:
                raise ValueError(f"检测到多台 {meta['short_label']}，请先在页面下拉选择目标设备")
            raise ValueError(f"网口未检测到在线 {meta['short_label']}，请检查网线/供电后重试")
        return "", hand, options

    @_exclusive_control
    def start(self, options: dict, *, demo_session: bool = False) -> dict:
        self.require_demo_stopped()
        replace_running = bool(options.get("replace_running", False))
        with self._lock:
            is_running = self._proc is not None and self._proc.poll() is None
            running_sim = self._session_simulated
        if is_running:
            if replace_running and running_sim:
                self._append_log("自动停止当前离线仿真，切换至新任务…")
                self.stop()
            else:
                raise ValueError("当前真机力反馈会话正在运行，请先安全停止")

        if options.get("robot"):
            req_robot = normalize_robot(options.get("robot"))
            if req_robot != self._robot:
                self.set_robot(req_robot)
        meta = ROBOT_META[self._robot]

        req_fb_mode = options.get("feedback_mode")
        feedback_mode = normalize_feedback_mode(req_fb_mode) if req_fb_mode else self._feedback_mode
        with self._lock:
            self._feedback_mode = feedback_mode

        raw_mode = str(options.get("mode") or "").strip()
        if not raw_mode:
            mode = "force-linear" if feedback_mode == "linear" else "force-contact"
        elif raw_mode == "force-contact" and feedback_mode == "linear":
            mode = "force-linear"
        else:
            mode = raw_mode
        if mode not in VALID_MODES:
            raise ValueError(f"不支持的运行模式: {mode}")
        simulation = mode in SIM_MODES or bool(options.get("simulation", False))
        sharpa_demo = demo_session and self._robot == "sharpa"
        # 真机演示只能使用用户确认的串口和已体检设备，不在确认后重新扫描替换。
        if not simulation and not sharpa_demo:
            self._auto_connect_glove_port()
            if self._robot == "sharpa":
                _ensure_sharpa_subnet(self._append_log)
        hand = str(options.get("hand", "right")).strip()
        if hand not in ("right", "left"):
            raise ValueError("手侧必须为 right 或 left")
        serial = str(options.get("serial", "")).strip()
        if not simulation and not serial:
            serial, hand, options = self._resolve_auto_device(hand, options, meta)
        execute = bool(options.get("execute", False))
        feedback = bool(options.get("feedback", mode in ("force-contact", "force-linear", "takeover")))
        needs_execute = (not simulation and mode in HARDWARE_OUTPUT_MODES) or (mode == "sim-teleop" and feedback)
        if needs_execute and not execute:
            raise ValueError("真机出力需显式确认 (--execute)")

        hardness = float(options.get("hardness", 1.0))
        if not 0.0 <= hardness <= 1.0:
            raise ValueError("力反馈硬度应在 0.0 ~ 1.0 之间")
        rate = int(options.get("rate", 50))
        if not 1 <= rate <= 200:
            raise ValueError("控制频率应在 1 ~ 200 Hz 之间")

        trajectory = str(options.get("trajectory", "")).strip()
        if mode in ("replay", "takeover"):
            if not trajectory:
                raise ValueError(f"回放/接管模式必须选择一条 {meta['dof']} 轴轨迹文件 (.jsonl)")
            traj_path = Path(trajectory)
            if not traj_path.is_absolute():
                traj_path = (RECORDINGS_DIR / traj_path).resolve()
            if not traj_path.is_file():
                raise ValueError(f"轨迹文件不存在: {traj_path}")
            trajectory = str(traj_path)

        output_path = ""
        if mode == "record" or bool(options.get("record_output", False)):
            RECORDINGS_DIR.mkdir(parents=True, exist_ok=True)
            custom = str(options.get("output_name", "")).strip()
            if custom:
                safe_name = Path(custom).name
                if not safe_name.endswith(".jsonl"):
                    safe_name += ".jsonl"
            else:
                safe_name = f"{self._robot}-{mode}-{datetime.now().strftime('%Y%m%d-%H%M%S')}.jsonl"
            output_path = str(RECORDINGS_DIR / safe_name)

        glove_model = get_hand_profile(options.get("glove_model") or options.get("hand_model") or self._hand_model).model_id
        spec = get_hand_profile(glove_model)
        binary = self._binary(simulation=simulation)
        telemetry_port = _free_udp_port()
        control_port = _free_udp_port()
        zero_for_model = self.zero_path if (self.zero_path is not None and glove_model == self._hand_model) else spec.default_zero_path
        mapping_path = build_runtime_mapping(None if sharpa_demo and simulation else zero_for_model, hand_model=glove_model,
                                             require_zero=not simulation and mode in HARDWARE_OUTPUT_MODES)

        cmd = [
            str(binary), mode,
            "--root", str(SHARPA_ROOT),
            "--hand", hand,
            "--glove-model", glove_model,
            "--mapping", str(mapping_path),
            "--rate", str(rate),
            "--curves-port", str(telemetry_port),
            "--control-port", str(control_port),
            "--feedback-hardness", f"{hardness:.3f}",
        ]
        if mode != "record":
            cmd += ["--feedback-mode", feedback_mode]
        if simulation and mode not in SIM_MODES:
            cmd.append("--simulation")
            if bool(options.get("fake_glove", False)):
                cmd.append("--fake-glove")
        if serial and not simulation:
            cmd += ["--serial", serial]
        firmware = str(options.get("firmware") or (self._firmware if not simulation else "")).strip()
        if firmware and not simulation:
            cmd += ["--approved-firmware", firmware]
        pn = str(options.get("pn") or (self._pn if not simulation else "")).strip()
        if pn and not simulation and self._robot == "sharpa":
            cmd += ["--expected-pn", pn]
        if execute:
            cmd.append("--execute")
        if mode in SIM_MODES and feedback:
            cmd.append("--feedback")
        if simulation and bool(options.get("with_object", True)):
            cmd.append("--with-object")
        if bool(options.get("skip_glove_home", True)) and not bool(options.get("fake_glove", False)):
            cmd.append("--no-glove-home")
        if trajectory:
            cmd += ["--trajectory", trajectory]
        if bool(options.get("loop", False)):
            cmd.append("--loop")
        if output_path:
            cmd += ["--output", output_path]

        env = os.environ.copy()
        if simulation and (mode == "sim" or options.get("fake_glove")):
            env.pop("MOTORHAND_GLOVE_PORT", None)
            env.pop("MOTORHAND_GLOVE_DRIVER", None)
        else:
            env["MOTORHAND_GLOVE_DRIVER"] = "2"
            if self.glove_port:
                env["MOTORHAND_GLOVE_PORT"] = self.glove_port

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", telemetry_port))
        sock.settimeout(0.1)

        with self._lock:
            self._stop_rx.clear()
            self._telemetry_sock = sock
            self._control_port = control_port
            self._hand_model = glove_model
            self._mode = mode
            self._hand = hand
            self._session_simulated = simulation
            self._session_fake_glove = mode == "sim" or (simulation and bool(options.get("fake_glove")))
            self._device_connected = False
            self._last_inspect = None
            if simulation:
                self._serial = serial or f"SIM-{self._robot.upper()}-{'LEFT' if hand == 'left' else 'RIGHT'}"
            else:
                self._serial = serial or "AUTO-USB"
                if firmware:
                    self._firmware = firmware
                if pn:
                    self._pn = pn
            self._latest_frame = None
            self._latest_frame_ts = 0.0
            self._last_error = None
            self._exit_code = None
            self._active_output = output_path
            self._with_object = bool(simulation and options.get("with_object", True))
            self._demo_axes_active = False
            self._demo_axes = [0.0] * spec.dof
            self._demo_session = demo_session
            self._demo_takeover_anchor = None
            self._demo_simulated = bool(self._demo_session and simulation)
            self._demo_stage_index, self._demo_stage = self._stage_at(0.) if demo_session else (0, "")
            self._logs.clear()
        if self._scene_bridge is not None:
            self._scene_bridge.ensure_hand(hand, glove_model, self._robot)

        self._append_log("启动命令: " + " ".join(cmd))
        try:
            proc = subprocess.Popen(
                cmd,
                cwd=str(SHARPA_ROOT),
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
            )
        except OSError as exc:
            sock.close()
            with self._lock:
                self._telemetry_sock = None
                self._control_port = 0
                self._last_error = str(exc)
            raise

        with self._lock:
            self._proc = proc
            self._preflight_proc = proc if self._robot == "sharpa" and not simulation and mode in HARDWARE_OUTPUT_MODES else None

        self._telemetry_thread = threading.Thread(target=self._rx_loop, args=(sock,), daemon=True)
        self._telemetry_thread.start()
        self._log_thread = threading.Thread(target=self._log_loop, args=(proc,), daemon=True)
        self._log_thread.start()
        return self.status()

    def _check_teleop_fault(self, sock: socket.socket) -> bool:
        """只监控已开始发布实时状态的真机进程。回零另有独立超时和完成回执。"""
        with self._lock:
            if self._telemetry_sock is not sock:
                return True
            proc = self._proc
            if (self._session_simulated or self._mode not in HARDWARE_OUTPUT_MODES
                    or self._stopping or self._servo_home_busy or not self._latest_frame_ts
                    or proc is None or proc.poll() is not None):
                return False
            fault = (self._latest_frame or {}).get("fault") is True
            if not fault and time.monotonic() - self._latest_frame_ts <= 0.5:
                return False
            # 不以杀进程代替失能。SIGTERM 通知原生控制器直接失能，并保留 SDK 停机工作器。
            self._home_fault = True
            self._device_connected = False
            reason = "灵巧手报告故障" if fault else "遥操反馈中断超过 500 ms"
            self._last_error = f"{reason}。{UNCONFIRMED_STOP}"
            try:
                proc.send_signal(signal.SIGTERM)
            except OSError as exc:
                self._last_error += f"（停止请求发送失败，{exc}）"
            self._append_log(self._last_error)
            return True

    def _rx_loop(self, sock: socket.socket) -> None:
        while not self._stop_rx.is_set():
            try:
                data, _ = sock.recvfrom(65536)
            except socket.timeout:
                if self._check_teleop_fault(sock):
                    return
                continue
            except OSError:
                break
            try:
                frame = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if isinstance(frame, dict):
                if frame.get("robot") == "sharpa":
                    frame.setdefault("load_unit", "newton_metre")
                with self._lock:
                    if self._telemetry_sock is not sock:
                        return
                    self._preflight_proc = None
                    self._latest_frame = frame
                    self._latest_frame_ts = time.monotonic()
                    if not self._session_simulated and frame.get("simulated") is False:
                        if self._serial == "AUTO-USB" and frame.get("serial"):
                            self._serial = str(frame["serial"])
                        if not self._firmware and frame.get("firmware"):
                            self._firmware = str(frame["firmware"])
                        self._device_connected = self._verified_hand(frame)
                        if self._device_connected and not self._stopping:
                            self._home_fault = False
                    if self._demo_session:
                        if self._demo_simulated and self._robot == "sharpa":
                            if not frame.get("takeover"):
                                self._demo_takeover_anchor = None
                            elif self._demo_takeover_anchor is None and self._virtual_demo_ready():
                                self._demo_takeover_anchor = list(frame["glove_motor_rad"])
                        if frame.get("homing_to_stop"):
                            self._demo_stage_index = 0
                            self._demo_stage = "双端同步回零中…"
                        elif frame.get("homing_to_takeover"):
                            self._demo_stage_index = 0
                            self._demo_stage = "双端同步回零待接管…"
                        elif frame.get("homed_hold"):
                            self._demo_stage_index = 0
                            self._demo_stage = "双端已回零保位 · 等待人手接管"
                        elif "playback_position_s" in frame:
                            idx, label = self._stage_at(float(frame["playback_position_s"]))
                            self._demo_stage_index = idx
                            self._demo_stage = label
                if frame.get("fault") is True and self._check_teleop_fault(sock):
                    return
                if self._scene_bridge is not None:
                    self._scene_bridge.update_from_frame(frame)

    def _preflight_rejected(self, proc: subprocess.Popen, code: int) -> bool:
        # 只信当前进程的专用退出码。活动帧、回零开始、停止或急停都会撤销该资格。
        return (code == SHARPA_PREFLIGHT_EXIT and self._proc is proc
                and self._preflight_proc is proc and not self._session_simulated and self._robot == "sharpa")

    def _log_loop(self, proc: subprocess.Popen) -> None:
        assert proc.stdout is not None
        error_line = ""
        preflight_line = ""
        try:
            for line in proc.stdout:
                with self._lock:
                    if self._proc is not proc:
                        return
                    if line.strip() in ("MOTORHAND_DUAL_HOME_STARTED", DUAL_HOME_OK) or line.startswith("启动回零"):
                        self._preflight_proc = None
                    if SHARPA_PREFLIGHT_MESSAGE in line:
                        preflight_line = line.strip()
                    if self._servo_home_busy and line.strip() == DUAL_HOME_OK:
                        self._dual_home_ok = True
                    if self._servo_home_busy and line.strip() == "MOTORHAND_DUAL_HOME_STARTED":
                        self._dual_home_started.set()
                    if any(word in line for word in ("失败", "错误", "ERROR")):
                        error_line = line.strip()
                    self._append_log(line)
        except (OSError, ValueError):
            pass
        code = proc.wait()
        with self._lock:
            if self._proc is not proc:
                return
            self._exit_code = code
            self._demo_session = False
            self._demo_simulated = False
            self._demo_stage = ""
            self._demo_stage_index = 0
            bin_name = ROBOT_META[self._robot]["binary"]
            if code != 0:
                self._device_connected = False
                self._last_inspect = None
                if not self._session_simulated:
                    self._home_fault = True
                if self._preflight_rejected(proc, code) and not self._last_error:
                    self._last_error = preflight_line or error_line or SHARPA_PREFLIGHT_MESSAGE
                elif not self._last_error:
                    self._last_error = error_line or f"进程异常退出 ({code})"
                    if not self._session_simulated:
                        self._last_error += f"。{UNCONFIRMED_STOP}"
        self._append_log(f"{bin_name} 已退出 (code={code})")

    def _can_takeover(self, frame: dict | None) -> bool:
        return bool(frame and frame.get("can_takeover") is True and type(frame.get("takeover")) is bool
                    and not (frame.get("homing_to_stop") or frame.get("homing_to_takeover") or frame.get("fault"))
                    and not self._stopping and not self._servo_home_busy and not self._last_error
                    and self._latest_frame_ts and time.monotonic() - self._latest_frame_ts <= .5)

    def set_takeover(self, takeover: bool, *, robot: str, pid: int) -> dict:
        if type(takeover) is not bool or type(pid) is not int or pid <= 0 or robot not in AVAILABLE_ROBOTS:
            raise ValueError("控制权请求参数无效")
        return self.send_control("takeover" if takeover else "replay", expected_pid=pid, expected_robot=robot)

    @_exclusive_control
    def send_control(self, command: str, *, expected_pid: int | None = None,
                     expected_robot: str | None = None) -> dict:
        if command not in ("toggle", "takeover", "replay", "pause", "resume", "home_stop", "home_takeover", "home_hold", "stop"):
            raise ValueError(f"无效控制命令: {command}")
        with self._lock:
            proc = self._proc
            port = self._control_port
            demo_session = self._demo_session
            frame = self._latest_frame or {}
            in_takeover = bool(frame.get("takeover"))
            paused = bool(frame.get("playback_paused"))
            if proc is None or proc.poll() is not None or not port:
                raise ValueError("当前没有运行中的控制会话")
            if self._robot == "sharpa" and command in ("home_stop", "home_hold", "home_takeover"):
                raise ValueError("Sharpa 请使用全局双端伺服回零")
            if command in ("pause", "resume") and (
                    self._robot == "sharpa" or expected_robot is not None or expected_pid is not None):
                if (not demo_session or not self._can_takeover(frame) or in_takeover
                        or frame.get("handover_blending") or expected_robot != self._robot or expected_pid != proc.pid):
                    raise ValueError("请核对当前演示会话后再操作")
                if paused == (command == "pause"):
                    return self.status()
            if command == "toggle":
                command = "replay" if in_takeover else "takeover"
            switching = command in ("takeover", "replay")
            if switching:
                if ((expected_pid is not None and proc.pid != expected_pid)
                        or (expected_robot is not None and self._robot != expected_robot)
                        or not self._can_takeover(frame)):
                    raise ValueError("会话已变化或控制状态过期，请核对当前状态后再操作")
                if (command == "takeover") == in_takeover:
                    return self.status()
        if (demo_session and command == "takeover" and not paused
                and not frame.get("homed_hold") and not frame.get("handover_blending")):
            raise ValueError("请先点击「暂停演示」保持当前位姿不失力，再点击「人手接管」")
        if command == "home_stop" and (not demo_session or in_takeover or not paused):
            raise ValueError("请先点击「暂停演示」保持当前位姿，再执行双端同步回零并关闭")
        if command in ("home_takeover", "home_hold") and demo_session and not in_takeover and not paused:
            raise ValueError("请先点击「暂停演示」保持当前位姿，再执行双端同步回零待接管")
        sent_at = time.monotonic()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.sendto(command.encode("ascii"), ("127.0.0.1", port))
        self._append_log(f"已发送实时控制指令: {command}")

        # 等待 C++ 控制进程在下一个遥测帧确认状态切换（≤350ms），避免前端按钮收到旧帧状态闪烁
        if command != "stop":
            deadline = sent_at + 0.35
            while time.monotonic() < deadline:
                with self._lock:
                    f = self._latest_frame or {}
                    cur_paused = bool(f.get("playback_paused"))
                    cur_homing_stop = bool(f.get("homing_to_stop"))
                    cur_homing_takeover = bool(f.get("homing_to_takeover"))
                    cur_homed_hold = bool(f.get("homed_hold"))
                    still_running = self._proc is proc and proc.poll() is None
                    if switching and still_running and self._latest_frame_ts > sent_at:
                        # 重试时旧拒绝状态还会连续上报。先等新状态，避免它掩盖随后的交还过渡。
                        changed_denial = (command == "replay" and _handover_status(f)["handover_blocked"]
                                          and (not frame.get("handover_blocked")
                                               or f.get("handover_reason") != frame.get("handover_reason")))
                        if f.get("takeover") is (command == "takeover") or changed_denial:
                            return self.status()
                if command in ("pause", "resume") and still_running and self._latest_frame_ts > sent_at:
                    if cur_paused == (command == "pause") and not f.get("takeover"):
                        return self.status()
                if command == "home_stop" and (cur_homing_stop or not still_running):
                    break
                if command in ("home_takeover", "home_hold") and (cur_homing_takeover or cur_homed_hold):
                    break
                time.sleep(0.012)
            if command in ("pause", "resume"):
                raise RuntimeError("演示状态切换未确认，请检查当前状态")
            if switching:
                with self._lock:
                    if (command == "replay" and self._proc is proc and proc.poll() is None
                            and self._latest_frame_ts > sent_at
                            and _handover_status(self._latest_frame)["handover_blocked"]):
                        return self.status()
                raise RuntimeError("控制权切换未确认，请核对当前状态后再操作")
        return self.status()

    def _stage_at(self, position_s: float) -> tuple[int, str]:
        stage = sharpa_demo_stage_for_position if self._robot == "sharpa" else demo_stage_for_position
        return stage(position_s)

    def _virtual_demo_ready(self) -> bool:
        f = self._latest_frame or {}
        axes = f.get("glove_motor_rad")
        return bool(self._robot == "sharpa" and self._hand_model == "16dof" and self._hand == "right"
                    and self._demo_session and self._demo_simulated and self._session_simulated
                    and self._session_fake_glove and self.is_running() and self._can_takeover(f)
                    and f.get("simulated") is True and f.get("takeover") is True
                    and f.get("robot") == "sharpa" and f.get("hand") == "right" and f.get("glove_model") == "16dof"
                    and isinstance(axes, list) and len(axes) == 16
                    and all(type(q) in (int, float) and math.isfinite(q) for q in axes))

    def _virtual_gesture(self, gesture: str, robot: str, pid: int) -> dict:
        with self._lock:
            proc, anchor = self._proc, self._demo_takeover_anchor
            if (not self._virtual_demo_ready() or anchor is None or robot != "sharpa" or proc.pid != pid):
                raise ValueError("仅可在当前 Sharpa 仿真演示的人手接管阶段调整虚拟手套")
            start = self._latest_frame["glove_motor_rad"]
            goal = anchor.copy()
            port = self._control_port
        if gesture == "index":
            goal[4] += .05
        elif gesture == "grip":
            goal[4:12] = [.92, 1.15] * 4
        elif gesture != "restore":
            raise ValueError("未知虚拟手势")
        # 这些坐标按 16 轴模型排序。原生 axes 通道按电机 ID 排序，发送前转换。
        motors = get_hand_runtime("16dof").load_mapping().motors
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            for step in range(1, 31):
                axes = [0.] * 16
                for i, motor in enumerate(motors):
                    lo, hi = motor.model_rad_limits()
                    q = start[i] + (goal[i] - start[i]) * (step / 30.)
                    axes[motor.motor_id - 1] = min(hi, max(lo, q))
                payload = "axes " + " ".join(f"{v:.9f}" for v in axes)
                with self._lock:
                    if (self._proc is not proc or not self._virtual_demo_ready()
                            or self._demo_takeover_anchor is not anchor):
                        raise RuntimeError("接管状态已变化，已停止虚拟手套动作")
                    sock.sendto(payload.encode("ascii"), ("127.0.0.1", port))
                    self._demo_axes = axes
                    self._demo_axes_active = True
                if step < 30:
                    time.sleep(.02)
        return self.status()

    @_exclusive_control
    def send_demo_axes(self, values: list[float] | None, *, active: bool | None = None,
                       gesture: str | None = None, robot: str | None = None, pid: int | None = None) -> dict:
        with self._lock:
            if not (self.is_running() and self._control_port and self._session_simulated and self._session_fake_glove):
                raise ValueError("虚拟输入仅适用于离线仿真和虚拟手套")
            port = self._control_port
            spec = get_hand_profile(self._hand_model)
            sharpa_demo = self._demo_session and self._robot == "sharpa"
        if gesture is not None or sharpa_demo:
            return self._virtual_gesture(gesture, robot, pid)
        use_manual = (values is not None) if active is None else bool(active)
        if not use_manual:
            payload = "axes auto"
            with self._lock:
                self._demo_axes_active = False
        else:
            if not isinstance(values, list) or len(values) != spec.dof:
                raise ValueError(f"演示关节数组长度应为 {spec.dof}")
            clean = [float(v) for v in values]
            if not all(math.isfinite(v) for v in clean):
                raise ValueError("虚拟手套角度必须有限")
            payload = "axes " + " ".join(f"{v:.5f}" for v in clean)
            with self._lock:
                self._demo_axes_active = True
                self._demo_axes = clean
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.sendto(payload.encode("ascii"), ("127.0.0.1", port))
        return self.status()

    def _sharpa_demo_real_ready(self) -> bool:
        verified = self._last_inspect or self._latest_frame or {}
        return bool(self._robot == "sharpa" and self._hand == "right" and self._hand_model == "16dof"
                    and self._pn == ROBOT_META["sharpa"]["expected_pn_right"] and not self.is_running()
                    and self._servo_home_target(False) == "dual" and verified.get("enabled") is False)

    @_exclusive_control
    def start_demo(self, *, robot: str | None = None, hand: str | None = None, simulation: bool = True,
                   fake_glove: bool | None = None, execute: bool = False,
                   serial: str = "", firmware: str = "", pn: str = "", glove_model: str | None = None,
                   glove_port: str = "", hardness: float = 1.0, rate: int = 50,
                   feedback_mode: str | None = None, replace_running: bool = True) -> dict:
        """演示轨迹、仿真与真机身份均由当前机型决定，禁止自动切换执行器。"""
        self.require_demo_stopped()
        target = self._robot
        if (robot != target and not (robot is None and target == "wuji")) or type(simulation) is not bool:
            raise ValueError("演示机型与当前会话不匹配，请重新选择")
        target_hand = hand or self._hand
        use_fake_glove = simulation if fake_glove is None else fake_glove
        if target == "sharpa":
            if (target_hand != "right" or self._hand != "right" or self._hand_model != "16dof"
                    or glove_model not in (None, "16dof")):
                raise ValueError("Sharpa 演示仅支持右手与 16 轴手套")
            if simulation:
                if self.is_running() and not (self._session_simulated and self._session_fake_glove):
                    raise ValueError("请先停止当前设备会话，再启动纯仿真演示")
                use_fake_glove, execute, serial, firmware, pn = True, False, "", "", ""
            elif (not self._sharpa_demo_real_ready() or execute is not True or use_fake_glove is not False
                  or serial != self._serial or firmware != self._firmware or pn != self._pn
                  or glove_port != self.glove_port or glove_model != self._hand_model or hand != self._hand):
                raise ValueError("请确认 Sharpa 右手已失能，并重新识别真机和手套后再启动演示")
            export = export_sharpa_demo_jsonl
        else:
            if not simulation and use_fake_glove:
                raise ValueError("真机演示不支持虚拟手套 (--fake-glove)")
            if (not simulation or not use_fake_glove) and execute is not True:
                raise ValueError("真机演示会驱动真实设备，需显式安全确认 (--execute)")
            if not simulation and not serial.strip():
                serial, target_hand, opts = self._resolve_auto_device(
                    target_hand, {"firmware": firmware}, ROBOT_META["wuji"])
                firmware = opts.get("firmware", firmware)
            export = export_wuji_demo_jsonl

        demo_traj = RECORDINGS_DIR / f"{target}-demo-4actions-{target_hand}.jsonl"
        export(demo_traj, hand=target_hand, rate_hz=100)
        return self.start({
            "robot": target, "mode": "takeover", "simulation": simulation, "fake_glove": use_fake_glove,
            "loop": True, "hand": target_hand, "serial": serial, "firmware": firmware, "pn": pn,
            "trajectory": str(demo_traj), "hardness": float(hardness), "rate": int(rate),
            "with_object": False, "feedback": True,
            "feedback_mode": feedback_mode or self._feedback_mode, "skip_glove_home": True,
            "execute": execute, "replace_running": bool(replace_running),
        }, demo_session=True)

    @_exclusive_control
    def stop_demo(self, *, robot: str | None, pid: int | None) -> dict:
        # 锁住检查到停止之间的会话切换。原有 Wuji 客户端不传目标，急停不经过此锁。
        with self._lock:
            if self._robot == "sharpa" or robot is not None or pid is not None:
                if (robot != self._robot or type(pid) is not int or not self._demo_session
                        or not self.is_running() or pid != self._proc.pid):
                    raise ValueError("请核对当前演示会话后再操作")
        return self.stop()

    def stop(self, *, emergency: bool = False) -> dict:
        with self._lock:
            if emergency or self._servo_home_busy or self.is_running():
                self._preflight_proc = None
            if self._servo_home_busy:
                self._servo_cancel.set()
            force_stop = emergency is True or self._servo_home_busy
            if self._stopping:
                # 普通停机可能正在做手套回零。后来的急停仍需立即中断它。
                if force_stop and self._proc is not None and self._proc.poll() is None:
                    try:
                        self._proc.send_signal(signal.SIGTERM)
                    except OSError:
                        pass
                return self.status()
            self._stopping = True
        try:
            return self._stop_session(emergency=force_stop)
        finally:
            with self._lock:
                self._stopping = False

    def _stop_session(self, *, emergency: bool = False) -> dict:
        with self._lock:
            proc = self._proc
            port = self._control_port
            force_stop = emergency or (self._servo_home_busy and self._servo_cancel.is_set())
            self._demo_session = False
            self._demo_simulated = False
            self._demo_stage = ""
            self._demo_stage_index = 0
        if proc is not None and proc.poll() is None:
            # 原生 UDP stop 和 SIGINT 会走常规停机回零，急停只能直接发 SIGTERM。
            if port and not force_stop:
                try:
                    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                        s.sendto(b"stop", ("127.0.0.1", port))
                except OSError:
                    pass
            try:
                proc.send_signal(signal.SIGTERM if force_stop else signal.SIGINT)
            except OSError:
                pass
            try:
                proc.wait(timeout=1.5 if force_stop else 6.0)
            except subprocess.TimeoutExpired:
                msg = "等待原生进程停机超时"
                if not self._session_simulated:
                    msg += f"。{UNCONFIRMED_STOP}"
                with self._lock:
                    self._last_error = msg
                    self._device_connected = False
                    self._last_inspect = None
                    if not self._session_simulated:
                        self._home_fault = True
                self._append_log(msg)
                try:
                    proc.terminate()
                    proc.wait(timeout=.5 if force_stop else 3.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    try:
                        proc.wait(timeout=1.0)
                    except subprocess.TimeoutExpired as exc:
                        raise RuntimeError(msg) from exc
        with self._lock:
            if self._proc is not proc:
                return self.status()
            self._stop_rx.set()
            sock = self._telemetry_sock
            self._telemetry_sock = None
            self._control_port = 0
            if proc is not None:
                self._exit_code = proc.poll()
                if self._exit_code != 0 and not self._session_simulated:
                    self._device_connected = False
                    self._last_inspect = None
                    self._home_fault = True
                    if not self._last_error:
                        self._last_error = (SHARPA_PREFLIGHT_MESSAGE if self._preflight_rejected(proc, self._exit_code)
                                            else f"进程异常退出 ({self._exit_code})。{UNCONFIRMED_STOP}")
                if proc.stdout is not None:
                    try:
                        proc.stdout.close()
                    except OSError:
                        pass
            self._proc = None
            self._preflight_proc = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        return self.status()

    def _verified_hand(self, frame: dict) -> bool:
        """真机身份只能来自成功的原生体检或本次进程的有效反馈。"""
        return bool(
            self._serial and not self._serial.upper().startswith(("SIM-", "AUTO-"))
            and self._firmware and frame.get("serial") == self._serial
            and frame.get("robot") == self._robot and frame.get("hand") == self._hand
            and frame.get("firmware") == self._firmware and frame.get("fault") is False
            and not frame.get("simulated")
        )

    def _servo_home_target(self, running: bool) -> str:
        # 调用方持有 _lock。根据本次会话的启动参数判定仿真，不能等待第一帧才区分。
        if self._servo_home_busy or self._stopping or self._discovering or not self.glove_port:
            return "blocked"
        frame = self._latest_frame or {}
        if running:
            if self._session_simulated:
                return "blocked" if self._session_fake_glove else "glove"
            if (self._mode not in HARDWARE_OUTPUT_MODES or not self._control_port
                    or time.monotonic() - self._latest_frame_ts > 0.5
                    or frame.get("glove_model") != self._hand_model
                    or frame.get("simulated") is not False or frame.get("enabled") is not True
                    or frame.get("homing_to_stop") or frame.get("homing_to_takeover")
                    or not self._verified_hand(frame)):
                return "blocked"
            return "dual"
        # 失能未确认时不允许下一次点击静默降级成手套单端动作。
        if self._home_fault:
            return "blocked"
        if not self._device_connected:
            return "glove"
        inspected = self._last_inspect
        if self._last_error or not self._verified_hand(inspected or frame):
            return "blocked"
        if inspected is not None:
            return "dual" if inspected.get("enabled") is False else "blocked"
        return "dual" if self._exit_code == 0 and not self._session_simulated else "blocked"

    @_exclusive_control
    def servo_home(self, request: dict) -> dict:
        with self._lock:
            proc = self._proc if self.is_running() else None
            target = self._servo_home_target(proc is not None)
            if target == "blocked" or request.get("target", "glove") != target:
                raise ValueError("回零目标已变化或尚未就绪，请核对当前连接后重试")
            if target == "dual":
                expected = dict(robot=self._robot, hand=self._hand, serial=self._serial,
                                glove_model=self._hand_model, glove_port=self.glove_port,
                                pid=proc.pid if proc is not None else None)
                if request.get("execute") is not True or any(k not in request or request[k] != v for k,v in expected.items()):
                    raise ValueError("双端回零需要明确确认当前真机和手套型号")
            self._servo_cancel.clear()
            self._servo_home_busy = True
            self._dual_home_ok = False
            self._dual_home_started.clear()
        try:
            if target == "dual":
                return self._dual_home(proc)
            if proc is not None:
                self._stop_session()
                if self._servo_cancel.is_set() or proc.poll() != 0:
                    raise RuntimeError("手套回零中断，未确认完成")
                return {"ok": True, "mode": "session_stop", "message": "已停止仿真并执行手套回零"}
            return self._servo_home_glove()
        except (ValueError, RuntimeError, OSError) as exc:
            with self._lock:
                self._last_error = str(exc)
                if target == "dual":
                    self._home_fault = True
                    self._device_connected = False
                    self._last_inspect = None
            self._append_log(f"伺服回零失败：{exc}")
            raise
        finally:
            with self._lock:
                self._servo_home_busy = False

    def _dual_home(self, proc: subprocess.Popen | None) -> dict:
        if proc is None:
            mapping = build_runtime_mapping(self.zero_path, hand_model=self._hand_model, require_zero=True)
            cmd = [str(self._binary()), "servo-home", "--execute", "--root", str(SHARPA_ROOT),
                   "--serial", self._serial, "--hand", self._hand, "--glove-model", self._hand_model,
                   "--mapping", str(mapping), "--approved-firmware", self._firmware]
            if self._robot == "sharpa":
                pn = ROBOT_META[self._robot][f"expected_pn_{self._hand}"]
                if self._pn and self._pn != pn:
                    raise ValueError("Sharpa 真机型号与手侧不匹配")
                cmd += ["--expected-pn", pn]
            env = dict(os.environ, MOTORHAND_GLOVE_DRIVER="2", MOTORHAND_GLOVE_PORT=self.glove_port)
            with self._lock:
                if self._servo_cancel.is_set() or self.is_running():
                    raise RuntimeError("双端回零已取消或会话已变化")
                proc = subprocess.Popen(cmd, cwd=str(SHARPA_ROOT), env=env, stdin=subprocess.DEVNULL,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
                self._proc = proc
                self._preflight_proc = proc if self._robot == "sharpa" else None
                self._mode = "servo-home"
                self._session_simulated = False
                self._control_port = 0
                self._log_thread = threading.Thread(target=self._log_loop, args=(proc,), daemon=True)
                self._log_thread.start()
        else:
            # 已运行的原生进程独占两端，不能另开串口或再次连接灵巧手。
            try:
                with self._lock:
                    if self._servo_cancel.is_set() or self._proc is not proc or proc.poll() is not None:
                        raise RuntimeError("控制会话已退出，双端回零已取消")
                    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                        sock.sendto(b"servo_home", ("127.0.0.1", self._control_port))
            except OSError as exc:
                self.stop(emergency=True)
                raise RuntimeError(f"双端回零发送失败。{UNCONFIRMED_STOP}") from exc
            if not self._dual_home_started.wait(timeout=.5):
                self.stop(emergency=True)
                raise RuntimeError(f"双端回零请求未确认。{UNCONFIRMED_STOP}")
        self._append_log("开始双端伺服回零…")
        try:
            code = proc.wait(timeout=DUAL_HOME_TIMEOUT_S)
        except subprocess.TimeoutExpired as exc:
            self.stop()
            raise RuntimeError(f"双端回零超时。{UNCONFIRMED_STOP}") from exc
        log_thread = self._log_thread
        if log_thread is not None:
            log_thread.join(timeout=1.)
        with self._lock:
            ok = (self._proc is proc and not self._servo_cancel.is_set()
                  and code == 0 and self._dual_home_ok)
            rejected = self._preflight_rejected(proc, code) and not self._servo_cancel.is_set()
            reason = self._last_error
        if self._proc is proc:
            self._stop_session()
        if not ok:
            if rejected and not self._servo_cancel.is_set():
                raise SharpaPreflightRejected(reason or SHARPA_PREFLIGHT_MESSAGE)
            reason = reason or f"双端回零未完成，进程退出码 {code}"
            if UNCONFIRMED_STOP not in reason:
                reason += f"。{UNCONFIRMED_STOP}"
            raise RuntimeError(reason)
        with self._lock:
            # 只能由原生进程完成回执更新使能状态，保留最后一次原始测量和时间戳。
            if self._latest_frame is not None:
                self._latest_frame["enabled"] = False
        message = "双端伺服回零完成，灵巧手已失能，手套已卸力"
        self._append_log(message)
        return {"ok": True, "mode": "dual", "message": message}

    def _servo_home_glove(self, duration_s: float = 2.0) -> dict:
        """未连接灵巧手时沿用原有的手套限流回零。"""
        port = self.glove_port
        if not port:
            raise ValueError("未配置手套串口，无法执行手动伺服回零")

        with self._lock:
            hand_model = self._hand_model
            zero_path = self.zero_path

        rt = get_hand_runtime(hand_model)
        spec = rt.spec
        mp = rt.load_mapping()
        if zero_path is None or not Path(zero_path).is_file():
            raise ValueError(f"未找到 {spec.label} 标零文件，请先在固定腕部页完成标零")
        zdata = json.loads(Path(zero_path).read_text(encoding="utf-8"))
        zmap = zdata.get("zero_deg", {})
        if len(zmap) < spec.dof:
            raise ValueError(f"标零文件轴数不足 ({len(zmap)}/{spec.dof})")

        from g4_hardware_zero import GatewaySession
        import math as _math
        import struct as _struct

        def _pack_servo(pos_deg: float, spd_rpm: float, cur_a: float) -> bytes:
            pos_bits = _struct.unpack(">I", _struct.pack(">f", float(pos_deg)))[0]
            vel = int(round(max(0.0, min(spd_rpm, 3276.7)) * 10.0)) & 0x7FFF
            cur = int(round(max(0.0, min(cur_a, 409.5)) * 10.0)) & 0xFFF
            word = (1 << 61) | (pos_bits << 29) | (vel << 14) | (cur << 2) | 2
            return word.to_bytes(8, "big")

        def _pack_mit_zero() -> bytes:
            # 零增益、零力矩 MIT 软卸力帧
            p = int(round((0.0 + 5.0) / 10.0 * 65535))
            v = int(round((0.0 + 10.0) / 20.0 * 4095))
            t = int(round((0.0 + 20.0) / 40.0 * 4095))
            word = (p << 24) | (v << 12) | t
            return word.to_bytes(8, "big")

        self._append_log(f"开始 {spec.label} 手动伺服回零（{duration_s:.1f}s，端口 {port}）…")
        gw = GatewaySession(port)
        try:
            gw.stop_periodic()
            found = gw.discover_all(spec.dof)
            if not found:
                raise RuntimeError("未发现任何在线手套电机，请确认 24V 供电与串口连接")

            ramp_s = max(0.2, duration_s * 0.875)
            targets: dict[int, tuple[int, float, float, float, float]] = {}
            any_far = False
            for m in mp.motors:
                mid = m.motor_id
                if mid not in found or str(mid) not in zmap:
                    continue
                bus, cur_deg = found[mid]
                base_zero = float(zmap[str(mid)])
                sgn = m.sign * m.scale
                lo_rad, hi_rad = m.model_rad_limits()
                lo_deg = _math.degrees(lo_rad)
                hi_deg = _math.degrees(hi_rad)
                ctr_deg = 0.5 * (lo_deg + hi_deg)
                raw_ctr = base_zero + ctr_deg / sgn

                def _in_range(cand_k: int) -> bool:
                    deg = (cur_deg - (base_zero + cand_k * 120.0)) * sgn
                    return lo_deg - 12.0 <= deg <= hi_deg + 12.0

                if _in_range(0):
                    k = 0
                else:
                    k_zero = int(round((cur_deg - base_zero) / 120.0))
                    k = k_zero if _in_range(k_zero) else int(round((cur_deg - raw_ctr) / 120.0))
                target_deg = base_zero + k * 120.0
                diff = abs(target_deg - cur_deg)
                if diff > 180.0:
                    continue
                peak_rpm = (0.5 * _math.pi * diff / ramp_s) / 6.0
                spd_rpm = max(8.0, min(peak_rpm * 1.5, 30.0))
                cur_a = 1.2 if mid == 1 else 0.8
                targets[mid] = (bus, cur_deg, target_deg, spd_rpm, cur_a)
                if diff > 2.5:
                    any_far = True

            t0 = time.monotonic()
            if any_far and targets:
                settled_since = None
                while not self._servo_cancel.is_set():
                    now = time.monotonic()
                    elapsed = now - t0
                    if elapsed >= duration_s:
                        break
                    u = max(0.0, min(elapsed / ramp_s, 1.0))
                    alpha = 0.5 * (1.0 - _math.cos(_math.pi * u))
                    for mid, (bus, start_deg, target_deg, spd_rpm, cur_a) in targets.items():
                        cmd_deg = start_deg + (target_deg - start_deg) * alpha
                        gw.send(2, bus=bus, length=8, can_id=mid,
                                data=_pack_servo(cmd_deg, spd_rpm, cur_a), aux=10)
                    replies = gw.drain_frames(0.02)
                    latest_deg: dict[int, float] = {}
                    for f in replies:
                        ang = gw.decode_angle(f)
                        if ang is not None:
                            latest_deg[f["can_id"]] = ang
                    if elapsed >= 0.2 and latest_deg:
                        all_ok = all(
                            abs(latest_deg.get(mid, targets[mid][1]) - targets[mid][2]) <= 2.5
                            for mid in targets
                        )
                        if all_ok:
                            if settled_since is None:
                                settled_since = now
                            elif now - settled_since >= 0.08:
                                break
                        else:
                            settled_since = None

            # 无论是否移动，结束后连发 3 次全轴零力矩 MIT 软卸力
            limp_payload = _pack_mit_zero()
            for _ in range(3):
                for mid, (bus, _) in found.items():
                    gw.send(2, bus=bus, length=8, can_id=mid, data=limp_payload, aux=10)
                gw.drain_frames(0.015)

            if self._servo_cancel.is_set():
                raise RuntimeError("手套回零已取消")
            elapsed_total = time.monotonic() - t0
            msg = (
                f"手动伺服回零完成：{len(targets)}/{spec.dof} 轴已归零并卸力（{elapsed_total:.2f}s）"
                if any_far else f"手套已在零位附近（{len(targets)}/{spec.dof} 轴在线），已确认卸力"
            )
            self._append_log(msg)
            return {"ok": True, "mode": "direct_servo", "axes": len(targets), "elapsed_s": round(elapsed_total, 2), "message": msg}
        finally:
            gw.close()

    def scene_snapshot(self) -> dict:
        if self._scene_bridge is None:
            return {"ready": False, "seq": 0}
        with self._lock:
            running = self._proc is not None and self._proc.poll() is None
            frame = self._latest_frame
            demo_mode = bool(running and self._demo_session)
            takeover = bool(running and isinstance(frame, dict) and frame.get("takeover"))
            playback_paused = bool(running and isinstance(frame, dict) and frame.get("playback_paused"))
            homing_to_stop = bool(running and isinstance(frame, dict) and frame.get("homing_to_stop"))
            homing_to_takeover = bool(running and isinstance(frame, dict) and frame.get("homing_to_takeover"))
            homed_hold = bool(running and isinstance(frame, dict) and frame.get("homed_hold"))
            demo_stage = self._demo_stage if demo_mode else ""
            simulated = bool(running and self._session_simulated)
            show_object = bool(running and simulated and self._with_object)
            contact_fingers: list[str] = []
            wuji_joint_forces: dict[str, float] = {}
            glove_joint_forces: dict[str, float] = {}
            if running and isinstance(frame, dict):
                contact_fingers, wuji_joint_forces, glove_joint_forces = extract_scene_forces(
                    frame, self._glove_joint_names
                )
        scene = self._scene_bridge.snapshot(
            running=running, simulated=simulated,
            show_object=show_object, contact_fingers=contact_fingers,
            wuji_joint_forces=wuji_joint_forces,
            glove_joint_forces=glove_joint_forces,
            demo_mode=demo_mode, demo_stage=demo_stage,
            playback_paused=playback_paused, takeover=takeover,
            homing_to_stop=homing_to_stop,
            homing_to_takeover=homing_to_takeover,
            homed_hold=homed_hold,
        )
        scene.update(_handover_status(frame if running else None))
        return scene

    def status(self) -> dict:
        with self._lock:
            running = self._proc is not None and self._proc.poll() is None
            demo_running = bool(running and self._demo_session)
            pid = self._proc.pid if running and self._proc is not None else None
            frame = dict(self._latest_frame) if self._latest_frame is not None else None
            age_ms = (time.monotonic() - self._latest_frame_ts) * 1000.0 if self._latest_frame_ts else None
            # 去掉 68 维大数组，避免状态轮询冗余体积
            if frame is not None and "glove_tree_rad" in frame:
                frame.pop("glove_tree_rad", None)
            if frame is not None and "qpos" in frame:
                frame.pop("qpos", None)
            hw_bin = resolve_robot_binary(self._robot, simulation=False)
            sim_bin = resolve_robot_binary(self._robot, simulation=True)
            meta = ROBOT_META[self._robot]
            rt = get_hand_runtime(self._hand_model)
            spec = rt.spec
            mp = rt.load_mapping()
            demo_axes_joints = [m.joint for m in mp.motors]
            demo_axes_limits = [list(m.model_rad_limits()) for m in mp.motors]
            return {
                "robot": self._robot,
                "robot_label": meta["label"],
                "robot_short_label": meta["short_label"],
                "robot_dof": meta["dof"],
                "robot_meta": meta,
                "available_robots": [ROBOT_META[r] for r in AVAILABLE_ROBOTS],
                "binary_ready": hw_bin is not None,
                "sim_binary_ready": sim_bin is not None,
                "binary_path": str(hw_bin or sim_bin or ""),
                "hand_model": spec.model_id,
                "hand_model_label": spec.label,
                "dof": spec.dof,
                "available_hand_models": list(AVAILABLE_HAND_MODELS),
                "demo_axes_active": bool(frame.get("demo_axes_active")) if (frame is not None and "demo_axes_active" in frame) else self._demo_axes_active,
                "demo_axes": list(self._demo_axes),
                "demo_axes_joints": demo_axes_joints,
                "demo_axes_limits": demo_axes_limits,
                "running": running,
                "running_simulated": bool(running and self._session_simulated),
                "servo_home_target": self._servo_home_target(running),
                "servo_home_busy": self._servo_home_busy,
                "demo_running": demo_running,
                "sharpa_demo_supported": True,
                "sharpa_demo_real_ready": self._sharpa_demo_real_ready(),
                "demo_virtual_input_ready": self._demo_takeover_anchor is not None and self._virtual_demo_ready(),
                "demo_simulated": bool(demo_running and self._demo_simulated),
                "playback_paused": bool(running and frame is not None and frame.get("playback_paused")),
                "homing_to_stop": bool(running and frame is not None and frame.get("homing_to_stop")),
                "homing_to_takeover": bool(running and frame is not None and frame.get("homing_to_takeover")),
                "homed_hold": bool(running and frame is not None and frame.get("homed_hold")),
                "homing_progress": float(frame.get("homing_progress") or 0.0) if (running and frame is not None) else 0.0,
                "demo_stage": self._demo_stage if demo_running else "",
                "demo_stage_index": self._demo_stage_index if demo_running else 0,
                "pid": pid,
                "mode": self._mode,
                "feedback_mode": self._feedback_mode,
                "available_feedback_modes": list(VALID_FEEDBACK_MODES),
                "hand": self._hand,
                "serial": self._serial,
                "pn": self._pn,
                "firmware": self._firmware,
                "device_address": self._device_address,
                "device_connected": self._device_connected,
                "has_scanned": self._has_scanned,
                "discovering": self._discovering,
                "can_takeover": running and self._can_takeover(frame),
                **_handover_status(frame if running else None),
                "exit_code": self._exit_code,
                "last_error": self._last_error,
                "active_output": self._active_output,
                "glove_port": self.glove_port,
                "zero_path": str(self.zero_path) if self.zero_path else None,
                "discovered_devices": list(self._discovered),
                "last_inspect": self._last_inspect,
                "recordings": self.list_recordings(),
                "web_config": load_web_config(),
                "logs": list(self._logs)[-40:],
                "frame": frame,
                "frame_age_ms": round(age_ms, 1) if age_ms is not None else None,
            }


def run_sharpa_web_host(port: int, web_control, glove_port: str | None,
                        zero_path: Path | None, stop_event) -> None:
    """在切换到 sharpa_real 标签时承载同一端口的 Web 控制台与 WujiHand2 独立控制进程。"""
    web_cfg = load_web_config()
    initial_model = web_control.current_hand_model() if hasattr(web_control, "current_hand_model") else "16dof"
    default_robot = normalize_robot(web_cfg.get("default_robot") or "sharpa")
    manager = SharpaManager(glove_port=glove_port, zero_path=zero_path, hand_model=initial_model, robot=default_robot)
    scene_bridge = SharpaSceneBridge(hand=web_cfg.get("default_hand", "right"), glove_model=initial_model, robot=default_robot)
    manager.attach_scene_bridge(scene_bridge)

    def _sync_glove_port(resolved_port: str) -> None:
        if getattr(web_control, "device_port_requested", None) is not None:
            web_control.command({"action": "connect_motorhand", "port": resolved_port})

    manager._on_glove_port_auto_connected = _sync_glove_port

    def _startup_auto_discover() -> None:
        if stop_event.is_set():
            return
        try:
            # 启动仅查询配置机型，用户主动点击「自动识别」时才搜索全部机型。
            manager.discover(robot=default_robot, auto_connect=True)
        except Exception as exc:
            manager._append_log(f"启动自动识别提示: {exc}")

    threading.Thread(target=_startup_auto_discover, name="sharpa-auto-discover", daemon=True).start()
    tools_dir = Path(__file__).resolve().parent

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def safe_send_error(self, code: int, message: str | None = None):
            try:
                if message is None:
                    self.send_error(code)
                else:
                    self.send_error(code, message)
            except (BrokenPipeError, ConnectionResetError):
                self.close_connection = True

        def reply(self, status, body: bytes, content_type: str):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
            self.send_header("Pragma", "no-cache")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                self.close_connection = True

        def reply_json(self, status, obj):
            self.reply(status, json.dumps(obj, ensure_ascii=False).encode("utf-8"), "application/json")

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path == "/":
                script = tools_dir / "ve33_sharpa.js"
                viewer = tools_dir / "quest_view/build/sharpa-viewer.js"
                ver = script.stat().st_mtime_ns if script.is_file() else 0
                vver = viewer.stat().st_mtime_ns if viewer.is_file() else 0
                html = (tools_dir / "ve33_sharpa.html").read_text(encoding="utf-8")
                html = html.replace('src="/sharpa-control.js"', f'src="/sharpa-control.js?v={ver}"')
                html = html.replace('src="/sharpa-viewer.js"', f'src="/sharpa-viewer.js?v={vver}"')
                self.reply(200, html.encode("utf-8"), "text/html; charset=utf-8")
            elif path == "/sharpa-control.js":
                script = tools_dir / "ve33_sharpa.js"
                if not script.is_file():
                    return self.safe_send_error(404)
                i18n_file = tools_dir / "quest_view/i18n.mjs"
                tc_file = tools_dir / "quest_view/telemetry-charts.mjs"
                iver = i18n_file.stat().st_mtime_ns if i18n_file.is_file() else 0
                tcver = tc_file.stat().st_mtime_ns if tc_file.is_file() else 0
                js_text = (
                    script.read_text(encoding="utf-8")
                    .replace('"/i18n.mjs"', f'"/i18n.mjs?v={iver}"')
                    .replace("'/i18n.mjs'", f"'/i18n.mjs?v={iver}'")
                    .replace('"/telemetry-charts.mjs"', f'"/telemetry-charts.mjs?v={tcver}"')
                    .replace("'/telemetry-charts.mjs'", f"'/telemetry-charts.mjs?v={tcver}'")
                )
                self.reply(200, js_text.encode("utf-8"), "text/javascript; charset=utf-8")
            elif path == "/telemetry-charts.mjs":
                tc_file = tools_dir / "quest_view/telemetry-charts.mjs"
                if not tc_file.is_file():
                    return self.safe_send_error(404)
                i18n_file = tools_dir / "quest_view/i18n.mjs"
                iver = i18n_file.stat().st_mtime_ns if i18n_file.is_file() else 0
                tc_text = (
                    tc_file.read_text(encoding="utf-8")
                    .replace("'./i18n.mjs'", f"'/i18n.mjs?v={iver}'")
                    .replace('"./i18n.mjs"', f'"/i18n.mjs?v={iver}"')
                )
                self.reply(200, tc_text.encode("utf-8"), "text/javascript; charset=utf-8")
            elif path == "/i18n.mjs":
                i18n_file = tools_dir / "quest_view/i18n.mjs"
                if not i18n_file.is_file():
                    return self.safe_send_error(404)
                self.reply(200, i18n_file.read_bytes(), "text/javascript; charset=utf-8")
            elif path == "/sharpa-viewer.js":
                viewer = tools_dir / "quest_view/build/sharpa-viewer.js"
                if not viewer.is_file():
                    return self.safe_send_error(404)
                self.reply(200, viewer.read_bytes(), "text/javascript; charset=utf-8")
            elif path == "/api/v1/sharpa-model.glb":
                qs = parse_qs(urlparse(self.path).query)
                hand = "left" if (qs.get("hand", ["right"])[0] == "left") else "right"
                gm_raw = qs.get("glove_model", [manager._hand_model])[0]
                gm = gm_raw if gm_raw in ("12dof", "16dof") else manager._hand_model
                robot_raw = qs.get("robot", [manager._robot])[0]
                robot = normalize_robot(robot_raw) if robot_raw in ("sharpa", "wavese", "sharpa_wavese", "wuji", "wujihand", "wujihand2") else manager._robot
                glb = scene_bridge.glb_bytes(hand, gm, robot)
                if glb is None:
                    return self.safe_send_error(503, "Dexterous hand 3D GLB not ready")
                self.reply(200, glb, "model/gltf-binary")
            elif path == "/api/v1/sharpa-scene":
                self.reply_json(200, manager.scene_snapshot())
            elif path == "/api/v1/motorhand/ports":
                from motorhand.serial_ports import scan_motorhand_ports
                self.reply_json(200, {
                    "ports": scan_motorhand_ports(),
                    "current_port": manager.glove_port,
                    "running": manager.is_running(),
                    "hot_connect_supported": True,
                })
            elif path == "/api/v1/hand-model":
                spec = get_hand_profile(manager._hand_model)
                self.reply_json(200, {
                    "hand_model": spec.model_id,
                    "label": spec.label,
                    "dof": spec.dof,
                    "available_hand_models": list(AVAILABLE_HAND_MODELS),
                })
            elif path == "/api/v1/control":
                state = web_control.read()
                spec = get_hand_profile(manager._hand_model)
                state["task"] = "sharpa_real"
                state["available_tasks"] = list(web_control.task_names)
                state["hand_model"] = spec.model_id
                state["hand_model_label"] = spec.label
                state["dof"] = spec.dof
                state["available_hand_models"] = list(AVAILABLE_HAND_MODELS)
                state["sharpa"] = manager.status()
                self.reply_json(200, state)
            elif path == "/api/v1/sharpa":
                self.reply_json(200, manager.status())
            else:
                self.safe_send_error(404)

        def do_POST(self):
            origin = self.headers.get("Origin")
            allowed = {f"http://{host}:{self.server.server_port}" for host in ("localhost", "127.0.0.1")}
            if origin and origin not in allowed:
                return self.safe_send_error(403)
            if self.headers.get_content_type() != "application/json":
                return self.safe_send_error(415)
            acquired = False
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 16384:
                    raise ValueError("包长无效")
                message = json.loads(self.rfile.read(size))
                if not isinstance(message, dict):
                    raise ValueError("请求必须是对象")
                if not (self.path == "/api/v1/sharpa" and message.get("action") in ("stop", "stop_demo", "refresh")):
                    acquired = manager._operation.acquire(blocking=False)
                    if not acquired:
                        raise ValueError("设备正在执行其他操作，请稍后重试")
                if self.path == "/api/v1/motorhand/connect":
                    from motorhand.serial_ports import pick_default_motorhand_port, scan_motorhand_ports
                    if manager.is_running():
                        raise ValueError("控制会话运行期间不能切换 MotorHand 串口，请先安全停止")
                    act = str(message.get("action") or "connect").strip().lower()
                    if act == "disconnect":
                        manager.glove_port = ""
                        if getattr(web_control, "device_port_requested", None) is not None:
                            web_control.command({"action": "disconnect_motorhand"})
                    else:
                        req = str(message.get("port") or "auto").strip()
                        if not req or req.lower() == "auto":
                            req = pick_default_motorhand_port() or ""
                            if not req:
                                raise ValueError("未检测到可用 USB 串口设备，请确认 MotorHand 已插入电脑")
                        p = Path(req)
                        if not p.exists():
                            raise ValueError(f"串口设备不存在: {req}")
                        if not os.access(req, os.R_OK | os.W_OK):
                            raise ValueError(f"串口无读写权限: {req}")
                        resolved = str(p.resolve())
                        manager.glove_port = resolved
                        if getattr(web_control, "device_port_requested", None) is not None:
                            web_control.command({"action": "connect_motorhand", "port": resolved})
                    self.reply_json(200, {
                        "ok": True,
                        "port": manager.glove_port,
                        "ports": scan_motorhand_ports(),
                        "status": manager.status(),
                    })
                elif self.path == "/api/v1/hand-model":
                    manager.require_demo_stopped()
                    target = str(message.get("hand_model") or message.get("model") or "").strip().lower()
                    spec = get_hand_profile(target)
                    if manager.is_running():
                        manager.stop()
                    web_control.command({"action": "switch_hand_model", "hand_model": spec.model_id})
                    self.reply_json(200, {"ok": True, "requested_hand_model": spec.model_id})
                elif self.path == "/api/v1/demo-axes":
                    st = manager.send_demo_axes(message.get("values"), active=message.get("active"))
                    self.reply_json(200, {"ok": True, "status": st})
                elif self.path == "/api/v1/control":
                    action = message.get("action")
                    if action == "switch_task":
                        manager.require_demo_stopped()
                        if manager.is_running():
                            manager.stop()
                        web_control.command(message)
                        self.reply(HTTPStatus.NO_CONTENT, b"", "text/plain")
                    elif action == "switch_hand_model":
                        manager.require_demo_stopped()
                        if manager.is_running():
                            manager.stop()
                        web_control.command(message)
                        self.reply(HTTPStatus.NO_CONTENT, b"", "text/plain")
                    elif action == "servo_home":
                        res = manager.servo_home(message)
                        self.reply_json(200, {"ok": True, "result": res, "status": manager.status()})
                    else:
                        raise ValueError("真机力反馈模式下请使用当前页面控制台操作")
                elif self.path == "/api/v1/sharpa":
                    action = message.get("action")
                    if action == "set_robot":
                        st = manager.set_robot(str(message.get("robot", "wuji")))
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "set_feedback_mode":
                        st = manager.set_feedback_mode(str(message.get("feedback_mode", "linear")))
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "discover":
                        auto_conn = bool(message.get("auto_connect", True))
                        devices = manager.discover(robot=message.get("robot"), auto_connect=auto_conn)
                        self.reply_json(200, {"ok": True, "devices": devices, "status": manager.status()})
                    elif action == "clear_link_latch":
                        res = manager.clear_link_latch(str(message.get("serial", "")))
                        self.reply_json(200, {"ok": True, "result": res, "status": manager.status()})
                    elif action == "inspect":
                        req_robot = normalize_robot(message.get("robot") or manager._robot)
                        default_fw = ROBOT_META[req_robot]["default_firmware"]
                        info = manager.inspect(
                            str(message.get("serial", "")),
                            hand=str(message.get("hand", "right")),
                            firmware=str(message.get("firmware", default_fw)),
                            pn=str(message.get("pn", "")),
                            robot=req_robot,
                        )
                        self.reply_json(200, {"ok": True, "inspect": info, "status": manager.status()})
                    elif action == "start":
                        st = manager.start(message)
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "start_demo":
                        sim_flag = message.get("simulation", True)
                        st = manager.start_demo(
                            robot=message.get("robot"), hand=message.get("hand"),
                            glove_model=message.get("glove_model"), glove_port=message.get("glove_port", ""),
                            pn=message.get("pn", ""),
                            simulation=sim_flag,
                            fake_glove=message.get("fake_glove", sim_flag),
                            execute=message.get("execute", False),
                            serial=str(message.get("serial", "")),
                            firmware=str(message.get("firmware", "")),
                            hardness=float(message.get("hardness", 1.0)),
                            rate=int(message.get("rate", 50)),
                            feedback_mode=message.get("feedback_mode"),
                            replace_running=bool(message.get("replace_running", True)),
                        )
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "pause_demo":
                        st = manager.send_control("pause", expected_robot=message.get("robot"), expected_pid=message.get("pid"))
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "resume_demo":
                        st = manager.send_control("resume", expected_robot=message.get("robot"), expected_pid=message.get("pid"))
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "home_stop_demo":
                        st = manager.send_control("home_stop")
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action in ("home_takeover", "home_takeover_demo", "home_hold"):
                        st = manager.send_control("home_takeover")
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "stop_demo":
                        st = manager.stop_demo(robot=message.get("robot"), pid=message.get("pid"))
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "stop":
                        st = manager.stop(emergency=message.get("emergency") is True)
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "servo_home":
                        res = manager.servo_home(message)
                        self.reply_json(200, {"ok": True, "result": res, "status": manager.status()})
                    elif action == "toggle_takeover":
                        st = manager.send_control("toggle")
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "set_takeover":
                        st = manager.set_takeover(message.get("takeover"), robot=message.get("robot"),
                                                  pid=message.get("pid"))
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "demo_axes":
                        st = manager.send_demo_axes(message.get("values"), active=message.get("active"),
                                                    gesture=message.get("gesture"), robot=message.get("robot"),
                                                    pid=message.get("pid"))
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "refresh":
                        self.reply_json(200, {"ok": True, "status": manager.status()})
                    else:
                        raise ValueError(f"不支持的控制操作: {action}")
                else:
                    self.safe_send_error(404)
            except (ValueError, RuntimeError, OSError) as exc:
                self.reply_json(400, _control_error_reply(exc, manager.status()))
            finally:
                if acquired:
                    manager._operation.release()

    class Server(ThreadingHTTPServer):
        allow_reuse_address = True

    server = Server(("0.0.0.0", port), Handler)
    server.timeout = 0.25
    try:
        while not stop_event.is_set():
            server.handle_request()
    finally:
        manager.stop()
        scene_bridge.close()
        server.server_close()
