"""真机力反馈（WujiHand2）遥操、力反馈与实时接管 Web 控制服务（完全独立于外部仓库）。"""
from __future__ import annotations

from collections import deque
from datetime import datetime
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
except ImportError:
    from tools.wuji_demo import demo_stage_for_position, export_wuji_demo_jsonl

SHARPA_FINGER_PREFIXES = ("thumb", "index", "middle", "ring", "pinky")
AVAILABLE_ROBOTS = ("wuji",)
ROBOT_META = {
    "wuji": {
        "id": "wuji",
        "label": "WujiHand2 (20-DOF)",
        "short_label": "WujiHand2",
        "dof": 20,
        "binary": "motorhand_wuji",
        "default_firmware": "",
        "load_unit": "A",
        "serial_required": False,
        "serial_placeholder": "留空自动选单台设备，或手输 SN",
        "firmware_placeholder": "留空自动识别固件",
    },
}


def normalize_robot(robot: str | None) -> str:
    value = str(robot or "wuji").strip().lower()
    if value in ("wuji", "wujihand", "wujihand2"):
        return "wuji"
    raise ValueError(f"不支持的灵巧手型号: {robot}（当前仅支持 WujiHand2）")


def _canonical_wuji_joint(name: str) -> str:
    """将 WujiHand2 关节名归一化为与 MotorHand 一致的无左右前缀名称（如 r_index_finger_pip -> index_pip）。"""
    text = str(name or "").strip().lower()
    if text.startswith(("r_", "l_")):
        text = text[2:]
    return text.replace("_finger_", "_")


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
    is_sim_nm = frame.get("load_unit") == "newton_metre"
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

    # 1) 将 WujiHand2 实时受力关节映射到左侧 MotorHand 对应关节（含 PIP/DIP 耦合连杆）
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

    # 2) 融合 MotorHand 实际阻抗/力矩反馈输出（仅在真实接触阻抗 kp>0 或纯力矩模式下计入，避免自由运动摩擦补偿误亮）
    glove_kp = frame.get("glove_driver_kp")
    glove_pd = frame.get("glove_driver_pd_nm")
    glove_nom = frame.get("glove_nominal_nm")
    feedback_mode = str(frame.get("feedback_mode") or "")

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
    elif feedback_mode == "torque" and isinstance(glove_nom, list) and glove_joint_names:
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
        "default_robot": "wuji",
        "default_mode": "force-contact",
        "default_hand": "right",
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
    """解析 WujiHand2 原生控制二进制；优先含真实 SDK 的构建产物。"""
    bin_name = ROBOT_META[normalize_robot(robot)]["binary"]
    hw_bin = SHARPA_ROOT / ".cache/sharpa-control" / bin_name
    sim_bin = SHARPA_ROOT / ".cache/sharpa-sim-control" / bin_name
    if simulation:
        for cand in (hw_bin, sim_bin):
            if cand.is_file():
                return cand
        return None
    return hw_bin if hw_bin.is_file() else None


def build_runtime_mapping(zero_path: Path | None, base_mapping: Path | None = None,
                          hand_model: str = "12dof") -> Path:
    """将当前标零文件中的 12/16 轴零偏同步叠加到对应型号映射文件，使 WujiHand2 链路复用同一套零位。"""
    spec = get_hand_profile(hand_model)
    source = base_mapping if base_mapping is not None else spec.mapping_path
    data = json.loads(source.read_text(encoding="utf-8"))
    if zero_path is not None and zero_path.is_file():
        try:
            saved = json.loads(zero_path.read_text(encoding="utf-8"))
            zero_deg = saved.get("zero_deg", {})
            motors = data.get("motors", {})
            for key, entry in motors.items():
                if key in zero_deg:
                    new_zero = float(zero_deg[key])
                    old_zero = float(entry["zero_deg"])
                    delta = new_zero - old_zero
                    entry["zero_deg"] = new_zero
                    entry["min_deg"] = float(entry["min_deg"]) + delta
                    entry["max_deg"] = float(entry["max_deg"]) + delta
        except (OSError, ValueError, KeyError, TypeError):
            pass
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
        self.glove_port = glove_port or ""
        self.zero_path = zero_path
        self.binary_override = binary_override
        self._lock = threading.RLock()
        self._robot: str = normalize_robot(robot)
        self._hand_model: str = get_hand_profile(hand_model).model_id
        self._proc: subprocess.Popen | None = None
        self._mode: str = ""
        self._hand: str = "right"
        self._serial: str = ""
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
        self._demo_simulated: bool = False
        self._demo_stage: str = ""
        self._demo_stage_index: int = 0
        self._scene_bridge: SharpaSceneBridge | None = None

    def set_robot(self, robot: str) -> dict:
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
                self._latest_frame = None
                self._latest_frame_ts = 0.0
                self._last_error = None
                self._demo_axes_active = False
        if self._scene_bridge is not None:
            self._scene_bridge.ensure_hand(self._hand, self._hand_model, target)
        if changed:
            self._append_log(f"切换灵巧手目标: {ROBOT_META[target]['label']}")
        return self.status()

    def set_hand_model(self, hand_model: str) -> dict:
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
            rec_robot = "wuji"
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

    def discover(self, robot: str | None = None) -> list[dict]:
        if self.is_running():
            raise ValueError("控制会话运行期间不能执行设备发现，请先安全停止")

        mode = str(robot or "auto").strip().lower()
        target = "wuji" if mode in ("auto", "all") else normalize_robot(mode)
        if resolve_robot_binary(target, simulation=False) is None:
            raise RuntimeError("未找到 WujiHand2 真机二进制产物 motorhand_wuji")

        try:
            found = self._discover_single_robot(target)
        except Exception as exc:
            err = f"{ROBOT_META[target]['short_label']}: {exc}"
            with self._lock:
                self._last_error = err
            self._append_log(f"discover 失败: {err}")
            raise RuntimeError(err) from exc

        with self._lock:
            self._discovered = found
            self._last_error = None
            if len(found) == 1:
                only = found[0]
                self._hand = only["hand"] if only.get("hand") in ("right", "left") else self._hand
                self._serial = str(only.get("serial") or "")

        if len(found) == 1:
            only = found[0]
            if self._scene_bridge is not None:
                self._scene_bridge.glb_bytes(hand=self._hand, glove_model=self._hand_model, robot=self._robot)
            ip_tag = f" · {only['address']}" if only.get("address") else ""
            hand_cn = "左手" if only.get("hand") == "left" else "右手"
            self._append_log(f"自动识别到唯一设备：{only['robot_label']} {hand_cn} (SN={only.get('serial')}{ip_tag})")
        else:
            self._append_log(f"自动扫描完成：共发现 {len(found)} 台 WujiHand2 设备")
        return found

    def inspect(self, serial: str, *, hand: str = "right", firmware: str = "",
                robot: str | None = None) -> dict:
        if self.is_running():
            raise ValueError("控制会话运行期间不能执行只读体检，请先安全停止")
        if robot:
            normalize_robot(robot)
        meta = ROBOT_META[self._robot]
        if hand not in ("right", "left"):
            raise ValueError("手侧必须为 right 或 left")
        binary = self._binary(simulation=False)
        cmd = [str(binary), "inspect", "--root", str(SHARPA_ROOT), "--hand", hand]
        if serial and serial.strip():
            cmd += ["--serial", serial.strip()]
        if firmware and firmware.strip():
            cmd += ["--approved-firmware", firmware.strip()]
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=12, check=False)
        if proc.returncode != 0:
            err = (proc.stderr or proc.stdout or "只读体检失败").strip()
            with self._lock:
                self._last_error = err
            self._append_log(f"inspect 失败: {err}")
            raise RuntimeError(err)
        data = _extract_json_from_stdout(proc.stdout, dict)
        with self._lock:
            self._last_inspect = data
            self._last_error = None
        self._append_log(f"体检通过 ({meta['short_label']}): {data.get('serial')} ({data.get('firmware')}) fault={data.get('fault')}")
        return data

    def _resolve_auto_device(self, hand: str, options: dict, meta: dict) -> tuple[str, str, dict]:
        """真机启动未指定 SN 时，优先匹配缓存或现场扫描的唯一在线灵巧手。"""
        with self._lock:
            cached = [d for d in self._discovered if d.get("robot", self._robot) == self._robot]
        if not cached:
            try:
                cached = self.discover(robot=self._robot)
            except Exception:
                cached = []
        by_hand = [d for d in cached if d.get("hand") == hand]
        pool = by_hand if by_hand else cached
        if len(pool) == 1:
            picked = pool[0]
            serial = str(picked.get("serial") or "").strip()
            resolved_hand = picked["hand"] if picked.get("hand") in ("right", "left") else hand
            resolved_opts = options
            if not str(options.get("firmware", "")).strip() and picked.get("firmware"):
                resolved_opts = {**options, "firmware": str(picked["firmware"])}
            return serial, resolved_hand, resolved_opts
        if meta["serial_required"]:
            if len(pool) > 1:
                raise ValueError(f"检测到多台 {meta['short_label']}，请先在页面下拉选择目标设备")
            raise ValueError(f"网口未检测到在线 {meta['short_label']}，请检查网线/供电后重试")
        return "", hand, options

    def start(self, options: dict) -> dict:
        replace_running = bool(options.get("replace_running", False))
        with self._lock:
            is_running = self._proc is not None and self._proc.poll() is None
            running_sim = self._mode in SIM_MODES or self._demo_simulated or (self._latest_frame or {}).get("simulated", False)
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

        mode = str(options.get("mode", "force-contact")).strip()
        if mode not in VALID_MODES:
            raise ValueError(f"不支持的运行模式: {mode}")
        simulation = mode in SIM_MODES or bool(options.get("simulation", False))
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
        mapping_path = build_runtime_mapping(zero_for_model, hand_model=glove_model)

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
        if simulation and mode not in SIM_MODES:
            cmd.append("--simulation")
            if bool(options.get("fake_glove", False)):
                cmd.append("--fake-glove")
        if serial and not simulation:
            cmd += ["--serial", serial]
        firmware = str(options.get("firmware", "")).strip()
        if firmware and not simulation:
            cmd += ["--approved-firmware", firmware]
        if execute:
            cmd.append("--execute")
        if mode == "sim-teleop" and feedback:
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
            if simulation:
                self._serial = serial or f"SIM-{self._robot.upper()}-{'LEFT' if hand == 'left' else 'RIGHT'}"
            else:
                self._serial = serial or "AUTO-USB"
            self._latest_frame = None
            self._latest_frame_ts = 0.0
            self._last_error = None
            self._exit_code = None
            self._active_output = output_path
            self._with_object = bool(simulation and options.get("with_object", True))
            self._demo_axes_active = False
            self._demo_axes = [0.0] * spec.dof
            self._demo_session = bool(options.get("demo_session", False))
            self._demo_simulated = bool(self._demo_session and simulation)
            self._demo_stage = "1/4 手掌完全张开（含侧摆）" if self._demo_session else ""
            self._demo_stage_index = 1 if self._demo_session else 0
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

        self._telemetry_thread = threading.Thread(target=self._rx_loop, args=(sock,), daemon=True)
        self._telemetry_thread.start()
        self._log_thread = threading.Thread(target=self._log_loop, args=(proc,), daemon=True)
        self._log_thread.start()
        return self.status()

    def _rx_loop(self, sock: socket.socket) -> None:
        while not self._stop_rx.is_set():
            try:
                data, _ = sock.recvfrom(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                frame = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if isinstance(frame, dict):
                with self._lock:
                    self._latest_frame = frame
                    self._latest_frame_ts = time.monotonic()
                    if self._demo_session:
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
                            idx, label = demo_stage_for_position(float(frame["playback_position_s"]))
                            self._demo_stage_index = idx
                            self._demo_stage = label
                if self._scene_bridge is not None:
                    self._scene_bridge.update_from_frame(frame)

    def _log_loop(self, proc: subprocess.Popen) -> None:
        assert proc.stdout is not None
        try:
            for line in proc.stdout:
                self._append_log(line)
        except OSError:
            pass
        code = proc.wait()
        with self._lock:
            self._exit_code = code
            if self._proc is proc:
                self._demo_session = False
                self._demo_simulated = False
                self._demo_stage = ""
                self._demo_stage_index = 0
            bin_name = ROBOT_META[self._robot]["binary"]
            if code not in (0, -signal.SIGINT, -signal.SIGTERM) and not self._last_error:
                err_lines = [ln for ln in self._logs if ("失败" in ln or "错误" in ln or "ERROR" in ln)]
                tail = err_lines[-1] if err_lines else (list(self._logs)[-1] if self._logs else f"进程异常退出 ({code})")
                self._last_error = tail
        self._append_log(f"{bin_name} 已退出 (code={code})")

    def send_control(self, command: str) -> dict:
        if command not in ("toggle", "takeover", "replay", "pause", "resume", "home_stop", "home_takeover", "home_hold", "stop"):
            raise ValueError(f"无效控制命令: {command}")
        with self._lock:
            running = self._proc is not None and self._proc.poll() is None
            port = self._control_port
            demo_session = self._demo_session
            frame = self._latest_frame or {}
            in_takeover = bool(frame.get("takeover"))
            paused = bool(frame.get("playback_paused"))
        if not running or not port:
            raise ValueError("当前没有运行中的控制会话")
        if demo_session and not in_takeover and command in ("toggle", "takeover") and not paused:
            raise ValueError("请先点击「暂停演示」保持当前位姿不失力，再点击「人手接管」")
        if command == "home_stop" and (not demo_session or in_takeover or not paused):
            raise ValueError("请先点击「暂停演示」保持当前位姿，再执行双端同步回零并关闭")
        if command in ("home_takeover", "home_hold") and demo_session and not in_takeover and not paused:
            raise ValueError("请先点击「暂停演示」保持当前位姿，再执行双端同步回零待接管")
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.sendto(command.encode("ascii"), ("127.0.0.1", port))
        self._append_log(f"已发送实时控制指令: {command}")

        # 等待 C++ 控制进程在下一个遥测帧确认状态切换（≤350ms），避免前端按钮收到旧帧状态闪烁
        if command in ("pause", "resume", "toggle", "takeover", "replay", "home_stop", "home_takeover", "home_hold"):
            deadline = time.monotonic() + 0.35
            while time.monotonic() < deadline:
                with self._lock:
                    f = self._latest_frame or {}
                    cur_paused = bool(f.get("playback_paused"))
                    cur_takeover = bool(f.get("takeover"))
                    cur_homing_stop = bool(f.get("homing_to_stop"))
                    cur_homing_takeover = bool(f.get("homing_to_takeover"))
                    cur_homed_hold = bool(f.get("homed_hold"))
                    still_running = self._proc is not None and self._proc.poll() is None
                if command == "pause" and cur_paused:
                    break
                if command == "resume" and not cur_paused:
                    break
                if command == "takeover" and cur_takeover:
                    break
                if command == "replay" and not cur_takeover:
                    break
                if command == "toggle" and cur_takeover != in_takeover:
                    break
                if command == "home_stop" and (cur_homing_stop or not still_running):
                    break
                if command in ("home_takeover", "home_hold") and (cur_homing_takeover or cur_homed_hold):
                    break
                time.sleep(0.012)
        return self.status()

    def send_demo_axes(self, values: list[float] | None, *, active: bool | None = None) -> dict:
        with self._lock:
            running = self._proc is not None and self._proc.poll() is None
            port = self._control_port
            spec = get_hand_profile(self._hand_model)
        if not running or not port:
            raise ValueError("请先启动 WujiHand2 离线仿真 (sim) 再使用交互式全轴控制")
        use_manual = (values is not None) if active is None else bool(active)
        if not use_manual:
            payload = "axes auto"
            with self._lock:
                self._demo_axes_active = False
        else:
            if not isinstance(values, list) or len(values) != spec.dof:
                raise ValueError(f"演示关节数组长度应为 {spec.dof}")
            clean = [float(v) for v in values]
            payload = "axes " + " ".join(f"{v:.5f}" for v in clean)
            with self._lock:
                self._demo_axes_active = True
                self._demo_axes = clean
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.sendto(payload.encode("ascii"), ("127.0.0.1", port))
        return self.status()

    def start_demo(self, *, hand: str | None = None, simulation: bool = True,
                   fake_glove: bool | None = None, execute: bool = False,
                   serial: str = "", firmware: str = "",
                   hardness: float = 1.0, rate: int = 50,
                   replace_running: bool = True) -> dict:
        """通过 C++ motorhand_wuji takeover 双向求解链路启动 WujiHand2 四动作循环演示（支持仿真与真机）。"""
        sim_mode = bool(simulation)
        use_fake_glove = bool(sim_mode if fake_glove is None else fake_glove)
        if not sim_mode and use_fake_glove:
            raise ValueError("真机演示不支持虚拟手套 (--fake-glove)")
        if (not sim_mode or not use_fake_glove) and not execute:
            raise ValueError("真机演示会驱动真实设备，需显式安全确认 (--execute)")

        with self._lock:
            cur_hand = self._hand
            cur_robot = self._robot
        if cur_robot != "wuji":
            self.set_robot("wuji")

        target_hand = hand if hand in ("right", "left") else cur_hand
        if target_hand not in ("right", "left"):
            target_hand = "right"

        resolved_serial = str(serial or "").strip()
        resolved_firmware = str(firmware or "").strip()
        if not sim_mode and not resolved_serial:
            resolved_serial, target_hand, extra_opts = self._resolve_auto_device(
                target_hand,
                {"firmware": resolved_firmware},
                ROBOT_META["wuji"],
            )
            resolved_firmware = str(extra_opts.get("firmware", resolved_firmware)).strip()

        demo_traj = RECORDINGS_DIR / f"wuji-demo-4actions-{target_hand}.jsonl"
        export_wuji_demo_jsonl(demo_traj, hand=target_hand, rate_hz=100)

        return self.start({
            "robot": "wuji",
            "mode": "takeover",
            "simulation": sim_mode,
            "fake_glove": use_fake_glove,
            "loop": True,
            "hand": target_hand,
            "serial": resolved_serial,
            "firmware": resolved_firmware,
            "trajectory": str(demo_traj),
            "hardness": float(hardness),
            "rate": int(rate),
            "with_object": False,
            "feedback": True,
            "skip_glove_home": True,
            "execute": bool(execute),
            "replace_running": bool(replace_running),
            "demo_session": True,
        })

    def stop(self) -> dict:
        with self._lock:
            proc = self._proc
            port = self._control_port
            self._demo_session = False
            self._demo_simulated = False
            self._demo_stage = ""
            self._demo_stage_index = 0
        if proc is not None and proc.poll() is None:
            if port:
                try:
                    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                        s.sendto(b"stop", ("127.0.0.1", port))
                except OSError:
                    pass
            try:
                proc.send_signal(signal.SIGINT)
            except OSError:
                pass
            try:
                proc.wait(timeout=6.0)
            except subprocess.TimeoutExpired:
                self._append_log("等待优雅停机超时，发送 SIGTERM")
                try:
                    proc.terminate()
                    proc.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=2.0)
        self._stop_rx.set()
        with self._lock:
            sock = self._telemetry_sock
            self._telemetry_sock = None
            self._control_port = 0
            if proc is not None:
                self._exit_code = proc.poll()
                if proc.stdout is not None:
                    try:
                        proc.stdout.close()
                    except OSError:
                        pass
            self._proc = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        return self.status()

    def servo_home_glove(self, duration_s: float = 2.0) -> dict:
        """在第三栏（真机力反馈）手动触发手套 2s 内平滑伺服回零并卸力。"""
        duration_s = max(0.3, min(float(duration_s), 5.0))
        was_running_real_glove = False
        if self.is_running():
            with self._lock:
                was_running_real_glove = self._mode != "sim"
            self._append_log("手动伺服回零：正在停止当前会话并回零…")
            self.stop()
            if was_running_real_glove:
                self._append_log("手动伺服回零：真机链路已通过 2s 伺服回零安全退出并卸力")
                return {"ok": True, "mode": "session_stop", "message": "已停止真机链路并完成 2s 自动伺服回零"}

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
                while True:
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
            simulated = bool(running and (self._mode in SIM_MODES or self._demo_simulated or (frame and frame.get("simulated"))))
            show_object = bool(running and simulated and self._with_object)
            contact_fingers: list[str] = []
            wuji_joint_forces: dict[str, float] = {}
            glove_joint_forces: dict[str, float] = {}
            if running and isinstance(frame, dict):
                contact_fingers, wuji_joint_forces, glove_joint_forces = extract_scene_forces(
                    frame, self._glove_joint_names
                )
        return self._scene_bridge.snapshot(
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
                "running_simulated": bool(running and (self._mode in SIM_MODES or self._demo_simulated or (frame and frame.get("simulated")))),
                "demo_running": demo_running,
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
                "hand": self._hand,
                "serial": self._serial,
                "can_takeover": bool(running and (self._mode == "takeover" or (frame and frame.get("can_takeover")))),
                "takeover": bool(frame.get("takeover")) if frame is not None else False,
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
    default_robot = normalize_robot(web_cfg.get("default_robot", "wuji"))
    manager = SharpaManager(glove_port=glove_port, zero_path=zero_path, hand_model=initial_model, robot=default_robot)
    scene_bridge = SharpaSceneBridge(hand=web_cfg.get("default_hand", "right"), glove_model=initial_model, robot=default_robot)
    manager.attach_scene_bridge(scene_bridge)
    tools_dir = Path(__file__).resolve().parent

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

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
                    return self.send_error(404)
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
                    return self.send_error(404)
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
                    return self.send_error(404)
                self.reply(200, i18n_file.read_bytes(), "text/javascript; charset=utf-8")
            elif path == "/sharpa-viewer.js":
                viewer = tools_dir / "quest_view/build/sharpa-viewer.js"
                if not viewer.is_file():
                    return self.send_error(404)
                self.reply(200, viewer.read_bytes(), "text/javascript; charset=utf-8")
            elif path == "/api/v1/sharpa-model.glb":
                qs = parse_qs(urlparse(self.path).query)
                hand = "left" if (qs.get("hand", ["right"])[0] == "left") else "right"
                gm_raw = qs.get("glove_model", [manager._hand_model])[0]
                gm = gm_raw if gm_raw in ("12dof", "16dof") else manager._hand_model
                robot_raw = qs.get("robot", [manager._robot])[0]
                robot = normalize_robot(robot_raw) if robot_raw in ("wuji", "wujihand", "wujihand2") else manager._robot
                glb = scene_bridge.glb_bytes(hand, gm, robot)
                if glb is None:
                    return self.send_error(503, "Dexterous hand 3D GLB not ready")
                self.reply(200, glb, "model/gltf-binary")
            elif path == "/api/v1/sharpa-scene":
                self.reply_json(200, manager.scene_snapshot())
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
                self.send_error(404)

        def do_POST(self):
            origin = self.headers.get("Origin")
            allowed = {f"http://{host}:{self.server.server_port}" for host in ("localhost", "127.0.0.1")}
            if origin and origin not in allowed:
                return self.send_error(403)
            if self.headers.get_content_type() != "application/json":
                return self.send_error(415)
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 16384:
                    raise ValueError("包长无效")
                message = json.loads(self.rfile.read(size))
                if not isinstance(message, dict):
                    raise ValueError("请求必须是对象")
                if self.path == "/api/v1/hand-model":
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
                        if manager.is_running():
                            manager.stop()
                        web_control.command(message)
                        self.reply(HTTPStatus.NO_CONTENT, b"", "text/plain")
                    elif action == "switch_hand_model":
                        if manager.is_running():
                            manager.stop()
                        web_control.command(message)
                        self.reply(HTTPStatus.NO_CONTENT, b"", "text/plain")
                    elif action == "servo_home":
                        res = manager.servo_home_glove()
                        self.reply_json(200, {"ok": True, "result": res, "status": manager.status()})
                    else:
                        raise ValueError("真机力反馈模式下请使用当前页面控制台操作")
                elif self.path == "/api/v1/sharpa":
                    action = message.get("action")
                    if action == "set_robot":
                        st = manager.set_robot(str(message.get("robot", "wuji")))
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "discover":
                        devices = manager.discover(robot=message.get("robot"))
                        self.reply_json(200, {"ok": True, "devices": devices, "status": manager.status()})
                    elif action == "inspect":
                        req_robot = normalize_robot(message.get("robot") or manager._robot)
                        default_fw = ROBOT_META[req_robot]["default_firmware"]
                        info = manager.inspect(
                            str(message.get("serial", "")),
                            hand=str(message.get("hand", "right")),
                            firmware=str(message.get("firmware", default_fw)),
                            robot=req_robot,
                        )
                        self.reply_json(200, {"ok": True, "inspect": info, "status": manager.status()})
                    elif action == "start":
                        st = manager.start(message)
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "start_demo":
                        sim_flag = bool(message.get("simulation", True))
                        st = manager.start_demo(
                            hand=message.get("hand"),
                            simulation=sim_flag,
                            fake_glove=message.get("fake_glove", sim_flag),
                            execute=bool(message.get("execute", False)),
                            serial=str(message.get("serial", "")),
                            firmware=str(message.get("firmware", "")),
                            hardness=float(message.get("hardness", 1.0)),
                            rate=int(message.get("rate", 50)),
                            replace_running=bool(message.get("replace_running", True)),
                        )
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "pause_demo":
                        st = manager.send_control("pause")
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "resume_demo":
                        st = manager.send_control("resume")
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "home_stop_demo":
                        st = manager.send_control("home_stop")
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action in ("home_takeover", "home_takeover_demo", "home_hold"):
                        st = manager.send_control("home_takeover")
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "stop_demo":
                        st = manager.stop()
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "stop":
                        st = manager.stop()
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "servo_home":
                        res = manager.servo_home_glove()
                        self.reply_json(200, {"ok": True, "result": res, "status": manager.status()})
                    elif action == "toggle_takeover":
                        st = manager.send_control("toggle")
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "set_takeover":
                        cmd = "takeover" if bool(message.get("takeover")) else "replay"
                        st = manager.send_control(cmd)
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "demo_axes":
                        st = manager.send_demo_axes(message.get("values"), active=message.get("active"))
                        self.reply_json(200, {"ok": True, "status": st})
                    elif action == "refresh":
                        self.reply_json(200, {"ok": True, "status": manager.status()})
                    else:
                        raise ValueError(f"不支持的控制操作: {action}")
                else:
                    self.send_error(404)
            except (ValueError, RuntimeError, OSError) as exc:
                self.reply_json(400, {"error": str(exc), "status": manager.status()})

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
