"""Meta Quest VR 头显连接管理（USB ADB 一键直连、无线 ADB 与局域网 HTTPS 证书服务）。"""

from __future__ import annotations

import ipaddress
import json
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import time

DEFAULT_ADB_PORT = 5041
OCULUS_USB_VENDOR_ID = "2833"
QUEST_BROWSER_PKG = "com.oculus.browser"

_VIRTUAL_IFACE_PREFIXES = (
    "lo",
    "docker",
    "br-",
    "veth",
    "virbr",
    "vmnet",
    "vboxnet",
    "tun",
    "tap",
    "utun",
    "wg",
    "tailscale",
    "zt",
    "flclash",
    "clash",
    "mihomo",
    "singbox",
    "meta",
)


def _is_usable_lan_ip(ip_str: str, iface: str) -> bool:
    name = (iface or "").lower()
    if any(name.startswith(prefix) for prefix in _VIRTUAL_IFACE_PREFIXES):
        return False
    try:
        addr = ipaddress.IPv4Address(ip_str)
    except ValueError:
        return False
    if addr.is_loopback or addr.is_link_local or addr.is_multicast or addr.is_unspecified:
        return False
    # 过滤常见代理虚拟网段 198.18.0.0/15（如 Clash TUN）
    if addr in ipaddress.IPv4Network("198.18.0.0/15"):
        return False
    return addr.is_private or addr.is_global


def _iface_kind(iface: str) -> tuple[int, str]:
    low = (iface or "").lower()
    if low.startswith(("wl", "wifi", "wlan")):
        return (0, "Wi-Fi")
    if low.startswith(("en", "eth")):
        return (1, "有线局域网")
    return (2, "局域网")


def list_lan_interfaces() -> list[dict[str, str]]:
    """枚举本机可用于 Quest 局域网访问的 IPv4 地址（Wi-Fi 优先，过滤虚拟/代理网卡）。"""
    found: list[tuple[int, str, str, str]] = []
    seen_ips: set[str] = set()
    try:
        proc = subprocess.run(
            ["ip", "-4", "-o", "addr", "show"],
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
        if proc.returncode == 0:
            for line in proc.stdout.splitlines():
                m = re.match(r"^\d+:\s+([^\s:]+)\s+inet\s+(\d+\.\d+\.\d+\.\d+)/", line.strip())
                if not m:
                    continue
                iface, ip_str = m.group(1), m.group(2)
                if ip_str in seen_ips or not _is_usable_lan_ip(ip_str, iface):
                    continue
                seen_ips.add(ip_str)
                prio, kind = _iface_kind(iface)
                found.append((prio, iface, kind, ip_str))
    except OSError:
        pass

    if not found:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect(("192.168.1.1", 80))
                ip_str = s.getsockname()[0]
                if _is_usable_lan_ip(ip_str, "lan"):
                    found.append((1, "lan", "局域网", ip_str))
        except OSError:
            pass

    found.sort(key=lambda item: (item[0], item[1], item[3]))
    return [{"iface": iface, "kind": kind, "ip": ip_str} for _, iface, kind, ip_str in found]


def vr_cert_dir() -> Path:
    base = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "superdex/vr-https"
    base.mkdir(parents=True, exist_ok=True, mode=0o700)
    return base


def ensure_vr_https_cert(ips: list[str], cache_dir: Path | None = None) -> tuple[Path, Path]:
    """使用 openssl 生成或复用涵盖当前局域网 IP 的自签名 TLS 证书（供 Quest Wi-Fi WebXR 使用）。"""
    target_dir = Path(cache_dir) if cache_dir is not None else vr_cert_dir()
    target_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
    cert_path = target_dir / "cert.pem"
    key_path = target_dir / "key.pem"
    meta_path = target_dir / "meta.json"

    san_ips = sorted({ip for ip in ["127.0.0.1", *ips] if ip})
    if cert_path.is_file() and key_path.is_file() and meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            age_s = time.time() - float(meta.get("created_at", 0.0))
            if meta.get("ips") == san_ips and 0.0 <= age_s < 180 * 86400:
                return cert_path, key_path
        except (OSError, ValueError, TypeError):
            pass

    openssl = shutil.which("openssl")
    if not openssl:
        raise RuntimeError("系统未安装 openssl，无法自动启用局域网 HTTPS")

    san_entries = ["DNS:localhost"] + [f"IP:{ip}" for ip in san_ips]
    tmp_cert = target_dir / "cert.pem.tmp"
    tmp_key = target_dir / "key.pem.tmp"
    cmd = [
        openssl, "req", "-x509", "-newkey", "rsa:2048", "-nodes",
        "-keyout", str(tmp_key),
        "-out", str(tmp_cert),
        "-days", "365",
        "-subj", "/CN=SuperDex-VR-Local",
        "-addext", f"subjectAltName={','.join(san_entries)}",
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=15.0, check=False)
    if proc.returncode != 0 or not tmp_cert.is_file() or not tmp_key.is_file():
        for p in (tmp_cert, tmp_key):
            try:
                p.unlink(missing_ok=True)
            except OSError:
                pass
        detail = (proc.stderr or proc.stdout or "").strip()[-240:]
        raise RuntimeError(f"生成局域网 HTTPS 证书失败：{detail or proc.returncode}")

    os.chmod(tmp_key, 0o600)
    os.chmod(tmp_cert, 0o644)
    tmp_key.replace(key_path)
    tmp_cert.replace(cert_path)
    meta_path.write_text(
        json.dumps({"ips": san_ips, "created_at": time.time()}, indent=2) + "\n",
        encoding="utf-8",
    )
    return cert_path, key_path


def find_adb() -> str | None:
    """查找本机可用的 adb 可执行文件路径。"""
    candidates = [
        os.environ.get("QUEST_ADB_BIN"),
        shutil.which("adb"),
        str(Path.home() / ".local/bin/adb"),
        str(Path.home() / ".local/opt/platform-tools/adb"),
        "/usr/bin/adb",
    ]
    for cand in candidates:
        if cand and Path(cand).is_file() and os.access(cand, os.X_OK):
            return str(cand)
    return None


def detect_usb_quest_devices(sys_usb_root: Path | None = None) -> list[dict[str, str]]:
    """扫描 sysfs 检测是否已有 Meta/Oculus Quest USB 设备接入（不依赖 adb）。"""
    root = sys_usb_root if sys_usb_root is not None else Path("/sys/bus/usb/devices")
    devices: list[dict[str, str]] = []
    if not root.is_dir():
        return devices
    try:
        entries = sorted(root.iterdir(), key=lambda p: p.name)
    except OSError:
        return devices
    for dev in entries:
        vendor_file = dev / "idVendor"
        if not vendor_file.is_file():
            continue
        try:
            vid = vendor_file.read_text(encoding="utf-8", errors="ignore").strip().lower()
        except OSError:
            continue
        if vid != OCULUS_USB_VENDOR_ID:
            continue
        def _read_attr(name: str) -> str:
            p = dev / name
            try:
                return p.read_text(encoding="utf-8", errors="ignore").strip() if p.is_file() else ""
            except OSError:
                return ""
        devices.append({
            "bus_id": dev.name,
            "vendor_id": vid,
            "product_id": _read_attr("idProduct"),
            "product": _read_attr("product") or "Meta Quest",
            "serial": _read_attr("serial"),
        })
    return devices


def parse_adb_devices_output(text: str) -> list[dict[str, object]]:
    devices: list[dict[str, object]] = []
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("List of devices") or line.startswith("*"):
            continue
        parts = line.split()
        if len(parts) < 2:
            continue
        serial, state = parts[0], parts[1]
        meta = {}
        for token in parts[2:]:
            if ":" in token:
                k, v = token.split(":", 1)
                meta[k] = v
        is_wifi = ":" in serial
        devices.append({
            "serial": serial,
            "state": state,
            "model": meta.get("model", "").replace("_", " "),
            "product": meta.get("product", ""),
            "is_wifi": is_wifi,
            "transport": "Wi-Fi ADB" if is_wifi else "USB",
        })
    return devices


def list_adb_devices(adb_bin: str | None = None, adb_port: int = DEFAULT_ADB_PORT) -> list[dict[str, object]]:
    adb = adb_bin or find_adb()
    if not adb:
        return []
    try:
        proc = subprocess.run(
            [adb, "-P", str(adb_port), "devices", "-l"],
            capture_output=True,
            text=True,
            timeout=4.0,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return []
    if proc.returncode != 0:
        return []
    return parse_adb_devices_output(proc.stdout)


def _adb_run(adb: str, adb_port: int, args: list[str], timeout: float = 6.0) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [adb, "-P", str(adb_port), *args],
        capture_output=True,
        text=True,
        timeout=timeout,
        check=False,
    )


def _reverse_and_launch(adb: str, adb_port: int, serial: str, http_port: int) -> dict[str, object]:
    url = f"http://localhost:{http_port}/"
    rev = _adb_run(adb, adb_port, ["-s", serial, "reverse", f"tcp:{http_port}", f"tcp:{http_port}"])
    if rev.returncode != 0:
        err = (rev.stderr or rev.stdout or "").strip()
        return {"ok": False, "serial": serial, "url": url, "message": f"ADB 端口转发失败：{err or rev.returncode}"}

    launch = _adb_run(
        adb,
        adb_port,
        ["-s", serial, "shell", "am", "start", "-a", "android.intent.action.VIEW", "-d", url, "-p", QUEST_BROWSER_PKG],
    )
    if launch.returncode != 0:
        # 兜底：不指定包名，使用头显默认浏览器打开
        launch = _adb_run(
            adb,
            adb_port,
            ["-s", serial, "shell", "am", "start", "-a", "android.intent.action.VIEW", "-d", url],
        )
    if launch.returncode != 0:
        err = (launch.stderr or launch.stdout or "").strip()
        return {
            "ok": True,
            "serial": serial,
            "url": url,
            "launched": False,
            "message": f"端口转发已建立（{serial}），但自动拉起浏览器失败：{err or '请手动在头显浏览器打开 ' + url}",
        }
    return {
        "ok": True,
        "serial": serial,
        "url": url,
        "launched": True,
        "message": f"已通过 ADB 连接头显（{serial}）并自动打开 {url}，请在头显内点击「进入头显场景」。",
    }


def connect_vr_usb(
    http_port: int,
    *,
    serial: str | None = None,
    adb_port: int = DEFAULT_ADB_PORT,
    adb_bin: str | None = None,
) -> dict[str, object]:
    adb = adb_bin or find_adb()
    if not adb:
        return {
            "ok": False,
            "code": "no_adb",
            "message": "本机未安装 adb。请先执行 sudo apt update && sudo apt install -y adb（或使用下方 Wi-Fi 无线直连）。",
        }
    devices = list_adb_devices(adb, adb_port=adb_port)
    if serial:
        matched = [d for d in devices if d["serial"] == serial]
        if not matched:
            return {"ok": False, "code": "device_not_found", "message": f"未找到序列号为 {serial} 的头显设备"}
        chosen = matched[0]
    else:
        usb_devs = [d for d in devices if not d["is_wifi"]]
        pool = usb_devs or devices
        if not pool:
            usb_raw = detect_usb_quest_devices()
            if usb_raw:
                return {
                    "ok": False,
                    "code": "usb_not_ready",
                    "message": "检测到 Quest 已插 USB，但 ADB 未识别：请确认头显已开启开发者模式并在头显内允许「USB 调试」。",
                }
            return {
                "ok": False,
                "code": "no_device",
                "message": "未检测到 Quest 头显：请用 USB-C 数据线连接本机，并在头显内点击「允许 USB 调试」。",
            }
        ready = [d for d in pool if d["state"] == "device"]
        chosen = ready[0] if ready else pool[0]

    state = str(chosen["state"])
    chosen_serial = str(chosen["serial"])
    if state == "unauthorized":
        return {
            "ok": False,
            "code": "unauthorized",
            "serial": chosen_serial,
            "message": f"头显（{chosen_serial}）尚未授权 USB 调试：请戴上头显点击「始终允许来自这台计算机」后再点一次连接。",
        }
    if state != "device":
        return {
            "ok": False,
            "code": "not_ready",
            "serial": chosen_serial,
            "message": f"头显（{chosen_serial}）当前状态为 {state}，请重插 USB 线或唤醒头显后重试。",
        }
    return _reverse_and_launch(adb, adb_port, chosen_serial, http_port)


def connect_vr_adb_wifi(
    http_port: int,
    host: str,
    *,
    adb_port: int = DEFAULT_ADB_PORT,
    adb_bin: str | None = None,
) -> dict[str, object]:
    adb = adb_bin or find_adb()
    if not adb:
        return {
            "ok": False,
            "code": "no_adb",
            "message": "本机未安装 adb，无线 ADB 需要先安装 adb（或直接使用下方 Wi-Fi HTTPS 地址）。",
        }
    raw = (host or "").strip()
    if not raw:
        return {"ok": False, "code": "invalid_host", "message": "请输入 Quest 头显的局域网 IP（例如 192.168.111.88）"}
    if ":" in raw:
        ip_part, port_part = raw.rsplit(":", 1)
    else:
        ip_part, port_part = raw, "5555"
    try:
        ipaddress.IPv4Address(ip_part)
        port_num = int(port_part)
        if not 1 <= port_num <= 65535:
            raise ValueError("port")
    except ValueError:
        return {"ok": False, "code": "invalid_host", "message": "请输入合法的 IPv4 地址（可选 :端口，默认 5555）"}
    target = f"{ip_part}:{port_num}"
    try:
        conn = _adb_run(adb, adb_port, ["connect", target], timeout=6.0)
    except subprocess.TimeoutExpired:
        return {"ok": False, "code": "timeout", "message": f"连接 {target} 超时，请确认头显与本机在同一 Wi-Fi 且已开启无线 ADB。"}
    out = (conn.stdout or conn.stderr or "").strip()
    if conn.returncode != 0 or ("connected" not in out.lower() and "already connected" not in out.lower()):
        return {"ok": False, "code": "connect_failed", "message": f"无线 ADB 连接失败（{target}）：{out or '请先插 USB 点击「开启无线 ADB」'}"}
    return _reverse_and_launch(adb, adb_port, target, http_port)


def enable_vr_adb_wifi(
    *,
    serial: str | None = None,
    adb_port: int = DEFAULT_ADB_PORT,
    adb_bin: str | None = None,
) -> dict[str, object]:
    adb = adb_bin or find_adb()
    if not adb:
        return {"ok": False, "code": "no_adb", "message": "本机未安装 adb。"}
    devices = [d for d in list_adb_devices(adb, adb_port=adb_port) if d["state"] == "device" and not d["is_wifi"]]
    if serial:
        devices = [d for d in devices if d["serial"] == serial]
    if not devices:
        return {"ok": False, "code": "no_usb_device", "message": "请先通过 USB 连接已授权的 Quest 头显，再开启无线 ADB。"}
    chosen = str(devices[0]["serial"])
    ip_proc = _adb_run(adb, adb_port, ["-s", chosen, "shell", "ip", "-4", "-o", "addr", "show", "wlan0"])
    quest_ip = ""
    if ip_proc.returncode == 0:
        m = re.search(r"inet\s+(\d+\.\d+\.\d+\.\d+)/", ip_proc.stdout)
        if m:
            quest_ip = m.group(1)
    tcp = _adb_run(adb, adb_port, ["-s", chosen, "tcpip", "5555"])
    if tcp.returncode != 0:
        err = (tcp.stderr or tcp.stdout or "").strip()
        return {"ok": False, "code": "tcpip_failed", "message": f"开启无线 ADB 失败：{err or tcp.returncode}"}
    target = f"{quest_ip}:5555" if quest_ip else ""
    msg = (
        f"已为头显（{chosen}）开启无线 ADB（{target}），现在可拔掉 USB 线并点「无线 ADB 连接」。"
        if target else
        f"已为头显（{chosen}）开启无线 ADB（端口 5555），请输入头显 Wi-Fi IP 进行无线连接。"
    )
    return {"ok": True, "serial": chosen, "quest_ip": quest_ip, "target": target, "message": msg}


def build_vr_status(
    http_port: int,
    *,
    https_port: int | None = None,
    https_error: str = "",
    bridge=None,
    task: str | None = None,
    fixed_wrist: bool = False,
    adb_port: int = DEFAULT_ADB_PORT,
) -> dict[str, object]:
    adb = find_adb()
    adb_devs = list_adb_devices(adb, adb_port=adb_port) if adb else []
    usb_devs = detect_usb_quest_devices()
    ifaces = list_lan_interfaces()
    lan_urls = [
        {
            "iface": item["iface"],
            "kind": item["kind"],
            "ip": item["ip"],
            "url": f"https://{item['ip']}:{https_port}/" if https_port else "",
        }
        for item in ifaces
    ]
    wrist_status = bridge.tracking_detail() if bridge is not None else "等待头显位姿数据"
    wrist_connected = False
    wrist_tracking = False
    if bridge is not None:
        with bridge.lock:
            now = time.monotonic()
            wrist_connected = bridge.packet_time is not None and (now - bridge.packet_time) <= 1.0
        wrist_tracking = wrist_status == "右腕跟踪中"
    return {
        "task": task or ("local_grasp" if fixed_wrist else "tabletop"),
        "fixed_wrist": bool(fixed_wrist),
        "http_port": int(http_port),
        "https_port": int(https_port) if https_port else None,
        "https_active": bool(https_port),
        "https_error": https_error or "",
        "adb_available": bool(adb),
        "adb_path": adb or "",
        "adb_port": int(adb_port),
        "adb_devices": adb_devs,
        "usb_quest_devices": usb_devs,
        "lan_urls": lan_urls,
        "wrist_connected": wrist_connected,
        "wrist_tracking": wrist_tracking,
        "wrist_status": wrist_status,
    }
