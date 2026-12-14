"""Encos G4 / MotorHand USB 串口设备扫描与自动选择辅助模块。"""
from __future__ import annotations

import os
from pathlib import Path

_PREFERRED_HINTS = ("1a86", "ch340", "ch341", "cp210", "ftdi", "usb_serial", "serial")


def scan_motorhand_ports() -> list[dict]:
    """扫描本机可用的 USB 串口设备，按 Encos G4 常见转接芯片优先级排序。"""
    by_real: dict[str, dict] = {}
    by_id_dir = Path("/dev/serial/by-id")
    if by_id_dir.is_dir():
        for entry in sorted(by_id_dir.iterdir()):
            try:
                real = str(entry.resolve())
            except OSError:
                continue
            name = entry.name
            low = name.lower()
            preferred = any(h in low for h in _PREFERRED_HINTS)
            by_real[real] = {
                "path": real,
                "by_id": str(entry),
                "label": name,
                "rw": os.access(real, os.R_OK | os.W_OK),
                "preferred": preferred,
            }

    dev_dir = Path("/dev")
    for pattern in ("ttyUSB*", "ttyACM*"):
        for entry in sorted(dev_dir.glob(pattern)):
            real = str(entry)
            if real in by_real:
                continue
            by_real[real] = {
                "path": real,
                "by_id": "",
                "label": entry.name,
                "rw": os.access(real, os.R_OK | os.W_OK),
                "preferred": entry.name.startswith("ttyUSB"),
            }

    items = list(by_real.values())
    items.sort(key=lambda item: (not item["rw"], not item["preferred"], item["path"]))
    return items


def pick_default_motorhand_port(ports: list[dict] | None = None) -> str | None:
    """从扫描结果中自动挑选最合适的可读写 MotorHand 串口。"""
    candidates = scan_motorhand_ports() if ports is None else ports
    for item in candidates:
        if item.get("rw"):
            return str(item["path"])
    return None
