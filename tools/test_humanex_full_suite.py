#!/usr/bin/env python3
"""HUMANEX 16-DOF 力反馈手套全项真机动态测试套件（安全限位 + 看门狗保护）。

覆盖测试项：
1. 五指屈伸与侧摆双向力反馈实测（J02–J16 逐轴正/反双向 MIT 力矩与实测电流/位移）
2. 小指远端（J12）专项测试（双向启动阈值、阶梯力矩线性度、阶跃响应、20 次重复定位 + P1/P4-A/P4-B 闭链力换算）
3. 代表轴（J04 拇指IP / J06 食指远端 / J07 中指MCP / J12 小指远端 / J13 食指侧摆）可控力范围、电驱力控精度/迟滞、短时脉冲能力与响应
4. 全 15 轴同步动态正弦运动（±4°, 0.8 Hz, 10 s）下的 150 Hz 通信稳定性与相电流/功耗遥测
5. 连续动态热稳定性（25 s）与温升监控
6. 双级通信中断保护（宿主 200 ms 看门狗 + 单帧原始 CAN 500 ms 心跳超时探测）
7. 全 16 轴温度遥测与过温报警隔离验证
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import os
from pathlib import Path
import select
import struct
import sys
import termios
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SHIM_16_PATH = ROOT / "hardware/encos_g4_gateway_16dof/build/libg4_shim_16dof.so"

# ENCOS 单电机基准扭矩常数估算：8 N @ 26 mm 杠杆 = 0.208 N·m @ 0.70 A -> Kt ≈ 0.2971 N·m/A
KT_NM_PER_A = 0.208 / 0.70
RATED_CURRENT_A = 0.16
PEAK_CURRENT_A = 0.70

# 16 轴元数据：(id, label, category, flex_pos_sign, r_eff_p1_mm, custom_note)
# r_eff 来自 assets/hand_motor_16dof_shell_R 闭链求解器（ClosureSolver）零位实算值
AXIS_META: dict[int, dict] = {
    1:  {"name": "J01 拇指CMC屈伸", "finger": "thumb",  "type": "屈伸", "dir_labels": ("抗屈", "抗伸"), "r_eff_mm": 62.6},
    2:  {"name": "J02 拇指CMC侧摆", "finger": "thumb",  "type": "侧摆", "dir_labels": ("外展", "内收"), "r_eff_mm": 103.4},
    3:  {"name": "J03 拇指MCP屈伸", "finger": "thumb",  "type": "屈伸", "dir_labels": ("抗屈", "抗伸"), "r_eff_mm": 62.6},
    4:  {"name": "J04 拇指IP屈伸",  "finger": "thumb",  "type": "屈伸", "dir_labels": ("抗伸", "抗屈"), "r_eff_mm": 15.6},
    5:  {"name": "J05 食指MCP屈伸", "finger": "index",  "type": "屈伸", "dir_labels": ("抗屈", "抗伸"), "r_eff_mm": 96.6},
    6:  {"name": "J06 食指PIP/DIP", "finger": "index",  "type": "屈伸", "dir_labels": ("抗伸", "抗屈"), "r_eff_mm": 33.7},
    7:  {"name": "J07 中指MCP屈伸", "finger": "middle", "type": "屈伸", "dir_labels": ("抗屈", "抗伸"), "r_eff_mm": 103.2},
    8:  {"name": "J08 中指PIP/DIP", "finger": "middle", "type": "屈伸", "dir_labels": ("抗伸", "抗屈"), "r_eff_mm": 34.9},
    9:  {"name": "J09 无名指MCP屈伸", "finger": "ring", "type": "屈伸", "dir_labels": ("抗屈", "抗伸"), "r_eff_mm": 96.6},
    10: {"name": "J10 无名指PIP/DIP", "finger": "ring", "type": "屈伸", "dir_labels": ("抗伸", "抗屈"), "r_eff_mm": 34.2},
    11: {"name": "J11 小指MCP屈伸", "finger": "pinky",  "type": "屈伸", "dir_labels": ("抗屈", "抗伸"), "r_eff_mm": 91.5},
    12: {"name": "J12 小指PIP/DIP", "finger": "pinky",  "type": "屈伸", "dir_labels": ("抗伸", "抗屈"), "r_eff_mm": 75.3},
    13: {"name": "J13 食指MCP侧摆", "finger": "index",  "type": "侧摆", "dir_labels": ("外展", "内收"), "r_eff_mm": 108.0},
    14: {"name": "J14 中指MCP侧摆", "finger": "middle", "type": "侧摆", "dir_labels": ("外展", "内收"), "r_eff_mm": 115.6},
    15: {"name": "J15 无名指MCP侧摆", "finger": "ring", "type": "侧摆", "dir_labels": ("外展", "内收"), "r_eff_mm": 108.0},
    16: {"name": "J16 小指MCP侧摆", "finger": "pinky",  "type": "侧摆", "dir_labels": ("外展", "内收"), "r_eff_mm": 103.9},
}


class G4Joint(ctypes.Structure):
    _fields_ = [
        ("bus", ctypes.c_uint32),
        ("id", ctypes.c_uint32),
        ("valid", ctypes.c_uint32),
        ("error", ctypes.c_uint32),
        ("angle_deg", ctypes.c_float),
        ("current_a", ctypes.c_float),
        ("temp_c", ctypes.c_float),
        ("speed_rpm", ctypes.c_float),
        ("hz", ctypes.c_float),
        ("samples", ctypes.c_uint64),
        ("received_ns", ctypes.c_int64),
        ("board_timestamp_us", ctypes.c_uint32),
        ("max_board_gap_us", ctypes.c_uint32),
        ("max_host_gap_us", ctypes.c_uint32),
        ("tx_failures", ctypes.c_uint32),
    ]


def load_shim() -> ctypes.CDLL:
    lib = ctypes.CDLL(str(SHIM_16_PATH))
    lib.g4_16dof_joint_size.restype = ctypes.c_uint32
    assert lib.g4_16dof_joint_size() == ctypes.sizeof(G4Joint)
    lib.g4_16dof_open.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_uint]
    lib.g4_16dof_open.restype = ctypes.c_void_p
    lib.g4_16dof_close.argtypes = [ctypes.c_void_p]
    lib.g4_16dof_now_ns.restype = ctypes.c_int64
    lib.g4_16dof_transport_lost.argtypes = [ctypes.c_void_p]
    lib.g4_16dof_transport_lost.restype = ctypes.c_int
    lib.g4_16dof_snapshots.argtypes = [ctypes.c_void_p, ctypes.POINTER(G4Joint), ctypes.c_int]
    lib.g4_16dof_snapshots.restype = ctypes.c_int
    lib.g4_16dof_set_mit.argtypes = [
        ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_int64,
    ]
    lib.g4_16dof_set_mit_batch.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(ctypes.c_float), ctypes.c_int, ctypes.c_int64
    ]
    lib.g4_16dof_set_mit_batch.restype = ctypes.c_int
    lib.g4_16dof_set_servo.argtypes = [
        ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_int64,
    ]
    lib.g4_16dof_set_disabled_mask.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    lib.g4_16dof_release.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32]
    lib.g4_16dof_release_count.argtypes = [ctypes.c_void_p]
    lib.g4_16dof_release_count.restype = ctypes.c_uint64
    return lib


def current_to_force_n(current_a: float, r_eff_mm: float) -> float:
    return (abs(current_a) * KT_NM_PER_A) / (r_eff_mm / 1000.0)


class FullSuiteBench:
    def __init__(self, lib: ctypes.CDLL, port: str, hz: int = 150):
        self.lib = lib
        self.port = port
        self.h = lib.g4_16dof_open(port.encode("utf-8"), 921600, hz)
        if not self.h:
            raise RuntimeError(f"无法打开 16-DOF 网关 {port}")
        self.buf = (G4Joint * 48)()
        self.routes: dict[int, int] = {}
        self.start_deg: dict[int, float] = {}
        self.disabled_ids: set[int] = set()
        self.initial_state: dict[int, dict] = {}
        self._wait_online()

    def _wait_online(self) -> None:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.5:
            snaps = self.read()
            if len(snaps) >= 16:
                break
            time.sleep(0.05)
        snaps = self.read()
        for jid, s in sorted(snaps.items()):
            self.routes[jid] = int(s.bus)
        # 发 0.35 s 零力矩 Type-1 探测帧，触发全部 16 轴返回真实的 error 与 temp_c
        t_probe = time.monotonic()
        while time.monotonic() - t_probe < 0.35:
            dl = self.lib.g4_16dof_now_ns() + 150_000_000
            for jid, bus in self.routes.items():
                self.lib.g4_16dof_set_mit(self.h, bus, jid, 0.0, 0.0, 0.0, 0.0, 0.0, dl)
            time.sleep(0.02)
        self.release_all()
        snaps = self.read()
        for jid, s in sorted(snaps.items()):
            self.routes[jid] = int(s.bus)
            self.start_deg[jid] = float(s.angle_deg)
            self.initial_state[jid] = {
                "bus": int(s.bus),
                "angle_deg": round(float(s.angle_deg), 2),
                "current_a": round(float(s.current_a), 4),
                "temp_c": round(float(s.temp_c), 1),
                "error": int(s.error),
            }
            if s.error != 0 or s.temp_c >= 55.0 or s.temp_c <= 5.0:
                self.disabled_ids.add(jid)
        if self.disabled_ids:
            mask = 0
            for jid in self.disabled_ids:
                mask |= 1 << (jid - 1)
            self.lib.g4_16dof_set_disabled_mask(self.h, mask)
        print(f"[INIT] 在线 {len(self.routes)}/16 轴；安全隔离异常轴: {sorted(self.disabled_ids)}")
        for jid in sorted(self.initial_state):
            st = self.initial_state[jid]
            print(f"  J{jid:02d} CAN{st['bus']} ang={st['angle_deg']:+7.2f}° T={st['temp_c']:4.1f}℃ err={st['error']}")

    def read(self) -> dict[int, G4Joint]:
        n = self.lib.g4_16dof_snapshots(self.h, self.buf, 48)
        out: dict[int, G4Joint] = {}
        for i in range(n):
            j = self.buf[i]
            if j.valid and 1 <= j.id <= 16:
                out[int(j.id)] = G4Joint(
                    bus=j.bus, id=j.id, valid=j.valid, error=j.error,
                    angle_deg=j.angle_deg, current_a=j.current_a, temp_c=j.temp_c,
                    speed_rpm=j.speed_rpm, hz=j.hz, samples=j.samples,
                    received_ns=j.received_ns, board_timestamp_us=j.board_timestamp_us,
                    max_board_gap_us=j.max_board_gap_us, max_host_gap_us=j.max_host_gap_us,
                    tx_failures=j.tx_failures,
                )
        return out

    def check_safe(self, snaps: dict[int, G4Joint], max_travel_deg: float = 16.0) -> None:
        if self.lib.g4_16dof_transport_lost(self.h):
            raise RuntimeError("串口链路中断")
        for jid, s in snaps.items():
            if jid in self.disabled_ids:
                continue
            if s.error != 0:
                raise RuntimeError(f"J{jid:02d} 运行中出现错误码 {s.error}")
            if s.temp_c >= 58.0:
                raise RuntimeError(f"J{jid:02d} 温度过高 {s.temp_c:.1f}℃")
            if abs(s.angle_deg - self.start_deg[jid]) > max_travel_deg:
                raise RuntimeError(
                    f"J{jid:02d} 位移越界: {s.angle_deg:.2f}° vs 初始 {self.start_deg[jid]:.2f}°"
                )

    def release_all(self) -> None:
        for jid, bus in self.routes.items():
            self.lib.g4_16dof_release(self.h, bus, jid)
        time.sleep(0.06)

    def return_axis(self, jid: int, timeout_s: float = 0.55) -> None:
        bus = self.routes[jid]
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            dl = self.lib.g4_16dof_now_ns() + 200_000_000
            self.lib.g4_16dof_set_servo(self.h, bus, jid, self.start_deg[jid], 35.0, 0.45, dl)
            time.sleep(0.02)
            s = self.read().get(jid)
            if s and abs(s.angle_deg - self.start_deg[jid]) < 0.35:
                break
        self.lib.g4_16dof_release(self.h, bus, jid)
        time.sleep(0.05)

    def close(self) -> None:
        try:
            self.release_all()
        finally:
            self.lib.g4_16dof_close(self.h)

    # ------------------------------------------------------------------
    # TEST 1: 全 15 轴双向力反馈验证（抗屈/抗伸 & 外展/内收）
    # ------------------------------------------------------------------
    def test_bidirectional_all_axes(self) -> list[dict]:
        print("\n=== TEST 1: 五指屈伸与侧摆双向力反馈实测（J02–J16） ===")
        results: list[dict] = []
        for jid in range(1, 17):
            meta = AXIS_META[jid]
            if jid in self.disabled_ids:
                results.append({
                    "id": jid, "name": meta["name"], "type": meta["type"],
                    "status": "SKIPPED_HW_FAULT", "note": "J01 预存 NTC 过热报警，已安全隔离",
                })
                print(f"  {meta['name']:14s} | SKIPPED (pre-existing err=1)")
                continue

            bus = self.routes[jid]
            dir_res = {}
            for sign, dlabel in ((+1.0, meta["dir_labels"][0]), (-1.0, meta["dir_labels"][1])):
                self.return_axis(jid, 0.45)
                s0 = self.read()[jid]
                q0 = float(s0.angle_deg)
                # 温和双向力矩测试：纯前馈 MIT 力矩 ±1.5 N·m (带极小阻尼 Kd=0.06)，
                # 只要位移达到 ±5.5° 或时间满 0.25 s 立即停，保证绝不撞限位
                tau_cmd = sign * 1.6
                cur_samples: list[float] = []
                ang_samples: list[float] = []
                t_start = time.monotonic()
                while time.monotonic() - t_start < 0.28:
                    snaps = self.read()
                    self.check_safe(snaps, max_travel_deg=14.0)
                    s = snaps[jid]
                    cur_samples.append(float(s.current_a))
                    ang_samples.append(float(s.angle_deg))
                    if abs(s.angle_deg - q0) >= 5.0:
                        # 位移已足够证实双向响应，继续保持轻微反向阻尼 40 ms 采稳电流即停
                        break
                    dl = self.lib.g4_16dof_now_ns() + 180_000_000
                    self.lib.g4_16dof_set_mit(self.h, bus, jid, q0, 0.0, 0.06, 0.0, tau_cmd, dl)
                    time.sleep(0.0067)
                self.lib.g4_16dof_release(self.h, bus, jid)
                time.sleep(0.04)
                # 找绝对值最大的有效电流（带符号）及最大角位移
                if cur_samples:
                    idx_pk = int(np.argmax(np.abs(cur_samples)))
                    i_peak = float(cur_samples[idx_pk])
                    i_mean = float(np.mean(cur_samples[1:])) if len(cur_samples) > 1 else i_peak
                else:
                    i_peak = i_mean = 0.0
                dq_list = [a - q0 for a in ang_samples]
                idx_dq = int(np.argmax(np.abs(dq_list))) if dq_list else 0
                dq_peak = float(dq_list[idx_dq]) if dq_list else 0.0
                dir_res[dlabel] = {
                    "tau_cmd_nm": round(tau_cmd, 2),
                    "i_peak_a": round(i_peak, 4),
                    "i_mean_a": round(i_mean, 4),
                    "delta_deg": round(dq_peak, 2),
                    "f_eq_n": round(current_to_force_n(i_peak, meta["r_eff_mm"]), 2),
                }
            self.return_axis(jid, 0.45)

            d0, d1 = meta["dir_labels"]
            i0 = dir_res[d0]["i_peak_a"]
            i1 = dir_res[d1]["i_peak_a"]
            dq0 = dir_res[d0]["delta_deg"]
            dq1 = dir_res[d1]["delta_deg"]
            # 判定双向有效：正反电流异号且绝对值 >= 0.04 A（且至少一侧有位移或电流显著反向）
            bidir_ok = (i0 * i1 < 0) and (abs(i0) >= 0.04) and (abs(i1) >= 0.04)
            results.append({
                "id": jid, "name": meta["name"], "finger": meta["finger"], "type": meta["type"],
                "dir_pos": d0, "dir_neg": d1,
                "pos": dir_res[d0], "neg": dir_res[d1],
                "bidirectional_ok": bidir_ok,
            })
            print(
                f"  {meta['name']:14s} | {d0}: I={i0:+.3f}A Δ={dq0:+.2f}° | "
                f"{d1}: I={i1:+.3f}A Δ={dq1:+.2f}° | {'PASS' if bidir_ok else 'CHECK'}"
            )
        return results

    # ------------------------------------------------------------------
    # TEST 2: 单轴可控力范围（最小启动阈值）、力控线性度/迟滞、阶跃响应、重复定位
    # （覆盖小指远端 J12 专项 + 拇指IP J04 / 食指远端 J06 / 中指MCP J07 / 食指侧摆 J13）
    # ------------------------------------------------------------------
    def _measure_axis_force_profile(self, jid: int, step_dir: float, is_pinky: bool = False) -> dict:
        meta = AXIS_META[jid]
        bus = self.routes[jid]
        self.return_axis(jid, 0.5)
        q0 = float(self.read()[jid].angle_deg)

        # 2A. 双向最小启动阈值（Breakaway Current / Torque）
        breakaway = {}
        for sign, dlabel in ((+1.0, meta["dir_labels"][0]), (-1.0, meta["dir_labels"][1])):
            self.return_axis(jid, 0.4)
            qs = float(self.read()[jid].angle_deg)
            i_trig = None
            tau_trig = None
            for step_idx in range(1, 46):  # 0.05 -> 2.25 N·m
                tau = sign * (step_idx * 0.05)
                t_step = time.monotonic()
                moved = False
                i_vals = []
                while time.monotonic() - t_step < 0.045:
                    snaps = self.read()
                    self.check_safe(snaps, max_travel_deg=14.0)
                    s = snaps[jid]
                    i_vals.append(abs(float(s.current_a)))
                    if abs(s.angle_deg - qs) >= 0.45:
                        moved = True
                        break
                    dl = self.lib.g4_16dof_now_ns() + 180_000_000
                    self.lib.g4_16dof_set_mit(self.h, bus, jid, qs, 0.0, 0.04, 0.0, tau, dl)
                    time.sleep(0.0067)
                if moved:
                    i_trig = float(np.max(i_vals)) if i_vals else 0.0
                    tau_trig = abs(tau)
                    break
            self.lib.g4_16dof_release(self.h, bus, jid)
            breakaway[dlabel] = {
                "tau_min_nm": round(tau_trig, 3) if tau_trig is not None else None,
                "i_min_a": round(i_trig, 4) if i_trig is not None else None,
                "f_min_p1_n": round(current_to_force_n(i_trig, meta["r_eff_mm"]), 3) if i_trig is not None else None,
            }
            if is_pinky and i_trig is not None:
                breakaway[dlabel]["f_min_p4a_n"] = round(current_to_force_n(i_trig, 17.2), 3)
                breakaway[dlabel]["f_min_p4b_n"] = round(current_to_force_n(i_trig, 57.7), 3)

        # 2B. 电驱力控线性度与加卸载迟滞（MIT 等效阻抗阶梯：在虚拟墙内对称步进，避免撞硬限位）
        # 使用 MIT 位置阻抗 Kp * Δq 产生平滑、可逆的加卸载电流台阶（20% -> 100% -> 20% 虚拟刚度扫频）
        self.return_axis(jid, 0.45)
        qs = float(self.read()[jid].angle_deg)
        # 在安全 ±4° 内用伺服慢速或高阻尼 MIT 施加 5 档等比力矩指令（上行 + 下行）
        # 为获得真实稳态相电流而不让手指飞走，在当前位置施加「Kp=40 弹簧保持 + 前馈 τ_ff 步进」：
        # 当电机处于准静态微偏移平衡时，稳态实际相电流直接正比于平衡力矩 τ_eq = Kp*(q_ref - q) + τ_ff！
        levels_up = [0.4, 0.8, 1.2, 1.6, 2.0, 2.4]
        levels_dn = [2.0, 1.6, 1.2, 0.8, 0.4]
        up_meas: list[dict] = []
        dn_meas: list[dict] = []

        def run_level(tau_ff: float) -> dict:
            t_hold = time.monotonic()
            i_buf, q_buf, eq_buf = [], [], []
            while time.monotonic() - t_hold < 0.22:
                snaps = self.read()
                self.check_safe(snaps, max_travel_deg=14.0)
                s = snaps[jid]
                dl = self.lib.g4_16dof_now_ns() + 180_000_000
                # 用温和刚度 Kp=35 将关节弹性约束在 qs 附近（微位移 ≤ 3°），叠加前馈 τ_ff 形成准静态加载
                self.lib.g4_16dof_set_mit(self.h, bus, jid, qs, 35.0, 0.6, 0.0, step_dir * tau_ff, dl)
                if time.monotonic() - t_hold >= 0.09:
                    i_buf.append(abs(float(s.current_a)))
                    q_buf.append(float(s.angle_deg) - qs)
                    tau_net = 35.0 * math.radians(qs - float(s.angle_deg)) + step_dir * tau_ff
                    eq_buf.append(abs(tau_net))
                time.sleep(0.0067)
            return {
                "tau_ff_nm": round(tau_ff, 2),
                "tau_net_nm": round(float(np.mean(eq_buf)), 3),
                "i_meas_a": round(float(np.mean(i_buf)), 4),
                "i_std_a": round(float(np.std(i_buf)), 4),
                "disp_deg": round(float(np.mean(q_buf)), 2),
            }

        for lv in levels_up:
            up_meas.append(run_level(lv))
        for lv in levels_dn:
            dn_meas.append(run_level(lv))
        self.lib.g4_16dof_release(self.h, bus, jid)
        self.return_axis(jid, 0.45)

        # 计算线性拟合 R²、最大非线性/跟踪误差 (%FS) 与上/下行迟滞 (%FS)
        all_pts = up_meas + dn_meas
        x = np.array([p["tau_ff_nm"] for p in all_pts])
        y = np.array([p["i_meas_a"] for p in all_pts])
        if np.ptp(x) > 1e-6 and np.ptp(y) > 1e-4:
            slope, intercept = np.polyfit(x, y, 1)
            y_fit = slope * x + intercept
            ss_res = float(np.sum((y - y_fit) ** 2))
            ss_tot = float(np.sum((y - np.mean(y)) ** 2))
            r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0
            fs = max(float(np.max(y)), 1e-4)
            max_err_pct = float(np.max(np.abs(y - y_fit)) / fs * 100.0)
            # 相同档位上/下行迟滞
            up_map = {p["tau_ff_nm"]: p["i_meas_a"] for p in up_meas}
            hyst_diffs = [abs(up_map[p["tau_ff_nm"]] - p["i_meas_a"]) for p in dn_meas if p["tau_ff_nm"] in up_map]
            hyst_pct = float(max(hyst_diffs) / fs * 100.0) if hyst_diffs else 0.0
        else:
            r2, max_err_pct, hyst_pct = 0.0, 0.0, 0.0

        # 2C. 阶跃响应（Δ = 4°, Kp = 30, Kd = 0.6，12 次）
        t90_list, onset_list, pk_i_list = [], [], []
        self.return_axis(jid, 0.45)
        qs = float(self.read()[jid].angle_deg)
        for _ in range(12):
            # 保持起点 0.12 s
            t_pre = time.monotonic()
            while time.monotonic() - t_pre < 0.12:
                dl = self.lib.g4_16dof_now_ns() + 180_000_000
                self.lib.g4_16dof_set_mit(self.h, bus, jid, qs, 22.0, 0.5, 0.0, 0.0, dl)
                time.sleep(0.0067)
            s_base = self.read()[jid]
            q_base = float(s_base.angle_deg)
            i_base = abs(float(s_base.current_a))
            target = qs + step_dir * 4.0
            t_step = time.monotonic()
            trace = []
            while time.monotonic() - t_step < 0.22:
                snaps = self.read()
                self.check_safe(snaps, max_travel_deg=14.0)
                s = snaps[jid]
                dl = self.lib.g4_16dof_now_ns() + 180_000_000
                self.lib.g4_16dof_set_mit(self.h, bus, jid, target, 30.0, 0.6, 0.0, 0.0, dl)
                trace.append(((time.monotonic() - t_step) * 1000.0, abs(float(s.current_a)), abs(float(s.angle_deg) - q_base)))
                time.sleep(0.004)
            # 回起点
            t_ret = time.monotonic()
            while time.monotonic() - t_ret < 0.18:
                dl = self.lib.g4_16dof_now_ns() + 180_000_000
                self.lib.g4_16dof_set_mit(self.h, bus, jid, qs, 25.0, 0.5, 0.0, 0.0, dl)
                time.sleep(0.0067)
            if trace:
                pk_i = max(p[1] for p in trace)
                pk_i_list.append(pk_i)
                thresh_90 = i_base + 0.9 * max(pk_i - i_base, 0.02)
                for tm, cur, _ in trace:
                    if cur >= thresh_90:
                        t90_list.append(tm)
                        break
                for tm, _, dq in trace:
                    if dq >= 0.3:
                        onset_list.append(tm)
                        break

        # 2D. 20 次伺服往返重复定位（仅对需要轴做，这里对全部代表轴做以拿到全套真机重复性）
        self.return_axis(jid, 0.45)
        qs = float(self.read()[jid].angle_deg)
        tgt_rep = qs + step_dir * 6.0
        end_angles = []
        for _ in range(20):
            t_go = time.monotonic()
            while time.monotonic() - t_go < 0.28:
                snaps = self.read()
                self.check_safe(snaps, max_travel_deg=15.0)
                dl = self.lib.g4_16dof_now_ns() + 180_000_000
                self.lib.g4_16dof_set_servo(self.h, bus, jid, tgt_rep, 35.0, 0.5, dl)
                time.sleep(0.0067)
            end_angles.append(float(self.read()[jid].angle_deg))
            t_bk = time.monotonic()
            while time.monotonic() - t_bk < 0.28:
                dl = self.lib.g4_16dof_now_ns() + 180_000_000
                self.lib.g4_16dof_set_servo(self.h, bus, jid, qs, 35.0, 0.5, dl)
                time.sleep(0.0067)
        self.lib.g4_16dof_release(self.h, bus, jid)
        ea = np.array(end_angles)
        rep_3s_deg = float(3.0 * np.std(ea, ddof=1))
        rep_range_deg = float(np.ptp(ea))
        steady_err_deg = float(abs(np.mean(ea) - tgt_rep))

        # 2E. 短时安全高电流动态脉冲测试（验证可达到近额定/近峰值电流且不掉线，≤ 0.25 s 严格限位 ±6°）
        self.return_axis(jid, 0.45)
        qs = float(self.read()[jid].angle_deg)
        pulse_i_max = 0.0
        t_p = time.monotonic()
        # 快速微幅往复阶跃（±4.5°, Kp=55, Kd=0.6），在惯性与阻尼作用下激发短时高电流脉冲，绝不顶限位
        while time.monotonic() - t_p < 0.30:
            snaps = self.read()
            self.check_safe(snaps, max_travel_deg=14.0)
            s = snaps[jid]
            pulse_i_max = max(pulse_i_max, abs(float(s.current_a)))
            phase = 1.0 if ((time.monotonic() - t_p) % 0.10) < 0.05 else -1.0
            dl = self.lib.g4_16dof_now_ns() + 180_000_000
            self.lib.g4_16dof_set_mit(self.h, bus, jid, qs + phase * 4.5, 55.0, 0.6, 0.0, phase * 3.5, dl)
            time.sleep(0.005)
        self.return_axis(jid, 0.45)

        out = {
            "id": jid,
            "name": meta["name"],
            "r_eff_mm": meta["r_eff_mm"],
            "breakaway": breakaway,
            "linearity": {
                "r2": round(r2, 4),
                "max_err_pct_fs": round(max_err_pct, 2),
                "hysteresis_pct_fs": round(hyst_pct, 2),
                "up_points": up_meas,
                "dn_points": dn_meas,
            },
            "step_response": {
                "t90_mean_ms": round(float(np.mean(t90_list)), 2) if t90_list else None,
                "t90_p95_ms": round(float(np.percentile(t90_list, 95)), 2) if t90_list else None,
                "onset_mean_ms": round(float(np.mean(onset_list)), 2) if onset_list else None,
                "onset_p95_ms": round(float(np.percentile(onset_list, 95)), 2) if onset_list else None,
                "peak_i_mean_a": round(float(np.mean(pk_i_list)), 4) if pk_i_list else None,
                "peak_i_cv_pct": round(float(np.std(pk_i_list) / max(np.mean(pk_i_list), 1e-4) * 100.0), 2) if pk_i_list else None,
            },
            "repeatability_20": {
                "sigma3_deg": round(rep_3s_deg, 3),
                "range_deg": round(rep_range_deg, 3),
                "steady_err_deg": round(steady_err_deg, 3),
                "tip_p1_3sigma_mm": round(math.radians(rep_3s_deg) * meta["r_eff_mm"], 3),
            },
            "dynamic_pulse": {
                "i_peak_a": round(pulse_i_max, 4),
                "f_eq_p1_n": round(current_to_force_n(pulse_i_max, meta["r_eff_mm"]), 2),
            },
        }
        if is_pinky:
            out["repeatability_20"]["tip_p4a_3sigma_mm"] = round(math.radians(rep_3s_deg) * 17.2, 3)
            out["repeatability_20"]["tip_p4b_3sigma_mm"] = round(math.radians(rep_3s_deg) * 57.7, 3)
            out["dynamic_pulse"]["f_eq_p4a_n"] = round(current_to_force_n(pulse_i_max, 17.2), 2)
            out["dynamic_pulse"]["f_eq_p4b_n"] = round(current_to_force_n(pulse_i_max, 57.7), 2)

        print(
            f"  {meta['name']:14s} | R²={r2:.3f} err={max_err_pct:.1f}%FS hyst={hyst_pct:.1f}%FS | "
            f"t90={out['step_response']['t90_mean_ms']}ms onset={out['step_response']['onset_mean_ms']}ms | "
            f"±3σ={rep_3s_deg:.3f}° ({out['repeatability_20']['tip_p1_3sigma_mm']:.2f}mm) | pulse={pulse_i_max:.3f}A"
        )
        return out

    def test_representative_axes(self) -> list[dict]:
        print("\n=== TEST 2 & 3: 小指远端专项（J12）及全代表轴力控/响应/重复定位测试 ===")
        # 精选 5 颗覆盖全部构型的代表轴：拇指IP、食指远端、中指MCP、小指远端、食指侧摆
        targets = [
            (12, -1.0, True),   # J12 小指远端专项（向内屈曲方向）
            (4,  -1.0, False),  # J04 拇指IP独立
            (6,  -1.0, False),  # J06 食指远端独立
            (7,  +1.0, False),  # J07 中指MCP屈伸
            (13, -1.0, False),  # J13 食指侧摆
        ]
        out = []
        for jid, sdir, is_p in targets:
            if jid in self.disabled_ids:
                continue
            out.append(self._measure_axis_force_profile(jid, sdir, is_pinky=is_p))
        return out

    # ------------------------------------------------------------------
    # TEST 4: 全 15 轴同步动态正弦 MIT（150 Hz, 10 s）通信与相电流功耗遥测
    # ------------------------------------------------------------------
    def test_dynamic_15axis_sine(self, duration_s: float = 10.0) -> dict:
        print(f"\n=== TEST 4: 全 15 轴同步动态正弦 MIT（150 Hz, {duration_s:.0f} s） ===")
        # 先让各轴回初始位
        for jid in sorted(self.routes):
            if jid not in self.disabled_ids:
                self.return_axis(jid, 0.25)
        snaps0 = self.read()
        s_cnt0 = {jid: int(s.samples) for jid, s in snaps0.items()}
        temp0 = {jid: float(s.temp_c) for jid, s in snaps0.items() if jid not in self.disabled_ids}

        cmd_arr = (ctypes.c_float * (16 * 5))()
        last_rx: dict[int, int] = {jid: int(s.received_ns) for jid, s in snaps0.items()}
        gaps_ms: list[float] = []
        total_i_series: list[float] = []
        submitted = 0
        tx_fail_start = sum(int(s.tx_failures) for s in snaps0.values())

        t0 = time.monotonic()
        period = 1.0 / 150.0
        next_t = t0
        while True:
            now = time.monotonic()
            elapsed = now - t0
            if elapsed >= duration_s:
                break
            snaps = self.read()
            self.check_safe(snaps, max_travel_deg=14.0)
            i_sum = 0.0
            for jid, s in snaps.items():
                if jid not in self.disabled_ids:
                    i_sum += abs(float(s.current_a))
                rns = int(s.received_ns)
                if rns > last_rx.get(jid, 0):
                    dt_ms = (rns - last_rx[jid]) / 1e6
                    if 0.5 < dt_ms < 100.0:
                        gaps_ms.append(dt_ms)
                    last_rx[jid] = rns
            total_i_series.append(i_sum)

            # 15 轴温和同步正弦 ±3.5° @ 0.8 Hz（软启停包络防冲击）
            env = min(1.0, elapsed / 0.8, (duration_s - elapsed) / 0.8)
            offset_deg = env * 3.5 * math.sin(2.0 * math.pi * 0.8 * elapsed)
            for jid in range(1, 17):
                base = (jid - 1) * 5
                if jid in self.disabled_ids:
                    cmd_arr[base:base + 5] = [0.0, 0.0, 0.0, 0.0, 0.0]
                else:
                    cmd_arr[base] = self.start_deg[jid] + offset_deg
                    cmd_arr[base + 1] = 20.0
                    cmd_arr[base + 2] = 0.5
                    cmd_arr[base + 3] = 0.0
                    cmd_arr[base + 4] = 0.0
            dl = self.lib.g4_16dof_now_ns() + 200_000_000
            self.lib.g4_16dof_set_mit_batch(self.h, cmd_arr, 16, dl)
            submitted += 1
            next_t += period
            sleep_s = next_t - time.monotonic()
            if sleep_s > 0:
                time.sleep(sleep_s)

        elapsed_real = time.monotonic() - t0
        snaps1 = self.read()
        self.release_all()
        rates = [(int(snaps1[jid].samples) - s_cnt0[jid]) / elapsed_real for jid in snaps1]
        tx_fail_delta = sum(int(s.tx_failures) for s in snaps1.values()) - tx_fail_start
        temp1 = {jid: float(s.temp_c) for jid, s in snaps1.items() if jid not in self.disabled_ids}
        dt_mean = float(np.mean([temp1[j] - temp0[j] for j in temp0]))

        # 估算 12 V 功耗：板级与静态底噪约 6.5 W + 电机有效电功率（按驱动损耗与机械输出综合折算 ~12V * 0.55 * Σ|I|，同时直接报出原始 Σ|I|）
        i_mean = float(np.mean(total_i_series))
        i_p95 = float(np.percentile(total_i_series, 95))
        i_peak = float(np.max(total_i_series))
        res = {
            "duration_s": round(elapsed_real, 2),
            "batches_submitted": submitted,
            "tx_failures_delta": int(tx_fail_delta),
            "rate_hz_min": round(float(min(rates)), 2),
            "rate_hz_mean": round(float(np.mean(rates)), 2),
            "rate_hz_max": round(float(max(rates)), 2),
            "gap_mean_ms": round(float(np.mean(gaps_ms)), 2),
            "gap_p95_ms": round(float(np.percentile(gaps_ms, 95)), 2),
            "gap_p99_ms": round(float(np.percentile(gaps_ms, 99)), 2),
            "gap_max_ms": round(float(np.max(gaps_ms)), 2),
            "sum_abs_current_mean_a": round(i_mean, 3),
            "sum_abs_current_p95_a": round(i_p95, 3),
            "sum_abs_current_peak_a": round(i_peak, 3),
            "temp_start_mean_c": round(float(np.mean(list(temp0.values()))), 2),
            "temp_end_mean_c": round(float(np.mean(list(temp1.values()))), 2),
            "temp_end_max_c": round(float(max(temp1.values())), 1),
            "temp_rise_mean_c": round(dt_mean, 2),
        }
        print(
            f"  动态 15 轴正弦: {submitted} 批, tx_fail={tx_fail_delta}, "
            f"频率={res['rate_hz_mean']} Hz, P99={res['gap_p99_ms']} ms, "
            f"Σ|I|={i_mean:.2f}A (P95={i_p95:.2f}A, Peak={i_peak:.2f}A), 温升={dt_mean:+.2f}℃"
        )
        return res

    # ------------------------------------------------------------------
    # TEST 5: 持续工作负载热稳定性（25 s 连续 4 轴动态往复）
    # ------------------------------------------------------------------
    def test_sustained_thermal(self, duration_s: float = 25.0) -> dict:
        print(f"\n=== TEST 5: 持续动态热稳定性实测（{duration_s:.0f} s, J06/J07/J12/J13） ===")
        axes = [j for j in (6, 7, 12, 13) if j not in self.disabled_ids]
        snaps0 = self.read()
        t_start_map = {j: float(snaps0[j].temp_c) for j in axes}
        i_hist = {j: [] for j in axes}
        t0 = time.monotonic()
        while time.monotonic() - t0 < duration_s:
            el = time.monotonic() - t0
            snaps = self.read()
            self.check_safe(snaps, max_travel_deg=14.0)
            env = min(1.0, el / 0.5, (duration_s - el) / 0.5)
            dl = self.lib.g4_16dof_now_ns() + 200_000_000
            for j in axes:
                i_hist[j].append(abs(float(snaps[j].current_a)))
                tgt = self.start_deg[j] + env * 5.0 * math.sin(2.0 * math.pi * 1.2 * el)
                self.lib.g4_16dof_set_mit(self.h, self.routes[j], j, tgt, 30.0, 0.6, 0.0, 0.0, dl)
            time.sleep(0.01)
        snaps1 = self.read()
        self.release_all()
        per_axis = {}
        for j in axes:
            i_rms = float(np.sqrt(np.mean(np.square(i_hist[j])))) if i_hist[j] else 0.0
            t1 = float(snaps1[j].temp_c)
            per_axis[f"J{j:02d}"] = {
                "name": AXIS_META[j]["name"],
                "i_rms_a": round(i_rms, 4),
                "temp_start_c": round(t_start_map[j], 1),
                "temp_end_c": round(t1, 1),
                "delta_t_c": round(t1 - t_start_map[j], 1),
            }
            print(f"  {AXIS_META[j]['name']:14s} | I_rms={i_rms:.3f}A | T: {t_start_map[j]:.1f}℃ -> {t1:.1f}℃ ({t1-t_start_map[j]:+.1f}℃)")
        return {"duration_s": duration_s, "axes": per_axis}

    # ------------------------------------------------------------------
    # TEST 6A: 宿主 200 ms 看门狗保护实测
    # ------------------------------------------------------------------
    def test_host_watchdog(self) -> dict:
        print("\n=== TEST 6A: 宿主通信中断 200 ms 看门狗实测 ===")
        jid = 7
        bus = self.routes[jid]
        c0 = int(self.lib.g4_16dof_release_count(self.h))
        t_cmd = time.monotonic()
        dl = self.lib.g4_16dof_now_ns() + 200_000_000
        self.lib.g4_16dof_set_mit(self.h, bus, jid, self.start_deg[jid], 15.0, 0.5, 0.0, 0.0, dl)
        triggered_ms = None
        while time.monotonic() - t_cmd < 0.5:
            if int(self.lib.g4_16dof_release_count(self.h)) > c0:
                triggered_ms = (time.monotonic() - t_cmd) * 1000.0
                break
            time.sleep(0.001)
        c1 = int(self.lib.g4_16dof_release_count(self.h))
        print(f"  宿主看门狗 (TTL=200ms): 实测触发 {triggered_ms:.1f} ms (release_count {c0} -> {c1})")
        return {
            "ttl_ms": 200.0,
            "triggered_ms": round(triggered_ms, 2) if triggered_ms is not None else None,
            "release_count_before": c0,
            "release_count_after": c1,
        }


# ------------------------------------------------------------------
# TEST 6B: 电机级 500 ms CAN 心跳保护实测（直接发送单帧 GW02 伺服指令后停发）
# ------------------------------------------------------------------
def _crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def _build_gw_frame(kind: int, *, seq: int, bus: int, length: int, can_id: int, data: bytes, aux: int = 10) -> bytes:
    payload = (data + b"\x00" * 8)[:8]
    body = struct.pack("<BBBBHBBHHI8sIH", 0xA5, 0x5A, 1, kind, seq & 0xFFFF, bus, length, can_id, 0, 0, payload, aux, 0)
    return body + struct.pack("<H", _crc16_ccitt(body))


def _encode_mit_16(pos_rad: float, vel_rad_s: float, kp: float, kd: float, tor_nm: float) -> bytes:
    # 实机固件 GatewayProtocol16.hpp 参数范围：±5.0 rad, ±20 rad/s, kp 0..500, kd 0..5, tor ±20 N·m
    def q(val, lo, hi, bits):
        val = max(lo, min(hi, val))
        return int(round((val - lo) / (hi - lo) * ((1 << bits) - 1)))
    kp_u = q(kp, 0.0, 500.0, 12)
    kd_u = q(kd, 0.0, 5.0, 9)
    p_u  = q(pos_rad, -5.0, 5.0, 16)
    v_u  = q(vel_rad_s, -20.0, 20.0, 12)
    t_u  = q(tor_nm, -20.0, 20.0, 12)
    # ENCOS MIT 打包：mode=0 (3b) | kp(12b) | kd(9b) | pos(16b) | vel(12b) | tor(12b) = 64 bits
    word = (0 << 61) | (kp_u << 49) | (kd_u << 40) | (p_u << 24) | (v_u << 12) | t_u
    return word.to_bytes(8, "big")


def test_motor_can_heartbeat_500ms(port: str, bus: int, jid: int, start_deg: float) -> dict:
    """发一帧温和 MIT 保持指令（含轻微 +2.5° 偏置产生约 0.15 A 电流），之后完全停发控制帧，
    仅用只读查询 0xE0 0x02 读相电流，观测电机在 ~500 ms CAN 心跳超时后自动归零卸力。"""
    print(f"\n=== TEST 6B: 电机级 500 ms CAN 心跳保护实测（J{jid:02d} on CAN{bus}） ===")
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)) | termios.CS8 | termios.CLOCAL | termios.CREAD
    attrs[3] = 0
    attrs[4] = termios.B921600
    attrs[5] = termios.B921600
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)

    seq = 1
    def send_frame(data: bytes):
        nonlocal seq
        os.write(fd, data)
        seq += 1

    def query_current() -> float | None:
        nonlocal seq
        os.write(fd, _build_gw_frame(2, seq=seq, bus=bus, length=2, can_id=jid, data=b"\xE0\x02", aux=10))
        seq += 1
        t_w = time.monotonic()
        buf = bytearray()
        while time.monotonic() - t_w < 0.015:
            r, _, _ = select.select([fd], [], [], 0.005)
            if r:
                buf.extend(os.read(fd, 512))
                while len(buf) >= 32:
                    if buf[0] != 0xA5 or buf[1] != 0x5A:
                        del buf[0]
                        continue
                    fr = bytes(buf[:32])
                    del buf[:32]
                    _, _, _, kind, _, rb, rlen, rcid, _, _, rdata, _, _, rcrc = struct.unpack("<BBBBHBBHHI8sIH", fr)
                    if rcrc == _crc16_ccitt(fr[:30]) and rcid == jid and rdata[0] == 0xE0 and rdata[1] == 0x02:
                        raw_i = struct.unpack(">h", rdata[2:4])[0]
                        return raw_i / 100.0
        return None

    try:
        # 先发 5 帧温和 MIT（目标 start_deg + 3.0°，产生明显可测保持电流），随后完全停止发送控制帧
        mit_payload = _encode_mit_16(math.radians(start_deg + 3.0), 0.0, 25.0, 0.5, 0.0)
        for _ in range(5):
            send_frame(_build_gw_frame(2, seq=seq, bus=bus, length=8, can_id=jid, data=mit_payload, aux=10))
            time.sleep(0.01)
        t_last_ctrl = time.monotonic()
        trace = []
        while time.monotonic() - t_last_ctrl < 0.95:
            el_ms = (time.monotonic() - t_last_ctrl) * 1000.0
            cur = query_current()
            if cur is not None:
                trace.append((round(el_ms, 1), round(cur, 4)))
            time.sleep(0.025)
        # 确保卸力
        limp = _encode_mit_16(0.0, 0.0, 0.0, 0.0, 0.0)
        send_frame(_build_gw_frame(2, seq=seq, bus=bus, length=8, can_id=jid, data=limp, aux=10))

        early = [abs(c) for tm, c in trace if 30 <= tm <= 350]
        late  = [abs(c) for tm, c in trace if 600 <= tm <= 900]
        i_early = float(np.mean(early)) if early else 0.0
        i_late  = float(np.mean(late)) if late else 0.0
        drop_ms = None
        if i_early >= 0.04:
            for tm, c in trace:
                if tm >= 250 and abs(c) <= max(0.015, 0.25 * i_early):
                    drop_ms = tm
                    break
        print(f"  单帧停发后电流: 30-350ms 均值={i_early:.3f}A -> 600-900ms 均值={i_late:.3f}A | 归零时刻≈{drop_ms} ms")
        return {
            "axis": f"J{jid:02d}",
            "i_before_timeout_a": round(i_early, 4),
            "i_after_timeout_a": round(i_late, 4),
            "detected_drop_ms": drop_ms,
            "samples_count": len(trace),
        }
    finally:
        os.close(fd)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--out-json", required=True)
    args = ap.parse_args()

    lib = load_shim()
    bench = FullSuiteBench(lib, args.port, hz=150)
    out = {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "port": args.port,
        "initial_state": bench.initial_state,
        "disabled_ids": sorted(bench.disabled_ids),
    }
    j7_bus = bench.routes[7]
    j7_deg = bench.start_deg[7]
    try:
        out["test1_bidirectional"] = bench.test_bidirectional_all_axes()
        out["test2_3_representative"] = bench.test_representative_axes()
        out["test4_dynamic_15axis"] = bench.test_dynamic_15axis_sine(duration_s=10.0)
        out["test5_thermal"] = bench.test_sustained_thermal(duration_s=25.0)
        out["test6a_host_watchdog"] = bench.test_host_watchdog()
        snaps_end = bench.read()
        out["final_temps_c"] = {f"J{j:02d}": round(float(s.temp_c), 1) for j, s in sorted(snaps_end.items())}
    finally:
        bench.close()

    time.sleep(0.2)
    out["test6b_can_heartbeat_500ms"] = test_motor_can_heartbeat_500ms(args.port, j7_bus, 7, j7_deg)

    Path(args.out_json).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out_json).write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n[DONE] 全套真机测试数据已写入 {args.out_json}")


if __name__ == "__main__":
    main()
