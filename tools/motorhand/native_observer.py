"""本地抓握控制台和录制。数据取自 C++ 周期结束后的有序快照（支持 12-DOF 与 16-DOF 并列切换）。"""
import math
from pathlib import Path
import time
from types import SimpleNamespace

from .feedback import CONFIG
from .hand_profiles import AVAILABLE_HAND_MODELS, get_hand_profile, get_hand_runtime
from ve33_web_control import measure_frame_gaps


def _finite(value):
    return value if math.isfinite(value) else None


def observe_native(sample, axes, *, config=None):
    """从单一控制周期解码状态，保留该周期使用的物理帧和命令期限。"""
    cfg = CONFIG if config is None else config
    dof = len(axes)
    ctrl = sample["feedback"]
    now = sample["now"]
    frame = sample["force"]
    matches = frame[-1] == sample["revision"]
    has_timing = matches and 0 < frame[0] <= frame[1] <= now
    source = min(frame[:2]) if matches else 0
    ttl = int(cfg["command_ttl_s"] * 1e9)
    expiry = min(source, sample["stamp"]) + ttl if source and sample["stamp"] else 0
    fresh = (matches and frame[2] == 1 and source > 0 and source <= now < expiry
             and all(math.isfinite(x) for x in frame))
    nominal = ctrl.nominal if ctrl.valid_nominal else None
    sent = ctrl.sent if ctrl.valid_sent and ctrl.active else None
    speed, position, mapped, gate, weights = ctrl.dq, ctrl.position, ctrl.mapped_contact, ctrl.gate, ctrl.frame_weight
    off_torque = 3
    off_sim = 3 + 2 * dof
    off_input = 3 + 3 * dof
    off_enc = 3 + 4 * dof
    rows = []
    for i, (mid, (name, _)) in enumerate(axes.items()):
        code = sample["axis_status"][i]
        stamp = sample["stamps"][i]
        state = {1: "在线", -2: "路由错误", -1: f"报警 {sample['errors'][i]}"}.get(code, "缺失或过期")
        rows.append(dict(id=mid, joint=name, state=state, raw_deg=_finite(sample["raw"][i]),
                         input_rad=_finite(sample["q"][i]), encoder_rad=_finite(sample["encoder"][i]),
                         age_ms=(now - stamp) / 1e6 if stamp else None,
                         sim_rad=frame[off_sim + i] if fresh else None,
                         contact_motor_nm=frame[off_torque + i] if fresh else None,
                         contact_input_rad=frame[off_input + i] if fresh else None,
                         contact_encoder_rad=frame[off_enc + i] if fresh else None,
                         motor_rad_s=speed[i] if nominal is not None else None,
                         position_motor_nm=position[i] if fresh and nominal is not None else None,
                         mapped_contact_nm=mapped[i] if fresh and nominal is not None else None,
                         contact_gate=gate[i] if fresh and nominal is not None else None,
                         retreat_weight=weights[i] if fresh and nominal is not None else None,
                         nominal_nm=nominal[i] if nominal is not None else None,
                         sent_motor_nm=sent[i] if sent is not None else None, current_a=_finite(sample["current"][i])))
    online = sample["axis_status"].count(1)
    message = ctrl.message
    if not sample["transport_online"]:
        message = "串口已断开 · 等待重新连接"
    elif not online and not any(code < 0 for code in sample["axis_status"]):
        message = "串口已打开 · 等待电机位置回包"
    elif sample["requires_new_zero"]:
        message = "网关已重连 · 请重新标零"
    return dict(rows=rows, online=online, dof=dof, calibrated=sample["calibrated"],
                control_sample_ns=now, control_revision=sample["revision"], diagnostic_ttl_ns=ttl,
                force_expiry_ns=expiry if fresh else 0,
                requested=sample["requested"], active=ctrl.active, output_error=ctrl.output_error,
                servo_homing=bool(sample.get("servo_homing", False)),
                feedback_rearm_required=ctrl.rearm_required,
                feedback_message=message, feedback_interruptions=ctrl.interruption_count,
                last_feedback_interruption=ctrl.last_interruption or None,
                last_feedback_trip_detail=getattr(ctrl, "last_trip_detail", "") or None,
                feedback_handoffs=ctrl.handoff_count,
                last_feedback_handoff_ms=ctrl.last_handoff_gap_ms if ctrl.handoff_count else None,
                pose_error=sample["pose_error"] or None, wrist_ms=None,
                contact_ms=(now - source) / 1e6 if source else None, contact_frame_ns=int(frame[1]) if fresh else None,
                physics_input_ns=int(frame[0]) if has_timing else None,
                physics_solved_ns=int(frame[1]) if has_timing else None,
                command_deadline_ns=ctrl.submitted_until if ctrl.valid_sent and ctrl.active else None,
                motor_ms=(now - sample["stamp"]) / 1e6 if sample["stamp"] else None,
                applied_ms=(now - frame[0]) / 1e6 if fresh else None, max_angle_error_rad=measure_frame_gaps(rows),
                control_cycle_ms=sample["cycle_ms"],
                control_max_cycle_ms=sample.get("max_cycle_ms"),
                control_max_cycle_phase=sample.get("max_cycle_phase") or None,
                control_missed_ticks=sample["missed_ticks"],
                transport_online=sample["transport_online"], reconnect_count=sample["reconnect_count"],
                requires_new_zero=sample["requires_new_zero"],
                zero_unwrap_period_deg=float(cfg.get("zero_unwrap_period_deg", 120.0)),
                zero_unwrap_steps=list(sample.get("zero_unwrap_steps", ())))


def run_native_control(loop, control, axes, zero_path, wrist_state, renderer, recorder,
                       device, demo, profile, load_zero, capture_zero, mapping_identity, *,
                       fixed_wrist=True, on_switch_task=None, on_switch_hand_model=None,
                       on_switch_device_port=None, hand_model="12dof"):
    zero = dict.fromkeys(axes, 0.) if demo else load_zero(zero_path, axes)
    spec = get_hand_profile(hand_model)
    live_feedback_cfg = get_hand_runtime(spec.model_id).load_feedback_config()

    def start(values, *, fresh_zero=False):
        loop.start([values[mid] for mid in axes] if values else [], fresh_zero=fresh_zero)

    def read_for_zero():
        return {mid: SimpleNamespace(id=mid, bus=bus, valid=valid, error=alarm, angle_deg=angle, received_ns=stamp)
                for mid, bus, valid, alarm, angle, stamp in loop.raw_for_zero()}

    def demo_meta():
        active, vals = control.demo_axes_state(len(axes))
        return dict(
            demo_grip=control.demo_grip.value if demo else None,
            demo_axes_active=active if demo else False,
            demo_axes=vals if demo else None,
            demo_axes_limits=[list(axes[mid][1].model_rad_limits()) for mid in axes] if demo else None,
            demo_axes_joints=[axes[mid][0] for mid in axes] if demo else None,
        )

    status = dict(device="演示" if demo else str(device.resolve()), zero_path=None if demo else str(zero_path.resolve()),
                  axes=mapping_identity(axes), zero_revision=0, zero_error=None,
                  hand_model=spec.model_id, hand_model_label=spec.label, dof=spec.dof,
                  available_hand_models=list(AVAILABLE_HAND_MODELS),
                  task=control.current_task() or ("local_grasp" if fixed_wrist else "tabletop"),
                  available_tasks=list(control.task_names),
                  can_align=not fixed_wrist and control.align is not None, fixed_wrist=fixed_wrist,
                  demo=demo, can_zero=not demo, can_feedback=not demo, feedback_profile=profile,
                  feedback_source="joint_position_and_contact_force", feedback_gain=1., grasp_backend="cpp",
                  control_backend="cpp", active=False, requested=False, **demo_meta())
    seq = 0
    waiting_for_zero = False
    settings = control.grasp_request()
    if loop is not None:
        start(zero)
    try:
        while renderer.is_alive():
            if on_switch_device_port is not None and hasattr(control, "pending_device_port"):
                has_port_req, next_port = control.pending_device_port()
                if has_port_req and not control.zero.is_set() and not control.home.is_set():
                    status.update(
                        requested=False, active=False,
                        feedback_message=f"正在连接 MotorHand ({next_port})…" if next_port else "正在断开 MotorHand 串口…",
                    )
                    control.publish(status)
                    try:
                        new_loop, new_device, new_demo = on_switch_device_port(renderer, next_port)
                        loop = new_loop
                        device = new_device
                        demo = new_demo
                        seq = 0
                        waiting_for_zero = False
                        zero = dict.fromkeys(axes, 0.) if demo else load_zero(zero_path, axes)
                        if loop is not None:
                            start(zero)
                        status.update(
                            device="演示" if demo else str(device.resolve()),
                            zero_path=None if demo else str(zero_path.resolve()),
                            demo=demo,
                            can_zero=not demo,
                            can_feedback=not demo and bool(zero),
                            rows=[], online=0, active=False, requested=False,
                            feedback_message="演示模式（已断开真机串口）" if demo else f"已连接 {device}，等待电机回包…",
                            **demo_meta(),
                        )
                    except (ValueError, OSError, RuntimeError) as exc:
                        control.commit_device_port(str(device.resolve()) if (device and not demo) else "", error=str(exc))
                        status.update(feedback_message=f"连接失败：{exc}")
                    control.publish(status)
                    continue
            next_model = control.pending_hand_model()
            if next_model and on_switch_hand_model is not None and not control.zero.is_set() and not control.home.is_set():
                status.update(requested=False, active=False, feedback_message=f"正在切换手部型号至 {next_model}…")
                control.publish(status)
                renderer, fixed_wrist, new_loop, axes, zero_path, spec = on_switch_hand_model(renderer, next_model)
                live_feedback_cfg = get_hand_runtime(spec.model_id).load_feedback_config()
                loop = new_loop
                seq = 0
                waiting_for_zero = False
                zero = dict.fromkeys(axes, 0.) if demo else load_zero(zero_path, axes)
                if loop is not None:
                    start(zero)
                status.update(
                    hand_model=spec.model_id, hand_model_label=spec.label, dof=spec.dof,
                    zero_path=None if demo else str(zero_path.resolve()),
                    axes=mapping_identity(axes),
                    fixed_wrist=fixed_wrist,
                    can_align=not fixed_wrist and control.current_task() != "sharpa_real" and control.align is not None,
                    rows=[], online=0, active=False, requested=False,
                    **demo_meta(),
                )
                settings = control.grasp_request()
                control.publish(status)
                continue
            next_task = control.pending_task()
            if next_task and on_switch_task is not None and not control.zero.is_set() and not control.home.is_set():
                status.update(requested=False, active=False, feedback_message="正在切换任务…")
                control.publish(status)
                switched = on_switch_task(renderer, next_task)
                if len(switched) == 3:
                    renderer, fixed_wrist, new_loop = switched
                    if new_loop is not loop:
                        loop = new_loop
                        seq = 0
                        waiting_for_zero = False
                        if loop is not None:
                            zero = dict.fromkeys(axes, 0.) if demo else load_zero(zero_path, axes)
                            start(zero)
                else:
                    renderer, fixed_wrist = switched
                status.update(task=next_task, fixed_wrist=fixed_wrist,
                              can_align=not fixed_wrist and next_task != "sharpa_real" and control.align is not None)
                settings = control.grasp_request()
                control.publish(status)
                continue
            if loop is None:
                # 真机力反馈标签（WujiHand2）独占串口，主观察循环仅待命监听标签/型号切换
                time.sleep(0.05)
                continue
            if control.home.is_set():
                import json as _json
                from .stall_homing import load_homing_config, run_stall_homing
                loop.stop()
                status.update(calibrating=True, homing=True, requested=False, active=False,
                              zero_error=None, feedback_message="自动顶限位回零中 · 切勿佩戴在人手上")
                control.publish(status)
                try:
                    live_cfg = _json.loads(spec.feedback_path.read_text(encoding="utf-8"))
                    homing_cfg = load_homing_config(
                        live_cfg.get("stall_homing"),
                        disabled_motor_ids=live_cfg.get("disabled_motor_ids", ()),
                        dof=len(axes),
                    )
                    ratios = [axes[i + 1][1].sign * axes[i + 1][1].scale * live_cfg["torque_sign"][i]
                              for i in range(len(axes))]
                    def _progress(done_n, total_n):
                        status["feedback_message"] = f"自动顶限位回零中 · 已到位 {done_n}/{total_n} 轴（按停止可急停）"
                        control.publish(status)
                    zero = run_stall_homing(
                        read_for_zero, loop.homing_send, loop.homing_release,
                        axes, ratios, homing_cfg,
                        zero_path=zero_path, mapping_identity=mapping_identity,
                        accept=lambda values: start(values, fresh_zero=True),
                        cancel_event=control.cancel_home, on_progress=_progress,
                    )
                    status["zero_error"] = None
                    status["feedback_message"] = "自动顶限位回零完成 · 零位已保存"
                except (ValueError, OSError, RuntimeError) as exc:
                    status["zero_error"] = str(exc)
                    loop.stop()
                    start(zero)
                status.update(calibrating=False, homing=False, zero_revision=status["zero_revision"] + 1)
                control.cancel_home.clear()
                control.home.clear()
                control.publish(status)
                continue
            if control.zero.is_set():
                loop.stop()
                status.update(calibrating=True, requested=False, active=False, feedback_message="标零中 · 真机出力关闭")
                control.publish(status)
                try:
                    zero = capture_zero(read_for_zero, axes, zero_path,
                                        accept=lambda values: start(values, fresh_zero=True))
                    status["zero_error"] = None
                except (ValueError, OSError, RuntimeError) as exc:
                    zero = None
                    status["zero_error"] = str(exc)
                    loop.stop()
                    start(None)
                status.update(calibrating=False, zero_revision=status["zero_revision"] + 1)
                control.zero.clear()

            recording = recorder is not None and control.is_local_grasp() and (recorder.active or control.record_requested.is_set())
            new_settings = control.grasp_request()
            samples = loop.samples(seq, not recording)
            for s in samples:
                if recording and seq and s["seq"] > seq + 1:
                    control.record_dropped.value += s["seq"] - seq - 1
                seq = s["seq"]
                if s["requires_new_zero"] and not waiting_for_zero:
                    zero = None
                    control.command({"action": "disable"})
                waiting_for_zero = s["requires_new_zero"]
                status.update(observe_native(s, axes, config=live_feedback_cfg))
                status["can_feedback"] = not demo and s["transport_online"] and s["calibrated"]
                status["can_zero"] = not demo and s["transport_online"]
                if recording:
                    cfg = new_settings if new_settings["contact_revision"] == s["revision"] else settings
                    if cfg["contact_revision"] == s["revision"]:
                        recorder.tick(s["now"], status["rows"], cfg, status["active"], demo, status)
                    else:
                        control.record_dropped.value += 1
            if samples:
                settings = new_settings
                wrist_stamp = control.wrist_stamp.value if control.wrist_stamp is not None else 0
                status.update(wrist=wrist_state.value.decode() if wrist_state is not None else "",
                              wrist_ms=(samples[-1]["now"] - wrist_stamp) / 1e6 if wrist_stamp else None,
                              **demo_meta())
                if control.record_requested is not None:
                    ready = control.record_ready.value
                    status.update(recording=control.record_requested.is_set(),
                                  recording_file=Path(ready.decode()).name if ready else None,
                                  recording_error=control.record_error.value.decode(),
                                  recording_dropped=control.record_dropped.value)
                control.publish(status)
            time.sleep(.025 if recording else .05)
    finally:
        if loop is not None:
            loop.stop()
