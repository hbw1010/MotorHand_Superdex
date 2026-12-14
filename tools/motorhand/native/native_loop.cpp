// 单一 G4 所有者。周期线程不调用 Python；观测者只复制已完成的整周期快照（并列支持 12-DOF 与 16-DOF）。
#include "gateway_transport.hpp"
#include "feedback_control.hpp"
#include "kinematics.hpp"
#include "shared_link.hpp"
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <optional>
#include <thread>

namespace nb = nanobind;
namespace ve33 {
using Clock = std::chrono::steady_clock;
using Ns = std::chrono::nanoseconds;
static int64_t ns_now() { return std::chrono::duration_cast<Ns>(Clock::now().time_since_epoch()).count(); }
constexpr int64_t history_size = 512;

template <size_t Dof>
struct SampleT {
    int64_t seq{}, now{}, stamp{}, scene{}, skipped{};
    double cycle_ms{}, max_cycle_ms{};
    bool requested{}, calibrated{}, transport_online{}, requires_new_zero{}, servo_homing{};
    unsigned reconnect_count{};
    std::array<G4Joint, Dof> joints{};
    AxesT<Dof> raw{}, current{}, q{}, encoder{};
    StampsT<Dof> stamps{};
    std::array<int, Dof> status{}, zero_unwrap_steps{};
    ForceFrameT<Dof> force{};
    ControlStateT<Dof> control;
    std::string pose_error, max_cycle_phase;
};

template <size_t Dof>
class NativeLoopT {
    static constexpr uint32_t max_bus = 3;
    static constexpr uint32_t full_mask = (uint32_t(1) << Dof) - 1u;
    using KinType = KinematicsT<Dof>;
    using ControlType = FeedbackControlT<Dof>;
    using LinkType = SharedLinkT<Dof>;
    using AxesType = AxesT<Dof>;
    using ForcePacketType = typename LinkType::ForcePacket;
    using DisplayPacketType = typename LinkType::DisplayPacket;
    using SampleType = SampleT<Dof>;

    KinType& kin_;
    ControlType control_;
    LinkType& link_;
    const AxesType ratio_, lo_, hi_, amplitude_;
    const int64_t period_;
    const uint32_t disabled_mask_;
    const uint32_t ignore_overtemp_mask_;
    using TransportType = GatewayTransportT<Dof>;
    const bool preserve_zero_on_reconnect_;
    const double zero_unwrap_period_deg_;
    const int64_t stop_home_duration_ns_;
    std::optional<TransportType> transport_;
    bool demo_;
    AxesType base_zero_{}, zero_{}, last_q_{}, last_raw_{};
    std::array<int, Dof> zero_unwrap_steps_{};
    std::array<bool, Dof> has_last_raw_{}, axis_unwrap_pending_{}, axis_suspicious_jump_{};
    std::array<int64_t, Dof> axis_offline_since_{};
    bool calibrated_ = false, have_pose_ = false, requires_new_zero_ = false;
    bool pending_stop_home_ = false, servo_homing_ = false;
    int64_t servo_home_start_ns_ = 0, servo_home_settled_ns_ = 0;
    uint32_t servo_home_mask_ = 0;
    AxesType servo_home_start_deg_{}, servo_home_target_deg_{};
    std::array<float, Dof> servo_home_speed_rpm_{};
    int64_t zero_capture_ns_ = 0;
    std::vector<double> target_;
    ForcePacketType last_force_{};
    Intent intent_{};
    int64_t seq_ = 0, skipped_ = 0, start_time_ = 0;
    double max_cycle_ms_ = 0.;
    std::string max_cycle_phase_;
    std::mutex history_lock_, lifecycle_lock_;
    std::array<SampleType, history_size> history_;
    std::string failure_;
    std::atomic<bool> running_{false};
    std::thread worker_;

    bool is_fatal_error(size_t axis_index, uint32_t err) const {
        return err != 0 && !(err == 1 && (ignore_overtemp_mask_ & (1u << axis_index)));
    }
    static const char* error_label(uint32_t err) {
        switch (err) {
            case 1: return "过热";
            case 2: return "过流";
            case 3: return "过压";
            case 4: return "欠压";
            case 5: return "编码器";
            case 6: return "刹车过压";
            case 7: return "DRV";
            default: return "未知";
        }
    }
    void cancel_servo_homing(bool do_release = true) {
        const bool was_homing = servo_homing_;
        pending_stop_home_ = false;
        servo_homing_ = false;
        servo_home_mask_ = 0;
        servo_home_start_ns_ = 0;
        servo_home_settled_ns_ = 0;
        if (was_homing && do_release) release();
    }
    void release() {
        if (transport_->handle())
            for (int i = 0; i < int(Dof); ++i) transport_->release(0, i + 1);
        control_.released();
    }
    void disarm_feedback(const char* reason, int64_t now) {
        const bool held = control_.state().active || control_.state().submitted_until > now || servo_homing_;
        cancel_servo_homing(false);
        control_.stop(reason);
        if (held) release(); else control_.released();
    }
    void clear_target() { target_[0] = 0.; link_.publish_target(target_); have_pose_ = false; }
    typename TransportType::Event poll_transport(int64_t now) {
        const auto event = transport_->poll(now);
        if (event != TransportType::Event::none) {
            cancel_servo_homing(false);
            if (!preserve_zero_on_reconnect_ || !calibrated_) {
                // 默认模式下串口重新枚举不得沿用旧零位；开启保留模式时仅安全卸力，保留已标定零位并重新按 120° 解卷绕。
                requires_new_zero_ = true;
                calibrated_ = false;
                base_zero_.fill(0.);
                zero_.fill(0.);
                zero_unwrap_steps_.fill(0);
                axis_unwrap_pending_.fill(false);
                axis_suspicious_jump_.fill(false);
                has_last_raw_.fill(false);
                axis_offline_since_.fill(0);
            } else {
                zero_ = base_zero_;
                zero_unwrap_steps_.fill(0);
                axis_unwrap_pending_.fill(!demo_ && zero_unwrap_period_deg_ > 0.);
                axis_suspicious_jump_.fill(false);
                has_last_raw_.fill(false);
                axis_offline_since_.fill(0);
            }
            zero_capture_ns_ = 0;
            last_force_ = {};
            link_.disarm();
            control_.stop(preserve_zero_on_reconnect_ && calibrated_
                          ? "串口连接变化 · 已安全卸力"
                          : "串口连接变化 · 等待重新标零");
            control_.released();  // 旧句柄已由 transport 销毁，新句柄只读位置。
            clear_target();
            transport_->set_disabled_mask(disabled_mask_);
        }
        return event;
    }
    struct Raw { std::array<G4Joint, 16> joints{}; std::array<int64_t, 16> currents{}; int size{}; };
    Raw read_raw() {
        Raw data;
        if (transport_->handle()) {
            data.size = transport_->snapshots_with_current_time(
                data.joints.data(), data.currents.data(), static_cast<int>(data.joints.size()));
        } else if (demo_) {
            const int64_t now = ns_now();
            const double phase = (now - start_time_) * 1e-9 * 2. * std::numbers::pi / 7.;
            const double auto_grip = .5 - .5 * std::cos(phase);
            const double auto_spread = .5 + .5 * std::cos(phase);
            data.size = int(Dof);
            for (unsigned i = 0; i < Dof; ++i) {
                auto& j = data.joints[i];
                j.id = i + 1;
                j.bus = (i < 12) ? (3 - i / 4) : (1 + (i - 12) % 3);
                j.valid = 1;
                j.received_ns = now;
                double target_rad = 0.;
                if (intent_.demo_axes_active) {
                    target_rad = std::clamp(intent_.demo_axes[i], lo_[i], hi_[i]);
                } else if (intent_.grip >= 0.) {
                    target_rad = (i < 12) ? (intent_.grip * amplitude_[i]) : 0.;
                } else {
                    target_rad = (i < 12) ? (auto_grip * amplitude_[i]) : (auto_spread * amplitude_[i]);
                }
                j.angle_deg = static_cast<float>(target_rad * 180. / (std::numbers::pi * ratio_[i]));
            }
        }
        return data;
    }
    void tick() {
        const int64_t began = ns_now();
        poll_transport(began);
        Intent next = intent_;
        if (link_.read_intent(next)) {
            // 正常手动停止力反馈（enabled: true -> false，且非保护跳闸）或手动点击「伺服回零」时，
            // 调度 2s 内平滑伺服回零；回零期间若用户再次点击停止/回零或重新启用，则立刻中断回零并安全卸力。
            const bool manual_servo_home = next.servo_home_generation != intent_.servo_home_generation;
            const bool clean_user_stop =
                intent_.enabled && !next.enabled &&
                !control_.state().output_error && !control_.state().rearm_required &&
                !demo_ && calibrated_ && !requires_new_zero_ &&
                transport_->handle() && stop_home_duration_ns_ > 0;
            if (servo_homing_ &&
                (next.enabled || manual_servo_home ||
                 next.disabled_generation != intent_.disabled_generation ||
                 next.generation != intent_.generation)) {
                disarm_feedback("回零已急停 · 已安全卸力", began);
            } else if (manual_servo_home) {
                if (!demo_ && calibrated_ && !requires_new_zero_ &&
                    transport_->handle() && stop_home_duration_ns_ > 0) {
                    control_.stop("手动伺服回零 · 准备 2s 自动伺服回零");
                    control_.released();
                    pending_stop_home_ = true;
                } else {
                    disarm_feedback("当前状态无法执行伺服回零", began);
                }
            } else if (clean_user_stop) {
                control_.stop("停止力反馈 · 准备 2s 自动伺服回零");
                control_.released();
                pending_stop_home_ = true;
            } else {
                // 即使停止和重新启用都发生在一次求解中，也必须重新建力。
                const bool can_reset = (!control_.state().output_error && !control_.state().rearm_required) ||
                                       next.disabled_generation != intent_.disabled_generation;
                if (next.generation != intent_.generation && can_reset)
                    disarm_feedback("控制请求更新", began);
            }
            intent_ = next;
        }
        SampleType s;
        s.requested = !demo_ && !requires_new_zero_ && intent_.enabled;
        s.scene = intent_.revision;
        s.calibrated = calibrated_;
        s.transport_online = demo_ || transport_->handle();
        s.requires_new_zero = requires_new_zero_;
        s.reconnect_count = transport_->reconnects();
        s.raw.fill(NAN); s.current.fill(NAN); s.encoder.fill(NAN); s.q.fill(NAN);
        const auto data = read_raw();
        const int64_t t_raw = ns_now();
        const int64_t now = t_raw;
        const int64_t sample_ttl_ns = control_.ttl_ns();
        for (int k = 0; k < data.size; ++k) {
            const auto& j = data.joints[k];
            if (j.id < 1 || j.id > int(Dof)) continue;
            const size_t i = j.id - 1;
            // 错误路由/同 ID 双应答不能被后一个正确应答覆盖。
            if (s.joints[i].id) { s.status[i] = -2; continue; }
            s.joints[i] = j; s.stamps[i] = j.received_ns;
            if ((j.valid & 2) && j.bus >= 1 && j.bus <= max_bus && data.currents[k] > 0 && now >= data.currents[k] &&
                now - data.currents[k] <= sample_ttl_ns && std::isfinite(j.current_a)) s.current[i] = j.current_a;
            if (!(j.valid & 1) || !std::isfinite(j.angle_deg)) continue;
            s.raw[i] = j.angle_deg;
            if (j.received_ns <= 0 || j.received_ns > now || now - j.received_ns >= sample_ttl_ns) continue;
            if (is_fatal_error(i, j.error)) { s.status[i] = -1; continue; }
            if (j.bus < 1 || j.bus > max_bus) { s.status[i] = -2; continue; }
            s.status[i] = 1;
        }
        // 逐轴监控 24V 断电重启 / 串口重连 / 单拍 ±120° 固件绕回跳变 / 区间外卡死，按合法行程中心无损还原零位。
        constexpr int64_t power_cycle_offline_ns = 250'000'000;
        bool sudden_jump_while_active = false;
        if (calibrated_ && !demo_ && zero_unwrap_period_deg_ > 0.) {
            for (size_t i = 0; i < Dof; ++i) {
                if (s.status[i] != 1) {
                    if (axis_offline_since_[i] == 0) axis_offline_since_[i] = now;
                    else if (now - axis_offline_since_[i] >= power_cycle_offline_ns)
                        axis_unwrap_pending_[i] = true;
                    continue;
                }
                axis_offline_since_[i] = 0;
                bool need_unwrap = axis_unwrap_pending_[i];
                int runtime_jump_k = 0;
                if (!need_unwrap && has_last_raw_[i]) {
                    const double jump = s.raw[i] - last_raw_[i];
                    const double steps_f = jump / zero_unwrap_period_deg_;
                    const int jump_k = static_cast<int>(std::llround(steps_f));
                    const double residual = std::abs(jump - jump_k * zero_unwrap_period_deg_);
                    // 单周期不可能靠人手瞬移 >= 85°；仅当跳变量落在 k×120° (±35°) 时判定为电机固件重启绕回。
                    if (jump_k != 0 && std::abs(jump) >= 85. && residual <= 35.) {
                        need_unwrap = true;
                        runtime_jump_k = jump_k;
                        if (control_.state().active) sudden_jump_while_active = true;
                    } else if (std::abs(jump) >= 35.) {
                        // 单周期 >= 35°（>3500°/s）属于异常非人手跳变，记录以便后续区间外自愈捕获分步跳圈。
                        axis_suspicious_jump_[i] = true;
                    }
                }
                // 区间外自愈：仅在非活跃出力且确实出现过异常跳变（>=35°/拍）时生效，
                // 防止人手连续用力握拳使 PIP 轴平滑超过 105° 时被误判为 120° 断电跳圈而全手卸力。
                if (!need_unwrap && !servo_homing_ && !control_.state().active && axis_suspicious_jump_[i]) {
                    const double lo_deg = lo_[i] * (180. / std::numbers::pi);
                    const double hi_deg = hi_[i] * (180. / std::numbers::pi);
                    const double enc_deg = (s.raw[i] - zero_[i]) * ratio_[i];
                    if (enc_deg < lo_deg - 15. || enc_deg > hi_deg + 15.) {
                        auto in_range_for = [&](int cand_k) {
                            const double deg = (s.raw[i] - (base_zero_[i] + cand_k * zero_unwrap_period_deg_)) * ratio_[i];
                            return deg >= lo_deg - 12. && deg <= hi_deg + 12.;
                        };
                        const int k_zero = static_cast<int>(std::llround((s.raw[i] - base_zero_[i]) / zero_unwrap_period_deg_));
                        const double center_deg = 0.5 * (lo_deg + hi_deg);
                        const double raw_center = base_zero_[i] + center_deg / ratio_[i];
                        const int cand_k = in_range_for(k_zero)
                            ? k_zero
                            : static_cast<int>(std::llround((s.raw[i] - raw_center) / zero_unwrap_period_deg_));
                        if (cand_k != zero_unwrap_steps_[i] && in_range_for(cand_k)) {
                            need_unwrap = true;
                        }
                    }
                }
                if (need_unwrap) {
                    const double lo_deg = lo_[i] * (180. / std::numbers::pi);
                    const double hi_deg = hi_[i] * (180. / std::numbers::pi);
                    const double center_deg = 0.5 * (lo_deg + hi_deg);
                    const double raw_center = base_zero_[i] + center_deg / ratio_[i];
                    auto in_range_for = [&](int cand_k) {
                        const double deg = (s.raw[i] - (base_zero_[i] + cand_k * zero_unwrap_period_deg_)) * ratio_[i];
                        return deg >= lo_deg - 12. && deg <= hi_deg + 12.;
                    };
                    int k = 0;
                    if (runtime_jump_k != 0) {
                        // 运行中检测到明确 ±k×120° 跳变：直接按增量累加，避免宽行程轴（如 130° PIP / 300° J2）被错误归零。
                        k = zero_unwrap_steps_[i] + runtime_jump_k;
                    } else if (in_range_for(0)) {
                        // 上电/重连首帧：若 k=0 已在合法行程内（含 ±12° 容差），严禁误做 ±120° 解卷绕。
                        k = 0;
                    } else {
                        const int k_zero = static_cast<int>(std::llround((s.raw[i] - base_zero_[i]) / zero_unwrap_period_deg_));
                        if (in_range_for(k_zero)) {
                            k = k_zero;
                        } else {
                            k = static_cast<int>(std::llround((s.raw[i] - raw_center) / zero_unwrap_period_deg_));
                        }
                    }
                    zero_unwrap_steps_[i] = k;
                    zero_[i] = base_zero_[i] + k * zero_unwrap_period_deg_;
                    axis_unwrap_pending_[i] = false;
                    axis_suspicious_jump_[i] = false;
                }
                last_raw_[i] = s.raw[i];
                has_last_raw_[i] = true;
            }
        }
        if (sudden_jump_while_active) {
            disarm_feedback("电机断电重启 · 已自动 120° 纠偏并安全卸力", now);
        }
        if (calibrated_) {
            for (size_t i = 0; i < Dof; ++i) {
                if (s.status[i] != 1) continue;
                s.encoder[i] = (s.raw[i] - zero_[i]) * ratio_[i] * (std::numbers::pi / 180.);
                s.q[i] = std::clamp(s.encoder[i], lo_[i], hi_[i]);
            }
        }
        s.zero_unwrap_steps = zero_unwrap_steps_;
        if (calibrated_ && std::all_of(s.status.begin(), s.status.end(), [](int v) { return v == 1; })) {
            try {
                if (!have_pose_ || last_q_ != s.q) {
                    auto tree = kin_.solve(s.q);
                    if (tree.size() + 1 + Dof != target_.size()) throw std::runtime_error("闭链接口维度不匹配");
                    std::copy(tree.begin(), tree.end(), target_.begin() + 1);
                    have_pose_ = true; last_q_ = s.q;
                }
                s.stamp = *std::min_element(s.stamps.begin(), s.stamps.end());
                target_[0] = static_cast<double>(s.stamp);
                std::copy(s.encoder.begin(), s.encoder.end(), target_.end() - Dof);
                link_.publish_target(target_);
            } catch (const std::exception& e) { s.pose_error = e.what(); clear_target(); }
        } else clear_target();

        const int64_t t_kin = ns_now();
        ForcePacketType frame{};
        if (link_.read_force(frame)) {
            if (frame[0] < static_cast<double>(start_time_)) frame[2] = 0.;
            last_force_ = frame;
        }
        s.force = last_force_;
        if (s.stamp) {
            control_.step(ns_now(), s.q, s.encoder, s.stamps, s.force, s.requested, s.scene);
        } else {
            std::string reason = calibrated_ ? "编码器采集或闭链姿态不可用" : "等待标零";
            if (calibrated_) {
                if (!s.pose_error.empty()) {
                    reason = "闭链姿态求解失败: " + s.pose_error;
                } else {
                    std::string bad;
                    for (int i = 0; i < int(Dof); ++i) {
                        if (s.status[i] == 1) continue;
                        if (!bad.empty()) bad += ",";
                        bad += "J" + std::to_string(i + 1) + "(";
                        if (s.status[i] == -1)
                            bad += std::string(error_label(s.joints[i].error)) + ",err=" + std::to_string(s.joints[i].error);
                        else if (s.status[i] == -2) bad += "bus=" + std::to_string(s.joints[i].bus);
                        else if (s.stamps[i] > 0) bad += "age=" + std::to_string((now - s.stamps[i]) / 1'000'000) + "ms";
                        else bad += "none";
                        bad += ")";
                    }
                    if (!bad.empty()) reason = "编码器异常: " + bad;
                }
            }
            control_.missing(ns_now(), s.requested, reason);
        }
        const int64_t t_step = ns_now();
        if (pending_stop_home_) {
            pending_stop_home_ = false;
            if (!demo_ && calibrated_ && !requires_new_zero_ && transport_->handle() &&
                !s.requested && stop_home_duration_ns_ > 0) {
                uint32_t mask = 0;
                bool any_far = false;
                const double ramp_s = std::max(0.2, stop_home_duration_ns_ * 1e-9 * 0.875);
                for (size_t i = 0; i < Dof; ++i) {
                    if (disabled_mask_ & (1u << i)) continue;
                    if (s.status[i] != 1 || !std::isfinite(s.raw[i]) || !std::isfinite(zero_[i])) continue;
                    const double diff = std::abs(zero_[i] - s.raw[i]);
                    if (diff > 180.) continue;  // 异常超距不盲转
                    servo_home_start_deg_[i] = s.raw[i];
                    servo_home_target_deg_[i] = zero_[i];
                    // 余弦缓入缓出峰值角速度 = (pi/2) * diff / ramp_s，留 1.5 倍跟踪裕量并安全限速
                    const double peak_rpm = (0.5 * std::numbers::pi * diff / ramp_s) / 6.0;
                    servo_home_speed_rpm_[i] = static_cast<float>(std::clamp(peak_rpm * 1.5, 8.0, 30.0));
                    mask |= (1u << i);
                    if (diff > 2.5) any_far = true;
                }
                if (mask && any_far) {
                    servo_homing_ = true;
                    servo_home_mask_ = mask;
                    servo_home_start_ns_ = t_step;
                    servo_home_settled_ns_ = 0;
                } else {
                    release();
                }
            } else {
                release();
            }
        }
        if (servo_homing_) {
            const int64_t elapsed = t_step - servo_home_start_ns_;
            bool fault = !transport_->handle() || s.requested || requires_new_zero_;
            bool all_arrived = true;
            for (size_t i = 0; i < Dof && !fault; ++i) {
                if (!(servo_home_mask_ & (1u << i))) continue;
                if (s.status[i] != 1 || !std::isfinite(s.raw[i])) { fault = true; break; }
                if (std::abs(s.raw[i] - servo_home_target_deg_[i]) > 2.5) all_arrived = false;
            }
            if (all_arrived && elapsed >= 200'000'000) {
                if (servo_home_settled_ns_ == 0) servo_home_settled_ns_ = t_step;
            } else {
                servo_home_settled_ns_ = 0;
            }
            const bool settled = servo_home_settled_ns_ > 0 && (t_step - servo_home_settled_ns_) >= 80'000'000;
            if (fault || settled || elapsed >= stop_home_duration_ns_) {
                cancel_servo_homing(true);
            } else {
                const double ramp_ns = std::max(1.0, stop_home_duration_ns_ * 0.875);
                const double u = std::clamp(double(elapsed) / ramp_ns, 0.0, 1.0);
                const double alpha = 0.5 * (1.0 - std::cos(std::numbers::pi * u));
                const int64_t deadline = t_step + control_.ttl_ns();
                for (size_t i = 0; i < Dof; ++i) {
                    if (!(servo_home_mask_ & (1u << i))) continue;
                    const float cmd_deg = static_cast<float>(
                        servo_home_start_deg_[i] + (servo_home_target_deg_[i] - servo_home_start_deg_[i]) * alpha);
                    const float cur_a = (i == 0) ? 1.2f : 0.8f;
                    transport_->set_servo(0, uint32_t(i + 1), cmd_deg, servo_home_speed_rpm_[i], cur_a, deadline);
                }
            }
        } else {
            if (control_.state().need_release) release();
            if (control_.state().need_send) {
                std::array<float, 5 * Dof> batch{};
                const auto& st = control_.state();
                for (int i = 0; i < int(Dof); ++i) {
                    if (disabled_mask_ & (1u << i)) continue;
                    const double kp = st.motor_kp[i];
                    double tor = st.motor[i];
                    if (kp > 0.) {
                        const double target_deg = zero_[i] + st.motor_target_rad[i] * (180. / std::numbers::pi) / ratio_[i];
                        // G4 MIT 位置域为 ±5 rad（±286.4°），超域时退回纯前馈力矩避免位置限幅跳变。
                        if (std::abs(target_deg) <= 280.0) {
                            batch[i * 5 + 0] = static_cast<float>(target_deg);
                            batch[i * 5 + 1] = static_cast<float>(kp);
                        } else {
                            tor = std::clamp(st.nominal[i] * ratio_[i], -control_.motor_limit(), control_.motor_limit());
                        }
                    }
                    batch[i * 5 + 2] = static_cast<float>(st.motor_kd[i]);
                    batch[i * 5 + 4] = static_cast<float>(tor);
                }
                const auto allowed = link_.if_permitted(intent_, [&] {
                    const auto& state = control_.state();
                    auto accepted = transport_->renew_mit_batch(batch.data(), int(Dof), state.deadline,
                                                                state.valid_sent ? state.submitted_until : 0);
                    if (accepted == 1) control_.accepted(); else control_.failed(accepted == 0);
                });
                if (allowed == CommitPermission::changed) disarm_feedback("控制请求更新", ns_now());
                if (control_.state().need_release) release();
                // 命令锁暂时忙时跳过该次提交；旧批次仍仅活到原期限。
            }
        }
        s.servo_homing = servo_homing_;
        s.control = control_.state();
        if (servo_homing_) {
            char hbuf[96];
            std::snprintf(hbuf, sizeof(hbuf), "停止力反馈 · 伺服回零中 (%.1fs / %.1fs，再按停止可急停)",
                          std::max(0.0, (t_step - servo_home_start_ns_) * 1e-9),
                          stop_home_duration_ns_ * 1e-9);
            s.control.message = hbuf;
        }
        s.now = ns_now(); s.cycle_ms = (s.now - began) * 1e-6;
        if (s.cycle_ms > max_cycle_ms_) {
            max_cycle_ms_ = s.cycle_ms;
            char pbuf[160];
            std::snprintf(pbuf, sizeof(pbuf), "raw=%.2f kin=%.2f step=%.2f send=%.2f",
                          (t_raw - began) * 1e-6, (t_kin - t_raw) * 1e-6,
                          (t_step - t_kin) * 1e-6, (s.now - t_step) * 1e-6);
            max_cycle_phase_ = pbuf;
        }
        s.max_cycle_ms = max_cycle_ms_; s.max_cycle_phase = max_cycle_phase_; s.skipped = skipped_;
        DisplayPacketType display{};
        display[0] = static_cast<double>(s.now);
        display[1] = s.control.active;
        for (size_t i = 0; i < Dof; ++i) {
            display[2 + i] = s.control.valid_nominal ? s.control.nominal[i] : NAN;
            display[2 + Dof + i] = s.current[i];
        }
        display[2 + 2 * Dof] = static_cast<double>(s.scene);
        if (s.control.valid_nominal)
            display[3 + 2 * Dof] = std::min({static_cast<double>(s.stamp), s.force[0], s.force[1]}) + control_.ttl_ns();
        display[4 + 2 * Dof] = s.force[1];
        display[5 + 2 * Dof] = static_cast<double>(intent_.generation);
        link_.publish_display(display);
        std::lock_guard lock(history_lock_);
        s.seq = ++seq_; history_[s.seq % history_size] = std::move(s);
    }
    void service_expiring_batch(Clock::time_point next) {
        const auto& state = control_.state();
        const auto next_ns = std::chrono::duration_cast<Ns>(next.time_since_epoch()).count();
        constexpr int64_t wake_margin_ns = 3'000'000;
        if (!state.active || !state.valid_sent || state.submitted_until > next_ns + wake_margin_ns) return;
        const auto expiry = state.submitted_until;
        const auto wait_until = std::min(next_ns, expiry);
        // 正常节拍来不及续接或临近到期时等待新物理帧，减少调度抖动导致的看门狗超时。
        while (running_.load()) {
            const auto observed = link_.force_notice();
            ForcePacketType incoming{};
            const auto now = ns_now();
            if (now >= next_ns) return;
            if (now >= expiry) {
                tick();
                return;
            }
            if (link_.read_force(incoming) && incoming[1] != last_force_[1]) {
                tick();
                if (!state.active || !state.valid_sent || state.submitted_until != expiry) return;
                // 该物理帧可能仍使用相同的编码器输入；再有新帧时仍有机会在截止前提交。
            }
            link_.wait_for_force(observed, wait_until - ns_now());
        }
    }
    void run() noexcept {
        try {
            sched_param rt_param{};
            rt_param.sched_priority = 10;
            if (pthread_setschedparam(pthread_self(), SCHED_RR, &rt_param) != 0) {
                (void)setpriority(PRIO_PROCESS, 0, -5);
            }
            auto next = Clock::now();
            while (running_.load()) {
                tick(); next += Ns(period_);
                const auto now = Clock::now();
                if (now > next) {
                    const auto missed = (now - next) / Ns(period_) + 1;
                    skipped_ += missed; next += missed * Ns(period_);
                }
                service_expiring_batch(next);
                std::this_thread::sleep_until(next);
            }
        } catch (const std::exception& e) {
            std::lock_guard lock(history_lock_); failure_ = e.what();
        }
        disarm_feedback("控制线程停止", ns_now());
        clear_target();
        running_ = false;
    }

public:
    NativeLoopT(KinType& kin, const ControlType& control, LinkType& link, const std::string& port,
                AxesType ratio, AxesType lo, AxesType hi, AxesType amplitude, int64_t period_ns,
                uint32_t disabled_mask = 0, bool preserve_zero_on_reconnect = false,
                double zero_unwrap_period_deg = 0., double stop_home_duration_s = 2.0,
                uint32_t ignore_overtemp_mask = 0)
        : kin_(kin), control_(control), link_(link), ratio_(ratio), lo_(lo), hi_(hi), amplitude_(amplitude),
          period_(period_ns), disabled_mask_(disabled_mask), ignore_overtemp_mask_(ignore_overtemp_mask),
          preserve_zero_on_reconnect_(preserve_zero_on_reconnect),
          zero_unwrap_period_deg_(std::isfinite(zero_unwrap_period_deg) && zero_unwrap_period_deg > 0. ? zero_unwrap_period_deg : 0.),
          stop_home_duration_ns_(std::isfinite(stop_home_duration_s) && stop_home_duration_s > 0.
                                 ? static_cast<int64_t>(std::llround(std::min(stop_home_duration_s, 10.0) * 1e9))
                                 : 0),
          demo_(port.empty()), target_(link.target_size()) {
        if (period_ <= 0 || period_ > 100'000'000) throw std::invalid_argument("无效控制周期");
        for (size_t i = 0; i < Dof; ++i)
            if (!std::isfinite(ratio[i]) || ratio[i] == 0 || !std::isfinite(lo[i]) ||
                !std::isfinite(hi[i]) || lo[i] >= hi[i] || !std::isfinite(amplitude[i]))
                throw std::invalid_argument("无效编码器映射");
        transport_.emplace(port);
        transport_->set_disabled_mask(disabled_mask_);
    }
    ~NativeLoopT() { close(); }
    void close() {
        std::lock_guard lock(lifecycle_lock_);
        running_ = false;
        if (worker_.joinable()) worker_.join();
        transport_.reset();
    }
    void start(const std::vector<double>& zero, bool fresh_zero = false) {
        std::lock_guard lock(lifecycle_lock_);
        if (worker_.joinable() || !transport_) throw std::runtime_error("线程无法启动");
        if ((!zero.empty() && zero.size() != Dof) ||
            !std::all_of(zero.begin(), zero.end(), [](double v) { return std::isfinite(v); }))
            throw std::invalid_argument("无效零位");
        const int64_t now = ns_now();
        poll_transport(now);
        if (fresh_zero) {
            if (zero.empty() || !transport_->handle() || !zero_capture_ns_ ||
                now - zero_capture_ns_ >= control_.ttl_ns())
                throw std::invalid_argument("标零反馈过期或网关已变化");
            requires_new_zero_ = false;
            link_.disarm();
        }
        zero_capture_ns_ = 0;
        cancel_servo_homing(false);
        calibrated_ = !requires_new_zero_ && !zero.empty();
        zero_unwrap_steps_.fill(0);
        has_last_raw_.fill(false);
        axis_suspicious_jump_.fill(false);
        axis_offline_since_.fill(0);
        if (calibrated_) {
            std::copy(zero.begin(), zero.end(), base_zero_.begin());
            zero_ = base_zero_;
            axis_unwrap_pending_.fill(!fresh_zero && !demo_ && zero_unwrap_period_deg_ > 0.);
        } else {
            axis_unwrap_pending_.fill(false);
        }
        have_pose_ = false; last_force_ = {};
        start_time_ = ns_now(); running_ = true;
        worker_ = std::thread(&NativeLoopT::run, this);
    }
    void stop() {
        std::lock_guard lock(lifecycle_lock_);
        running_ = false;
        if (worker_.joinable()) worker_.join();
        cancel_servo_homing(true);
        zero_capture_ns_ = 0;
    }
    nb::list raw_for_zero() {
        std::lock_guard lock(lifecycle_lock_);
        if (worker_.joinable() || !transport_) throw std::runtime_error("标零前必须停控制线程");
        const auto now = ns_now();
        if (poll_transport(now) != TransportType::Event::none || !transport_->handle())
            throw std::invalid_argument("串口离线或已重新连接，请重新标零");
        const auto raw = read_raw(); nb::list result;
        uint32_t valid_mask = 0;
        for (int k = 0; k < raw.size; ++k) {
            const auto& j = raw.joints[k];
            const bool fatal = (j.id >= 1 && j.id <= int(Dof)) ? is_fatal_error(j.id - 1, j.error) : (j.error != 0);
            const uint32_t reported_error = fatal ? j.error : 0u;
            result.append(nb::make_tuple(j.id, j.bus, j.valid, reported_error, j.angle_deg, j.received_ns));
            if (j.id >= 1 && j.id <= int(Dof) && j.bus >= 1 && j.bus <= max_bus && !fatal && (j.valid & 1) &&
                std::isfinite(j.angle_deg) && j.received_ns > 0 && j.received_ns <= now &&
                now - j.received_ns < control_.ttl_ns()) valid_mask |= (1u << (j.id - 1));
        }
        zero_capture_ns_ = (raw.size == int(Dof) && valid_mask == full_mask) ? now : 0;
        return result;
    }
    int homing_send(const std::array<float, 5 * Dof>& batch, uint32_t active_mask, int64_t ttl_ns) {
        std::lock_guard lock(lifecycle_lock_);
        if (worker_.joinable() || !transport_) throw std::runtime_error("自动回零前必须停控制线程");
        if (ttl_ns <= 0 || ttl_ns > 200'000'000) throw std::invalid_argument("无效回零指令期限");
        const auto now = ns_now();
        if (poll_transport(now) != TransportType::Event::none || !transport_->handle())
            return -1;
        return transport_->homing_mit_batch(batch.data(), int(Dof), active_mask, now + ttl_ns);
    }
    void homing_release() {
        std::lock_guard lock(lifecycle_lock_);
        if (worker_.joinable() || !transport_) return;
        release();
    }
    nb::list samples(int64_t after, bool latest) {
        // 只有拷贝时持锁，构造 Python 字典以及写 CSV 不占用控制线程。
        std::vector<SampleType> batch;
        {
            std::lock_guard lock(history_lock_);
            if (!failure_.empty()) throw std::runtime_error(failure_);
            const auto first = latest ? seq_ : std::max<int64_t>(after + 1, seq_ - history_size + 1);
            if (first >= 1 && first <= seq_ && seq_ > after) batch.reserve(seq_ - first + 1);
            for (auto seq = std::max<int64_t>(1, first); seq <= seq_ && seq > after; ++seq)
                batch.push_back(history_[seq % history_size]);
        }
        nb::list result;
        for (const auto& s : batch) {
            nb::dict d;
            d["seq"] = s.seq; d["now"] = s.now; d["stamp"] = s.stamp; d["revision"] = s.scene;
            d["cycle_ms"] = s.cycle_ms; d["max_cycle_ms"] = s.max_cycle_ms;
            d["max_cycle_phase"] = s.max_cycle_phase;
            d["missed_ticks"] = s.skipped; d["calibrated"] = s.calibrated;
            d["transport_online"] = s.transport_online; d["reconnect_count"] = s.reconnect_count;
            d["requires_new_zero"] = s.requires_new_zero;
            d["servo_homing"] = s.servo_homing;
            d["requested"] = s.requested; d["raw"] = s.raw; d["q"] = s.q; d["encoder"] = s.encoder;
            d["stamps"] = s.stamps; d["axis_status"] = s.status; d["current"] = s.current;
            d["zero_unwrap_steps"] = s.zero_unwrap_steps;
            std::array<uint32_t, Dof> errors{};
            for (size_t i = 0; i < Dof; ++i) errors[i] = s.joints[i].error;
            d["errors"] = errors; d["force"] = s.force; d["feedback"] = nb::cast(s.control, nb::rv_policy::copy);
            d["pose_error"] = s.pose_error;
            result.append(d);
        }
        return result;
    }
};

using NativeLoop = NativeLoopT<12>;
using NativeLoop12 = NativeLoopT<12>;
using NativeLoop16 = NativeLoopT<16>;
} // namespace ve33

namespace {
template <size_t Dof>
void bind_native_loop_for(nb::module_& m, const char* link_name, const char* loop_name) {
    using namespace ve33;
    using namespace nanobind::literals;
    using Link = SharedLinkT<Dof>;
    using Loop = NativeLoopT<Dof>;
    using Kin = KinematicsT<Dof>;
    using Ctrl = FeedbackControlT<Dof>;
    using Ax = AxesT<Dof>;
    nb::class_<Link>(m, link_name)
        .def(nb::init<const std::string&, size_t>(), "path"_a, "tree_size"_a = 0)
        .def("read_target", &Link::read_target)
        .def("read_display_for", &Link::read_display_for)
        .def("publish_force", &Link::publish_force)
        .def("invalidate_force", &Link::invalidate_force)
        .def("command", &Link::command)
        .def("command_demo_axes", &Link::command_demo_axes)
        .def("disarm", &Link::disarm)
        .def("request_servo_home", &Link::request_servo_home);
    nb::class_<Loop>(m, loop_name)
        .def(nb::init<Kin&, const Ctrl&, Link&, const std::string&, Ax, Ax, Ax, Ax, int64_t, uint32_t, bool, double, double, uint32_t>(),
             "kin"_a, "control"_a, "link"_a, "port"_a, "ratio"_a, "lo"_a, "hi"_a, "amplitude"_a, "period_ns"_a,
             "disabled_mask"_a = 0, "preserve_zero_on_reconnect"_a = false, "zero_unwrap_period_deg"_a = 0.,
             "stop_home_duration_s"_a = 2.0, "ignore_overtemp_mask"_a = 0,
             nb::keep_alive<1, 2>(), nb::keep_alive<1, 4>())
        .def("start", &Loop::start, "zero"_a, "fresh_zero"_a = false)
        .def("stop", &Loop::stop, nb::call_guard<nb::gil_scoped_release>())
        .def("close", &Loop::close, nb::call_guard<nb::gil_scoped_release>())
        .def("samples", &Loop::samples)
        .def("raw_for_zero", &Loop::raw_for_zero)
        .def("homing_send", &Loop::homing_send)
        .def("homing_release", &Loop::homing_release);
}
} // namespace

void bind_native_loop(nb::module_& m) {
    bind_native_loop_for<12>(m, "SharedLink", "NativeLoop");
    m.attr("SharedLink12") = m.attr("SharedLink");
    m.attr("NativeLoop12") = m.attr("NativeLoop");
    bind_native_loop_for<16>(m, "SharedLink16", "NativeLoop16");
}
