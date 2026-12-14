#include "feedback.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace motorhand::native::wuji {
namespace {
using Json = nlohmann::json;
constexpr double half_lsb = 10. / 4095.;
constexpr double full_turn = 6.283185307179586;

// 官方 WujiHand2 MJCF actuatorfrcrange (Nm) 名义参考力矩（用于仿真接触力矩归一化）
constexpr JointArray<20> kWujiSimEffortReferenceNm{
    0.6, 0.6, 0.3, 0.3,
    2.0, 0.2, 0.3, 0.3,
    2.0, 0.2, 0.3, 0.3,
    2.0, 0.2, 0.3, 0.3,
    2.0, 0.2, 0.3, 0.3,
};

template <class T> bool finite(const T& x) {
    for (double v : x) if (!std::isfinite(v)) return false;
    return true;
}
bool fresh(std::uint64_t stamp, std::uint64_t now, double age) {
    return stamp && stamp <= now && (now - stamp) * 1e-9 < age;
}
double number(const Json& j) {
    if (!j.is_number()) throw std::invalid_argument("Wuji反馈参数必须为数字");
    double x = j.get<double>();
    if (!std::isfinite(x)) throw std::invalid_argument("Wuji反馈参数必须有限");
    return x;
}
double nonnegative(const Json& j, const char* key) {
    double x = number(j.at(key));
    if (x < 0) throw std::invalid_argument(std::string("Wuji反馈参数不能为负: ") + key);
    return x;
}
template <std::size_t N>
std::array<double, N> array(const Json& j, const char* key) {
    const auto& a = j.at(key);
    if (!a.is_array() || a.size() != N)
        throw std::invalid_argument(std::string("Wuji反馈参数维度错误: ") + key);
    std::array<double, N> out;
    for (std::size_t i = 0; i < N; ++i) out[i] = number(a[i]);
    return out;
}
Json read_profile(const std::filesystem::path& path) {
    std::ifstream file(path);
    if (!file) throw std::invalid_argument("无法读取Wuji反馈配置: " + path.string());
    return Json::parse(file);
}
template <std::size_t G>
int glove_finger_index(std::size_t row) {
    if (row < 4) return 0;
    if (row == 4 || row == 5) return 1;
    if (row == 6 || row == 7) return 2;
    if (row == 8 || row == 9) return 3;
    if (row == 10 || row == 11) return 4;
    if constexpr (G == 16) {
        if (row >= 12 && row < 16) return static_cast<int>(row - 11);
    }
    return -1;
}
int wuji_finger_index(int col) {
    return std::clamp(col / 4, 0, 4);
}
} // namespace

template <std::size_t G>
FeedbackT<G>::FeedbackT(const std::filesystem::path& contact_path,
                        const std::filesystem::path& linear_path,
                        bool linear,
                        const std::array<EncosMotorCalibration, G>& cal,
                        std::string expected_source,
                        std::uint64_t startup_delay_ns,
                        double hardness)
    : hardness_(std::clamp(hardness, 0.0, 1.0)),
      expected_source_(std::move(expected_source)),
      linear_(linear),
      startup_delay_ns_(startup_delay_ns) {
    if (!std::isfinite(hardness) || hardness < 0.0 || hardness > 1.0)
        throw std::invalid_argument("Wuji反馈硬度必须在 [0, 1] 范围内");
    const bool is_sim = (expected_source_ == sim_contact_load_source);
    if (expected_source_ != current_load_source && !is_sim)
        throw std::invalid_argument("Wuji反馈负载来源不受支持: " + expected_source_);
    expected_unit_ = is_sim ? HandLoadUnit::newton_metre : HandLoadUnit::ampere;

    const auto motor = read_profile(linear_path);
    const auto contact = read_profile(contact_path);
    const auto current_ref = array<20>(motor, "wuji_max_current_a");
    bias_ = is_sim ? JointArray<20>{} : array<20>(motor, "wuji_current_bias_a");
    sign_ = is_sim ? JointArray<20>{1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1}
                   : array<20>(motor, "wuji_effort_sign");
    reference_ = is_sim ? kWujiSimEffortReferenceNm : current_ref;

    const auto current_on = array<20>(contact, "current_on_a");
    const auto current_off = array<20>(contact, "current_off_a");
    const double load_weight_scale = nonnegative(contact, "load_weight_scale_a");
    error_on_ = array<20>(contact, "error_on_rad");
    error_off_ = array<20>(contact, "error_off_rad");
    stalled_ = array<20>(contact, "stalled_speed_rad_s");
    stiffness_ = array<20>(contact, "stiffness_nm_per_rad");
    damping_ = array<20>(contact, "damping_nm_s_per_rad");
    for (int i = 0; i < 20; ++i) {
        if (reference_[i] <= 0 || current_ref[i] <= 0 || std::abs(sign_[i]) != 1 ||
            current_on[i] <= current_off[i] || current_off[i] < 0 || load_weight_scale <= 0 ||
            error_on_[i] <= error_off_[i] || error_off_[i] < 0 ||
            stalled_[i] <= 0 || stiffness_[i] <= 0 || damping_[i] < 0)
            throw std::invalid_argument("Wuji接触/电流配置参数无效");
        const double ratio = reference_[i] / current_ref[i];
        on_[i] = current_on[i] * ratio;
        off_[i] = current_off[i] * ratio;
        load_scale_[i] = load_weight_scale * ratio;
    }

    dwell_ = nonnegative(contact, "dwell_s");
    release_dwell_ = nonnegative(contact, "release_dwell_s");
    filter_hz_ = (linear_ && motor.contains("torque_filter_hz"))
        ? nonnegative(motor, "torque_filter_hz")
        : nonnegative(contact, "current_filter_hz");
    if (linear_ && motor.contains("anti_rebound") && motor.at("anti_rebound").is_object()) {
        const auto& ar = motor.at("anti_rebound");
        anti_rebound_.enabled = ar.value("enabled", true);
        anti_rebound_.auto_baseline = ar.value("auto_baseline", anti_rebound_.auto_baseline);
        anti_rebound_.baseline_frames = std::max(0, ar.value("baseline_frames", anti_rebound_.baseline_frames));
        anti_rebound_.baseline_max_load = std::max(0.0, ar.value("baseline_max_load", anti_rebound_.baseline_max_load));
        anti_rebound_.deadband_fraction = ar.value("deadband_fraction", anti_rebound_.deadband_fraction);
        anti_rebound_.deadband_min_load = ar.value("deadband_min_load", anti_rebound_.deadband_min_load);
        anti_rebound_.deadband_max_load = std::max(0.005, ar.value("deadband_max_load", anti_rebound_.deadband_max_load));
        anti_rebound_.onset_span_fraction = ar.value("onset_span_fraction", anti_rebound_.onset_span_fraction);
        anti_rebound_.reverse_brake_off_rad = ar.value("reverse_brake_off_rad", anti_rebound_.reverse_brake_off_rad);
        anti_rebound_.reverse_brake_on_rad = ar.value("reverse_brake_on_rad", anti_rebound_.reverse_brake_on_rad);
        anti_rebound_.free_speed_start_rad_s = ar.value("free_speed_start_rad_s", anti_rebound_.free_speed_start_rad_s);
        anti_rebound_.free_speed_end_rad_s = ar.value("free_speed_end_rad_s", anti_rebound_.free_speed_end_rad_s);
        anti_rebound_.free_speed_load_exempt = ar.value("free_speed_load_exempt", anti_rebound_.free_speed_load_exempt);
        anti_rebound_.capacity_floor = ar.value("capacity_floor", anti_rebound_.capacity_floor);
        anti_rebound_.finger_local_projection = ar.value("finger_local_projection", anti_rebound_.finger_local_projection);
        anti_rebound_.l2_capacity_norm = ar.value("l2_capacity_norm", anti_rebound_.l2_capacity_norm);
        anti_rebound_.zero_limit_margin_rad = std::clamp(ar.value("zero_limit_margin_rad", anti_rebound_.zero_limit_margin_rad), 0.0, 0.45);
        anti_rebound_.glove_velocity_filter_hz = ar.value("glove_velocity_filter_hz", anti_rebound_.glove_velocity_filter_hz);
        anti_rebound_.press_damping_nm_s_per_rad = ar.value("press_damping_nm_s_per_rad", anti_rebound_.press_damping_nm_s_per_rad);
        anti_rebound_.retreat_damping_nm_s_per_rad = ar.value("retreat_damping_nm_s_per_rad", anti_rebound_.retreat_damping_nm_s_per_rad);
        anti_rebound_.retreat_speed_scale_rad_s = ar.value("retreat_speed_scale_rad_s", anti_rebound_.retreat_speed_scale_rad_s);
        anti_rebound_.unload_slew_multiplier = ar.value("unload_slew_multiplier", anti_rebound_.unload_slew_multiplier);
        anti_rebound_.output_filter_hz = ar.value("output_filter_hz", anti_rebound_.output_filter_hz);
        anti_rebound_.local_kd_max = std::clamp(ar.value("local_kd_max", anti_rebound_.local_kd_max), 0.0, 0.8);
        anti_rebound_.local_kd_full_nm = std::max(0.1, ar.value("local_kd_full_nm", anti_rebound_.local_kd_full_nm));
    }
    output_filter_hz_ = nonnegative(contact, "output_filter_hz");
    max_gap_ = nonnegative(contact, "max_sample_gap_s");
    opening_deadband_ = nonnegative(contact, "opening_speed_deadband_rad_s");
    relative_speed_limit_ = nonnegative(contact, "relative_velocity_limit_rad_s");
    gain_ = nonnegative(motor, "gain");
    reflection_ = contact.contains("reflection_gain") ? nonnegative(contact, "reflection_gain") : 1.0;
    ramp_ = nonnegative(motor, "ramp_duration_s");
    feedback_age_ = nonnegative(motor, "feedback_max_age_s");
    jac_age_ = nonnegative(motor, "jacobian_max_age_s");
    jac_pose_delta_ = nonnegative(motor, "jacobian_max_pose_delta_rad");
    if (gain_ <= 0 || gain_ > 1 || reflection_ <= 0 || reflection_ > 10000 ||
        ramp_ <= 0 || filter_hz_ <= 0 || output_filter_hz_ <= 0 ||
        dwell_ <= 0 || release_dwell_ <= 0 || max_gap_ <= 0 ||
        opening_deadband_ >= relative_speed_limit_ ||
        feedback_age_ <= 0 || feedback_age_ > 0.2 || jac_age_ <= 0 || jac_pose_delta_ <= 0)
        throw std::invalid_argument("Wuji反馈公共参数无效");

    const auto raw_cap = array<G>(motor, "glove_max_output_torque_nm");
    const auto raw_slew = array<G>(motor, "max_torque_slew_nm_s");
    VecG raw_motor_gain{};
    raw_motor_gain.fill(1.0);
    if (motor.contains("motor_gain")) {
        raw_motor_gain = array<G>(motor, "motor_gain");
    }
    std::array<bool, G> used{};
    for (std::size_t model = 0; model < G; ++model) {
        const auto& c = cal[model];
        int raw = c.raw_motor_id - 1;
        double factor = std::abs(c.sign * c.scale);
        if (raw < 0 || raw >= static_cast<int>(G) || used[raw] || !std::isfinite(factor) ||
            factor <= 0 || !c.has_torque_limit || !std::isfinite(c.raw_torque_limit_nm) ||
            raw_cap[raw] <= half_lsb || raw_cap[raw] > 20.0 ||
            raw_cap[raw] > c.raw_torque_limit_nm + 1e-12 || raw_slew[raw] <= 0 ||
            raw_motor_gain[raw] <= 0 || raw_motor_gain[raw] > 4.0)
            throw std::invalid_argument("Wuji反馈Encos绑定/限额无效");
        used[raw] = true;
        cap_[model] = std::nextafter(raw_cap[raw] - half_lsb, 0.) / factor;
        ack_cap_[model] = raw_cap[raw] / factor;
        slew_[model] = raw_slew[raw] / factor;
        motor_gain_[model] = raw_motor_gain[raw];
    }
}

template <std::size_t G>
void FeedbackT<G>::set_motor_limits(const VecG& lo, const VecG& hi) {
    if (!finite(lo) || !finite(hi)) throw std::invalid_argument("Wuji反馈电机限位必须有限");
    for (std::size_t i = 0; i < G; ++i)
        if (lo[i] >= hi[i]) throw std::invalid_argument("Wuji反馈电机限位无效");
    lower_ = lo;
    upper_ = hi;
    limits_set_ = true;
}

template <std::size_t G>
void FeedbackT<G>::clear_contact() {
    for (int i = 0; i < 20; ++i) clear_axis(i);
}

template <std::size_t G>
void FeedbackT<G>::clear_axis(int i) {
    contact_[i] = candidate_[i] = releasing_[i] = false;
    direction_[i] = candidate_direction_[i] = 0;
    contact_output_[i] = 0;
}

template <std::size_t G>
void FeedbackT<G>::reset(std::uint64_t now) {
    clear_contact();
    history_ = {};
    filtered_ = {};
    baseline_ = {};
    baseline_count_ = {};
    glove_vel_ = {};
    glove_prev_pos_ = {};
    glove_stamp_ = {};
    have_source_ = have_hand_ = pending_ = geometry_active_ = false;
    reset_set_ = true;
    reset_ns_ = history_ns_ = now;
    mode_started_ns_ = now;
    source_ns_ = hand_ns_ = 0;
}

template <std::size_t G>
FeedbackResult<20, G> FeedbackT<G>::step(const JointArray<20>& target, const HandState<20>& hand,
                                         const GloveFrameT<G>& glove, const GlovePoseT<G>& pose,
                                         const RetargetJacobian<20, G>& jac, const VecG& jac_reference,
                                         std::uint64_t jac_ns, std::uint64_t now) {
    auto stop = [&]() {
        clear_contact();
        pending_ = false;
        throw std::runtime_error("Wuji力反馈缺少新鲜完整负载或有效几何");
    };
    if (!reset_set_ || !limits_set_ || now < reset_ns_ || now < history_ns_ ||
        !hand.connected || hand.fault || !hand.has_load ||
        hand.load_unit != expected_unit_ || hand.load_source != expected_source_ ||
        !fresh(hand.received_ns, now, feedback_age_) ||
        !fresh(glove.oldest_ns, now, feedback_age_) || !finite(target) ||
        !finite(hand.position_rad) || !finite(hand.load) ||
        (hand.has_velocity && !finite(hand.velocity_rad_s)) ||
        !finite(glove.motor_rad) || !finite(pose.motor_rad) ||
        !finite(pose.joint_rad) || !finite(pose.motor_jacobian) || !finite(jac) ||
        !finite(jac_reference))
        stop();

    bool geometry = fresh(jac_ns, now, jac_age_) && jac_ns <= glove.oldest_ns &&
                    now >= mode_started_ns_ && now - mode_started_ns_ >= startup_delay_ns_;
    std::uint64_t oldest = std::numeric_limits<std::uint64_t>::max();
    for (std::size_t i = 0; i < G; ++i) {
        if (!fresh(glove.received_ns[i], now, feedback_age_) ||
            std::abs(pose.motor_rad[i] - glove.motor_rad[i]) > 1e-7)
            stop();
        if (std::abs(pose.joint_rad[i] - jac_reference[i]) > jac_pose_delta_)
            geometry = false;
        oldest = std::min(oldest, glove.received_ns[i]);
    }
    if (oldest != glove.oldest_ns) stop();
    const auto source = std::min(hand.received_ns, glove.oldest_ns);
    if ((have_source_ && source < source_ns_) || (have_hand_ && hand.received_ns < hand_ns_)) stop();

    using MatG = Eigen::Matrix<double, G, G, Eigen::RowMajor>;
    using Mat20 = Eigen::Matrix<double, 20, G, Eigen::RowMajor>;
    using Projection = Eigen::Matrix<double, G, 20, Eigen::RowMajor>;
    const Eigen::Map<const MatG> motor(pose.motor_jacobian.data());
    const Eigen::Map<const Mat20> retarget(jac.data());
    Eigen::FullPivLU<MatG> lu(motor.transpose());
    if (!lu.isInvertible() || lu.rcond() < 1e-8) stop();
    const Projection projection = lu.solve(retarget.transpose());
    if (!projection.allFinite() || retarget.norm() < 1e-8) geometry = false;

    FeedbackResult<20, G> out;
    out.linear = linear_;
    out.active = geometry;
    out.reflection_gain = gain_ * reflection_;
    out.projection_load = hand.load;
    out.projection_received_ns = hand.received_ns;
    std::copy_n(projection.data(), 20 * G, out.hand_to_motor.begin());
    if (!linear_ && have_source_ && (source - source_ns_) * 1e-9 > max_gap_) {
        clear_contact();
        have_source_ = have_hand_ = false;
    }
    const bool new_hand = !have_hand_ || hand.received_ns > hand_ns_;
    const bool new_frame = !have_source_ || source > source_ns_;
    const double dt = have_source_ ? (source - source_ns_) * 1e-9 : 0;
    const double hand_dt = have_hand_ ? (hand.received_ns - hand_ns_) * 1e-9 : 0;
    JointArray<20> velocity = hand.velocity_rad_s;
    bool has_velocity = hand.has_velocity;
    if (!has_velocity && new_frame && have_hand_ && hand_dt > 0) {
        has_velocity = true;
        for (int i = 0; i < 20; ++i)
            velocity[i] = (hand.position_rad[i] - last_position_[i]) / hand_dt;
    }
    if (!geometry) clear_contact();
    const bool use_anti_rebound = linear_ && anti_rebound_.enabled;
    const bool is_sim_source = (expected_source_ == sim_contact_load_source);
    if (use_anti_rebound) {
        for (std::size_t row = 0; row < G; ++row) {
            const auto t = glove.received_ns[row];
            if (t != glove_stamp_[row]) {
                if (!glove_stamp_[row] || t < glove_stamp_[row] || (t - glove_stamp_[row]) >= 250'000'000ULL) {
                    glove_vel_[row] = 0.0;
                } else {
                    const double g_dt = (t - glove_stamp_[row]) * 1e-9;
                    const double raw_v = (glove.motor_rad[row] - glove_prev_pos_[row]) / g_dt;
                    const double v_alpha = -std::expm1(-full_turn * anti_rebound_.glove_velocity_filter_hz * g_dt);
                    glove_vel_[row] += v_alpha * (raw_v - glove_vel_[row]);
                }
                glove_stamp_[row] = t;
                glove_prev_pos_[row] = glove.motor_rad[row];
            }
        }
    }
    JointArray<20> effective_fraction{};
    const double load_alpha = -std::expm1(-full_turn * filter_hz_ * (linear_ ? hand_dt : dt));
    const double output_alpha = -std::expm1(-full_turn * output_filter_hz_ * dt);
    for (int i = 0; i < 20; ++i) {
        if (!hand.online[i] || !hand.enabled[i]) stop();
        double corrected = (hand.load[i] - bias_[i]) * sign_[i];
        if (!std::isfinite(corrected)) stop();
        if (linear_ ? new_hand : new_frame) {
            const double sample = linear_ ? corrected : std::abs(corrected);
            const bool initialized = linear_ ? have_hand_ : have_source_;
            filtered_[i] = initialized ? filtered_[i] + load_alpha * (sample - filtered_[i]) : sample;
        }
        out.filtered_load[i] = filtered_[i];
        if (use_anti_rebound) {
            if (anti_rebound_.auto_baseline && !is_sim_source && new_hand &&
                baseline_count_[i] < anti_rebound_.baseline_frames) {
                const double spd = has_velocity ? std::abs(velocity[i]) : 0.0;
                const double err = std::abs(target[i] - hand.position_rad[i]);
                if (std::abs(corrected) <= anti_rebound_.baseline_max_load && spd < 0.25 && err < 0.035) {
                    const int n = ++baseline_count_[i];
                    baseline_[i] += (corrected - baseline_[i]) / static_cast<double>(n);
                } else {
                    baseline_count_[i] = anti_rebound_.baseline_frames;
                }
            }
            const double load_used = filtered_[i] - (is_sim_source ? 0.0 : baseline_[i]);
            const double min_db = is_sim_source ? std::min(0.012, anti_rebound_.deadband_min_load)
                                                : anti_rebound_.deadband_min_load;
            const double max_db = std::min(0.55 * reference_[i], std::max(min_db, anti_rebound_.deadband_max_load));
            const double db = std::clamp(anti_rebound_.deadband_fraction * reference_[i], min_db, max_db);
            const double span = std::max(1e-6, reference_[i] - db);
            const double raw_mag = std::max(0.0, std::abs(load_used) - db) / span;
            const double u_on = anti_rebound_.onset_span_fraction > 1e-6
                ? std::clamp(raw_mag / anti_rebound_.onset_span_fraction, 0.0, 1.0)
                : (raw_mag > 0.0 ? 1.0 : 0.0);
            const double onset = u_on * u_on * (3.0 - 2.0 * u_on);
            double eff = std::copysign(std::min(1.0, raw_mag) * onset, load_used);

            const double s_load = (load_used >= 0.0) ? 1.0 : -1.0;
            const double aligned_err = s_load * (target[i] - hand.position_rad[i]);
            double w_brake = 1.0;
            if (aligned_err <= anti_rebound_.reverse_brake_off_rad) {
                w_brake = 0.0;
            } else if (aligned_err < anti_rebound_.reverse_brake_on_rad) {
                const double denom = std::max(1e-6, anti_rebound_.reverse_brake_on_rad - anti_rebound_.reverse_brake_off_rad);
                const double u_e = std::clamp((aligned_err - anti_rebound_.reverse_brake_off_rad) / denom, 0.0, 1.0);
                w_brake = u_e * u_e * (3.0 - 2.0 * u_e);
            }

            double w_free = 1.0;
            if (has_velocity && anti_rebound_.free_speed_end_rad_s > anti_rebound_.free_speed_start_rad_s &&
                raw_mag < anti_rebound_.free_speed_load_exempt) {
                const double along_v = s_load * velocity[i];
                if (along_v > anti_rebound_.free_speed_start_rad_s) {
                    const double denom = anti_rebound_.free_speed_end_rad_s - anti_rebound_.free_speed_start_rad_s;
                    const double u_v = std::clamp((along_v - anti_rebound_.free_speed_start_rad_s) / denom, 0.0, 1.0);
                    const double speed_cut = u_v * u_v * (3.0 - 2.0 * u_v);
                    const double load_keep = std::clamp(raw_mag / std::max(1e-6, anti_rebound_.free_speed_load_exempt), 0.0, 1.0);
                    w_free = 1.0 - speed_cut * (1.0 - load_keep);
                }
            }

            eff *= w_brake * w_free;
            effective_fraction[i] = eff;
            out.load_fraction[i] = eff;
            out.contact[i] = geometry && (std::abs(eff) >= 0.04);
        } else {
            out.load_fraction[i] = std::clamp(corrected / reference_[i], -1., 1.);
            effective_fraction[i] = out.load_fraction[i];
        }
        if (linear_ || !geometry) continue;
        const double error = target[i] - hand.position_rad[i];
        const int dir = (error > 0) - (error < 0);
        if (!std::isfinite(error) || !std::isfinite(filtered_[i]) ||
            (has_velocity && !std::isfinite(velocity[i]))) stop();
        if (retarget.row(i).isZero(0)) { clear_axis(i); continue; }
        const double speed = has_velocity ? velocity[i] : 0;
        if (contact_[i]) {
            if (direction_[i] * error <= error_off_[i] || filtered_[i] <= off_[i]) {
                contact_output_[i] = 0;
                if (!releasing_[i]) { releasing_[i] = true; release_ns_[i] = source; }
                if ((source - release_ns_[i]) * 1e-9 >= release_dwell_) clear_axis(i);
                continue;
            }
            releasing_[i] = false;
        } else {
            if (!new_frame) {
                if (std::abs(error) < error_on_[i] || dir != candidate_direction_[i] ||
                    (has_velocity && std::abs(speed) > stalled_[i])) clear_axis(i);
                continue;
            }
            if (std::abs(error) < error_on_[i] || filtered_[i] < on_[i] ||
                !has_velocity || std::abs(speed) > stalled_[i]) { clear_axis(i); continue; }
            if (!candidate_[i] || candidate_direction_[i] != dir) {
                candidate_[i] = true; candidate_direction_[i] = dir; candidate_ns_[i] = source;
            }
            if ((source - candidate_ns_[i]) * 1e-9 < dwell_) continue;
            contact_[i] = true; direction_[i] = dir; candidate_[i] = false; candidate_direction_[i] = 0;
        }
        if (!new_frame) {
            if (have_source_ && direction_[i] * (target[i] - last_target_[i]) < 0) contact_output_[i] = 0;
            continue;
        }
        const int n = direction_[i];
        const double penetration = std::max(0., n * error - error_off_[i]);
        double relative = 0;
        if (have_source_ && dt > 0 && has_velocity)
            relative = std::clamp(n * ((target[i] - last_target_[i]) / dt - speed),
                                  -relative_speed_limit_, relative_speed_limit_);
        if (relative < -opening_deadband_) { contact_output_[i] = 0; continue; }
        const double load = std::min(filtered_[i] / load_scale_[i], 20.0);
        const double speed_fraction = std::min(std::abs(relative) / stalled_[i], 20.0);
        const double load_weight = -std::expm1(-load * load);
        const double damping_weight = .6 / (1 + std::exp(-load)) + .4 / (1 + std::exp(-speed_fraction));
        const double requested = -n * std::max(0., load_weight * stiffness_[i] * penetration +
                                                   damping_weight * damping_[i] * relative);
        contact_output_[i] += output_alpha * (requested - contact_output_[i]);
        if (!std::isfinite(contact_output_[i])) stop();
    }
    if (!linear_) {
        out.virtual_hand_nm = contact_output_;
        out.contact = contact_;
        out.contact_direction = direction_;
        for (int i = 0; i < 20; ++i)
            out.impedance_contact[i] = geometry && contact_[i] && !releasing_[i] &&
                                       direction_[i] * contact_output_[i] < 0;
    }
    if (new_hand) { hand_ns_ = hand.received_ns; last_position_ = hand.position_rad; have_hand_ = true; }
    if (new_frame) { source_ns_ = source; last_target_ = target; have_source_ = true; }
    if (linear_ && geometry && !geometry_active_) reset_ns_ = now;
    geometry_active_ = geometry;
    const double x = std::clamp((now - reset_ns_) * 1e-9 / ramp_, 0., 1.);
    const double ramp = x * x * x * (10 + x * (-15 + 6 * x));
    const double history_dt = (now - history_ns_) * 1e-9;
    for (std::size_t row = 0; row < G; ++row) {
        double projected = 0;
        double press_speed = 0.0;
        double retreat_speed = 0.0;
        if (geometry) {
            if (linear_) {
                double capacity = 0;
                double capacity_sq = 0;
                const int row_finger = glove_finger_index<G>(row);
                for (int col = 0; col < 20; ++col) {
                    if (use_anti_rebound && anti_rebound_.finger_local_projection &&
                        row_finger >= 0 && wuji_finger_index(col) != row_finger) {
                        continue;
                    }
                    const double p_rc = projection(row, col);
                    capacity += std::abs(p_rc);
                    capacity_sq += p_rc * p_rc;
                    projected += p_rc * effective_fraction[col];
                }
                if (use_anti_rebound) {
                    const double raw_cap_norm = anti_rebound_.l2_capacity_norm ? std::sqrt(capacity_sq) : capacity;
                    const double denom = std::max(raw_cap_norm, std::max(1e-6, anti_rebound_.capacity_floor));
                    projected = raw_cap_norm > 1e-8
                        ? -gain_ * hardness_ * motor_gain_[row] * cap_[row] * std::clamp(projected / denom, -1., 1.)
                        : 0.0;
                    projected = std::clamp(projected, -cap_[row], cap_[row]);
                    if (std::abs(projected) > 1e-6) {
                        const double s_r = (projected > 0.0) ? 1.0 : -1.0;
                        const double dq = std::clamp(glove_vel_[row], -4.0, 4.0);
                        retreat_speed = std::max(0.0, s_r * dq);
                        press_speed = std::max(0.0, -s_r * dq);
                        const double load_blend = std::clamp(std::abs(projected) / (0.22 * cap_[row] + 1e-6), 0.0, 1.0);
                        const double b_soft = (press_speed > 0.0) ? anti_rebound_.press_damping_nm_s_per_rad
                                                                  : anti_rebound_.retreat_damping_nm_s_per_rad;
                        double damped = projected - load_blend * b_soft * dq;
                        if (anti_rebound_.retreat_speed_scale_rad_s > 1e-6) {
                            damped /= (1.0 + retreat_speed / anti_rebound_.retreat_speed_scale_rad_s);
                        }
                        projected = (damped * projected > 0.0) ? damped : 0.0;
                    }
                } else {
                    projected = capacity > 0 ? -gain_ * cap_[row] * std::clamp(projected / capacity, -1., 1.) : 0;
                }
            } else {
                for (int col = 0; col < 20; ++col)
                    projected += gain_ * reflection_ * projection(row, col) * out.virtual_hand_nm[col];
            }
        }
        if (!std::isfinite(projected)) stop();
        out.projected_motor_nm[row] = projected;
        double wanted = std::clamp(projected * ramp, -cap_[row], cap_[row]);
        if (!geometry) {
            wanted = 0;
        } else if (use_anti_rebound) {
            if (history_[row] * wanted < 0.0) {
                wanted = 0.0;
            } else if (std::abs(wanted) >= std::abs(history_[row])) {
                const double rise_rate = slew_[row] * (1.0 + std::clamp(press_speed / 0.6, 0.0, 1.5));
                wanted = std::copysign(std::min(std::abs(wanted), std::abs(history_[row]) + rise_rate * history_dt), wanted);
                if (anti_rebound_.output_filter_hz > 0.0 && history_dt > 0.0) {
                    const double out_a = -std::expm1(-full_turn * anti_rebound_.output_filter_hz * history_dt);
                    wanted = history_[row] + out_a * (wanted - history_[row]);
                }
            } else {
                const double fall_rate = slew_[row] * std::max(1.0, anti_rebound_.unload_slew_multiplier);
                const double decayed = std::max(0.0, std::abs(history_[row]) - fall_rate * history_dt);
                if (retreat_speed > 0.12 || std::abs(wanted) < 1e-4) {
                    wanted = (std::abs(wanted) < 1e-4 && retreat_speed > 0.05)
                        ? 0.0
                        : std::copysign(std::min(std::abs(wanted), decayed), history_[row]);
                } else {
                    wanted = std::copysign(std::max(std::abs(wanted), decayed), history_[row]);
                }
            }
        } else if (linear_) {
            wanted = std::clamp(wanted, history_[row] - slew_[row] * history_dt,
                                history_[row] + slew_[row] * history_dt);
        } else if (history_[row] * wanted < 0) {
            wanted = 0;
        } else {
            wanted = std::copysign(std::min(std::abs(wanted), std::abs(history_[row]) + slew_[row] * history_dt), wanted);
        }
        const double lo_margin = (use_anti_rebound && std::abs(lower_[row]) < 0.02)
            ? anti_rebound_.zero_limit_margin_rad : 0.0;
        const double hi_margin = (use_anti_rebound && std::abs(upper_[row]) < 0.02)
            ? anti_rebound_.zero_limit_margin_rad : 0.0;
        const double eff_lo = lower_[row] - lo_margin;
        const double eff_hi = upper_[row] + hi_margin;
        if (wanted < 0.0) {
            if (pose.motor_rad[row] <= eff_lo) {
                wanted = 0.0;
            } else if (lo_margin > 1e-6 && pose.motor_rad[row] < eff_lo + 0.35 * lo_margin) {
                const double u = (pose.motor_rad[row] - eff_lo) / (0.35 * lo_margin);
                wanted *= u * u * (3.0 - 2.0 * u);
            }
        } else if (wanted > 0.0) {
            if (pose.motor_rad[row] >= eff_hi) {
                wanted = 0.0;
            } else if (hi_margin > 1e-6 && pose.motor_rad[row] > eff_hi - 0.35 * hi_margin) {
                const double u = (eff_hi - pose.motor_rad[row]) / (0.35 * hi_margin);
                wanted *= u * u * (3.0 - 2.0 * u);
            }
        }
        out.model_motor_nm[row] = wanted;
        if (use_anti_rebound && std::abs(wanted) > 0.03 && anti_rebound_.local_kd_max > 0.0) {
            const double load_ratio = std::clamp(std::abs(wanted) / anti_rebound_.local_kd_full_nm, 0.0, 1.0);
            const double excess_retreat = std::max(0.0, retreat_speed - 0.7);
            const double kd_fade = 1.0 / (1.0 + excess_retreat / 0.45);
            out.model_motor_kd[row] = anti_rebound_.local_kd_max * load_ratio * kd_fade;
        } else {
            out.model_motor_kd[row] = 0.0;
        }
    }
    if (linear_) out.phase = ContactPhase::not_configured;
    else if (!geometry) out.phase = ContactPhase::waiting_geometry;
    else {
        bool contact = false, release = false, candidate = false;
        for (int i = 0; i < 20; ++i) {
            contact |= contact_[i] && !releasing_[i];
            release |= releasing_[i];
            candidate |= candidate_[i];
        }
        out.phase = contact ? ContactPhase::contact : release ? ContactPhase::releasing :
                    candidate ? ContactPhase::arming : ContactPhase::free;
    }
    pending_output_ = out.model_motor_nm;
    pending_ns_ = now;
    pending_ = true;
    return out;
}

template <std::size_t G>
void FeedbackT<G>::acknowledge_torque(const VecG& actual) {
    if (!pending_ || !finite(actual)) throw std::runtime_error("Wuji反馈力矩确认无效");
    for (std::size_t i = 0; i < G; ++i)
        if (std::abs(actual[i]) > ack_cap_[i] + 1e-12) throw std::runtime_error("Wuji反馈确认超过名义限额");
    for (std::size_t i = 0; i < G; ++i) {
        double zero = ack_cap_[i] - cap_[i];
        bool zero_bin = std::abs(std::abs(actual[i]) - zero) < 1e-12 + 1e-9 * zero;
        history_[i] = zero_bin && pending_output_[i] * actual[i] <= 0 ? 0 : std::clamp(actual[i], -cap_[i], cap_[i]);
    }
    history_ns_ = pending_ns_;
    pending_ = false;
}

template class FeedbackT<12>;
template class FeedbackT<16>;
} // namespace motorhand::native::wuji
