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
} // namespace

template <std::size_t G>
FeedbackT<G>::FeedbackT(const std::filesystem::path& contact_path,
                        const std::filesystem::path& linear_path,
                        bool linear,
                        const std::array<EncosMotorCalibration, G>& cal,
                        std::string expected_source,
                        std::uint64_t startup_delay_ns)
    : expected_source_(std::move(expected_source)), linear_(linear), startup_delay_ns_(startup_delay_ns) {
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
    filter_hz_ = nonnegative(contact, "current_filter_hz");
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
    std::array<bool, G> used{};
    for (std::size_t model = 0; model < G; ++model) {
        const auto& c = cal[model];
        int raw = c.raw_motor_id - 1;
        double factor = std::abs(c.sign * c.scale);
        if (raw < 0 || raw >= static_cast<int>(G) || used[raw] || !std::isfinite(factor) ||
            factor <= 0 || !c.has_torque_limit || !std::isfinite(c.raw_torque_limit_nm) ||
            raw_cap[raw] <= half_lsb || raw_cap[raw] > 20.0 ||
            raw_cap[raw] > c.raw_torque_limit_nm + 1e-12 || raw_slew[raw] <= 0)
            throw std::invalid_argument("Wuji反馈Encos绑定/限额无效");
        used[raw] = true;
        cap_[model] = std::nextafter(raw_cap[raw] - half_lsb, 0.) / factor;
        ack_cap_[model] = raw_cap[raw] / factor;
        slew_[model] = raw_slew[raw] / factor;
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
        out.load_fraction[i] = std::clamp(corrected / reference_[i], -1., 1.);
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
        if (geometry) {
            if (linear_) {
                double capacity = 0;
                for (int col = 0; col < 20; ++col) {
                    capacity += std::abs(projection(row, col));
                    projected += projection(row, col) * out.load_fraction[col];
                }
                projected = capacity > 0 ? -gain_ * cap_[row] * std::clamp(projected / capacity, -1., 1.) : 0;
            } else {
                for (int col = 0; col < 20; ++col)
                    projected += gain_ * reflection_ * projection(row, col) * out.virtual_hand_nm[col];
            }
        }
        if (!std::isfinite(projected)) stop();
        out.projected_motor_nm[row] = projected;
        double wanted = std::clamp(projected * ramp, -cap_[row], cap_[row]);
        if (!geometry) wanted = 0;
        else if (linear_)
            wanted = std::clamp(wanted, history_[row] - slew_[row] * history_dt,
                                history_[row] + slew_[row] * history_dt);
        else if (history_[row] * wanted < 0) wanted = 0;
        else
            wanted = std::copysign(std::min(std::abs(wanted), std::abs(history_[row]) + slew_[row] * history_dt), wanted);
        if ((pose.motor_rad[row] <= lower_[row] && wanted < 0) ||
            (pose.motor_rad[row] >= upper_[row] && wanted > 0)) wanted = 0;
        out.model_motor_nm[row] = wanted;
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
