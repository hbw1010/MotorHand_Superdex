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
constexpr double half_lsb = encos_mit_torque_half_lsb;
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
                        double hardness, bool stabilize_pinch)
    : stabilize_pinch_(stabilize_pinch && G == 16 && linear && expected_source == current_load_source),
      hardness_(std::clamp(hardness, 0.0, 1.0)),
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
        if constexpr (G == 16) {
            if (ar.contains("abduction_load_gain"))
                anti_rebound_.abduction_load_gain = nonnegative(ar, "abduction_load_gain");
        }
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

    if constexpr (G == 16) {
        if (linear_ && anti_rebound_.enabled) {
            const auto source = is_sim ? FlexionResponse::Source::simulation : FlexionResponse::Source::current;
            flexion_.configure_wuji(motor, source, anti_rebound_.abduction_load_gain);
        }
    }
    const auto base_cap = array<G>(motor, "glove_max_output_torque_nm");
    const auto raw_cap = stabilize_pinch_ && motor.contains(real_current_limits)
        ? array<G>(motor, real_current_limits) : base_cap;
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
            base_cap[raw] <= half_lsb || raw_cap[raw] < base_cap[raw] || raw_cap[raw] > 20.0 ||
            (model < 12 && raw_cap[raw] != base_cap[raw]) ||
            raw_cap[raw] > c.raw_torque_limit_nm + 1e-12 || raw_slew[raw] <= 0 ||
            raw_motor_gain[raw] <= 0 || raw_motor_gain[raw] > 4.0)
            throw std::invalid_argument("Wuji反馈Encos绑定/限额无效");
        used[raw] = true;
        base_cap_[model] = std::nextafter(base_cap[raw] - half_lsb, 0.) / factor;
        cap_[model] = std::nextafter(raw_cap[raw] - half_lsb, 0.) / factor;
        ack_cap_[model] = raw_cap[raw] / factor;
        slew_[model] = raw_slew[raw] / factor;
        motor_gain_[model] = raw_motor_gain[raw];
        if constexpr (G == 16) {
            if (model >= 12 && anti_rebound_.enabled &&
                (anti_rebound_.abduction_load_gain <= 0. ||
                 motor_gain_[model] * anti_rebound_.abduction_load_gain > 4.))
                throw std::invalid_argument("Wuji 侧摆合成增益需大于 0 且不超过 4");
        }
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
    flexion_.reset();
    thumb_motion_ = {};
    vibration_ns_ = pinch_stamp_ = 0;
    pinch_reduction_ = {};
    pinch_moving_ns_ = {};
    pinch_distance_ = {};
    pinch_micromotion_ = {};
    pinch_near_ = false;
    for (int i = 0; i < 20; ++i) clear_axis(i);
}

// 在手套指尖即将靠拢时就限制建力，不能依赖振动已经发生。
// 手套闭链任务点按拇指、食指、中指、无名指、小指排列，单位为米。
template <std::size_t G>
auto FeedbackT<G>::pinch_response(const GloveFrameT<G>& glove, const GlovePoseT<G>& pose,
                                 std::uint64_t now) -> PinchResponse {
    const auto smooth = [](double value, double start, double end) {
        const double x = std::clamp((value - start) / (end - start), 0., 1.);
        return x * x * (3. - 2. * x);
    };
    PinchResponse response;
    const auto stamp = glove.oldest_ns;
    const double dt = pinch_stamp_ && stamp > pinch_stamp_ ? (stamp - pinch_stamp_) * 1e-9 : 0.;
    std::array<double, 5> speed{}, motion{}, fine_motion{};
    for (std::size_t row = 0; row < G; ++row) {
        const int finger = glove_finger_index<G>(row);
        if (finger >= 0) speed[finger] = std::max(speed[finger], std::abs(glove_vel_[row]));
    }
    double nearest = 1.;
    for (int f = 1; f <= 4; ++f) {
        double d2 = 0.;
        for (int j = 0; j < 3; ++j) {
            const double delta = pose.points_m[12+j] - pose.points_m[12+f*12+j];
            d2 += delta * delta;
        }
        const double distance = std::sqrt(d2);
        nearest = std::min(nearest, distance);
        const double proximity = 1. - smooth(distance, .032, .050);
        response.near[f] = proximity;
        response.near[0] = std::max(response.near[0], proximity);
        const double closing = dt > 0. && dt <= .060 ? (pinch_distance_[f-1] - distance) / dt : 0.;
        if (stamp > pinch_stamp_) {
            pinch_distance_[f-1] = distance;
            // 将碰未碰时，相对微动比单个电机速度更敏感。按距离变化的绝对值
            // 积累，避免往复抵消。截断快速运动的输入，避免停住后延长减力。
            double& micro = pinch_micromotion_[f-1];
            if (dt > .060) micro = 0.;
            else micro += -std::expm1(-dt / .040) * (std::min(.006, std::abs(closing)) - micro);
        }
        fine_motion[f] = proximity * .72 * smooth(pinch_micromotion_[f-1], .0008, .0032);
        fine_motion[0] = std::max(fine_motion[0], fine_motion[f]);
        const double approach = smooth(closing, .012, .055);
        motion[f] = proximity * std::max(approach, smooth(speed[f], .12, .55));
        motion[0] = std::max(motion[0], proximity * std::max(approach, smooth(speed[0], .12, .55)));
    }
    // 进出区间留出迟滞，防止边界附近的细小往复清掉换向记录。
    pinch_near_ = nearest < (pinch_near_ ? .048 : .038);
    for (int i = 0; i < 4; ++i) {
        auto& m = thumb_motion_[i];
        const auto sample = glove.received_ns[i];
        const double q = glove.motor_rad[i];
        if (!pinch_near_ || !m.stamp || sample < m.stamp || sample - m.stamp > 60'000'000) {
            m = {q, 0, sample, 0};
            continue;
        }
        if (sample == m.stamp) continue;
        m.stamp = sample;
        const double delta = q - m.extreme;
        if (m.direction * delta > 0.) {
            m.extreme = q;
        } else if (std::abs(delta) >= (m.direction ? .0035 : .00175)) {
            // 首帧可能恰在摆动中心，先用半个行程确定方向，后续换向仍需完整行程。
            if (m.direction) {
                if (m.last_turn && sample - m.last_turn <= 160'000'000) vibration_ns_ = now;
                m.last_turn = sample;
            }
            m.direction = delta > 0. ? 1 : -1;
            m.extreme = q;
        }
    }
    // 仅限制防抖倍率的变化，绝不对电流、卸载或反向指令做保持。
    if (stamp > pinch_stamp_) {
        pinch_stamp_ = stamp;
        const double elapsed = std::min(.020, dt);
        for (int f = 0; f < 5; ++f) {
            if (std::max(motion[f], fine_motion[f]) > .20) pinch_moving_ns_[f] = stamp;
            const double peak = f == 0 ? .84 : .72;
            double reduction = peak * motion[f];
            if (f == 0 && vibration_ns_) {
                const double restore = smooth((now - vibration_ns_) * 1e-9, .16, .36);
                reduction = std::max(reduction, .90 * (1. - restore));
            }
            // 慢速微动只允许每 20 ms 渐降 4 个百分点，防止保护本身引起反冲。
            // 快速碰撞或持续换向仍允许每 20 ms 降 20 个百分点。
            const double fine = std::min(peak * fine_motion[f], pinch_reduction_[f] + 2. * elapsed);
            reduction = std::max(reduction, fine);
            // 静稳 60 ms 后再恢复，避免速度在零点附近反复开关大增益。
            const double recovery = stamp - pinch_moving_ns_[f] < 60'000'000 ? 0. : elapsed / .22;
            pinch_reduction_[f] += std::clamp(reduction - pinch_reduction_[f], -recovery, 10. * elapsed);
        }
    }
    for (int f = 0; f < 5; ++f) response.gain[f] = 1. - pinch_reduction_[f];
    return response;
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
        (stabilize_pinch_ && !finite(pose.points_m)) || !finite(jac_reference))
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
    const bool small_gap = flexion_.small_gap_current();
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
    FlexionSample<20> flexion_sample{effective_fraction};
    if (geometry) flexion_.begin_frame(hand.received_ns, glove.oldest_ns, now, has_velocity);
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
                const bool continuous = !small_gap || (has_velocity && hand_dt <= max_gap_);
                if (continuous && std::abs(corrected) <= anti_rebound_.baseline_max_load && spd < 0.25 && err < 0.035) {
                    const int n = ++baseline_count_[i];
                    baseline_[i] += (corrected - baseline_[i]) / static_cast<double>(n);
                } else {
                    // 启动已有负载或运动时，只保留基础反馈。下次静止时重新连续采集空载。
                    if (small_gap) {
                        baseline_count_[i] = 0;
                        baseline_[i] = 0.;
                    } else {
                        baseline_count_[i] = anti_rebound_.baseline_frames;
                    }
                }
            }
            const double raw_base = is_sim_source ? 0. : baseline_[i];
            const double load_used = remove_load_bias(filtered_[i], raw_base);
            const double live = remove_load_bias(corrected, raw_base);
            flexion_sample.observe(i, live, load_used, target[i] - hand.position_rad[i]);
            flexion_sample.baseline[i] = raw_base;
            flexion_sample.baseline_pending[i] = small_gap && anti_rebound_.auto_baseline &&
                                                 baseline_count_[i] < anti_rebound_.baseline_frames;
            const double min_db = is_sim_source ? std::min(0.012, anti_rebound_.deadband_min_load)
                                                : anti_rebound_.deadband_min_load;
            const double max_db = std::min(0.55 * reference_[i], std::max(min_db, anti_rebound_.deadband_max_load));
            double db = std::clamp(anti_rebound_.deadband_fraction * reference_[i], min_db, max_db);
            if (flexion_.enabled() && is_sim_source && i >= 4 && i % 4 == 0)
                db = flexion_.mcp_deadband_nm(db, load_used, flexion_sample.error[i], velocity[i]);
            flexion_sample.deadband[i] = db;
            const double span = std::max(1e-6, reference_[i] - db);
            // 建力仍经低通；松手时用同向瞬时值限制基础反射，避免滤波尾值拖住手指。
            const double reflected = small_gap ? flexion_sample.load[i] : load_used;
            const double raw_mag = std::max(0.0, std::abs(reflected) - db) / span;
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
    const auto pinch = stabilize_pinch_ && geometry ? pinch_response(glove, pose, now) : PinchResponse{};
    for (std::size_t row = 0; row < G; ++row) {
        const bool thumb = stabilize_pinch_ && row < 4;
        const int row_finger = glove_finger_index<G>(row);
        const double pinch_scale = row_finger >= 0 ? pinch.gain[row_finger] : 1.;
        const double proximity = row_finger >= 0 ? pinch.near[row_finger] : 0.;
        double projected = 0;
        double press_speed = 0.0;
        double retreat_speed = 0.0;
        if (geometry) {
            if (linear_) {
                double capacity = 0;
                double capacity_sq = 0;
                for (int col = 0; col < 20; ++col) {
                    if (use_anti_rebound && anti_rebound_.finger_local_projection &&
                        row_finger >= 0 && wuji_finger_index(col) != row_finger) {
                        continue;
                    }
                    const double p_rc = projection(row, col);
                    capacity += std::abs(p_rc);
                    capacity_sq += p_rc * p_rc;
                    // 每指 S2 为侧摆，仅增强同指侧向负载，保留原雅可比和屈伸交叉项。
                    double fraction = effective_fraction[col];
                    if constexpr (G == 16) {
                        if (use_anti_rebound && row >= 12 && col == 4 * row_finger + 1)
                            fraction *= anti_rebound_.abduction_load_gain;
                    }
                    projected += p_rc * fraction;
                }
                if (use_anti_rebound) {
                    const double raw_cap_norm = anti_rebound_.l2_capacity_norm ? std::sqrt(capacity_sq) : capacity;
                    const double denom = std::max(raw_cap_norm, std::max(1e-6, anti_rebound_.capacity_floor));
                    const double net = projected;
                    projected = raw_cap_norm > 1e-8
                        ? -gain_ * hardness_ * motor_gain_[row] * base_cap_[row] * std::clamp(projected / denom, -1., 1.)
                        : 0.0;
                    projected = std::clamp(projected, -base_cap_[row], base_cap_[row]);
                    if constexpr (G == 16) {
                        const double travel = projected < 0. ? pose.motor_rad[row] - lower_[row]
                                                            : upper_[row] - pose.motor_rad[row];
                        // 另一指正与拇指对指时，远指的保持电流不能推高侧摆档位。
                        // 对指保护仍在减力时同样保留原档，恢复后才允许进入高档。
                        const double side_weight = std::min(1. - pinch.near[0] + proximity,
                                                            (pinch_scale - .85) / .15);
                        projected = flexion_.apply(row, projected, net, projection.row(row).data(), flexion_sample,
                                                   velocity, gain_ * motor_gain_[row], hardness_, base_cap_[row],
                                                   travel, cap_[row], side_weight);
                    }
                    if (std::abs(projected) > 1e-6) {
                        const double s_r = (projected > 0.0) ? 1.0 : -1.0;
                        const double dq = std::clamp(glove_vel_[row], -4.0, 4.0);
                        retreat_speed = std::max(0.0, s_r * dq);
                        press_speed = std::max(0.0, -s_r * dq);
                        const double load_blend = std::clamp(std::abs(projected) / (0.22 * base_cap_[row] + 1e-6), 0.0, 1.0);
                        const double b_soft = (press_speed > 0.0) ? anti_rebound_.press_damping_nm_s_per_rad
                                                                  : anti_rebound_.retreat_damping_nm_s_per_rad;
                        double damped = projected - load_blend * b_soft * dq;
                        if (anti_rebound_.retreat_speed_scale_rad_s > 1e-6) {
                            damped /= (1.0 + retreat_speed / anti_rebound_.retreat_speed_scale_rad_s);
                        }
                        projected = (damped * projected > 0.0) ? damped : 0.0;
                        if (thumb) {
                            // 不让回退速度在 0.12 rad/s 附近来回切换整段反力。
                            const double fade = std::clamp((retreat_speed - .08) / .27, 0., 1.);
                            projected *= 1. - fade * fade * (3. - 2. * fade);
                        }
                    }
                } else {
                    projected = capacity > 0 ? -gain_ * cap_[row] * std::clamp(projected / capacity, -1., 1.) : 0;
                }
            } else {
                for (int col = 0; col < 20; ++col)
                    projected += gain_ * reflection_ * projection(row, col) * out.virtual_hand_nm[col];
            }
        }
        projected *= pinch_scale;
        if (!std::isfinite(projected)) stop();
        out.projected_motor_nm[row] = projected;
        double wanted = std::clamp(projected * ramp, -cap_[row], cap_[row]);
        if (!geometry) {
            wanted = 0;
        } else if (use_anti_rebound) {
            if (history_[row] * wanted < 0.0) {
                wanted = 0.0;
            } else if (std::abs(wanted) >= std::abs(history_[row])) {
                // 近距离压入取消随速度加快的爬升倍率，限制瞬态建力而不限制卸力。
                const double fast = 1. + std::clamp(press_speed / .6, 0., 1.5);
                const double rise_rate = slew_[row] * (fast + proximity * (.50 - fast));
                wanted = std::copysign(std::min(std::abs(wanted), std::abs(history_[row]) + rise_rate * flexion_.rise_dt(row, history_dt)), wanted);
                if (anti_rebound_.output_filter_hz > 0.0 && history_dt > 0.0) {
                    const double out_a = -std::expm1(-full_turn * anti_rebound_.output_filter_hz * history_dt);
                    wanted = history_[row] + out_a * (wanted - history_[row]);
                }
            } else {
                const double fall_rate = slew_[row] * std::max(1.0, anti_rebound_.unload_slew_multiplier);
                const double decayed = std::max(0.0, std::abs(history_[row]) - fall_rate * history_dt);
                if ((thumb && retreat_speed > .08) || pinch_scale < 1.) {
                    // 已按方向和速度连续减力，直接采用减小后的值，不再叠加历史下限或强制清零。
                    if (std::abs(wanted) < 1e-4) wanted = 0.;
                } else if (retreat_speed > 0.12 || std::abs(wanted) < 1e-4) {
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
        if (small_gap) {
            // 基础反射、增强与运动阻尼合并后也遵循所选硬度，并给 MIT 舍入留半步。
            const double limit = std::max(0., cap_[row] - (1. - hardness_) * ack_cap_[row]);
            wanted = std::clamp(wanted, -limit, limit);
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
