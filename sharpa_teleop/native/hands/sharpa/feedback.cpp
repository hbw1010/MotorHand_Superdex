#include "feedback.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>
namespace motorhand::native::sharpa {
namespace {
using Json = nlohmann::json;
constexpr double half_lsb = encos_mit_torque_half_lsb;
constexpr double full_turn = 6.283185307179586;
template <class T> bool finite(const T& x) {
    for (double v : x) if (!std::isfinite(v)) return false;
    return true;
}
bool fresh(std::uint64_t stamp, std::uint64_t now, double age) {
    return stamp && stamp <= now && (now - stamp) * 1e-9 < age;
}
double number(const Json& j) {
    if (!j.is_number()) throw std::invalid_argument("Sharpa反馈参数必须为数字");
    double x = j.get<double>();
    if (!std::isfinite(x)) throw std::invalid_argument("Sharpa反馈参数必须有限");
    return x;
}
double nonnegative(const Json& j, const char* key) {
    double x = number(j.at(key));
    if (x < 0) throw std::invalid_argument(std::string("Sharpa反馈参数不能为负: ") + key);
    return x;
}
template <std::size_t N>
std::array<double, N> array(const Json& j, const char* key) {
    const auto& a = j.at(key);
    if (!a.is_array() || a.size() != N)
        throw std::invalid_argument(std::string("Sharpa反馈参数维度错误: ") + key);
    std::array<double, N> out;
    for (std::size_t i = 0; i < N; ++i) out[i] = number(a[i]);
    return out;
}
Json read_profile(const std::filesystem::path& path) {
    std::ifstream file(path);
    if (!file) throw std::invalid_argument("无法读取反馈配置: " + path.string());
    return Json::parse(file);
}
JointArray<22> wuji_joint_values(const Json& profile, const char* key) {
    const auto values = array<20>(profile, key);
    constexpr std::array<int, 22> wuji_axis{
        0, 1, 2, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 17, 18, 19};
    JointArray<22> result{};
    for (std::size_t i = 0; i < result.size(); ++i) result[i] = values[wuji_axis[i]];
    return result;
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
int sharpa_finger_index(int col) {
    if (col < 5) return 0;
    if (col < 9) return 1;
    if (col < 13) return 2;
    if (col < 17) return 3;
    return 4;
}
} // namespace

template <std::size_t G>
FeedbackT<G>::FeedbackT(const std::filesystem::path& path,
                        const std::filesystem::path& wuji_config_dir, bool linear,
                        const std::array<EncosMotorCalibration, G>& cal,
                        std::string expected_source, std::uint64_t startup_delay_ns,
                        double hardness)
    : hardness_(std::clamp(hardness, 0.0, 1.0)),
      expected_source_(std::move(expected_source)),
      linear_(linear),
      startup_delay_ns_(startup_delay_ns) {
    if (!std::isfinite(hardness) || hardness < 0.0 || hardness > 1.0)
        throw std::invalid_argument("Sharpa反馈硬度必须在 [0, 1] 范围内");
    if (expected_source_ != torque_source &&
        expected_source_ != "sharpa-mujoco-contact-joint-torque")
        throw std::invalid_argument("Sharpa反馈负载来源不受支持");
    const auto j = read_profile(path);
    if (j.at("schema_version") != 1 || j.at("load_unit") != "newton_metre" ||
        j.at("load_source") != torque_source ||
        j.at("load_reference_source") != "urdf-effort-nominal-normalization" ||
        j.at("estimate_acknowledged") != true)
        throw std::invalid_argument("Sharpa反馈必须明确SDK关节力矩来源与名义估计");
    reference_ = array<22>(j, "joint_load_reference_nm");
    bias_ = array<22>(j, "joint_torque_bias_nm");
    sign_ = array<22>(j, "joint_torque_sign");
    for (int i = 0; i < 22; ++i)
        if (reference_[i] <= 0 || std::abs(sign_[i]) != 1)
            throw std::invalid_argument("Sharpa关节力矩参考值或符号无效");
    const auto motor = linear_ ? j : read_profile(wuji_config_dir / "wuji-max-torque-linear-right.json");
    if (!linear_) {
        const auto contact = read_profile(wuji_config_dir / "wuji-contact-impedance-right.json");
        const auto current_reference = wuji_joint_values(motor, "wuji_max_current_a");
        const auto current_on = wuji_joint_values(contact, "current_on_a");
        const auto current_off = wuji_joint_values(contact, "current_off_a");
        const double load_weight_scale = nonnegative(contact, "load_weight_scale_a");
        error_on_ = wuji_joint_values(contact, "error_on_rad");
        error_off_ = wuji_joint_values(contact, "error_off_rad");
        stalled_ = wuji_joint_values(contact, "stalled_speed_rad_s");
        stiffness_ = wuji_joint_values(contact, "stiffness_nm_per_rad");
        damping_ = wuji_joint_values(contact, "damping_nm_s_per_rad");
        for (int i = 0; i < 22; ++i) {
            if (current_reference[i] <= 0 || current_on[i] <= current_off[i] ||
                current_off[i] < 0 || load_weight_scale <= 0 ||
                error_on_[i] <= error_off_[i] || error_off_[i] < 0 ||
                stalled_[i] <= 0 || stiffness_[i] <= 0 || damping_[i] < 0)
                throw std::invalid_argument("Wuji接触配置无法适配Sharpa");
            const double load_reference_ratio = reference_[i] / current_reference[i];
            on_[i] = current_on[i] * load_reference_ratio;
            off_[i] = current_off[i] * load_reference_ratio;
            load_scale_[i] = load_weight_scale * load_reference_ratio;
            if (!std::isfinite(on_[i]) || !std::isfinite(off_[i]) ||
                !std::isfinite(load_scale_[i]) || load_scale_[i] <= 0)
                throw std::invalid_argument("Wuji接触负载比例无法表示为Sharpa力矩");
        }
        dwell_ = nonnegative(contact, "dwell_s");
        release_dwell_ = nonnegative(contact, "release_dwell_s");
        filter_hz_ = nonnegative(contact, "current_filter_hz");
        output_filter_hz_ = nonnegative(contact, "output_filter_hz");
        max_gap_ = nonnegative(contact, "max_sample_gap_s");
        opening_deadband_ = nonnegative(contact, "opening_speed_deadband_rad_s");
        relative_speed_limit_ = nonnegative(contact, "relative_velocity_limit_rad_s");
        if (dwell_ <= 0 || release_dwell_ <= 0 || output_filter_hz_ <= 0 ||
            max_gap_ <= 0 || opening_deadband_ >= relative_speed_limit_)
            throw std::invalid_argument("Wuji接触时间或速度参数无效");
    } else {
        filter_hz_ = nonnegative(j, "torque_filter_hz");
        if (j.contains("anti_rebound") && j.at("anti_rebound").is_object()) {
            const auto& ar = j.at("anti_rebound");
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
            if (ar.contains("abduction_load_gain"))
                anti_rebound_.abduction_load_gain = nonnegative(ar, "abduction_load_gain");
            anti_rebound_.l2_capacity_norm = ar.value("l2_capacity_norm", anti_rebound_.l2_capacity_norm);
            anti_rebound_.thumb_pinch_assist = ar.value("thumb_pinch_assist", anti_rebound_.thumb_pinch_assist);
            anti_rebound_.zero_limit_margin_rad = std::clamp(ar.value("zero_limit_margin_rad", anti_rebound_.zero_limit_margin_rad), 0.0, 0.45);
            anti_rebound_.glove_velocity_filter_hz = ar.value("glove_velocity_filter_hz", anti_rebound_.glove_velocity_filter_hz);
            anti_rebound_.press_damping_nm_s_per_rad = ar.value("press_damping_nm_s_per_rad", anti_rebound_.press_damping_nm_s_per_rad);
            anti_rebound_.retreat_damping_nm_s_per_rad = ar.value("retreat_damping_nm_s_per_rad", anti_rebound_.retreat_damping_nm_s_per_rad);
            anti_rebound_.retreat_speed_scale_rad_s = ar.value("retreat_speed_scale_rad_s", anti_rebound_.retreat_speed_scale_rad_s);
            anti_rebound_.unload_slew_multiplier = ar.value("unload_slew_multiplier", anti_rebound_.unload_slew_multiplier);
            anti_rebound_.output_filter_hz = ar.value("output_filter_hz", anti_rebound_.output_filter_hz);
            anti_rebound_.local_kd_max = std::clamp(ar.value("local_kd_max", anti_rebound_.local_kd_max), 0.0, 0.8);
            anti_rebound_.local_kd_full_nm = std::max(0.1, ar.value("local_kd_full_nm", anti_rebound_.local_kd_full_nm));
            anti_rebound_.contact_display_fraction = std::clamp(
                ar.value("contact_display_fraction", anti_rebound_.contact_display_fraction), 0.02, 0.50);
        }
    }
    VecG raw_fric_coulomb{};
    VecG raw_fric_max{};
    if (linear_ && j.contains("friction_comp") && j.at("friction_comp").is_object()) {
        const auto& fc = j.at("friction_comp");
        friction_comp_.enabled = fc.value("enabled", false);
        friction_comp_.viscous_nm_s_per_rad = std::max(0.0, fc.value("viscous_nm_s_per_rad", friction_comp_.viscous_nm_s_per_rad));
        friction_comp_.velocity_scale_rad_s = std::max(1e-3, fc.value("velocity_scale_rad_s", friction_comp_.velocity_scale_rad_s));
        friction_comp_.velocity_deadband_rad_s = std::max(0.0, fc.value("velocity_deadband_rad_s", friction_comp_.velocity_deadband_rad_s));
        friction_comp_.gain = std::clamp(fc.value("gain", friction_comp_.gain), 0.0, 2.0);
        friction_comp_.contact_fade_load_fraction = std::max(1e-3, fc.value("contact_fade_load_fraction", friction_comp_.contact_fade_load_fraction));
        friction_comp_.soft_limit_taper_rad = std::clamp(fc.value("soft_limit_taper_rad", friction_comp_.soft_limit_taper_rad), 0.0, 0.35);
        if (fc.contains("coulomb_nm")) {
            raw_fric_coulomb = array<G>(fc, "coulomb_nm");
            for (double v : raw_fric_coulomb)
                if (v < 0.0) throw std::invalid_argument("Sharpa摩擦补偿 coulomb_nm 不能为负");
        }
        if (fc.contains("max_nm")) {
            if (fc.at("max_nm").is_array()) {
                raw_fric_max = array<G>(fc, "max_nm");
            } else {
                raw_fric_max.fill(nonnegative(fc, "max_nm"));
            }
            for (double v : raw_fric_max)
                if (v < 0.0) throw std::invalid_argument("Sharpa摩擦补偿 max_nm 不能为负");
        } else {
            raw_fric_max.fill(0.8);
        }
    }
    const auto& slew_src = (j.contains("max_torque_slew_nm_s") && j.at("max_torque_slew_nm_s").is_array() &&
                            j.at("max_torque_slew_nm_s").size() == G) ? j : motor;
    gain_ = nonnegative(motor, "gain");
    reflection_ = nonnegative(j, "reflection_gain");
    ramp_ = nonnegative(motor, "ramp_duration_s");
    feedback_age_ = j.contains("feedback_max_age_s") ? nonnegative(j, "feedback_max_age_s")
                                                     : nonnegative(motor, "feedback_max_age_s");
    jac_age_ = nonnegative(motor, "jacobian_max_age_s");
    jac_pose_delta_ = nonnegative(motor, "jacobian_max_pose_delta_rad");
    if (gain_ <= 0 || gain_ > 1 || reflection_ <= 0 || reflection_ > 10 ||
        ramp_ <= 0 || filter_hz_ <= 0 ||
        feedback_age_ <= 0 || feedback_age_ > .45 || jac_age_ <= 0 ||
        jac_pose_delta_ <= 0)
        throw std::invalid_argument("Sharpa反馈公共参数无效");
    if constexpr (G == 16) {
        if (linear_ && anti_rebound_.enabled)
            flexion_.configure(motor, expected_source_ == torque_source ? FlexionResponse::Source::torque
                                                                       : FlexionResponse::Source::simulation);
    }
    const auto raw_cap = array<G>(j, "glove_max_output_torque_nm");
    const auto raw_slew = array<G>(slew_src, "max_torque_slew_nm_s");
    VecG raw_motor_gain{};
    raw_motor_gain.fill(1.0);
    if (j.contains("motor_gain")) {
        raw_motor_gain = array<G>(j, "motor_gain");
    }
    std::array<bool, G> used{};
    for (std::size_t model = 0; model < G; ++model) {
        const auto& c = cal[model];
        int raw = c.raw_motor_id - 1;
        double factor = std::abs(c.sign * c.scale);
        if (raw < 0 || raw >= static_cast<int>(G) || used[raw] || !std::isfinite(factor) ||
            factor <= 0 || !c.has_torque_limit ||
            !std::isfinite(c.raw_torque_limit_nm) || raw_cap[raw] <= half_lsb ||
            raw_cap[raw] > 20.0 || raw_cap[raw] > c.raw_torque_limit_nm + 1e-12 ||
            raw_slew[raw] <= 0 || raw_motor_gain[raw] <= 0 || raw_motor_gain[raw] > 4.0)
            throw std::invalid_argument("Sharpa反馈Encos绑定/限额无效");
        used[raw] = true;
        cap_[model] = std::nextafter(raw_cap[raw] - half_lsb, 0.) / factor;
        ack_cap_[model] = raw_cap[raw] / factor;
        slew_[model] = raw_slew[raw] / factor;
        motor_gain_[model] = raw_motor_gain[raw];
        if constexpr (G == 16) {
            if (model >= 12 && anti_rebound_.enabled &&
                (anti_rebound_.abduction_load_gain <= 0. ||
                 motor_gain_[model] * anti_rebound_.abduction_load_gain > 4.))
                throw std::invalid_argument("Sharpa 侧摆合成增益需大于 0 且不超过 4");
        }
        friction_coulomb_model_[model] = raw_fric_coulomb[raw] / factor;
        friction_max_model_[model] = std::min(cap_[model], raw_fric_max[raw] / factor);
        if (!std::isfinite(cap_[model]) || !std::isfinite(ack_cap_[model]) ||
            !std::isfinite(slew_[model]))
            throw std::invalid_argument("Sharpa反馈传动比例产生非法限额");
    }
}
template <std::size_t G>
void FeedbackT<G>::set_motor_limits(const VecG& lo, const VecG& hi) {
    if (!finite(lo) || !finite(hi))
        throw std::invalid_argument("Sharpa反馈电机限位必须有限");
    for (std::size_t i = 0; i < G; ++i)
        if (lo[i] >= hi[i]) throw std::invalid_argument("Sharpa反馈电机限位无效");
    lower_ = lo;
    upper_ = hi;
    limits_set_ = true;
}
template <std::size_t G>
void FeedbackT<G>::clear_contact() {
    flexion_.reset();
    for (int i = 0; i < 22; ++i) clear_axis(i);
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
    contact_history_ = {};
    pending_contact_ = {};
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
FeedbackResult<22, G> FeedbackT<G>::step(const JointArray<22>& target, const HandState<22>& hand,
                                         const GloveFrameT<G>& glove, const GlovePoseT<G>& pose,
                                         const RetargetJacobian<22, G>& jac, const VecG& jac_reference,
                                         std::uint64_t jac_ns, std::uint64_t now) {
    auto stop = [&]() {
        clear_contact();
        pending_ = false;
        throw std::runtime_error("Sharpa力反馈缺少新鲜完整SDK关节力矩Nm或有效几何");
    };
    if (!reset_set_ || !limits_set_ || now < reset_ns_ || now < history_ns_ ||
        !hand.connected || hand.fault || !hand.has_load ||
        hand.load_unit != HandLoadUnit::newton_metre ||
        hand.load_source != expected_source_ ||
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
    using Mat22 = Eigen::Matrix<double, 22, G, Eigen::RowMajor>;
    using Projection = Eigen::Matrix<double, G, 22, Eigen::RowMajor>;
    const Eigen::Map<const MatG> motor(pose.motor_jacobian.data());
    const Eigen::Map<const Mat22> retarget(jac.data());
    Eigen::FullPivLU<MatG> lu(motor.transpose());
    if (!lu.isInvertible() || lu.rcond() < 1e-8) stop();
    const Projection projection = lu.solve(retarget.transpose());
    if (!projection.allFinite() || retarget.norm() < 1e-8) geometry = false;
    FeedbackResult<22, G> out;
    out.linear = linear_;
    out.active = geometry;
    out.reflection_gain = gain_ * reflection_;
    out.projection_load = hand.load;
    out.projection_received_ns = hand.received_ns;
    std::copy_n(projection.data(), 22 * G, out.hand_to_motor.begin());
    if (!linear_ && have_source_ && (source - source_ns_) * 1e-9 > max_gap_) {
        clear_contact();
        have_source_ = have_hand_ = false;
    }
    const bool new_hand = !have_hand_ || hand.received_ns > hand_ns_,
               new_frame = !have_source_ || source > source_ns_;
    const double dt = have_source_ ? (source - source_ns_) * 1e-9 : 0,
                 hand_dt = have_hand_ ? (hand.received_ns - hand_ns_) * 1e-9 : 0;
    JointArray<22> velocity = hand.velocity_rad_s;
    bool has_velocity = hand.has_velocity;
    if (!has_velocity && new_frame && have_hand_ && hand_dt > 0) {
        has_velocity = true;
        for (int i = 0; i < 22; ++i)
            velocity[i] = (hand.position_rad[i] - last_position_[i]) / hand_dt;
    }
    if (!geometry) clear_contact();
    const bool use_anti_rebound = linear_ && anti_rebound_.enabled;
    const bool track_glove_vel = linear_ && (anti_rebound_.enabled || friction_comp_.enabled);
    const bool is_sim_source = (expected_source_ != torque_source);
    if (track_glove_vel) {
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
    JointArray<22> effective_fraction{};
    FlexionSample<22> flexion_sample{effective_fraction};
    if (geometry) flexion_.begin_frame(hand.received_ns, glove.oldest_ns, now, has_velocity);
    JointArray<22> raw_load_mag{}, lateral_fraction{};
    const double load_alpha = -std::expm1(-full_turn * filter_hz_ * (linear_ ? hand_dt : dt));
    const double output_alpha = -std::expm1(-full_turn * output_filter_hz_ * dt);
    for (int i = 0; i < 22; ++i) {
        if (!hand.online[i] || !hand.enabled[i]) stop();
        double corrected = (hand.load[i] - bias_[i]) * sign_[i];
        if (!std::isfinite(corrected)) stop();
        if (use_anti_rebound && geometry && anti_rebound_.auto_baseline && !is_sim_source && new_hand) {
            const double spd = has_velocity ? std::abs(velocity[i]) : 0.0;
            const double err = std::abs(target[i] - hand.position_rad[i]);
            if (baseline_count_[i] < anti_rebound_.baseline_frames) {
                if (std::abs(corrected) <= anti_rebound_.baseline_max_load && spd < 0.20 && err < 0.030) {
                    const int n = ++baseline_count_[i];
                    baseline_[i] += (corrected - baseline_[i]) / static_cast<double>(n);
                } else {
                    baseline_count_[i] = anti_rebound_.baseline_frames;
                }
            } else if (hand_dt > 0.0 && std::abs(corrected) < std::abs(baseline_[i]) &&
                       spd < 0.06 && err < 0.018) {
                const double b_alpha = -std::expm1(-full_turn * 0.6 * hand_dt);
                baseline_[i] += b_alpha * (corrected - baseline_[i]);
            }
        }
        const bool shape_mcp = flexion_.enabled() && (i == 5 || i == 9 || i == 13 || i == 18);
        double sample_for_filter = corrected;
        if (use_anti_rebound && has_velocity &&
            anti_rebound_.free_speed_end_rad_s > anti_rebound_.free_speed_start_rad_s) {
            const double raw_base_pre = is_sim_source ? 0.0 : baseline_[i];
            const double delta_pre = remove_load_bias(corrected, raw_base_pre);
            const double eff_base_pre = corrected - delta_pre;
            const double s_pre = (delta_pre >= 0.0) ? 1.0 : -1.0;
            const double min_db_pre = is_sim_source ? std::min(0.012, anti_rebound_.deadband_min_load)
                                                    : anti_rebound_.deadband_min_load;
            const double max_db_pre = std::min(0.55 * reference_[i], std::max(min_db_pre, anti_rebound_.deadband_max_load));
            const double db_pre = std::clamp(anti_rebound_.deadband_fraction * reference_[i], min_db_pre, max_db_pre);
            const double raw_mag_pre = std::max(0.0, std::abs(delta_pre) - db_pre) / std::max(1e-6, reference_[i] - db_pre);
            const double along_v_pre = s_pre * velocity[i];
            if (shape_mcp) {
                sample_for_filter = eff_base_pre + delta_pre * FlexionResponse::moving_weight(along_v_pre, delta_pre);
            } else if (along_v_pre > anti_rebound_.free_speed_start_rad_s &&
                raw_mag_pre < anti_rebound_.free_speed_load_exempt) {
                const double denom = anti_rebound_.free_speed_end_rad_s - anti_rebound_.free_speed_start_rad_s;
                const double u_v = std::clamp((along_v_pre - anti_rebound_.free_speed_start_rad_s) / denom, 0.0, 1.0);
                const double speed_cut = u_v * u_v * (3.0 - 2.0 * u_v);
                const double load_keep = (anti_rebound_.free_speed_load_exempt <= 1.0)
                    ? std::clamp(raw_mag_pre / std::max(1e-6, anti_rebound_.free_speed_load_exempt), 0.0, 1.0)
                    : 0.0;
                const double w_pre = 1.0 - speed_cut * (1.0 - load_keep);
                sample_for_filter = eff_base_pre + delta_pre * w_pre;
            }
        }
        if (linear_ ? new_hand : new_frame) {
            const double sample = linear_ ? sample_for_filter : std::abs(corrected);
            const bool initialized = linear_ ? have_hand_ : have_source_;
            filtered_[i] = initialized ? filtered_[i] + load_alpha * (sample - filtered_[i]) : sample;
        }
        out.filtered_load[i] = filtered_[i];
        if (use_anti_rebound) {
            // 零边界静偏置扣除：静置回归 0.000 时绝不反向扣出幽灵负载，同时完整扣除真实常值偏置。
            const double raw_base = is_sim_source ? 0.0 : baseline_[i];
            const double load_used = remove_load_bias(filtered_[i], raw_base);
            const double live = remove_load_bias(corrected, raw_base);
            flexion_sample.observe(i, live, load_used, target[i] - hand.position_rad[i]);
            const double min_db = is_sim_source ? std::min(0.012, anti_rebound_.deadband_min_load)
                                                : anti_rebound_.deadband_min_load;
            const double max_db = std::min(0.55 * reference_[i], std::max(min_db, anti_rebound_.deadband_max_load));
            double db = std::clamp(anti_rebound_.deadband_fraction * reference_[i], min_db, max_db);
            if (shape_mcp)
                db = flexion_.mcp_deadband_nm(db, load_used, flexion_sample.error[i], velocity[i]);
            flexion_sample.deadband[i] = db;
            const double span = std::max(1e-6, reference_[i] - db);
            const double raw_mag = std::max(0.0, std::abs(load_used) - db) / span;
            const double u_on = anti_rebound_.onset_span_fraction > 1e-6
                ? std::clamp(raw_mag / anti_rebound_.onset_span_fraction, 0.0, 1.0)
                : (raw_mag > 0.0 ? 1.0 : 0.0);
            const double onset = u_on * u_on * (3.0 - 2.0 * u_on);
            double eff = std::copysign(std::min(1.0, raw_mag) * onset, load_used);

            // 仅剔除目标角大幅后退时的“反向追赶制动力矩”（aligned_err < -0.003 ~ -0.018 rad）；
            // 柔性物体压缩（target ≈ pos，aligned_err ≈ 0）与人手静止被动受推均保持 w_brake = 1.0 完整直通！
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

            // 仅对空载极高速甩指的小惯性力矩做衰减；真实受载（raw_mag >= free_speed_load_exempt）始终完整保留
            double w_free = 1.0;
            if (has_velocity && anti_rebound_.free_speed_end_rad_s > anti_rebound_.free_speed_start_rad_s &&
                raw_mag < anti_rebound_.free_speed_load_exempt) {
                const double along_v = s_load * velocity[i];
                if (along_v > anti_rebound_.free_speed_start_rad_s) {
                    const double denom = anti_rebound_.free_speed_end_rad_s - anti_rebound_.free_speed_start_rad_s;
                    const double u_v = std::clamp((along_v - anti_rebound_.free_speed_start_rad_s) / denom, 0.0, 1.0);
                    const double speed_cut = u_v * u_v * (3.0 - 2.0 * u_v);
                    const double load_keep = (anti_rebound_.free_speed_load_exempt <= 1.0)
                        ? std::clamp(raw_mag / std::max(1e-6, anti_rebound_.free_speed_load_exempt), 0.0, 1.0)
                        : 0.0;
                    w_free = 1.0 - speed_cut * (1.0 - load_keep);
                }
            }

            // MCP 直接屈伸在滤波前已处理速度。侧摆的交叉项仍保留空挥抑制。
            lateral_fraction[i] = eff * w_brake * w_free;
            eff *= w_brake * (shape_mcp ? 1. : w_free);
            if (anti_rebound_.thumb_pinch_assist && i < 5) {
                if (i == 3) {
                    // 无手套对应自由度的拇指侧摆轴 right_thumb_MCP_AA 在空载对指时易由 w_pad_oppose 扭出内力，抑制其 load_fraction 误亮
                    eff *= 0.20;
                } else {
                    constexpr std::array<double, 5> thumb_lo{-0.1745, -0.3491, -0.5236, -0.3491, 0.0};
                    constexpr std::array<double, 5> thumb_hi{ 1.9199,  0.3491,  1.3963,  0.3491, 1.7453};
                    double w_stop = 1.0;
                    if (load_used < 0.0) {
                        const double q_lo = std::min(target[i], hand.position_rad[i]) - thumb_lo[i];
                        if (q_lo <= 0.020) {
                            w_stop = 0.0;
                        } else if (q_lo < 0.095) {
                            const double u_s = (q_lo - 0.020) / (0.095 - 0.020);
                            w_stop = u_s * u_s * (3.0 - 2.0 * u_s);
                        }
                    } else if (i == 1 && load_used > 0.0) {
                        const double q_hi = thumb_hi[1] - std::max(target[1], hand.position_rad[1]);
                        if (q_hi <= 0.018) {
                            w_stop = 0.0;
                        } else if (q_hi < 0.075) {
                            const double u_s = (q_hi - 0.018) / (0.075 - 0.018);
                            w_stop = u_s * u_s * (3.0 - 2.0 * u_s);
                        }
                    }
                    eff *= w_stop;
                }
            }
            raw_load_mag[i] = raw_mag;
            effective_fraction[i] = eff;
            out.load_fraction[i] = eff;
            out.contact[i] = geometry && (std::abs(eff) >= anti_rebound_.contact_display_fraction);
        } else {
            out.load_fraction[i] = std::clamp(corrected / reference_[i], -1., 1.);
            raw_load_mag[i] = std::abs(out.load_fraction[i]);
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
        for (int i = 0; i < 22; ++i)
            out.impedance_contact[i] = geometry && contact_[i] && !releasing_[i] &&
                                       direction_[i] * contact_output_[i] < 0;
    }
    if (new_hand) { hand_ns_ = hand.received_ns; last_position_ = hand.position_rad; have_hand_ = true; }
    if (new_frame) { source_ns_ = source; last_target_ = target; have_source_ = true; }
    if (linear_ && geometry && !geometry_active_) reset_ns_ = now;
    geometry_active_ = geometry;
    const double x = std::clamp((now - reset_ns_) * 1e-9 / ramp_, 0., 1.),
                 ramp = x * x * x * (10 + x * (-15 + 6 * x)),
                 history_dt = (now - history_ns_) * 1e-9;
    for (std::size_t row = 0; row < G; ++row) {
        double projected = 0;
        double press_speed = 0.0;
        double retreat_speed = 0.0;
        if (geometry) {
            if (linear_) {
                double capacity = 0;
                double capacity_sq = 0;
                const int row_finger = glove_finger_index<G>(row);
                for (int col = 0; col < 22; ++col) {
                    if (use_anti_rebound && anti_rebound_.finger_local_projection &&
                        row_finger >= 0 && sharpa_finger_index(col) != row_finger) {
                        continue;
                    }
                    double p_rc = projection(row, col);
                    double load_fraction = effective_fraction[col];
                    if (use_anti_rebound && anti_rebound_.thumb_pinch_assist && row < 4 && col < 5) {
                        // Sharpa 第 4 轴 right_thumb_MCP_AA (col=3) 在 4-DOF 手套拇指上无对应自由度，
                        // 对指区间内主要由 w_pad_oppose 指腹对置约束驱动扭转，抑制其伪雅可比幅值以防反向翻号或稀释容量。
                        if (col == 3) p_rc *= 0.50;
                        // 防止指腹对置约束将 Sharpa 拇指 IP/MCP 压在 0 rad 下限导致数值雅可比整列归零，
                        // 并避免对掌轴 J2 / 屈伸轴 J1 上的鞍状侧摆交叉项抵消正向捏持主阻力。
                        const double flex_closing = std::max(0.0, effective_fraction[0]) +
                                                    std::max(0.0, effective_fraction[2]) +
                                                    std::max(0.0, effective_fraction[4]);
                        if (row == 0) {
                            if (col == 0) p_rc = std::max(p_rc, 0.55);
                            else if (col == 2) p_rc = std::max(p_rc, 0.25);
                            if (flex_closing > 0.05 && col == 1 && p_rc * effective_fraction[col] < 0.0) p_rc *= 0.20;
                        } else if (row == 1) {
                            if (pose.motor_rad[1] > 0.08) {
                                if (col == 0) p_rc = std::max(p_rc, 0.65);
                                else if (col == 2) p_rc = std::max(p_rc, 0.30);
                                else if (col == 4) p_rc = std::max(p_rc, 0.20);
                                if (flex_closing > 0.05 && col == 1 && p_rc * effective_fraction[col] < 0.0) {
                                    p_rc *= 0.20;
                                }
                            }
                        } else if (row == 2) {
                            if (col == 2) p_rc = std::max(p_rc, 0.55);
                            else if (col == 4) p_rc = std::max(p_rc, 0.38);
                        } else if (row == 3) {
                            if (col == 4) p_rc = std::max(p_rc, 0.70);
                            else if (col == 2) p_rc = std::max(p_rc, 0.20);
                        }
                    }
                    if constexpr (G == 16) {
                        if (use_anti_rebound && row >= 12 && row < 16) {
                            load_fraction = lateral_fraction[col];
                            constexpr std::array<int, 4> finger_aa_col{6, 10, 14, 19};
                            const int aa_col = finger_aa_col[row - 12];
                            if (col == aa_col) {
                                // 只增强同指侧摆负载，不改变雅可比归一化、屈伸及小指掌根的权重。
                                load_fraction *= anti_rebound_.abduction_load_gain;
                                if (std::abs(p_rc) > 1e-4) {
                                    p_rc = std::copysign(std::max(std::abs(p_rc), 0.70), p_rc);
                                }
                            } else if (!(row == 15 && col == 17)) {
                                // 抑制同指屈伸轴对侧摆轴 J13-J16 的交叉数值雅可比稀释，让侧摆受力直通侧摆电机
                                p_rc *= 0.25;
                            }
                        }
                    }
                    capacity += std::abs(p_rc);
                    capacity_sq += p_rc * p_rc;
                    projected += p_rc * load_fraction;
                }
                if (use_anti_rebound) {
                    const double raw_cap_norm = anti_rebound_.l2_capacity_norm ? std::sqrt(capacity_sq) : capacity;
                    const double denom = std::max(raw_cap_norm, std::max(1e-6, anti_rebound_.capacity_floor));
                    const double net = projected;
                    projected = raw_cap_norm > 1e-8
                        ? -gain_ * hardness_ * motor_gain_[row] * cap_[row] * std::clamp(projected / denom, -1., 1.)
                        : 0.0;
                    projected = std::clamp(projected, -cap_[row], cap_[row]);
                    if constexpr (G == 16) {
                        projected = flexion_.apply(row, projected, net, projection.row(row).data(), flexion_sample,
                                                   velocity, gain_ * motor_gain_[row], hardness_, cap_[row]);
                    }
                    if (std::abs(projected) > 1e-6) {
                        const double s_r = (projected > 0.0) ? 1.0 : -1.0;
                        const double dq = std::clamp(glove_vel_[row], -4.0, 4.0);
                        retreat_speed = std::max(0.0, s_r * dq);
                        press_speed = std::max(0.0, -s_r * dq);
                        const double load_blend = std::clamp(std::abs(projected) / (0.22 * cap_[row] + 1e-6), 0.0, 1.0);
                        const double b_soft = (press_speed > 0.0) ? anti_rebound_.press_damping_nm_s_per_rad
                                                                  : anti_rebound_.retreat_damping_nm_s_per_rad;
                        double damped = projected - load_blend * b_soft * dq;
                        // 速度无源性抑制：缓慢松开柔性海绵时保留连续弹性推力，仅在高速被弹退时耗散正功率回弹
                        if (anti_rebound_.retreat_speed_scale_rad_s > 1e-6) {
                            damped /= (1.0 + retreat_speed / anti_rebound_.retreat_speed_scale_rad_s);
                        }
                        projected = (damped * projected > 0.0) ? damped : 0.0;
                    }
                } else {
                    projected = capacity > 0 ? -gain_ * cap_[row] * std::clamp(projected / capacity, -1., 1.) : 0;
                }
            } else {
                for (int col = 0; col < 22; ++col)
                    projected += gain_ * reflection_ * projection(row, col) * out.virtual_hand_nm[col];
            }
        }
        if (!std::isfinite(projected)) stop();
        out.projected_motor_nm[row] = projected;
        const double prev_contact = contact_history_[row];
        double contact_wanted = std::clamp(projected * ramp, -cap_[row], cap_[row]);
        if (!geometry) {
            contact_wanted = 0;
        } else if (use_anti_rebound) {
            if (prev_contact * contact_wanted < 0.0) {
                contact_wanted = 0.0;
            } else if (std::abs(contact_wanted) >= std::abs(prev_contact)) {
                const double rise_rate = slew_[row] * (1.0 + std::clamp(press_speed / 0.6, 0.0, 1.5));
                contact_wanted = std::copysign(std::min(std::abs(contact_wanted), std::abs(prev_contact) + rise_rate * flexion_.rise_dt(row, history_dt)), contact_wanted);
                if (anti_rebound_.output_filter_hz > 0.0 && history_dt > 0.0) {
                    const double out_a = -std::expm1(-full_turn * anti_rebound_.output_filter_hz * history_dt);
                    contact_wanted = prev_contact + out_a * (contact_wanted - prev_contact);
                }
            } else {
                const double fall_rate = slew_[row] * std::max(1.0, anti_rebound_.unload_slew_multiplier);
                const double decayed = std::max(0.0, std::abs(prev_contact) - fall_rate * history_dt);
                if (retreat_speed > 0.12 || std::abs(contact_wanted) < 1e-4) {
                    contact_wanted = (std::abs(contact_wanted) < 1e-4 && retreat_speed > 0.05)
                        ? 0.0
                        : std::copysign(std::min(std::abs(contact_wanted), decayed), prev_contact);
                } else {
                    contact_wanted = std::copysign(std::max(std::abs(contact_wanted), decayed), prev_contact);
                }
            }
        } else if (linear_) {
            contact_wanted = std::clamp(contact_wanted, prev_contact - slew_[row] * history_dt,
                                        prev_contact + slew_[row] * history_dt);
        } else if (prev_contact * contact_wanted < 0) {
            contact_wanted = 0;
        } else {
            contact_wanted = std::copysign(std::min(std::abs(contact_wanted), std::abs(prev_contact) + slew_[row] * history_dt), contact_wanted);
        }
        const double lo_margin = (use_anti_rebound && std::abs(lower_[row]) < 0.02)
            ? anti_rebound_.zero_limit_margin_rad : 0.0;
        const double hi_margin = (use_anti_rebound && std::abs(upper_[row]) < 0.02)
            ? anti_rebound_.zero_limit_margin_rad : 0.0;
        const double eff_lo = lower_[row] - lo_margin;
        const double eff_hi = upper_[row] + hi_margin;
        if (contact_wanted < 0.0) {
            if (pose.motor_rad[row] <= eff_lo) {
                contact_wanted = 0.0;
            } else if (lo_margin > 1e-6 && pose.motor_rad[row] < eff_lo + 0.35 * lo_margin) {
                const double u = (pose.motor_rad[row] - eff_lo) / (0.35 * lo_margin);
                contact_wanted *= u * u * (3.0 - 2.0 * u);
            }
        } else if (contact_wanted > 0.0) {
            if (pose.motor_rad[row] >= eff_hi) {
                contact_wanted = 0.0;
            } else if (hi_margin > 1e-6 && pose.motor_rad[row] > eff_hi - 0.35 * hi_margin) {
                const double u = (eff_hi - pose.motor_rad[row]) / (0.35 * hi_margin);
                contact_wanted *= u * u * (3.0 - 2.0 * u);
            }
        }
        if (use_anti_rebound && std::abs(contact_wanted) > 0.03 && anti_rebound_.local_kd_max > 0.0) {
            const double load_ratio = std::clamp(std::abs(contact_wanted) / anti_rebound_.local_kd_full_nm, 0.0, 1.0);
            const double excess_retreat = std::max(0.0, retreat_speed - 0.7);
            const double kd_fade = 1.0 / (1.0 + excess_retreat / 0.45);
            out.model_motor_kd[row] = anti_rebound_.local_kd_max * load_ratio * kd_fade;
        } else {
            out.model_motor_kd[row] = 0.0;
        }

        // 自由空间摩擦力前馈补偿：仅在无接触/无卸力瞬态时顺着手指速度方向轻度助推，一进入接触即平滑切零。
        double fric_wanted = 0.0;
        if (geometry && linear_ && friction_comp_.enabled &&
            std::abs(contact_wanted) <= 1e-4 && std::abs(prev_contact) <= 1e-4) {
            double finger_raw_peak = 0.0;
            const int row_finger = glove_finger_index<G>(row);
            for (int col = 0; col < 22; ++col) {
                const bool same_finger = (row_finger >= 0)
                    ? (sharpa_finger_index(col) == row_finger)
                    : (std::abs(projection(row, col)) > 1e-6);
                if (same_finger) finger_raw_peak = std::max(finger_raw_peak, raw_load_mag[col]);
            }
            const double u_c = std::clamp(finger_raw_peak / friction_comp_.contact_fade_load_fraction, 0.0, 1.0);
            const double w_free_space = 1.0 - u_c * u_c * (3.0 - 2.0 * u_c);
            if (w_free_space > 1e-6) {
                const double dq = std::clamp(glove_vel_[row], -4.0, 4.0);
                const double moving = std::copysign(
                    std::max(0.0, std::abs(dq) - friction_comp_.velocity_deadband_rad_s), dq);
                if (std::abs(moving) > 0.0) {
                    double tau_f = friction_comp_.gain * (
                        friction_coulomb_model_[row] * std::tanh(moving / friction_comp_.velocity_scale_rad_s) +
                        friction_comp_.viscous_nm_s_per_rad * moving);
                    tau_f = std::clamp(tau_f, -friction_max_model_[row], friction_max_model_[row]) * ramp * w_free_space;
                    if (tau_f < 0.0) {
                        if (pose.motor_rad[row] <= lower_[row]) {
                            tau_f = 0.0;
                        } else if (friction_comp_.soft_limit_taper_rad > 1e-6 &&
                                   pose.motor_rad[row] < lower_[row] + friction_comp_.soft_limit_taper_rad) {
                            const double u = (pose.motor_rad[row] - lower_[row]) / friction_comp_.soft_limit_taper_rad;
                            tau_f *= u * u * (3.0 - 2.0 * u);
                        }
                    } else if (tau_f > 0.0) {
                        if (pose.motor_rad[row] >= upper_[row]) {
                            tau_f = 0.0;
                        } else if (friction_comp_.soft_limit_taper_rad > 1e-6 &&
                                   pose.motor_rad[row] > upper_[row] - friction_comp_.soft_limit_taper_rad) {
                            const double u = (upper_[row] - pose.motor_rad[row]) / friction_comp_.soft_limit_taper_rad;
                            tau_f *= u * u * (3.0 - 2.0 * u);
                        }
                    }
                    fric_wanted = tau_f;
                }
            }
        }
        pending_contact_[row] = contact_wanted;
        out.model_contact_nm[row] = contact_wanted;
        out.model_friction_nm[row] = fric_wanted;
        out.model_motor_nm[row] = std::clamp(contact_wanted + fric_wanted, -cap_[row], cap_[row]);
    }
    if (linear_) out.phase = ContactPhase::not_configured;
    else if (!geometry) out.phase = ContactPhase::waiting_geometry;
    else {
        bool contact = false, release = false, candidate = false;
        for (int i = 0; i < 22; ++i) {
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
    if (!pending_ || !finite(actual)) throw std::runtime_error("Sharpa反馈力矩确认无效");
    for (std::size_t i = 0; i < G; ++i)
        if (std::abs(actual[i]) > ack_cap_[i] + 1e-12) throw std::runtime_error("Sharpa反馈确认超过名义限额");
    for (std::size_t i = 0; i < G; ++i) {
        double zero = ack_cap_[i] - cap_[i];
        bool zero_bin = std::abs(std::abs(actual[i]) - zero) < 1e-12 + 1e-9 * zero;
        history_[i] = zero_bin && pending_output_[i] * actual[i] <= 0 ? 0 : std::clamp(actual[i], -cap_[i], cap_[i]);
        contact_history_[i] = (std::abs(pending_contact_[i]) > 1e-6) ? history_[i] : 0.0;
    }
    history_ns_ = pending_ns_;
    pending_ = false;
}

template class FeedbackT<12>;
template class FeedbackT<16>;
} // namespace motorhand::native::sharpa
