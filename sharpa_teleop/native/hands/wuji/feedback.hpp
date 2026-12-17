#pragma once
#include "common/feedback.hpp"
#include "common/flexion_response.hpp"
#include "encos_driver.hpp"
#include <filesystem>
#include <string>

namespace motorhand::native::wuji {
inline constexpr const char* current_load_source = "wuji-current";
inline constexpr const char* real_current_limits = "real_current_glove_limits";
inline constexpr const char* sim_contact_load_source = "wuji-mujoco-contact-joint-torque";

struct LinearAntiReboundConfig {
    bool enabled = false;
    bool auto_baseline = true;
    int baseline_frames = 8;
    double baseline_max_load = 0.12;
    double deadband_fraction = 0.035;
    double deadband_min_load = 0.04;
    double deadband_max_load = 0.50;
    double onset_span_fraction = 0.05;
    double reverse_brake_off_rad = -0.018;
    double reverse_brake_on_rad = -0.003;
    double free_speed_start_rad_s = 1.20;
    double free_speed_end_rad_s = 2.40;
    double free_speed_load_exempt = 0.28;
    double capacity_floor = 0.65;
    bool finger_local_projection = false;
    double abduction_load_gain = 1.0;
    bool l2_capacity_norm = false;
    double zero_limit_margin_rad = 0.0;
    double glove_velocity_filter_hz = 20.0;
    double press_damping_nm_s_per_rad = 0.90;
    double retreat_damping_nm_s_per_rad = 0.65;
    double retreat_speed_scale_rad_s = 0.35;
    double unload_slew_multiplier = 5.5;
    double output_filter_hz = 30.0;
    double local_kd_max = 0.36;
    double local_kd_full_nm = 0.90;
};

// 并列支持 12-DOF 与 16-DOF 手套；兼容 WujiHand2 真机电流 (A) 与 MuJoCo 仿真接触力矩 (Nm)。
template <std::size_t G = 12>
class FeedbackT final : public HandFeedback<20, G> {
public:
    using VecG = GloveVec<G>;
    FeedbackT(const std::filesystem::path& contact_config_path,
              const std::filesystem::path& linear_config_path,
              bool linear_mode,
              const std::array<EncosMotorCalibration, G>& cal,
              std::string expected_source = current_load_source,
              std::uint64_t startup_delay_ns = 0,
              double hardness = 1.0,
              bool stabilize_pinch = false);
    void set_motor_limits(const VecG&, const VecG&) override;
    void reset(std::uint64_t now_ns) override;
    FeedbackResult<20, G> step(const JointArray<20>&, const HandState<20>&,
                               const GloveFrameT<G>&, const GlovePoseT<G>&,
                               const RetargetJacobian<20, G>&, const VecG&,
                               std::uint64_t, std::uint64_t) override;
    void acknowledge_torque(const VecG&) override;

private:
    void clear_axis(int);
    void clear_contact();
    struct ThumbMotion {
        double extreme{};
        int direction{};
        std::uint64_t stamp{}, last_turn{};
    };
    std::array<ThumbMotion, 4> thumb_motion_{};
    std::uint64_t vibration_ns_{};
    bool stabilize_pinch_{};
    struct PinchResponse {
        std::array<double, 5> near{}, gain{1., 1., 1., 1., 1.};
    };
    std::array<double, 4> pinch_distance_{}, pinch_micromotion_{};
    std::array<double, 5> pinch_reduction_{};
    std::array<std::uint64_t, 5> pinch_moving_ns_{};
    std::uint64_t pinch_stamp_{};
    bool pinch_near_{};
    PinchResponse pinch_response(const GloveFrameT<G>&, const GlovePoseT<G>&, std::uint64_t now);
    JointArray<20> reference_{}, bias_{}, sign_{}, on_{}, off_{}, error_on_{},
        error_off_{}, stalled_{}, stiffness_{}, damping_{}, load_scale_{};
    JointArray<20> filtered_{}, baseline_{}, last_position_{}, last_target_{}, contact_output_{};
    std::array<int, 20> baseline_count_{};
    std::array<bool, 20> contact_{}, candidate_{}, releasing_{};
    std::array<int, 20> direction_{}, candidate_direction_{};
    std::array<std::uint64_t, 20> candidate_ns_{}, release_ns_{};
    VecG base_cap_{}, cap_{}, ack_cap_{}, slew_{}, motor_gain_{}, lower_{}, upper_{}, history_{}, pending_output_{};
    VecG glove_vel_{}, glove_prev_pos_{};
    std::array<std::uint64_t, G> glove_stamp_{};
    LinearAntiReboundConfig anti_rebound_{};
    FlexionResponse flexion_;
    double hardness_{1.0};
    double gain_{}, reflection_{}, ramp_{}, dwell_{}, release_dwell_{},
        filter_hz_{}, feedback_age_{}, jac_age_{}, jac_pose_delta_{},
        opening_deadband_{}, output_filter_hz_{}, max_gap_{}, relative_speed_limit_{};
    std::string expected_source_;
    HandLoadUnit expected_unit_{HandLoadUnit::ampere};
    bool linear_{}, limits_set_{}, reset_set_{}, have_source_{}, have_hand_{},
        pending_{}, geometry_active_{};
    std::uint64_t reset_ns_{}, source_ns_{}, hand_ns_{}, history_ns_{}, pending_ns_{};
    std::uint64_t startup_delay_ns_{}, mode_started_ns_{};
};

using Feedback = FeedbackT<12>;
using Feedback12 = FeedbackT<12>;
using Feedback16 = FeedbackT<16>;
} // namespace motorhand::native::wuji
