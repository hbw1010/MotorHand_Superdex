#pragma once
#include "common/feedback.hpp"
#include "common/flexion_response.hpp"
#include "encos_driver.hpp"
#include "identity.hpp"
#include <filesystem>
namespace motorhand::native::sharpa {
// 仅使用SDK报告关节力矩；偏置/符号是反馈参数，绝不写入设备（并列支持 12-DOF 与 16-DOF 手套）。
struct LinearAntiReboundConfig {
    bool enabled = false;
    bool auto_baseline = true;
    int baseline_frames = 8;
    double baseline_max_load = 0.10;
    double deadband_fraction = 0.035;
    double deadband_min_load = 0.025;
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
    bool thumb_pinch_assist = false;
    double zero_limit_margin_rad = 0.0;
    double glove_velocity_filter_hz = 20.0;
    double press_damping_nm_s_per_rad = 0.90;
    double retreat_damping_nm_s_per_rad = 0.65;
    double retreat_speed_scale_rad_s = 0.35;
    double unload_slew_multiplier = 5.5;
    double output_filter_hz = 30.0;
    double local_kd_max = 0.36;
    double local_kd_full_nm = 0.90;
    double contact_display_fraction = 0.12;
};

struct LinearFrictionCompConfig {
    bool enabled = false;
    double viscous_nm_s_per_rad = 0.06;
    double velocity_scale_rad_s = 0.08;
    double velocity_deadband_rad_s = 0.03;
    double gain = 0.90;
    double contact_fade_load_fraction = 0.06;
    double soft_limit_taper_rad = 0.08;
};

template <std::size_t G = 12>
class FeedbackT final : public HandFeedback<22, G> {
public:
    using VecG = GloveVec<G>;
    FeedbackT(const std::filesystem::path& config_path,
              const std::filesystem::path& wuji_config_dir, bool linear_mode,
              const std::array<EncosMotorCalibration, G>&,
              std::string expected_source = torque_source,
              std::uint64_t startup_delay_ns = 0,
              double hardness = 1.0);
    void set_motor_limits(const VecG&, const VecG&) override;
    void reset(std::uint64_t now_ns) override;
    FeedbackResult<22, G> step(const JointArray<22>&, const HandState<22>&,
                               const GloveFrameT<G>&, const GlovePoseT<G>&,
                               const RetargetJacobian<22, G>&, const VecG&,
                               std::uint64_t, std::uint64_t) override;
    void acknowledge_torque(const VecG&) override;

private:
    void clear_axis(int);
    void clear_contact();
    JointArray<22> reference_{}, bias_{}, sign_{}, on_{}, off_{}, error_on_{},
        error_off_{}, stalled_{}, stiffness_{}, damping_{}, load_scale_{};
    JointArray<22> filtered_{}, baseline_{}, last_position_{}, last_target_{}, contact_output_{};
    std::array<int, 22> baseline_count_{};
    std::array<bool, 22> contact_{}, candidate_{}, releasing_{};
    std::array<int, 22> direction_{}, candidate_direction_{};
    std::array<std::uint64_t, 22> candidate_ns_{}, release_ns_{};
    VecG cap_{}, ack_cap_{}, slew_{}, motor_gain_{}, lower_{}, upper_{}, history_{}, pending_output_{};
    VecG friction_coulomb_model_{}, friction_max_model_{}, contact_history_{}, pending_contact_{};
    VecG glove_vel_{}, glove_prev_pos_{};
    std::array<std::uint64_t, G> glove_stamp_{};
    LinearAntiReboundConfig anti_rebound_{};
    FlexionResponse flexion_;
    LinearFrictionCompConfig friction_comp_{};
    double hardness_{1.0};
    double gain_{}, reflection_{}, ramp_{}, dwell_{}, release_dwell_{},
        filter_hz_{}, feedback_age_{}, jac_age_{}, jac_pose_delta_{},
        opening_deadband_{}, output_filter_hz_{}, max_gap_{}, relative_speed_limit_{};
    std::string expected_source_;
    bool linear_{}, limits_set_{}, reset_set_{}, have_source_{}, have_hand_{},
        pending_{}, geometry_active_{};
    std::uint64_t reset_ns_{}, source_ns_{}, hand_ns_{}, history_ns_{}, pending_ns_{};
    std::uint64_t startup_delay_ns_{}, mode_started_ns_{};
};

using Feedback = FeedbackT<12>;
using Feedback12 = FeedbackT<12>;
using Feedback16 = FeedbackT<16>;
} // namespace motorhand::native::sharpa
