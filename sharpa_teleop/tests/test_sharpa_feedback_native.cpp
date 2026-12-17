#include "flexion_cases.hpp"
#include "hands/sharpa/feedback.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace motorhand::native;
using namespace motorhand::native::sharpa;
namespace {
constexpr std::uint64_t stamp = 2'000'000'000;
const std::filesystem::path wuji_config_dir = "config/feedback";
std::array<EncosMotorCalibration, 12> calibration() {
  std::array<EncosMotorCalibration, 12> c{};
  for (int i = 0; i < 12; ++i) {
    c[i].raw_motor_id = 12 - i;
    c[i].sign = -1;
    c[i].scale = 2;
    c[i].raw_torque_limit_nm = 10;
    c[i].has_torque_limit = true;
  }
  return c;
}
struct Input {
  HandState<22> h;
  GloveFrame g;
  GlovePose p;
  RetargetJacobian<22> jac{};
  JointArray<22> target{};
  Vec12 reference{};
  std::uint64_t now = stamp;
  Input() {
    h.connected = true;
    h.enabled.fill(true);
    h.online.fill(true);
    h.has_load = h.has_velocity = true;
    h.load_unit = HandLoadUnit::newton_metre;
    h.load_source = torque_source;
    for (int i = 0; i < 12; ++i)
      p.motor_jacobian[i * 12 + i] = 2;
    jac[21 * 12] = 2;
    fresh();
  }
  void fresh() {
    h.received_ns = g.oldest_ns = now;
    g.received_ns.fill(now);
  }
  FeedbackResult<22> step(Feedback &f) {
    fresh();
    return f.step(target, h, g, p, jac, reference, now, now);
  }
};
template <class F> void rejects(F f) {
  bool caught = false;
  try {
    f();
  } catch (const std::exception &) {
    caught = true;
  }
  assert(caught);
}
void linear_last_axis_and_calibration(const std::string &path) {
  Feedback f(path, wuji_config_dir, true, calibration());
  Vec12 lo, hi;
  lo.fill(-2);
  hi.fill(2);
  f.set_motor_limits(lo, hi);
  f.reset(stamp - 1'000'000'000);
  Input in;
  in.h.load[21] = .189369;
  auto r = in.step(f);
  assert(r.active && r.linear);
  assert(std::abs(r.load_fraction[21] - 1) < 1e-10);
  assert(std::abs(r.hand_to_motor[21] - 1) < 1e-10);
  assert(r.projected_motor_nm[0] < -4.9 && r.projected_motor_nm[0] > -5);
  assert(r.model_motor_nm[0] == 0);
  assert(r.model_motor_nm[11] == 0);
  f.acknowledge_torque(r.model_motor_nm);
  in.now += 300'000'000;
  r = in.step(f);
  assert(r.model_motor_nm[0] < -4.9 && r.model_motor_nm[0] > -5);
  f.acknowledge_torque(r.model_motor_nm);
  in.now += 20'000'000;
  in.h.load[21] = -.189369;
  r = in.step(f);
  assert(r.projected_motor_nm[0] > 4.9);
}
void coupled_projection_cancels(const std::string &path) {
  Feedback f(path, wuji_config_dir, true, calibration());
  Vec12 lo, hi;
  lo.fill(-2);
  hi.fill(2);
  f.set_motor_limits(lo, hi);
  f.reset(stamp - 1'000'000'000);
  Input in;
  in.jac[0] = -2;
  in.h.load[0] = 3.3;
  in.h.load[21] = .189369;
  auto r = in.step(f);
  assert(std::abs(r.projected_motor_nm[0]) < 1e-10);
}
void missing_and_wrong_units_stop(const std::string &path) {
  for (int i = 0; i < 3; ++i) {
    Feedback f(path, wuji_config_dir, false, calibration());
    Vec12 lo, hi;
    lo.fill(-2);
    hi.fill(2);
    f.set_motor_limits(lo, hi);
    f.reset(stamp);
    Input in;
    if (i == 0)
      in.h.has_load = false;
    if (i == 1)
      in.h.load_unit = HandLoadUnit::ampere;
    if (i == 2)
      in.h.load_source = "net-external-torque";
    rejects([&] { in.step(f); });
  }
}
void contact_and_immediate_opening_release(const std::string &path) {
  Feedback f(path, wuji_config_dir, false, calibration());
  Vec12 lo, hi;
  lo.fill(-2);
  hi.fill(2);
  f.set_motor_limits(lo, hi);
  f.reset(stamp - 1'000'000'000);
  Input in;
  in.h.load[21] = .1;
  in.target[21] = .3;
  auto r = in.step(f);
  assert(!r.contact[21]);
  for (int i = 0; i < 12; ++i) {
    in.now += 20'000'000;
    r = in.step(f);
    f.acknowledge_torque(r.model_motor_nm);
  }
  assert(r.contact[21] && r.impedance_contact[21] &&
         r.contact_direction[21] == 1);
  assert(r.virtual_hand_nm[21] < 0 && r.model_motor_nm[0] < 0);
  in.target[21] = .2;
  in.now += 20'000'000;
  r = in.step(f);
  assert(!r.impedance_contact[21] && r.model_motor_nm[0] == 0);
}
void thumb_contact_survives_small_target_retreat(const std::string &path) {
  Feedback feedback(path, wuji_config_dir, false, calibration());
  Vec12 lower, upper;
  lower.fill(-2);
  upper.fill(2);
  feedback.set_motor_limits(lower, upper);
  feedback.reset(stamp - 1'000'000'000);
  Input input;
  input.jac[0] = 2;
  input.h.position_rad[0] = .03;
  input.h.load[0] = .33;
  input.h.velocity_rad_s[0] = .2;
  input.target[0] = .10;
  auto output = input.step(feedback);
  assert(!output.impedance_contact[0]);
  for (int frame = 0; frame < 2; ++frame) {
    input.now += 20'000'000;
    output = input.step(feedback);
  }
  assert(output.impedance_contact[0]);
  input.now += 20'000'000;
  input.target[0] -= .0005;
  assert(input.step(feedback).impedance_contact[0]);
  input.now += 20'000'000;
  input.target[0] -= .02;
  assert(!input.step(feedback).impedance_contact[0]);
}
void contact_uses_sharpa_motor_cap(const std::string &path) {
  const auto axes = calibration();
  Feedback feedback(path, wuji_config_dir, false, axes);
  Vec12 lower, upper;
  lower.fill(-2);
  upper.fill(2);
  feedback.set_motor_limits(lower, upper);
  feedback.reset(stamp - 1'000'000'000);
  Input input;
  input.jac[21 * 12] = 400;
  input.h.load[21] = .189369;
  input.target[21] = .3;
  FeedbackResult<22> output;
  for (int frame = 0; frame < 5; ++frame) {
    output = input.step(feedback);
    input.now += 20'000'000;
  }
  assert(axes[0].raw_motor_id == 12);
  assert(output.impedance_contact[21]);
  const double raw_torque = std::abs(output.model_motor_nm[0] * axes[0].scale);
  assert(raw_torque > 9.9 && raw_torque <= 10);
}
void simulator_source_is_explicit(const std::string &path) {
  Feedback real(path, wuji_config_dir, true, calibration());
  Feedback simulated(path, wuji_config_dir, true, calibration(),
                     "sharpa-mujoco-contact-joint-torque");
  Vec12 lo, hi;
  lo.fill(-2);
  hi.fill(2);
  real.set_motor_limits(lo, hi);
  simulated.set_motor_limits(lo, hi);
  real.reset(stamp);
  simulated.reset(stamp);
  Input in;
  in.h.load_source = "sharpa-mujoco-contact-joint-torque";
  rejects([&] { in.step(real); });
  assert(in.step(simulated).active);
  rejects([&] {
    Feedback invalid(path, wuji_config_dir, true, calibration(), "unverified-source");
  });
}

void stale_geometry_releases(const std::string &path) {
  Feedback f(path, wuji_config_dir, false, calibration());
  Vec12 lo, hi;
  lo.fill(-2);
  hi.fill(2);
  f.set_motor_limits(lo, hi);
  f.reset(stamp);
  Input in;
  in.p.motor_jacobian = {};
  rejects([&] { in.step(f); });
}
void absolute_start_waits_for_position_transition(const std::string &path) {
  for(bool linear:{false,true}) {
    Feedback f(path, wuji_config_dir, linear,calibration(),torque_source,500'000'000);
    Vec12 lo,hi;lo.fill(-2);hi.fill(2);f.set_motor_limits(lo,hi);f.reset(stamp);
    Input in;in.h.load[21]=.189369;
    for(int k=0;k<25;++k){auto r=in.step(f);assert(!r.active);for(double v:r.model_motor_nm)assert(v==0);f.acknowledge_torque(r.model_motor_nm);in.now+=20'000'000;}
    for(int k=0;k<5;++k){auto r=in.step(f);assert(r.active);f.acknowledge_torque(r.model_motor_nm);in.now+=20'000'000;}
  }
}

void anti_rebound_16dof_suppresses_rebound_and_free_space_bias() {
  std::array<EncosMotorCalibration, 16> cal{};
  for (int i = 0; i < 16; ++i) {
    cal[i].raw_motor_id = i + 1;
    cal[i].sign = 1.0;
    cal[i].scale = 1.0;
    cal[i].raw_torque_limit_nm = 15.0;
    cal[i].has_torque_limit = true;
  }
  Feedback16 f("config/feedback/sharpa-right-16dof.json", wuji_config_dir, true, cal);
  GloveVec<16> lo, hi;
  lo.fill(-2.0);
  hi.fill(2.0);
  f.set_motor_limits(lo, hi);
  f.reset(stamp - 1'000'000'000ULL);

  HandState<22> h{};
  GloveFrameT<16> g{};
  GlovePoseT<16> p{};
  RetargetJacobian<22, 16> jac{};
  JointArray<22> target{};
  GloveVec<16> ref{};
  std::uint64_t now = stamp;
  h.connected = true;
  h.enabled.fill(true);
  h.online.fill(true);
  h.has_load = h.has_velocity = true;
  h.load_unit = HandLoadUnit::newton_metre;
  h.load_source = torque_source;
  for (int i = 0; i < 16; ++i) p.motor_jacobian[i * 16 + i] = 1.0;
  jac[5 * 16 + 4] = 1.0;  // index_MCP_FE (5) <-> glove index_mcp_flex (4)

  auto step_once = [&]() {
    h.received_ns = g.oldest_ns = now;
    g.received_ns.fill(now);
    auto res = f.step(target, h, g, p, jac, ref, now, now);
    f.acknowledge_torque(res.model_motor_nm);
    return res;
  };

  // 1) Startup resting bias (0.065 Nm static offset in free air) is auto-tared -> exact 0 torque and 0 Kd.
  h.load[5] = 0.065;
  target[5] = 0.0;
  h.position_rad[5] = 0.0;
  FeedbackResult<22, 16> r0{};
  for (int k = 0; k < 8; ++k) {
    now += 20'000'000ULL;
    r0 = step_once();
  }
  assert(std::abs(r0.model_motor_nm[4]) == 0.0);
  assert(r0.model_motor_kd[4] == 0.0);

  // 2) Soft/compliant object compression (e.g. sponge): Sharpa servo tracks target tightly (target == pos, 0 error!)
  //    while moving at 0.35 rad/s and motor torque rises by +0.35 Nm above baseline -> MUST synchronously feed back!
  FeedbackResult<22, 16> r_soft{};
  h.velocity_rad_s[5] = 0.35;
  for (int k = 0; k < 5; ++k) {
    now += 20'000'000ULL;
    const double q_soft = 0.10 + 0.007 * (k + 1);
    target[5] = h.position_rad[5] = q_soft;  // Zero tracking lag!
    g.motor_rad[4] = p.motor_rad[4] = q_soft;
    h.load[5] = 0.065 + 0.35;  // +0.35 Nm current change from soft sponge
    r_soft = step_once();
  }
  assert(r_soft.contact[5]);
  assert(r_soft.model_motor_nm[4] < -0.5);
  assert(r_soft.model_motor_kd[4] > 0.10);

  // 3) Partial elastic release on soft sponge (relaxing slowly from 0.135 -> 0.115 rad while sponge still pushes +0.22 Nm):
  //    MUST preserve continuous elastic force reflection (not muted by position peak!).
  now += 20'000'000ULL;
  h.velocity_rad_s[5] = -0.10;
  target[5] = h.position_rad[5] = 0.133;
  g.motor_rad[4] = p.motor_rad[4] = 0.133;
  h.load[5] = 0.065 + 0.22;
  auto r_soft_rel = step_once();
  assert(r_soft_rel.model_motor_nm[4] < -0.25);

  // 4) Rigid-body stalled pinch (target > pos, velocity ~ 0, load = 1.265 Nm) builds strong opposing torque + local Kd ~ 0.36.
  FeedbackResult<22, 16> r_pinch{};
  h.velocity_rad_s[5] = 0.01;
  target[5] = 0.34;
  h.position_rad[5] = 0.30;
  h.load[5] = 0.065 + 1.20;
  g.motor_rad[4] = p.motor_rad[4] = 0.34;
  for (int k = 0; k < 5; ++k) {
    now += 20'000'000ULL;
    r_pinch = step_once();
  }
  assert(r_pinch.contact[5]);
  assert(r_pinch.model_motor_nm[4] < -1.8);
  assert(r_pinch.model_motor_kd[4] > 0.30 && r_pinch.model_motor_kd[4] <= 0.37);

  // 5) Rebound / active reverse-chase braking (glove kicked back, target jumps behind pos by 0.025 rad, Sharpa brakes < 0):
  //    must cut reverse braking spike immediately to 0 without pulling finger back!
  now += 20'000'000ULL;
  g.motor_rad[4] = p.motor_rad[4] = 0.310;
  target[5] = 0.335;          // target > pos while Sharpa load flips negative (-0.7 Nm) -> aligned_err = -0.035 < -0.018
  h.position_rad[5] = 0.300;
  h.load[5] = -0.70;
  auto r_rebound = step_once();
  assert(std::abs(r_rebound.model_motor_nm[4]) == 0.0);
  assert(r_rebound.model_motor_kd[4] == 0.0);
}

void thumb_16dof_pinch_sensitivity_and_zero_limit_window() {
  std::array<EncosMotorCalibration, 16> cal{};
  for (int i = 0; i < 16; ++i) {
    cal[i].raw_motor_id = i + 1;
    cal[i].sign = 1.0;
    cal[i].scale = 1.0;
    cal[i].raw_torque_limit_nm = 15.0;
    cal[i].has_torque_limit = true;
  }
  Feedback16 f("config/feedback/sharpa-right-16dof.json", wuji_config_dir, true, cal);
  GloveVec<16> lo{}, hi{};
  // Real 16-DOF mapping: J1/J3/J4 have lower == 0.0 rad (zero_deg == min_deg), J2 has [-2.6, 2.6].
  lo.fill(0.0);
  hi.fill(1.5);
  lo[1] = -2.6;
  hi[1] = 2.6;
  f.set_motor_limits(lo, hi);
  f.reset(stamp - 1'000'000'000ULL);

  HandState<22> h{};
  GloveFrameT<16> g{};
  GlovePoseT<16> p{};
  RetargetJacobian<22, 16> jac{};
  JointArray<22> target{};
  GloveVec<16> ref{};
  std::uint64_t now = stamp;
  h.connected = true;
  h.enabled.fill(true);
  h.online.fill(true);
  h.has_load = h.has_velocity = true;
  h.load_unit = HandLoadUnit::newton_metre;
  h.load_source = torque_source;
  for (int i = 0; i < 16; ++i) p.motor_jacobian[i * 16 + i] = 1.0;

  // Simulate realistic pinch coupling + cross-finger w_pad_oppose artifact on Index DIP (col=8)
  // AND saturated 0.0 column on right_thumb_IP (col=4):
  jac[0 * 16 + 0] = 0.62;  // CMC_FE <- M1
  jac[0 * 16 + 1] = 0.85;  // CMC_FE <- M2
  jac[1 * 16 + 1] = -0.48; // CMC_AA <- M2 (opposing saddle sign)
  jac[2 * 16 + 2] = 0.45;  // MCP_FE <- M3
  jac[4 * 16 + 3] = 0.00;  // IP <- M4 saturated to 0 by w_pad_oppose!
  jac[8 * 16 + 1] = 3.00;  // Giant cross-finger artifact onto Index DIP (must be ignored by finger_local_projection!)

  auto step_once = [&]() {
    h.received_ns = g.oldest_ns = now;
    g.received_ns.fill(now);
    auto res = f.step(target, h, g, p, jac, ref, now, now);
    f.acknowledge_torque(res.model_motor_nm);
    return res;
  };

  // Straight-thumb opposition pose: M1=0.0, M2=0.80, M3=0.0, M4=0.0 (at lower==0.0!)
  g.motor_rad = {0.0, 0.80, 0.0, 0.0};
  p.motor_rad = g.motor_rad;
  ref = p.joint_rad;

  for (int k = 0; k < 10; ++k) {
    now += 20'000'000ULL;
    step_once();
  }

  // Light ~2.5 N thumb pinch load: CMC_FE=0.18, CMC_AA=0.35, MCP_FE=0.16, IP=0.09 Nm
  h.load[0] = 0.18;
  h.load[1] = 0.35;
  h.load[2] = 0.16;
  h.load[4] = 0.09;
  FeedbackResult<22, 16> r{};
  for (int k = 0; k < 8; ++k) {
    now += 20'000'000ULL;
    r = step_once();
  }
  // All 4 thumb motors M1..M4 must deliver clear opposing feedback (< -1.0 MIT),
  // neither zeroed at motor_rad == 0.0 nor canceled on M2 nor dead on M4!
  for (int m = 0; m < 4; ++m) {
    assert(r.model_motor_nm[m] < -1.0);
  }
  // Beyond -12 deg (-0.22 rad), zero-limit margin must clamp opening torque safely to 0.
  now += 20'000'000ULL;
  g.motor_rad[0] = p.motor_rad[0] = -0.22;
  auto r_clamped = step_once();
  assert(r_clamped.model_motor_nm[0] == 0.0);
}

void free_space_friction_comp_16dof_assists_motion_and_fades_on_contact() {
  std::array<EncosMotorCalibration, 16> cal{};
  for (int i = 0; i < 16; ++i) {
    cal[i].raw_motor_id = i + 1;
    cal[i].sign = 1.0;
    cal[i].scale = 1.0;
    cal[i].raw_torque_limit_nm = 15.0;
    cal[i].has_torque_limit = true;
  }
  Feedback16 f("config/feedback/sharpa-right-16dof.json", wuji_config_dir, true, cal);
  GloveVec<16> lo{}, hi{};
  lo.fill(0.0);
  hi.fill(1.5);
  f.set_motor_limits(lo, hi);
  f.reset(stamp - 1'000'000'000ULL);

  HandState<22> h{};
  GloveFrameT<16> g{};
  GlovePoseT<16> p{};
  RetargetJacobian<22, 16> jac{};
  JointArray<22> target{};
  GloveVec<16> ref{};
  std::uint64_t now = stamp;
  h.connected = true;
  h.enabled.fill(true);
  h.online.fill(true);
  h.has_load = h.has_velocity = true;
  h.load_unit = HandLoadUnit::newton_metre;
  h.load_source = torque_source;
  for (int i = 0; i < 16; ++i) p.motor_jacobian[i * 16 + i] = 1.0;
  jac[5 * 16 + 4] = 1.0;

  auto step_once = [&]() {
    h.received_ns = g.oldest_ns = now;
    g.received_ns.fill(now);
    auto res = f.step(target, h, g, p, jac, ref, now, now);
    f.acknowledge_torque(res.model_motor_nm);
    return res;
  };

  // 1) Stationary in free air -> strictly 0 Nm, 0 Kd.
  g.motor_rad[4] = p.motor_rad[4] = 0.50;
  h.load[5] = 0.04;
  FeedbackResult<22, 16> r{};
  for (int k = 0; k < 10; ++k) {
    now += 20'000'000ULL;
    r = step_once();
  }
  assert(r.model_motor_nm[4] == 0.0);
  assert(r.model_motor_kd[4] == 0.0);

  // 2) Free-space flexion (dq > 0) -> positive assistive torque bounded by 0.75 Nm, Kd == 0,
  //    while pure contact torque & contact flags remain strictly 0 (no false 3D orange glow).
  for (int k = 0; k < 4; ++k) {
    now += 20'000'000ULL;
    g.motor_rad[4] += 0.012;  // +0.6 rad/s
    p.motor_rad[4] = g.motor_rad[4];
    r = step_once();
  }
  assert(r.model_motor_nm[4] > 0.35 && r.model_motor_nm[4] <= 0.75);
  assert(r.model_contact_nm[4] == 0.0);
  assert(std::abs(r.model_friction_nm[4] - r.model_motor_nm[4]) < 1e-12);
  assert(r.model_motor_kd[4] == 0.0);
  for (bool c : r.contact) assert(!c);

  // 3) Free-space extension (dq < 0) -> negative assistive torque, Kd == 0, contact torque == 0.
  for (int k = 0; k < 5; ++k) {
    now += 20'000'000ULL;
    g.motor_rad[4] -= 0.012;  // -0.6 rad/s
    p.motor_rad[4] = g.motor_rad[4];
    r = step_once();
  }
  assert(r.model_motor_nm[4] < -0.35 && r.model_motor_nm[4] >= -0.75);
  assert(r.model_contact_nm[4] == 0.0);
  assert(std::abs(r.model_friction_nm[4] - r.model_motor_nm[4]) < 1e-12);
  assert(r.model_motor_kd[4] == 0.0);
  for (bool c : r.contact) assert(!c);

  // 4) Soft-limit stop at lower_[4] == 0.0 -> extension friction assist clamped to 0.
  now += 20'000'000ULL;
  g.motor_rad[4] = p.motor_rad[4] = 0.0;
  r = step_once();
  assert(r.model_motor_nm[4] == 0.0);
  assert(r.model_contact_nm[4] == 0.0);
  assert(r.model_friction_nm[4] == 0.0);

  // 5) Contact load rises while flexing -> friction assist fades out and opposing resistance + local Kd appear.
  g.motor_rad[4] = p.motor_rad[4] = 0.50;
  for (int k = 0; k < 5; ++k) {
    now += 20'000'000ULL;
    g.motor_rad[4] += 0.006;
    p.motor_rad[4] = g.motor_rad[4];
    target[5] = h.position_rad[5] = g.motor_rad[4];
    h.load[5] = 0.04 + 0.40;
    r = step_once();
  }
  assert(r.contact[5]);
  assert(r.model_friction_nm[4] == 0.0);
  assert(r.model_contact_nm[4] == r.model_motor_nm[4]);
  assert(r.model_motor_nm[4] < -0.5);
  assert(r.model_motor_kd[4] > 0.10);
}

void phantom_baseline_and_fast_free_air_chasing_never_trigger_false_contact() {
  std::array<EncosMotorCalibration, 16> cal{};
  for (int i = 0; i < 16; ++i) {
    cal[i].raw_motor_id = i + 1;
    cal[i].sign = 1.0;
    cal[i].scale = 1.0;
    cal[i].raw_torque_limit_nm = 15.0;
    cal[i].has_torque_limit = true;
  }
  Feedback16 f("config/feedback/sharpa-right-16dof.json", wuji_config_dir, true, cal);
  GloveVec<16> lo{}, hi{};
  lo.fill(-2.0);
  hi.fill(2.0);
  f.set_motor_limits(lo, hi);
  f.reset(stamp - 1'000'000'000ULL);

  HandState<22> h{};
  GloveFrameT<16> g{};
  GlovePoseT<16> p{};
  RetargetJacobian<22, 16> jac{};
  JointArray<22> target{};
  GloveVec<16> ref{};
  std::uint64_t now = stamp;
  h.connected = true;
  h.enabled.fill(true);
  h.online.fill(true);
  h.has_load = h.has_velocity = true;
  h.load_unit = HandLoadUnit::newton_metre;
  h.load_source = torque_source;
  for (int i = 0; i < 16; ++i) p.motor_jacobian[i * 16 + i] = 1.0;
  jac[2 * 16 + 2] = 1.0;   // right_thumb_MCP_FE -> J3
  jac[8 * 16 + 5] = 1.0;   // right_index_DIP -> J6
  jac[16 * 16 + 9] = 1.0;  // right_ring_DIP -> J10

  auto step_once = [&]() {
    h.received_ns = g.oldest_ns = now;
    g.received_ns.fill(now);
    auto res = f.step(target, h, g, p, jac, ref, now, now);
    f.acknowledge_torque(res.model_motor_nm);
    return res;
  };

  // 1) Startup transient load (+0.065 Nm on thumb_MCP_FE, -0.045 Nm on ring_DIP),
  //    then Sharpa settles to 0.000 Nm -> must NEVER produce phantom opposite-sign load_fraction!
  h.load[2] = 0.065;
  h.load[16] = -0.045;
  for (int k = 0; k < 10; ++k) {
    now += 20'000'000ULL;
    step_once();
  }
  h.load[2] = 0.0;
  h.load[16] = 0.0;
  h.load[8] = -0.038;  // Resting DIP tendon tension observed on live WaveSE
  FeedbackResult<22, 16> r{};
  for (int k = 0; k < 6; ++k) {
    now += 20'000'000ULL;
    r = step_once();
  }
  assert(r.load_fraction[2] == 0.0);
  assert(r.load_fraction[16] == 0.0);
  assert(r.load_fraction[8] == 0.0);
  assert(r.model_contact_nm[2] == 0.0);
  assert(r.model_contact_nm[9] == 0.0);
  for (bool c : r.contact) assert(!c);

  // 2) Fast empty-air curl on index DIP (velocity=1.35 rad/s, chasing PID load=0.18 Nm = 95% ref)
  //    followed by abrupt mid-air stop (velocity=0.0, load=0.02 Nm) -> zero false contact & zero stop flash!
  h.load[8] = 0.18;
  h.velocity_rad_s[8] = 1.35;
  target[8] = 0.49;
  h.position_rad[8] = 0.40;
  for (int k = 0; k < 5; ++k) {
    now += 20'000'000ULL;
    r = step_once();
    assert(!r.contact[8]);
    assert(r.model_contact_nm[5] == 0.0);
  }
  h.velocity_rad_s[8] = 0.0;
  h.load[8] = 0.02;
  target[8] = h.position_rad[8] = 0.50;
  now += 20'000'000ULL;
  r = step_once();
  assert(!r.contact[8]);
  assert(r.model_contact_nm[5] == 0.0);

  // 3) Curled mid-air passive DIP tendon tension (0.085 Nm at rest) stays below 0.14 (< 0.18 scene gate),
  //    while genuine fingertip pinch (0.28 Nm) clearly exceeds 0.50 and sets contact[8].
  h.velocity_rad_s[8] = 0.0;
  h.load[8] = 0.085;
  for (int k = 0; k < 5; ++k) {
    now += 20'000'000ULL;
    r = step_once();
  }
  assert(std::abs(r.load_fraction[8]) < 0.14);
  assert(!r.contact[8]);

  h.load[8] = 0.28;
  for (int k = 0; k < 5; ++k) {
    now += 20'000'000ULL;
    r = step_once();
  }
  assert(r.load_fraction[8] > 0.50);
  assert(r.contact[8]);

  // 4) Thumb empty-air gravity/opposition/end-stop loads must stay below 0.16 (< 0.18 3D scene gate):
  //    mid-range CMC_FE=0.35 Nm, CMC_AA=0.42 Nm, passive twist MCP_AA=0.80 Nm,
  //    CMC_AA upper saddle stop (+0.34 rad, 0.90 Nm), and CMC_FE opening stop (-0.17 rad, -0.60 Nm).
  h.load.fill(0.0);
  h.velocity_rad_s.fill(0.0);
  target.fill(0.0);
  h.position_rad.fill(0.0);
  h.load[0] = 0.35;
  h.load[1] = 0.42;
  h.load[3] = 0.80;
  for (int k = 0; k < 6; ++k) {
    now += 20'000'000ULL;
    r = step_once();
  }
  assert(std::abs(r.load_fraction[0]) < 0.16);
  assert(std::abs(r.load_fraction[1]) < 0.16);
  assert(std::abs(r.load_fraction[3]) < 0.16);

  target[1] = h.position_rad[1] = 0.34;
  h.load[1] = 0.90;
  target[0] = h.position_rad[0] = -0.17;
  h.load[0] = -0.60;
  for (int k = 0; k < 6; ++k) {
    now += 20'000'000ULL;
    r = step_once();
  }
  assert(std::abs(r.load_fraction[0]) < 0.02);
  assert(std::abs(r.load_fraction[1]) < 0.02);
}

void abduction_16dof_j13_to_j16_amplifies_lateral_force_without_flexion_dilution() {
  std::array<EncosMotorCalibration, 16> cal{};
  for (int i = 0; i < 16; ++i) {
    cal[i].raw_motor_id = i + 1;
    cal[i].sign = 1.0;
    cal[i].scale = 1.0;
    cal[i].raw_torque_limit_nm = 15.0;
    cal[i].has_torque_limit = true;
  }
  Feedback16 f("config/feedback/sharpa-right-16dof.json", wuji_config_dir, true, cal);
  GloveVec<16> lo{}, hi{};
  lo.fill(-0.20);
  hi.fill(0.20);
  f.set_motor_limits(lo, hi);
  f.reset(stamp - 1'000'000'000ULL);

  HandState<22> h{};
  GloveFrameT<16> g{};
  GlovePoseT<16> p{};
  RetargetJacobian<22, 16> jac{};
  JointArray<22> target{};
  GloveVec<16> ref{};
  std::uint64_t now = stamp;
  h.connected = true;
  h.enabled.fill(true);
  h.online.fill(true);
  h.has_load = h.has_velocity = true;
  h.load_unit = HandLoadUnit::newton_metre;
  h.load_source = torque_source;
  for (int i = 0; i < 16; ++i) p.motor_jacobian[i * 16 + i] = 1.0;
  // 食、中、无名、小指。每个侧摆电机同时带有同指屈伸的交叉项。
  constexpr std::array<int, 4> aa{6, 10, 14, 19};
  for (int i = 0; i < 4; ++i) {
    jac[aa[i] * 16 + 12 + i] = .45;
    jac[(aa[i] - 1) * 16 + 12 + i] = .35;
  }
  auto settle = [&](int joint, double load) {
    h.load.fill(0.);
    h.load[joint] = load;
    FeedbackResult<22, 16> r{};
    for (int k = 0; k < 16; ++k) {
      now += 20'000'000ULL;
      h.received_ns = g.oldest_ns = now;
      g.received_ns.fill(now);
      r = f.step(target, h, g, p, jac, ref, now, now);
      f.acknowledge_torque(r.model_motor_nm);
      for (int row = 12; row < 16; ++row)
        assert(std::abs(r.model_motor_nm[row]) <= 7.);
    }
    return r;
  };

  for (int i = 0; i < 4; ++i) {
    const int row = 12 + i;
    for (double sign : {-1., 1.}) {
      g.motor_rad.fill(0.);
      p.motor_rad.fill(0.);
      f.reset(now);
      settle(aa[i], 0.);
      const auto noise = settle(aa[i], sign * .035);
      assert(!noise.contact[aa[i]] && noise.model_contact_nm[row] == 0.);

      const auto lateral = settle(aa[i], sign * .25);
      const auto firm = settle(aa[i], sign * .48);
      const auto flex = settle(aa[i] - 1, sign * .25);
      std::cout << "J" << row + 1 << " 侧向中载 " << lateral.model_contact_nm[row]
                << " 高载 " << firm.model_contact_nm[row]
                << " 纯屈伸交叉项 " << flex.model_contact_nm[row] << std::endl;
      // 0.25 N·m 输入的基准反馈为 3.22571 个 MIT 指令单位，原来的 1.50 倍再提高 20%。
      constexpr double baseline = 3.22571;
      assert(std::abs(-sign * lateral.model_contact_nm[row] / baseline - 1.80) < .005);
      assert(-sign * firm.model_contact_nm[row] > 6.95);
      assert(std::abs(-sign * flex.model_contact_nm[row] - .181) < .002);
      for (int other = 12; other < 16; ++other)
        if (other != row) assert(lateral.model_contact_nm[other] == 0.);

      // 位于端点时不继续向外推。
      p.motor_rad[row] = g.motor_rad[row] = sign > 0 ? lo[row] : hi[row];
      assert(settle(aa[i], sign * .25).model_motor_nm[row] == 0.);
    }
  }
}
} // namespace
int main(int argc, char **argv) {
  const std::string path =
      argc > 1 ? argv[1] : "config/feedback/sharpa-right.json";
  simulator_source_is_explicit(path);
  linear_last_axis_and_calibration(path);
  coupled_projection_cancels(path);
  missing_and_wrong_units_stop(path);
  contact_and_immediate_opening_release(path);
  thumb_contact_survives_small_target_retreat(path);
  contact_uses_sharpa_motor_cap(path);
  stale_geometry_releases(path);
  absolute_start_waits_for_position_transition(path);
  anti_rebound_16dof_suppresses_rebound_and_free_space_bias();
  const auto mapping = "../hardware/encos_g4_gateway_16dof/config/right_sim_mapping_16dof.json";
  const auto profile = "config/feedback/sharpa-right-16dof.json";
  const auto cal = EncosDriver16(mapping, profile).calibration();
  for (double hardness : {1., .35, 0.}) {
    Feedback16 feedback(profile, wuji_config_dir, true, cal, torque_source, 0, hardness);
    test::check_finger_flexion(feedback, torque_source, false, hardness);
  }
  thumb_16dof_pinch_sensitivity_and_zero_limit_window();
  free_space_friction_comp_16dof_assists_motion_and_fades_on_contact();
  phantom_baseline_and_fast_free_air_chasing_never_trigger_false_contact();
  abduction_16dof_j13_to_j16_amplifies_lateral_force_without_flexion_dilution();
  std::cout << "Sharpa 22轴Nm反馈数学通过\n";
}
