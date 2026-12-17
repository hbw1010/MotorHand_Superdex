#include "GatewayProtocol16.hpp"
#include "flexion_cases.hpp"
#include "common/force_jacobian.hpp"
#include "common/driver_impedance_config.hpp"
#include "common/session.hpp"
#include "encos_driver.hpp"
#include "hands/wuji/device_adapter.hpp"
#include "hands/wuji/transport/transport.h"
#include "hands/wuji/entry_options.hpp"
#include "hands/wuji/feedback.hpp"
#include "hands/wuji/wuji_retarget.hpp"
#include "simulation/fake_glove.hpp"
#include "simulation/wuji_device.hpp"
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace motorhand::native;

// 按现场对指姿态给手套 J2 叠加 6.25 Hz、约 ±1.1° 的小扰动。
void check_pinch_stability(const std::filesystem::path& root) {
    const auto yaml = root / "config/retargeting/wuji/right_16dof.yaml";
    GloveModelT<16> glove(root / "assets/hand_motor_16dof", false);
    WujiRetarget normal(yaml, false), stable(yaml, false, 50);
    Vec16 motors{.3982,.4949,.534,.3772,.2455,1.6812,-.1552,1.6738,
                 .1074,1.4545,.1053,.611,.126,.0796,.0936,.1016};
    auto pose = glove.zero();
    Vec20 low{}, high{}, base_low{}, base_high{};
    low.fill(10.); high.fill(-10.); base_low = low; base_high = high;
    for (int k = 0; k < 80; ++k) {
        motors[1] = .4949 + .019 * std::sin(k * 2. * 3.141592653589793 / 8.);
        pose = glove.evaluate_motors(motors, &pose);
        const auto ref = normal.solve(pose.points_m);
        const auto cmd = stable.solve(pose.points_m);
        if (k >= 24) for (int i = 0; i < 4; ++i) {
            low[i] = std::min(low[i], cmd[i]); high[i] = std::max(high[i], cmd[i]);
            base_low[i] = std::min(base_low[i], ref[i]); base_high[i] = std::max(base_high[i], ref[i]);
        }
    }
    assert(base_high[2] - base_low[2] > .08);
    for (int i = 0; i < 4; ++i)
        assert(high[i] - low[i] < .30 * (base_high[i] - base_low[i]));
    // 时间滤波只在正向控制生效，静态投影的传动方向和增益必须与原方案一致。
    CommonForceJacobianColumns<20,16> diff(root / "assets/hand_motor_16dof",
        [&] { return stable.create_solver(true); }, false);
    const auto a = diff.compute(pose, {0,1,2,3}, .01);
    const auto b = diff.compute(pose, {3,2,1,0}, .01);
    for (int i = 0; i < 20; ++i) for (int j = 0; j < 4; ++j)
        assert(std::abs(a[4*i+j] - b[4*i+3-j]) < 1e-8);
    CommonForceJacobianColumns<20,16> original(root / "assets/hand_motor_16dof",
        [&] { return normal.create_solver(true); }, false);
    const auto unchanged = original.compute(pose, {0,1,2,3}, .01);
    for (std::size_t k = 0; k < a.size(); ++k) assert(std::abs(a[k] - unchanged[k]) < 1e-8);
    // 稳定按压后原有静态目标不变，重新建立会话也不能带入旧对指姿态。
    for (int k = 0; k < 40; ++k) {
        normal.solve(pose.points_m);
        stable.solve(pose.points_m);
    }
    const auto ref = normal.solve(pose.points_m), held = stable.solve(pose.points_m);
    for (int i = 0; i < 20; ++i) assert(std::abs(ref[i] - held[i]) < .01);
    const auto open = glove.zero();
    // 换指或张开时，四个拇指关节以同一比例跟进，不超过真机每轴 4 rad/s。
    const auto opening = stable.solve(open.points_m);
    double largest = 0.;
    for (int i = 0; i < 4; ++i) largest = std::max(largest, std::abs(opening[i] - held[i]));
    assert(largest > .01 && largest <= .080001);
    for (int k = 0; k < 50; ++k) {
        normal.solve(open.points_m);
        stable.solve(open.points_m);
    }
    const auto ref_open = normal.solve(open.points_m), at_open = stable.solve(open.points_m);
    for (int i = 0; i < 4; ++i) assert(std::abs(ref_open[i] - at_open[i]) < .01);
    normal.reset(); stable.reset();
    assert(normal.solve(pose.points_m) == stable.solve(pose.points_m));
}

// 在原厂 16 轴 MIT 编码下，零指令回填为半个量化步长，符号随电机方向变化。
// 真实换向要先卸力一帧，卸力帧自身不能阻止下一帧反向建力。
void check_quantized_release(const std::filesystem::path& contact, const std::filesystem::path& linear,
                            const std::array<EncosMotorCalibration, 16>& cal, double hardness) {
    wuji::Feedback16 feedback(contact, linear, true, cal, wuji::current_load_source, 0, hardness, true);
    GloveFrame16 glove{};
    GlovePose16 pose{};
    RetargetJacobian<20, 16> jac{};
    HandState<20> hand{};
    hand.connected = hand.has_load = hand.has_velocity = true;
    hand.online.fill(true);
    hand.enabled.fill(true);
    hand.load_unit = HandLoadUnit::ampere;
    hand.load_source = wuji::current_load_source;
    Vec16 lo{}, hi{};
    for (int i = 0; i < 16; ++i) {
        lo[i] = cal[i].model_min_rad;
        hi[i] = cal[i].model_max_rad;
        pose.motor_jacobian[i * 16 + i] = 1.0;
    }
    for (int i = 0; i < 4; ++i) jac[i * 16 + i] = i == 1 ? -1. : 1.;
    for (int finger = 1; finger <= 4; ++finger) {
        jac[(4 * finger + 1) * 16 + 11 + finger] = -1.;
        const int mcp = 2 * finger + 2;
        jac[(4 * finger) * 16 + mcp] = 1.;
        jac[(4 * finger + 2) * 16 + mcp + 1] = 1.;
    }
    feedback.set_motor_limits(lo, hi);
    std::uint64_t now = 1'000'000'000;
    feedback.reset(now);
    auto step = [&](double amps, double lag = 0., double speed = 0., bool fresh = true,
                    std::uint64_t interval = 20'000'000) {
        now += interval;
        glove.received_ns.fill(now);
        glove.oldest_ns = now;
        if (fresh) hand.received_ns = now;
        hand.load.fill(amps);
        hand.velocity_rad_s.fill(speed);
        Vec20 target{};
        target.fill(lag);
        const auto out = feedback.step(target, hand, glove, pose, jac, {}, now, now);
        assert(out.active);
        Vec16 applied{};
        for (int i = 0; i < 16; ++i) {
            const double factor = cal[i].sign * cal[i].scale;
            std::uint8_t data[8]{};
            gateway::PackMit(0, 0, 0, 0, float(out.model_motor_nm[i] * factor), data);
            const int code = ((data[6] & 15) << 8) | data[7];
            applied[i] = (-20. + code * 40. / 4095.) / factor;
            assert(std::abs(applied[i] * factor) <= hardness * cal[i].raw_torque_limit_nm + 1e-9);
        }
        feedback.acknowledge_torque(applied);
        return out.model_motor_nm;
    };
    for (int i = 0; i < 20; ++i) {
        const auto free = step(0.);
        for (int j = 4; j < 12; ++j) assert(free[j] == 0.);
    }
    bool reversing = false;
    for (double load : {0.3, -0.3, 0.3}) {
        const auto first = step(load);
        const auto second = step(load);
        for (int i = 4; i < 12; ++i) {
            if (reversing) assert(first[i] == 0.);
            else assert(first[i] * load < 0.);
            assert(second[i] * load < -0.1);
        }
        reversing = true;
    }

    // 各轴放在行程中间，避免零位的外推保护掩盖受阻反力。
    for (int i = 0; i < 16; ++i)
        glove.motor_rad[i] = pose.motor_rad[i] = .5 * (lo[i] + hi[i]);
    // 同一电流分别模拟静止保持、持续轻压和明显受阻，覆盖拇指 J2 与侧摆的负投影。
    const auto settle = [&](double amps, double lag, double speed = 0.) {
        for (int k = 0; k < 24; ++k) step(amps, lag, speed);
        return step(amps, lag, speed);
    };
    for (const double sign : {-1., 1.}) {
        // 首次采样时可能已夹住物体，或处在运动中。未获得稳定空载前不能按零偏为零增强。
        for (const double preload : {.119, .121, .30}) {
            feedback.reset(now);
            settle(sign * preload, sign * .014);
            const auto hold = settle(sign * .30, sign * .020);
            const auto base = settle(sign * .30, 0.);
            for (int i = 0; i < 16; ++i) assert(std::abs(hold[i] - base[i]) < .01);
        }
        // 未满八帧就中断的偏置不能继续抵消之后的真实负载。
        feedback.reset(now);
        for (int k = 0; k < 7; ++k) step(sign * .10);
        const auto interrupted = settle(sign * .15, sign * .020);
        assert(-sign * interrupted[4] > .4 * hardness);
        feedback.reset(now);
        step(0., 0., sign * .5);
        const auto unconfirmed = settle(sign * .30, sign * .020);
        settle(0., 0.);
        const auto recovered = settle(sign * .30, sign * .020);
        for (int i = 0; i < 16; ++i)
            assert(std::abs(recovered[i]) > std::abs(unconfirmed[i]) + hardness);
        // 满载后即使滤波值仍大，松手也应撤掉前馈。核对 50、100、200 Hz 的单步。
        for (const auto dt : {20'000'000, 10'000'000, 5'000'000}) {
            settle(sign * 1.5, sign * .08);
            const auto release = step(0., 0., 0., true, dt);
            for (double command : release) assert(command == 0.);
            settle(sign * .50, sign * .08);
            const auto residue = step(sign * .0526, 0., 0., true, dt);
            for (double command : residue) assert(std::abs(command) < .01);
        }
        if (hardness < 1.) continue;
        feedback.reset(now);
        settle(0., 0.);
        const auto neutral = settle(sign * .30, 0.);
        const auto tracking = settle(sign * .30, sign * .020, sign * .5);
        const auto first = step(sign * .30, sign * .020);
        const auto repeat = step(sign * .30, sign * .020, 0., false);
        const auto second = step(sign * .30, sign * .020);
        const auto small = settle(sign * .30, sign * .020);
        const auto medium = settle(sign * .30, sign * .035);
        const auto blocked = settle(sign * .30, sign * .080);
        const auto released = step(0.);
        const auto idle = settle(0., 0.);
        const auto light = settle(sign * .12, sign * .050);
        const auto withdrawing = step(sign * .12, -sign * .030);
        for (int i = 0; i < 16; ++i) {
            const double oppose = i == 1 || i >= 12 ? sign : -sign;
            assert(oppose * neutral[i] > 0.);
            assert(std::abs(tracking[i] - neutral[i]) < .01);
            assert(std::abs(first[i] - neutral[i]) < .01);
            assert(std::abs(repeat[i] - neutral[i]) < .01);
            assert(std::abs(second[i] - neutral[i]) < .01);
            assert(oppose * small[i] > std::abs(neutral[i]) + 1.);
            assert(oppose * medium[i] > oppose * small[i]);
            if (i < 12) assert(oppose * blocked[i] > oppose * medium[i]);
            else assert(oppose * medium[i] > 6.98 && std::abs(blocked[i] - medium[i]) < .01);
            assert(oppose * blocked[i] > (i >= 12 ? 4. : 6.));
            assert(std::abs(released[i]) < .05 && idle[i] == 0.);
            assert(oppose * light[i] > .9);
            assert(withdrawing[i] == 0.);
        }
        // 真机电流前馈下，四指确认持续侧推后应能到达 G4 的最高合法码。
        for (int f = 1; f <= 4; ++f) pose.points_m[12 + 12*f] = .10;
        settle(0., 0.);
        const auto early_side = settle(sign * .15, sign * .02);
        const auto full_side = settle(sign * .22, sign * .03);
        for (int i = 12; i < 16; ++i) {
            assert(sign * early_side[i] > 2.0 && sign * early_side[i] < 5.);
            assert(sign * full_side[i] > 6.98 && sign * full_side[i] < 7.);
        }
        const auto side_release = step(0.);
        for (int i = 12; i < 16; ++i) assert(side_release[i] == 0.);
        // 食指对指时，小指等未参与指的保持电流不能触发新增强档。
        pose.points_m[24] = .020;
        const auto opposed = settle(sign * .22, sign * .03);
        assert(sign * opposed[12] > 6.98);
        for (int i = 13; i < 16; ++i)
            assert(sign * opposed[i] > 0. && sign * opposed[i] <= 5.);
        assert(step(0.)[12] == 0.);
        // 两个指尖将碰未碰。保持拇指电机静止，仅让食指以 2 mm/s 缓慢接近。
        // 近区微动时先抑制可能的保持电流，稳定压入后允许原幅恢复。
        pose.points_m = {};
        for (int finger = 1; finger <= 4; ++finger) pose.points_m[12 + 12*finger] = .12;
        pose.points_m[24] = .026;
        feedback.reset(now);
        settle(0., 0.);
        const auto resting = settle(sign * .30, sign * .020);
        for (int k = 1; k <= 25; ++k) {
            pose.points_m[24] = .026 - .00004 * k;
            const auto approach = step(sign * .30, sign * .020);
            if (k >= 12) {
                assert(std::abs(approach[0]) < .80 * std::abs(resting[0]));
                assert(std::abs(approach[4]) < .85 * std::abs(resting[4]));
                assert(std::abs(approach[6] - resting[6]) < .01);
            }
        }
        // 稳定按住后才开始 ±0.2 mm 微动，降档本身也不能形成一次反冲。
        auto last_hover = settle(sign * .30, sign * .020);
        for (int k = 0; k < 24; ++k) {
            pose.points_m[24] = .025 + .0002 * std::sin(k * 3.141592653589793 / 4.);
            const auto hover = step(sign * .30, sign * .020);
            assert(std::abs(hover[0] - last_hover[0]) < .055 * std::abs(resting[0]));
            last_hover = hover;
            if (k >= 14) assert(std::abs(hover[0]) < .55 * std::abs(resting[0]));
        }
        const auto pressed = settle(sign * .30, sign * .020);
        for (int i = 0; i < 16; ++i) assert(std::abs(pressed[i] - resting[i]) < .01);
        assert(step(0.)[0] == 0.);

        // 快靠近或即将接触时不能等两次换向才降力。用食指对指，其他指放远。
        for (int finger = 1; finger <= 4; ++finger) pose.points_m[12 + 12*finger] = .12;
        pose.points_m[12] = 0.;
        pose.points_m[24] = .055;
        feedback.reset(now);
        settle(0., 0.);
        const double thumb_start = pose.motor_rad[0], index_start = pose.motor_rad[4];
        for (int k = 1; k <= 8; ++k) {
            pose.points_m[24] = .055 - .0045 * k;
            glove.motor_rad[0] = pose.motor_rad[0] = thumb_start + sign * k * .021;
            glove.motor_rad[4] = pose.motor_rad[4] = index_start + sign * k * .018;
            const auto closing = step(k >= 4 ? sign * .40 : 0., sign * .08);
            if (k >= 4) {
                assert(std::abs(closing[0]) < 3.);
                assert(std::abs(closing[4]) < 3.);
            }
        }
        auto previous = step(sign * .40, sign * .08);
        assert(std::abs(previous[0]) < 3.5);
        for (int k = 0; k < 25; ++k) {
            const auto pressing = step(sign * .40, sign * .08);
            assert(std::abs(pressing[0]) <= std::abs(previous[0]) + .85);
            previous = pressing;
        }
        assert(-sign * previous[0] > 8. && -sign * previous[4] > 6.);
        // 距离在旧边界两侧反复穿过，即使每次行程不到 .005 rad 也要抑制。
        // J1 始终同向受力且未回撤，J2 的保护不应让 J1 一拍掉到低档。
        double prior = previous[0];
        for (int k = 0; k < 20; ++k) {
            pose.points_m[24] = k % 2 ? .0319 : .0321;
            glove.motor_rad[1] = pose.motor_rad[1] = k % 2 ? .0023 : -.0023;
            const auto shaking = step(sign * .40, sign * .08);
            assert(std::abs(shaking[0] - prior) < 2.8);
            prior = shaking[0];
            if (k > 10) {
                assert(std::abs(shaking[0]) < .25 * std::abs(previous[0]));
                assert(std::abs(shaking[6] - previous[6]) < .02);
            }
        }
        assert(step(0.)[0] == 0.);
        glove.motor_rad[0] = pose.motor_rad[0] = thumb_start;
        glove.motor_rad[4] = pose.motor_rad[4] = index_start;
        glove.motor_rad[1] = pose.motor_rad[1] = 0.;
        pose.points_m = {};
        feedback.reset(now);
        settle(0., 0.);
        // 对指时快速往复运动应衰减拇指反力，稳定按压后逐步恢复。其他指保持原输出。
        pose.points_m[12] = .020;
        const auto holding = settle(sign * .30, sign * .080);
        for (int k = 0; k < 32; ++k) {
            glove.motor_rad[1] = pose.motor_rad[1] = .019 * std::sin(k * 3.141592653589793 / 4.);
            const auto moving = step(sign * .30, sign * .080);
            if (k >= 16) {
                for (int i = 0; i < 4; ++i)
                    assert(std::abs(moving[i]) < .25 * std::abs(holding[i]));
                assert(std::abs(moving[4] - holding[4]) < .01);
            }
        }
        assert(step(0.)[1] == 0.);
        const auto still = settle(sign * .30, sign * .080);
        assert(std::abs(still[1] - holding[1]) < .02);
        // 轻微同向回退时平滑减力，保持负载时不应从强阻力直接跳到零。
        glove.motor_rad[1] = pose.motor_rad[1] += sign * .0036;
        const auto easing = step(sign * .30, sign * .080);
        assert(sign * easing[1] > .1 && sign * easing[1] < sign * still[1]);
        assert(step(0.)[1] == 0.);
        // 拇指 J2 的主投影为负。同指交叉项抵消、主轴过零及外向限位时不能放大。
        jac[1] = .99999;
        assert(std::abs(settle(sign * .30, sign * .080)[1]) < .01);
        jac[1] = 0.;
        jac[16 + 1] = -.04;
        assert(std::abs(settle(sign * .30, sign * .080)[1]) < .3);
        jac[16 + 1] = -1.;
        glove.motor_rad[1] = pose.motor_rad[1] = sign > 0 ? hi[1] : lo[1];
        assert(settle(sign * .30, sign * .080)[1] == 0.);
        assert(-sign * settle(-sign * .30, -sign * .080)[1] > 6.);
        glove.motor_rad[1] = pose.motor_rad[1] = .5 * (lo[1] + hi[1]);
    }
}

// 用同一个侧摆轴的主分量与屈伸交叉项分别加载，确认只提高侧向反力。
void check_abduction(const std::filesystem::path& contact, const std::filesystem::path& linear,
                     const std::array<EncosMotorCalibration, 16>& cal) {
    wuji::Feedback16 feedback(contact, linear, true, cal);
    GloveFrame16 glove{};
    GlovePose16 pose{};
    HandState<20> hand{};
    hand.connected = hand.has_load = hand.has_velocity = true;
    hand.online.fill(true);
    hand.enabled.fill(true);
    hand.load_unit = HandLoadUnit::ampere;
    hand.load_source = wuji::current_load_source;
    Vec16 lo{}, hi{};
    RetargetJacobian<20, 16> jac{};
    for (int i = 0; i < 16; ++i) {
        lo[i] = cal[i].model_min_rad;
        hi[i] = cal[i].model_max_rad;
        pose.motor_jacobian[i * 16 + i] = 1.;
    }
    feedback.set_motor_limits(lo, hi);
    for (int f = 0; f < 4; ++f) {
        jac[(4 + 4 * f) * 16 + 12 + f] = .3;
        jac[(5 + 4 * f) * 16 + 12 + f] = 1.;
    }
    std::uint64_t now = 1'000'000'000;
    auto settle = [&](int col, double amps) {
        hand.load.fill(0.);
        hand.load[col] = amps;
        FeedbackResult<20, 16> out{};
        for (int k = 0; k < 20; ++k) {
            now += 20'000'000;
            hand.received_ns = glove.oldest_ns = now;
            glove.received_ns.fill(now);
            out = feedback.step({}, hand, glove, pose, jac, {}, now, now);
            feedback.acknowledge_torque(out.model_motor_nm);
        }
        return out.model_motor_nm;
    };
    for (int f = 0; f < 4; ++f) {
        const int aa = 5 + 4 * f, row = 12 + f;
        for (double sign : {-1., 1.}) {
            feedback.reset(now);
            glove.motor_rad = pose.motor_rad = {};
            settle(aa, 0.);
            assert(settle(aa, sign * .035)[row] == 0.);
            const auto lateral = settle(aa, sign * .30);
            const auto cross = settle(aa - 1, sign * .30);
            // 改前 0.30 A 下侧摆约 0.638，纯屈伸传入约 0.191。
            assert(std::abs(-sign * lateral[row] - .766) < .003);
            assert(std::abs(-sign * cross[row] - .191) < .003);
            for (int i = 12; i < 16; ++i) if (i != row) assert(lateral[i] == 0.);
            assert(std::abs(settle(aa, sign * 1.5)[row]) <= 5.);
            glove.motor_rad[row] = pose.motor_rad[row] = sign > 0. ? lo[row] : hi[row];
            assert(settle(aa, sign * .30)[row] == 0.);
        }
    }
}

// 实际手型的侧摆主雅可比可能为负，且会随握姿过零。用双向受阻测试方向与时序。
void check_wuji_target_axes(const std::filesystem::path& contact, const std::filesystem::path& linear,
                            const std::array<EncosMotorCalibration, 16>& cal, bool simulated,
                            double hardness) {
    const char* source = simulated ? wuji::sim_contact_load_source : wuji::current_load_source;
    wuji::Feedback16 feedback(contact, linear, true, cal, source, 0, hardness);
    GloveFrame16 glove{};
    GlovePose16 pose{};
    HandState<20> hand{};
    hand.connected = hand.has_load = hand.has_velocity = true;
    hand.online.fill(true);
    hand.enabled.fill(true);
    hand.load_unit = simulated ? HandLoadUnit::newton_metre : HandLoadUnit::ampere;
    hand.load_source = source;
    Vec16 lo{}, hi{};
    RetargetJacobian<20, 16> jac{};
    for (int i = 0; i < 16; ++i) {
        lo[i] = cal[i].model_min_rad;
        hi[i] = cal[i].model_max_rad;
        pose.motor_jacobian[i * 16 + i] = 1.;
    }
    feedback.set_motor_limits(lo, hi);
    std::uint64_t now = 1'000'000'000;
    for (int row : {10, 12, 13, 14, 15}) {
        const bool lateral = row >= 12;
        const int joint = lateral ? 5 + (row - 12) * 4 : 16;
        const double limit = lateral ? 5. : 8.5;
        const double input = simulated ? (lateral ? .133 : .136) : .30;
        for (double sign : {-1., 1.}) {
            for (double leverage : {lateral ? -.88 : .528, lateral ? .88 : .58}) {
                jac.fill(0.);
                jac[joint * 16 + row] = leverage;
                feedback.reset(now);
                glove.motor_rad = pose.motor_rad = {};
                auto step = [&](double value, double gap, bool fresh = true, bool geometry = true) {
                    now += 20'000'000;
                    if (fresh) hand.received_ns = now;
                    glove.received_ns.fill(now);
                    glove.oldest_ns = now;
                    hand.load[joint] = sign * value;
                    Vec20 target{};
                    target[joint] = sign * gap;
                    const auto out = feedback.step(target, hand, glove, pose, jac, {}, geometry ? now : 0, now);
                    feedback.acknowledge_torque(out.model_motor_nm);
                    for (int i = 0; i < 16; ++i) {
                        if (i != row) assert(out.model_motor_nm[i] == 0.);
                        else assert(std::abs(out.model_motor_nm[i]) <= limit);
                    }
                    return out.model_motor_nm[row];
                };
                auto settle = [&](double value, double gap) {
                    for (int i = 0; i < 20; ++i) step(value, gap);
                    return step(value, gap);
                };
                const double gap = simulated ? 0. : .08;
                settle(0., 0.);
                if (!simulated) {
                    assert(std::abs(settle(.30, .0)) <= 1.5);
                    if (lateral && hardness > 0.) {
                        // 每个点从未受阻状态开始，检查首次侧推时中段也能渐进建力。
                        auto push = [&](double amps, double lag) {
                            settle(0., 0.);
                            return -std::copysign(1., sign * leverage) * settle(amps, lag) / hardness;
                        };
                        const auto light = push(.15, .08);
                        const auto medium = push(.20, .08);
                        assert(light > 2. && medium > light && medium < 4.9);
                        const auto base = push(.30, .0);
                        const auto early = push(.30, .014);
                        const auto partial = push(.30, .025);
                        const auto full = push(.30, .045);
                        assert(base < 1. && early > base + .5 && partial > early && full > partial);
                        assert(std::abs(push(.30, .059) - push(.30, .061)) < .1);
                        hand.velocity_rad_s[joint] = .5 * sign;
                        assert(std::abs(push(.30, .055) - base) < .001);
                        hand.velocity_rad_s[joint] = 0.;
                        assert(push(.08, .08) < .2 && push(.12, .08) > .9);
                    }
                    settle(0., 0.);
                }
                const double first = step(input, gap);
                assert(std::abs(first) <= (lateral ? .901 : 1.101));
                step(input, gap);
                const double building = step(input, gap);
                assert(std::abs(step(input, gap, false)) <= std::abs(building) + 1e-9);
                const double held = settle(input, gap);
                const double resistance = -std::copysign(1., sign * leverage) * held;
                if (hardness == 0.) assert(held == 0.);
                else {
                    const double min_support = lateral ? 3.5 : (simulated ? 6.5 : 4.5);
                    assert(resistance > min_support * hardness);
                    assert(resistance <= limit * hardness + 1e-9);
                }
                assert(step(input, -.03) == 0.);
                assert(step(input, gap, true, false) == 0.);
                assert(settle(0., 0.) == 0.);
                if (lateral) {
                    jac[joint * 16 + row] = .04;
                    assert(std::abs(settle(input, gap)) < .3);
                    jac[joint * 16 + row] = leverage;
                    const double stop = sign * leverage > 0. ? lo[row] : hi[row];
                    glove.motor_rad[row] = pose.motor_rad[row] = stop;
                    assert(settle(input, gap) == 0.);
                    glove.motor_rad[row] = pose.motor_rad[row] = stop - std::copysign(.004, stop);
                    const auto near_stop = settle(input, gap);
                    if (hardness > 0.) assert(std::abs(near_stop) < .85 * std::abs(held));
                    // 反向投影先卸力，向行程内部施力不受外推保护限制。
                    jac[joint * 16 + row] = -leverage;
                    assert(step(input, gap) == 0.);
                    const auto inward = settle(input, gap);
                    if (hardness > 0.) assert(inward * stop < 0. && std::abs(inward) >= .95 * std::abs(held));
                    if (!simulated) {
                        // 同指屈伸几乎抵消侧摆，不能因为净投影很小但同号就恢复整段增益。
                        jac[(joint - 1) * 16 + row] = leverage * 1.20 * .99999;
                        hand.load[joint - 1] = sign * input;
                        assert(std::abs(settle(input, gap)) < .01);
                    }
                }
                hand.load.fill(0.);
            }
        }
    }
}

struct IdleHandTransport final : real_hand::Transport {
    real_hand::Feedback state;
    std::atomic<bool> cancel{false};
    bool cancel_before_enable{}, cancel_during_confirmation{};
    int prepared{}, sent{}, enabled{}, stopped{}, cleared{};
    real_hand::Identity connect(const RealHandOptions& o) override {
        real_hand::Identity info{o.model, o.hand, o.serial_number, o.preflight_firmware_version};
        info.lower.fill(-1.);
        info.upper.fill(1.);
        state.complete = true;
        state.online.fill(1);
        return info;
    }
    real_hand::Feedback feedback() override {
        state.position_ns = state.diagnostics_ns = real_hand::monotonic_ns();
        if (cancel_during_confirmation && enabled) cancel = true;
        return state;
    }
    void prepare(const RealHandOptions& options) override {
        assert(options.mit_kp == 5.0 && options.mit_kd == 0.1);
        assert(options.effort_limit == -1.0);
        ++prepared;
    }
    void send(const real_hand::Angles&) override {
        ++sent;
        if (cancel_before_enable) cancel = true;
    }
    void enable() override { ++enabled; state.enabled.fill(1); }
    void stop(bool) override { ++stopped; state.enabled.fill(0); }
    void clear_fault() override { ++cleared; state.errors.fill(0); }
    void release() override {}
};

void check_idle_home_preflight() {
    enum class Case { partial, fault, cancelled, waiting, warning, ordinary };
    for (auto scenario : {Case::partial, Case::fault, Case::cancelled, Case::waiting, Case::warning, Case::ordinary}) {
        auto transport = std::make_unique<IdleHandTransport>();
        auto* f = transport.get();
        if (scenario == Case::partial) f->state.enabled[17] = 1;
        if (scenario == Case::fault || scenario == Case::warning || scenario == Case::ordinary)
            f->state.errors[13] = 1;
        f->state.warnings[13] = scenario == Case::warning;
        f->cancel_before_enable = scenario == Case::cancelled;
        f->cancel_during_confirmation = scenario == Case::waiting;
        WujiHandDevice hand({"TEST", "fake", "2.13.1", false}, "2.13.1", {},
                            scenario != Case::ordinary, std::move(transport));
        hand.connect();
        if (scenario == Case::partial) {
            const auto state = hand.read();
            assert(state.enabled[17] && !state.enabled[0]);
        }
        if (scenario == Case::fault) {
            bool rejected = false;
            try { hand.read(); } catch (const std::exception&) { rejected = true; }
            assert(rejected);
        }
        bool failed = false;
        try {
            if (scenario == Case::ordinary) hand.enable();
            else hand.enable_for_home(&f->cancel);
        } catch (const std::exception&) { failed = true; }
        assert(failed == (scenario != Case::warning && scenario != Case::ordinary));
        if (!failed) hand.disable();
        hand.close();
        assert(f->cleared == (scenario == Case::ordinary ? 1 : 0));
        if (scenario == Case::partial || scenario == Case::fault)
            assert(!f->prepared && !f->sent && !f->enabled && !f->stopped);
        if (scenario == Case::cancelled) assert(f->sent == 1 && !f->enabled);
        if (scenario == Case::waiting) assert(f->enabled == 1 && f->stopped == 1);
        if (!failed) assert(f->enabled == 1);
    }
}

class RecordingHandDevice final : public HandDevice<20> {
public:
    RecordingHandDevice(std::unique_ptr<HandDevice<20>> inner, std::vector<std::string>& log, std::mutex& m)
        : inner_(std::move(inner)), log_(log), mutex_(m) {}
    void connect() override { inner_->connect(); }
    HandState<20> read() override { return inner_->read(); }
    const HandDescriptor<20>& descriptor() const override { return inner_->descriptor(); }
    void enable() override { inner_->enable(); }
    void home(const std::atomic<bool>* stop_requested = nullptr) override {
        { std::lock_guard<std::mutex> lock(mutex_); log_.push_back("hand.home"); }
        inner_->home(stop_requested);
        { std::lock_guard<std::mutex> lock(mutex_); log_.push_back("hand.homed"); }
    }
    void send(const JointArray<20>& t, std::uint64_t until) override { inner_->send(t, until); }
    JointArray<20> submit_position(const JointArray<20>& t, std::uint64_t until) override {
        return inner_->submit_position(t, until);
    }
    void disable() override {
        { std::lock_guard<std::mutex> lock(mutex_); log_.push_back("hand.disable"); }
        inner_->disable();
    }
    void close() override {
        { std::lock_guard<std::mutex> lock(mutex_); log_.push_back("hand.close"); }
        inner_->close();
    }
private:
    std::unique_ptr<HandDevice<20>> inner_;
    std::vector<std::string>& log_;
    std::mutex& mutex_;
};

class RecordingGloveDevice final : public GloveDeviceT<16> {
public:
    RecordingGloveDevice(std::unique_ptr<GloveDeviceT<16>> inner, std::vector<std::string>& log, std::mutex& m)
        : inner_(std::move(inner)), log_(log), mutex_(m) {}
    void connect() override { inner_->connect(); }
    Frame read() override { return inner_->read(); }
    std::array<EncosMotorCalibration, 16> calibration() const override { return inner_->calibration(); }
    std::array<std::uint64_t, 16> last_command_write_ns() const override { return inner_->last_command_write_ns(); }
    void home() override { inner_->home(); }
    void home_soft(double duration_s, double tolerance_rad, const std::atomic<bool>* abort_requested) override {
        { std::lock_guard<std::mutex> lock(mutex_); log_.push_back("glove.home_soft"); }
        inner_->home_soft(duration_s, tolerance_rad, abort_requested);
    }
    void mark_homed() override { inner_->mark_homed(); }
    void enable_force() override { inner_->enable_force(); }
    VecG write_position(const VecG& v, std::uint64_t until) override { return inner_->write_position(v, until); }
    VecG write_torque(const VecG& v, std::uint64_t until) override { return inner_->write_torque(v, until); }
    ImpedanceSub write_impedance(const ImpedanceCmd& v, std::uint64_t until) override {
        return inner_->write_impedance(v, until);
    }
    void disable() override {
        { std::lock_guard<std::mutex> lock(mutex_); log_.push_back("glove.disable"); }
        inner_->disable();
    }
    void close() override {
        { std::lock_guard<std::mutex> lock(mutex_); log_.push_back("glove.close"); }
        inner_->close();
    }
private:
    std::unique_ptr<GloveDeviceT<16>> inner_;
    std::vector<std::string>& log_;
    std::mutex& mutex_;
};

enum class ShutdownCase { idle_home, expired_command, external_fault };

void check_shutdown(ShutdownCase scenario, const std::filesystem::path& root,
                    const HandDescriptor<20>& descriptor,
                    const std::array<EncosMotorCalibration, 16>& calibration,
                    ControlOptionsT<16> options) {
    std::vector<std::string> events;
    std::mutex mutex;
    auto hand = std::make_unique<RecordingHandDevice>(
        std::make_unique<simulation::WujiSimDevice>(root / "assets/wuji-hand2/body", descriptor, false),
        events, mutex);
    auto glove = std::make_unique<RecordingGloveDevice>(
        std::make_unique<simulation::FakeGloveT<16>>(calibration), events, mutex);
    auto model = std::make_unique<WujiRetarget>(root / "config/retargeting/wuji/right_16dof.yaml", false);
    options.force_feedback = false;
    options.driver_impedance_feedback = false;
    options.glove_output = scenario != ShutdownCase::idle_home;
    ControlSession<20, 16> session(options, std::move(hand), std::move(model), nullptr, std::move(glove));
    session.connect();
    if (scenario == ShutdownCase::idle_home) {
        session.home_both_and_stop();
    } else {
        session.enable();
        const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const auto tick = session.step_direct_positions({}, {}, now);
        assert(tick.hand.enabled[0]);
        if (scenario == ShutdownCase::external_fault) {
            // 主循环在会话外遇到异常，直接请求故障停机。
            session.stop_on_fault();
        } else {
            bool rejected = false;
            try {
                session.step_direct_positions({}, {}, 0);
            } catch (const std::runtime_error& e) {
                rejected = std::string(e.what()).find("stale or future source timestamp") != std::string::npos;
            }
            assert(rejected);
        }
    }
    // 入口在异常收尾时可能再次请求停止，不能触发二次动作或关闭。
    const auto previous_events = events;
    session.stop();
    assert(events == previous_events);
    const auto once = [&](const std::string& event) {
        assert(std::count(events.begin(), events.end(), event) == 1);
        return std::find(events.begin(), events.end(), event);
    };
    const auto hand_disabled = once("hand.disable");
    const auto glove_disabled = once("glove.disable");
    // 仅允许一次机械手回零，故障用例中这一回发生在正常启动时。
    assert(once("hand.home") < once("hand.homed"));
    assert(once("hand.homed") < hand_disabled);
    assert(hand_disabled < once("hand.close"));
    assert(hand_disabled < once("glove.close"));
    assert(glove_disabled < once("glove.close"));
    if (scenario == ShutdownCase::idle_home) {
        assert(once("glove.home_soft") < glove_disabled);
    } else {
        assert(hand_disabled < glove_disabled);
        assert(std::find(events.begin(), events.end(), "glove.home_soft") == events.end());
    }
}
}  // namespace

int main() {
    check_idle_home_preflight();
    using namespace motorhand::native;
    namespace wj = motorhand::native::wuji;
    namespace sim = motorhand::native::simulation;
    const std::vector<std::string> home{"servo-home", "--execute", "--serial", "TEST-SN",
        "--hand", "right", "--glove-model", "16dof", "--mapping", "test.json", "--approved-firmware", "2.13.1"};
    const auto real_home = wj::parse_options(home);
    assert(real_home.execute && !real_home.simulation && !real_home.feedback && real_home.serial == "TEST-SN");
    const auto fake_home = wj::parse_options({"servo-home", "--simulation", "--fake-glove"});
    assert(fake_home.simulation && fake_home.fake_glove && !fake_home.execute);
    const auto reject_home = [](const std::vector<std::string>& args) {
        try { wj::parse_options(args); }
        catch (const std::invalid_argument&) { return; }
        assert(false && "缺少身份信息或混合仿真与硬件的回零请求必须被拒绝");
    };
    for (std::size_t i = 1; i < home.size(); i += i == 1 ? 1 : 2) {
        auto missing = home;
        missing.erase(missing.begin() + i, missing.begin() + i + (i == 1 ? 1 : 2));
        reject_home(missing);
    }
    reject_home({"servo-home", "--simulation"});
    reject_home({"servo-home", "--simulation", "--fake-glove", "--loop"});
    reject_home({"servo-home", "--simulation", "--fake-glove", "--feedback"});
    reject_home({"servo-home", "--simulation", "--fake-glove", "--trajectory", "foo"});
    const auto root = std::filesystem::current_path();
    const auto mapping16 = root.parent_path() / "hardware/encos_g4_gateway_16dof/config/right_sim_mapping_16dof.json";
    const auto contact_cfg = root / "config/feedback/wuji-contact-impedance-right.json";
    const auto linear16_cfg = root / "config/feedback/wuji-max-torque-linear-right-16dof.json";

    auto model = std::make_unique<WujiRetarget>(root / "config/retargeting/wuji/right_16dof.yaml", false);
    HandDescriptor<20> desc;
    desc.identity = {"wuji", "SIM-WUJI-RIGHT", "mujoco-4.0.0", false};
    desc.joint_names = model->joint_names();
    desc.lower_rad = model->lower_limits();
    desc.upper_rad = model->upper_limits();
    desc.load_unit = HandLoadUnit::newton_metre;
    desc.load_source = wj::sim_contact_load_source;
    desc.online_source = HandStatusSource::complete_state_packet;
    desc.enabled_source = HandStatusSource::device_report;

    auto device = std::make_unique<sim::WujiSimDevice>(root / "assets/wuji-hand2/body", desc, true);
    EncosDriverT<16> cal_only(mapping16.string(), linear16_cfg.string());
    const auto cal = cal_only.calibration();
    EncosDriver16 real_driver(mapping16.string(), linear16_cfg.string(), wj::real_current_limits);
    const auto real_cal = real_driver.calibration();
    for (int i = 0; i < 16; ++i) {
        if (i < 12) assert(real_cal[i].raw_torque_limit_nm == cal[i].raw_torque_limit_nm);
        else {
            assert(cal[i].raw_torque_limit_nm == 5.);
            assert(real_cal[i].raw_torque_limit_nm == 7.);
        }
    }
    for (double hardness : {1., .35}) check_quantized_release(contact_cfg, linear16_cfg, real_cal, hardness);
    check_pinch_stability(root);
    check_abduction(contact_cfg, linear16_cfg, cal);
    for (double hardness : {1., .35, 0.}) {
        for (auto source : {wj::current_load_source, wj::sim_contact_load_source}) {
            check_wuji_target_axes(contact_cfg, linear16_cfg, cal, source == wj::sim_contact_load_source, hardness);
            wj::Feedback16 controller(contact_cfg, linear16_cfg, true, cal, source, 0, hardness);
            test::check_finger_flexion(controller, source, source == wj::current_load_source, hardness);
        }
    }
    auto fake = std::make_unique<sim::FakeGloveT<16>>(cal);

    std::vector<std::string> shutdown_log;
    std::mutex log_mutex;
    auto rec_hand = std::make_unique<RecordingHandDevice>(std::move(device), shutdown_log, log_mutex);
    auto rec_glove = std::make_unique<RecordingGloveDevice>(std::move(fake), shutdown_log, log_mutex);

    ControlOptionsT<16> o;
    o.asset_root = root / "assets/hand_motor_16dof";
    o.glove_mapping = mapping16;
    o.left = false;
    o.linear_feedback = linear16_cfg;
    o.force_feedback = true;
    o.glove_output = true;
    o.driver_impedance_feedback = true;
    o.driver_impedance_override = load_driver_impedance_config_for<16>(
        (root / "config/feedback/wuji-driver-impedance-right-16dof.json").string());
    o.feedback_hardness = 0.3;
    o.home_hand_on_enable = true;
    o.home_glove_on_stop = true;
    o.stop_home_duration_s = 0.2;

    check_shutdown(ShutdownCase::idle_home, root, desc, cal, o);
    check_shutdown(ShutdownCase::expired_command, root, desc, cal, o);
    check_shutdown(ShutdownCase::external_fault, root, desc, cal, o);

    auto fb = std::make_unique<wj::FeedbackT<16>>(contact_cfg, linear16_cfg, false, cal, desc.load_source, 0);
    ControlSession<20, 16> session(o, std::move(rec_hand), std::move(model), std::move(fb), std::move(rec_glove));
    session.connect();
    session.enable();

    // First exercise position mode (like 真机演示 / 回零保位), then transition into 人手接管.
    const auto now_ns = [] {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    };
    JointArray<20> zero_hand{};
    GloveVec<16> zero_glove{};
    for (int i = 0; i < 4; ++i) {
        auto tick = session.step_direct_positions(zero_hand, zero_glove, now_ns());
        assert(!tick.takeover);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }

    session.request_takeover(true);
    for (int i = 0; i < 12; ++i) {
        auto tick = session.step_takeover();
        assert(tick.hand.connected);
        assert(tick.takeover);
        for (double v : tick.hand.position_rad) assert(std::isfinite(v));
        for (double v : tick.hand_target) assert(std::isfinite(v));
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    session.stop();

    // Verify WujiHand2 is disabled BEFORE glove home_soft() runs, preventing the 100ms command-deadline watchdog latch.
    const auto it_hand_disable = std::find(shutdown_log.begin(), shutdown_log.end(), "hand.disable");
    const auto it_glove_home = std::find(shutdown_log.begin(), shutdown_log.end(), "glove.home_soft");
    assert(it_hand_disable != shutdown_log.end());
    assert(it_glove_home != shutdown_log.end());
    assert(it_hand_disable < it_glove_home);
    assert(std::count(shutdown_log.begin(), shutdown_log.end(), "hand.disable") == 1);

    std::cout << "wuji_16dof_native_test PASS\n";
    return 0;
}
