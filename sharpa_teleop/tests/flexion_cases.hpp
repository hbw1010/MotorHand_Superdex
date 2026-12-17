#pragma once
#include "common/feedback.hpp"
#include <cassert>
#include <cmath>

namespace motorhand::native::test {

// 在反馈入口注入独立的关节负载，分开验证映射、保护及不同机型的单位。
template <std::size_t N>
void check_finger_flexion(HandFeedback<N, 16>& feedback, const std::string& source,
                          bool amperes, double hardness) {
    constexpr std::array<int, 4> mcp = N == 22 ? std::array<int, 4>{5, 9, 13, 18}
                                              : std::array<int, 4>{4, 8, 12, 16};
    GlovePose16 pose{};
    GloveFrame16 glove{};
    RetargetJacobian<N, 16> jac{};
    HandState<N> hand{};
    hand.connected = hand.has_load = hand.has_velocity = true;
    hand.online.fill(true);
    hand.enabled.fill(true);
    hand.load_unit = amperes ? HandLoadUnit::ampere : HandLoadUnit::newton_metre;
    hand.load_source = source;
    Vec16 lo{}, hi{};
    lo.fill(-1.);
    hi.fill(1.);
    feedback.set_motor_limits(lo, hi);
    for (int i = 0; i < 16; ++i) pose.motor_jacobian[i * 16 + i] = 1.;
    for (int f = 0; f < 4; ++f) {
        jac[16 * mcp[f] + 4 + f * 2] = 1.;
        jac[16 * (mcp[f] + 2) + 5 + f * 2] = 1.;
    }
    std::uint64_t now = 1'000'000'000;
    JointArray<N> goal{};
    auto step = [&](double load, double gap, double speed = 0., bool valid = true) {
        now += 20'000'000;
        hand.received_ns = glove.oldest_ns = now;
        glove.received_ns.fill(now);
        for (int col : mcp) {
            hand.load[col] = load;
            hand.velocity_rad_s[col] = speed;
            goal[col] = gap;
        }
        const auto out = feedback.step(goal, hand, glove, pose, jac, {}, valid ? now : 0, now);
        feedback.acknowledge_torque(out.model_motor_nm);
        return out;
    };
    const auto settle = [&](double load, double gap, double speed = 0.) {
        for (int k = 0; k < 24; ++k) step(load, gap, speed);
        return step(load, gap, speed);
    };

    // 已进入建力段时，只有灵巧手和手套都更新，才允许继续上升。
    for (bool repeat_hand : {false, true}) {
        feedback.reset(now);
        settle(0., 0.);
        for (int k = 0; k < 3; ++k) step(.30, .08);
        const auto previous = step(.30, .08);
        now += 20'000'000;
        if (repeat_hand) {
            glove.oldest_ns = now;
            glove.received_ns.fill(now);
        } else {
            hand.received_ns = now;
        }
        const auto repeated = feedback.step(goal, hand, glove, pose, jac, {}, glove.oldest_ns, now);
        feedback.acknowledge_torque(repeated.model_motor_nm);
        assert(std::abs(repeated.model_motor_nm[4]) <= std::abs(previous.model_motor_nm[4]) + 1e-9);
        const auto release = step(0., 0.);
        assert(std::abs(release.model_motor_nm[4]) < .5);
    }

    // 反向的同指分量几乎抵消时，不能把剩余的微小净投影当成完整负载。
    if (amperes) {
        feedback.reset(now);
        settle(0., 0.);
        jac[6 * 16 + 4] = -.99999;
        hand.load[6] = .30;
        assert(std::abs(settle(.30, .08).model_motor_nm[4]) < .01);
        jac[6 * 16 + 4] = 0.;
        hand.load = {};
    }
    for (double sign : {1., -1.}) {
        feedback.reset(now);
        hand.load = {};
        settle(0., 0.);
        const double load = sign * (amperes ? .30 : .08);
        const auto no_load = settle(0., sign * .1);
        if (!amperes) {
            // 小力矩只有在确有阻挡时才需要明显反馈。独立空载抖动仍需过滤。
            const auto light = settle(sign * .05, sign * .08);
            if (hardness > 0.) assert(-sign * light.model_motor_nm[4] > 1. * hardness);
            settle(0., 0.);
            if constexpr (N == 22) {
                assert(settle(sign * .05, 0.).model_motor_nm[4] == 0.);
                assert(settle(sign * .05, sign * .08, sign * 1.5).model_motor_nm[4] == 0.);
                settle(0., 0.);
            }
        }
        const auto first = step(load, sign * .08);
        const auto hold = settle(load, sign * .08);
        const auto blocked = settle(load, sign * .12);
        for (int i = 4; i < 12; i += 2) {
            assert(no_load.model_motor_nm[i] == 0.);
            assert(std::abs(first.model_motor_nm[i]) <= 1.101);
            const double effort = -sign * hold.model_motor_nm[i];
            if (hardness > 0.) {
                assert(effort > 3.0 * hardness && effort <= 8.5 * hardness);
                assert(-sign * blocked.model_motor_nm[i] > effort);
            } else {
                assert(effort == 0. && hold.model_motor_kd[i] == 0.);
            }
            assert(hold.model_motor_nm[i + 1] == 0.);
        }
        for (int i : {0, 1, 2, 3, 12, 13, 14, 15}) assert(hold.model_motor_nm[i] == 0.);
        const auto brake = step(load, -sign * .03);
        assert(brake.model_motor_nm[4] == 0. && brake.model_motor_kd[4] == 0.);
        const auto strong = settle(sign * 2., sign * .2);
        assert(std::abs(strong.model_motor_nm[4]) <= 8.5 * hardness + 1e-9);
        const auto invalid = step(load, sign * .08, 0., false);
        assert(!invalid.active && invalid.model_motor_nm[4] == 0.);
        assert(settle(0., 0.).model_motor_nm[4] == 0.);
        const auto fast = settle(sign * .10, sign * .08, sign * 3.);
        assert(std::abs(fast.model_motor_nm[4]) < .1);
        // PIP 单独受阻时也应建立阻力，不得误带动无交叉投影的 MCP。
        for (int col : mcp) {
            hand.load[col + 2] = load;
            goal[col + 2] = sign * .08;
        }
        const auto pip = settle(0., 0.);
        for (int i = 5; i < 12; i += 2) {
            if (hardness > 0.) assert(-sign * pip.model_motor_nm[i] > 3. * hardness);
            assert(pip.model_motor_nm[i - 1] == 0.);
        }
        hand.load = {};
        goal = {};
        if (amperes) {
            // 启动偏置消失不能制造反向负载。低速保持电流也不能单独触发增强。
            feedback.reset(now);
            settle(sign * .10, 0.);
            assert(settle(0., 0.).model_motor_nm[4] == 0.);
            assert(std::abs(settle(sign * .34, sign * .0358).model_motor_nm[4]) < 1.5);
            // 启动时有明显预载则保留小角差保护。越过旧门槛时，阻力应连续。
            const auto tracking = settle(sign * .44, sign * .059);
            const auto entering = settle(sign * .44, sign * .061);
            assert(std::abs(tracking.model_motor_nm[4]) >= 3. * hardness);
            assert(std::abs(entering.model_motor_nm[4] - tracking.model_motor_nm[4]) < .25);
        } else if constexpr (N == 22) {
            // 低速单轴空载保持与有同指负载的慢速挤压。
            settle(0., 0.);
            assert(std::abs(settle(sign * .136, sign * .0034).model_motor_nm[4]) < .4);
            jac[5 * 16 + 12] = .35;
            jac[6 * 16 + 12] = .45;
            const auto moving = settle(sign * .30, 0., sign * 1.10);
            assert(std::abs(moving.model_contact_nm[12]) < .01);
            jac[5 * 16 + 12] = jac[6 * 16 + 12] = 0.;
            const auto press = settle(sign * .30, 0., sign * .70);
            if (hardness > 0.) assert(-sign * press.model_motor_nm[4] > 3. * hardness);
        }
    }
}

} // namespace motorhand::native::test
