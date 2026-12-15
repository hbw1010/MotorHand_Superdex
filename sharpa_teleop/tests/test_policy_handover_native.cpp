#include "common/policy_handover.hpp"
#include <cassert>
#include <iostream>

namespace {
using namespace motorhand::native;
std::uint64_t now = 1'000'000'000;
constexpr std::uint64_t age = 100'000'000;
struct Session {
    using Tick = ControlTick<22, 16>;
    bool manual{}, reject{}, disabled{};
    int manual_ticks{}, policy_ticks{}, returns{};
    std::uint64_t source{}, sensor_delay{}, action_deadline{};
    double target = .45, grasp = .72;
    bool contact = true, blending = false;
    void request_takeover(bool value) {
        if (!value) ++returns;
        manual = value;
    }
    Tick sample() const {
        Tick t;
        t.takeover = manual;
        t.handover_blending = !manual && blending;
        t.hand.received_ns = now - sensor_delay;
        t.glove.oldest_ns = now - sensor_delay - 1;
        t.hand.position_rad[0] = .35;
        t.glove.motor_rad[0] = .14;
        t.hand_target[0] = target;
        t.hand_submit_ns = now;
        t.hand_target[5] = grasp;
        t.protected_fingers[1] = contact;
        return t;
    }
    Tick step_takeover() {
        assert(manual && !disabled);
        ++manual_ticks;
        return sample();
    }
    Tick step_inference(const JointArray<22>& q, std::uint64_t stamp, std::uint64_t deadline = 0) {
        assert(!manual && !disabled);
        ++policy_ticks;
        source = stamp;
        action_deadline = deadline;
        if (reject) manual = true;
        else { target = q[0]; grasp = q[5]; }
        auto tick = sample();
        tick.handover_blocked = reject;
        if (reject) tick.handover_reason = "持握保护";
        return tick;
    }
    void stop_on_fault() { disabled = true; }
};
using Bridge = PolicyHandover<22, 16, Session>;
std::uint64_t clock_ns() { return now; }
Bridge::Action reply(const Bridge::Observation& o, double target) {
    Bridge::Action action;
    action.request = o.request;
    action.target[0] = target;
    return action;
}
Bridge::Observation replan(Bridge& bridge) {
    bridge.request_policy();
    now += 10;
    auto result = bridge.step();
    assert(result.tick.takeover && result.observation && result.observation->replan);
    return *result.observation;
}

void round_trip() {
    Session s;
    Bridge bridge(s, age, clock_ns);
    const auto first = replan(bridge);
    assert(first.hand.position_rad[0] == .35 && first.glove.motor_rad[0] == .14);
    assert(first.last_target[0] == .45 && first.hand_submit_ns == now);
    assert(first.protected_fingers[1] && !first.protected_fingers[0]);
    assert(first.request.source_ns == now - 1);
    auto action = reply(first, .49);
    action.external_source_ns = now - 4;
    now += 12;
    auto running = bridge.step(action);
    assert(!running.tick.takeover && running.observation && !running.observation->replan);
    assert(s.source == *action.external_source_ns && s.target == .49);
    assert(s.action_deadline == *action.external_source_ns + age);
    const auto original_source = s.source;
    now += 25;
    assert(!bridge.step().observation && s.source == original_source);
    const auto next = reply(*running.observation, .51);
    auto cycle = bridge.step(next);
    assert(s.target == .51 && s.source == next.request.source_ns && cycle.observation);
    auto late = reply(*cycle.observation, .05);
    bridge.take_over();
    const auto calls = s.policy_ticks;
    assert(bridge.step(late).tick.takeover && s.policy_ticks == calls);
    s.target = .63;
    bridge.request_policy();
    s.sensor_delay = 10;
    assert(!bridge.step().observation); // 尚未取得申请后的新反馈
    s.sensor_delay = 0;
    now += 15;
    const auto fresh = bridge.step().observation;
    assert(fresh && fresh->replan && fresh->last_target[0] == .63);
    assert(fresh->request.generation != late.request.generation);
    assert(bridge.step(late).tick.takeover && s.policy_ticks == calls);
    auto mismatched = reply(*fresh, .2);
    ++mismatched.request.id;
    assert(bridge.step(mismatched).tick.takeover && s.policy_ticks == calls);
    assert(!bridge.step(reply(*fresh, .64)).tick.takeover);
    assert(s.target == .64 && s.returns == 2);
}

void manual_changes_invalidate_the_pending_plan() {
    Session s;
    Bridge bridge(s, age, clock_ns);
    const auto old = replan(bridge);
    s.target = .82;
    now += 20;
    const auto moved = bridge.step();
    assert(moved.tick.takeover && moved.observation && moved.observation->replan);
    assert(moved.observation->last_target[0] == .82);
    assert(bridge.step(reply(old, .05)).tick.takeover && !s.policy_ticks);
    now += 10;
    const auto resumed = bridge.step(reply(*moved.observation, .86));
    assert(!resumed.tick.takeover && s.target == .86 && s.grasp == .72);
    assert(resumed.observation);
    // 首次交还后的策略帧也不能意外解除人工预紧。
    now += 10;
    assert(!bridge.step(reply(*resumed.observation, .9)).tick.takeover);
    assert(s.grasp == .72);

    bridge.take_over();
    const auto holding = replan(bridge);
    s.contact = false;
    now += 10;
    const auto lost = bridge.step();
    assert(lost.tick.takeover && lost.tick.handover_reason == "contact_lost");
    assert(bridge.step(reply(holding, .2)).tick.handover_blocked && s.target == .9);
}

void only_a_new_post_transition_decision_can_release() {
    Session s;
    Bridge bridge(s, age, clock_ns);
    auto initial = replan(bridge);
    assert(initial.held_fingers[1] && initial.replan);
    auto open = [](const Bridge::Observation& observation) {
        auto cmd = reply(observation, .5);
        cmd.release_fingers[1] = true;
        return cmd;
    };
    s.blending = true;
    now += 10;
    auto transition = bridge.step(open(initial));
    assert(transition.observation && transition.observation->blending && s.grasp == .72);
    s.blending = false;
    now += 10;
    auto stable = bridge.step(open(*transition.observation));
    assert(stable.observation && !stable.observation->blending && s.grasp == .72);
    now += 10;
    auto released = bridge.step(open(*stable.observation));
    assert(released.observation && !released.observation->held_fingers[1] && s.grasp == 0.);
}

void stale_and_rejected_returns_require_new_request() {
    Session s;
    Bridge bridge(s, age, clock_ns);
    auto old = reply(replan(bridge), .1);
    now += age;
    const auto expired = bridge.step(old);
    assert(expired.tick.takeover && expired.tick.handover_blocked && !expired.tick.handover_reason.empty());
    assert(!s.disabled && !s.returns);
    assert(!bridge.step().observation && !s.policy_ticks);
    auto stale_image = reply(replan(bridge), .12);
    stale_image.external_source_ns = now - 20; // 图像来自此次交还申请前
    assert(bridge.step(stale_image).tick.takeover && !s.policy_ticks);
    assert(!bridge.step().observation);
    auto denied = reply(replan(bridge), .2);
    s.reject = true;
    auto blocked = bridge.step(denied);
    assert(blocked.tick.takeover && blocked.tick.handover_reason == "持握保护");
    s.reject = false;
    assert(!bridge.step(denied).observation && s.manual && s.returns == 1);
    auto accepted = reply(replan(bridge), .47);
    now += 50;
    const auto automatic = bridge.step(accepted);
    assert(!automatic.tick.takeover && automatic.observation);
    // 即使下一帧观测仍有效，也不允许用它掩盖已经过期的在执行动作。
    now = accepted.request.source_ns + age;
    bool failed = false;
    try { bridge.step(reply(*automatic.observation, .63)); } catch (const std::runtime_error&) { failed = true; }
    assert(failed && s.disabled && !s.manual && bridge.mode() == Bridge::Mode::faulted);
}
} // namespace

int main() {
    round_trip();
    manual_changes_invalidate_the_pending_plan();
    only_a_new_post_transition_decision_can_release();
    stale_and_rejected_returns_require_new_request();
    std::cout << "在线策略接管、重新规划及过期保护通过\n";
}
