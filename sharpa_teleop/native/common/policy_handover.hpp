#pragma once
#include "common/session.hpp"
#include "common/handover.hpp"
#include <algorithm>
#include <chrono>
#include <optional>
#include <stdexcept>
#include <utility>

namespace motorhand::native {

// 由已使能会话的控制线程持有。推理线程只收发观测和动作副本，不直接调用会话。
// 每个控制周期调用一次 step，等待推理时也不能停掉控制循环。
template<std::size_t N, std::size_t G, class Session = ControlSession<N, G>>
class PolicyHandover {
    static_assert(N == 22, "当前交还保护仅适用于 Sharpa 22 轴执行器");
public:
    struct Request {
        std::uint64_t generation{}, id{}, source_ns{};
        bool operator==(const Request& other) const {
            return generation == other.generation && id == other.id && source_ns == other.source_ns;
        }
    };
    struct Observation {
        Request request;
        HandState<N> hand;
        GloveFrameT<G> glove;
        JointArray<N> last_target; // 已交给驱动的目标，保留与受阻实测角之间的差值。
        std::uint64_t hand_submit_ns;
        std::array<bool, 5> protected_fingers;
        bool replan; // 交还首帧，策略应清空旧动作和历史观测，再基于本帧求解。
        FingerMask held_fingers{}; // 人工建立的握持，策略需明确决定何时接手这些手指。
        bool blending{};
    };
    struct Action {
        Request request;
        JointArray<N> target{};
        // 上层按 request 配对视觉或物体状态，使用时须带上最早的原始单调时间戳。
        std::optional<std::uint64_t> external_source_ns;
        // 仅在交还过渡完成后的全新观测上生效。未授权的手指继续维持人工预紧。
        FingerMask release_fingers{};
    };
    struct Cycle {
        ControlTick<N, G> tick;
        std::optional<Observation> observation;
    };
    enum class Mode { manual, replanning, automatic, faulted };
    using Clock = std::uint64_t (*)();

    explicit PolicyHandover(Session& session, std::uint64_t max_age_ns = hand_timeout_ns,
                            Clock clock = steady_now)
        : session_(session), max_age_(max_age_ns), clock_(clock) {
        if (!clock || !max_age_ || max_age_ > hand_timeout_ns)
            throw std::invalid_argument("策略观测有效期超出机械手反馈期限");
        take_over();
    }
    PolicyHandover(const PolicyHandover&) = delete;
    PolicyHandover& operator=(const PolicyHandover&) = delete;

    Mode mode() const { return mode_; }
    std::uint64_t generation() const { return generation_; }

    void take_over() {
        if (mode_ == Mode::faulted) throw std::logic_error("故障停机后不能重新接管");
        invalidate();
        mode_ = Mode::manual;
        refusal_.clear();
        held_.fill(false);
        manual_contacts_.fill(false);
        session_.request_takeover(true);
    }
    void request_policy() {
        if (mode_ != Mode::manual) throw std::logic_error("仅可从人工接管申请交还");
        invalidate();
        requested_at_ = clock_();
        refusal_.clear();
        held_ = manual_contacts_;
        mode_ = Mode::replanning;
    }

    Cycle step(const std::optional<Action>& reply = std::nullopt) {
        if (mode_ == Mode::faulted) throw std::logic_error("策略控制已故障停机");
        const auto now = clock_();
        // 新回包不能覆盖已过期的控制周期。等待期间保持原动作和原时间戳。
        if (mode_ == Mode::automatic && !fresh(active_source_, now)) stop_expired();
        if (mode_ == Mode::replanning && !fresh(requested_at_, now))
            return reject_return();
        if (pending_ && reply && reply->request == *pending_) {
            const auto external = reply->external_source_ns.value_or(pending_->source_ns);
            const auto source = std::min(pending_->source_ns, external);
            if (source < requested_at_ || external > now || !fresh(source, now)) {
                if (mode_ == Mode::automatic) stop_expired();
                return reject_return();
            } else {
                if (mode_ == Mode::replanning) {
                    session_.request_takeover(false);
                } else if (can_release_) {
                    for (std::size_t f = 0; f < held_.size(); ++f)
                        if (reply->release_fingers[f]) held_[f] = false;
                }
                mode_ = Mode::automatic;
                active_ = *reply;
                active_->target = preserve_grasp(reply->target, planning_target_, held_);
                active_source_ = source;
                pending_.reset();
            }
        }
        auto tick = mode_ == Mode::automatic
            ? session_.step_inference(active_->target, active_source_, active_source_ + max_age_)
            : session_.step_takeover();
        if (mode_ == Mode::automatic && (tick.takeover || tick.handover_blocked)) {
            take_over();
            refusal_ = tick.handover_reason;
        }
        if (tick.takeover) manual_contacts_ = tick.protected_fingers;
        if (mode_ == Mode::replanning) {
            // 观测送出后，等待期间人手仍有控制权。接触消失不能伪装成一次空手交还。
            bool changed = false;
            for (std::size_t f = 0; f < held_.size(); ++f) {
                if (held_[f] && !manual_contacts_[f])
                    return reject_return(std::move(tick), "contact_lost");
                changed |= held_[f] != manual_contacts_[f];
            }
            held_ = manual_contacts_;
            if (pending_) {
                for (std::size_t i = 0; i < N; ++i)
                    changed |= std::abs(tick.hand_target[i] - planning_target_[i]) > .005;
                if (changed) invalidate(); // 只换观测代次，不能续期最初的交还请求。
            }
        }
        if (mode_ == Mode::manual && !refusal_.empty()) {
            tick.handover_blocked = true;
            tick.handover_reason = refusal_;
        }

        std::optional<Observation> observation;
        if (mode_ != Mode::manual && !pending_) {
            const auto stamp = std::min({tick.hand.received_ns, tick.glove.oldest_ns, tick.hand_submit_ns});
            const auto sampled = clock_();
            if (stamp >= requested_at_ && fresh(stamp, sampled) &&
                tick.hand.received_ns <= sampled && tick.glove.oldest_ns <= sampled &&
                tick.hand_submit_ns <= sampled && (!active_ || stamp > active_->request.source_ns)) {
                pending_ = Request{generation_, ++next_id_, stamp};
                can_release_ = mode_ == Mode::automatic && !tick.handover_blending;
                if (mode_ == Mode::replanning) planning_target_ = tick.hand_target;
                observation = Observation{*pending_, tick.hand, tick.glove, tick.hand_target,
                                          tick.hand_submit_ns, tick.protected_fingers, mode_ == Mode::replanning,
                                          held_, tick.handover_blending};
            }
        }
        return {std::move(tick), std::move(observation)};
    }

private:
    static std::uint64_t steady_now() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    bool fresh(std::uint64_t stamp, std::uint64_t now) const {
        return stamp != 0 && stamp <= now && now - stamp < max_age_;
    }
    void invalidate() {
        ++generation_;
        pending_.reset();
        active_.reset();
    }
    Cycle reject_return() {
        return reject_return(session_.step_takeover(), "stale_action");
    }
    Cycle reject_return(ControlTick<N, G> tick, const char* reason) {
        take_over();
        manual_contacts_ = tick.protected_fingers;
        refusal_ = reason;
        tick.handover_blocked = true;
        tick.handover_reason = reason;
        return {std::move(tick), std::nullopt};
    }
    [[noreturn]] void stop_expired() {
        invalidate();
        mode_ = Mode::faulted;
        session_.stop_on_fault();
        throw std::runtime_error("自动策略动作过期，已失能");
    }
    Session& session_;
    const std::uint64_t max_age_;
    Clock clock_;
    Mode mode_ = Mode::manual;
    std::uint64_t generation_{}, next_id_{}, requested_at_{}, active_source_{};
    std::optional<Request> pending_;
    std::optional<Action> active_;
    JointArray<N> planning_target_{};
    FingerMask held_{}, manual_contacts_{};
    bool can_release_ = false;
    std::string refusal_;
};
} // namespace motorhand::native
