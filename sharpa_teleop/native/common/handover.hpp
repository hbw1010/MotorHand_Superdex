#pragma once
#include "common/hand.hpp"
#include "common/session_options.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace motorhand::native {
using FingerMask = std::array<bool, 5>;

template <std::size_t N>
constexpr std::size_t hand_finger(std::size_t axis) {
    static_assert(N == 20 || N == 22);
    if constexpr (N == 20) return axis / 4;
    return axis < 5 ? 0 : axis < 9 ? 1 : axis < 13 ? 2 : axis < 17 ? 3 : 4;
}

// 演示回放和在线策略只覆盖已受保护手指的目标，其余关节直接跟随期望轨迹。
template <std::size_t N>
JointArray<N> preserve_grasp(JointArray<N> target, const JointArray<N>& submitted, const FingerMask& held) {
    for (std::size_t i = 0; i < N; ++i)
        if (held[hand_finger<N>(i)] && std::isfinite(target[i])) target[i] = submitted[i];
    return target;
}

// 手套数组按模型关节顺序排列。16 轴版最后四个电机对应食指至小指侧摆。
constexpr std::size_t glove_finger(std::size_t axis) {
    return axis < 4 ? 0 : axis < 12 ? 1 + (axis - 4) / 2 : axis - 11;
}

// 接管后使用固定参考，不累计沿途运动量。未动手指不接受全手重定向的串扰。
template <std::size_t N, std::size_t G>
class RelativeTakeover {
    GloveVec<G> initial_{}, last_{};
    JointArray<N> raw_origin_{}, goal_{};
public:
    void begin(const GloveVec<G>& glove, const JointArray<N>& raw, const JointArray<N>& anchor) {
        initial_ = last_ = glove;
        raw_origin_ = raw;
        goal_ = anchor;
    }

    // 仅在没有待执行的限速余量、也没有新的手套输入时，拒绝交还可继续沿用原参考。
    bool settled(const GloveVec<G>& glove, const JointArray<N>& submitted, double deadband) const {
        for (std::size_t j = 0; j < N; ++j)
            if (std::abs(submitted[j] - goal_[j]) > 1e-8) return false;
        for (std::size_t i = 0; i < G; ++i)
            if (std::abs(glove[i] - last_[i]) > deadband) return false;
        return true;
    }

    template<class Solve>
    JointArray<N> update(const GloveVec<G>& glove, const JointArray<N>& anchor,
                         const JointArray<N>& lower, const JointArray<N>& upper,
                         double deadband, Solve solve) {
        FingerMask moved{}, displaced{};
        for (std::size_t i = 0; i < G; ++i) {
            const auto f = glove_finger(i);
            moved[f] |= std::abs(glove[i] - last_[i]) > deadband;
            displaced[f] |= std::abs(glove[i] - initial_[i]) > deadband;
        }
        bool need_solve = false;
        for (std::size_t f = 0; f < moved.size(); ++f) need_solve |= moved[f] && displaced[f];
        const auto raw = need_solve ? solve() : raw_origin_;
        for (std::size_t j = 0; j < N; ++j) {
            const auto f = hand_finger<N>(j);
            if (!displaced[f]) goal_[j] = anchor[j];
            else if (moved[f])
                goal_[j] = std::clamp(anchor[j] + (raw[j] - raw_origin_[j]), lower[j], upper[j]);
        }
        for (std::size_t i = 0; i < G; ++i) {
            const auto f = glove_finger(i);
            if (!displaced[f]) last_[i] = initial_[i];
            else if (moved[f]) last_[i] = glove[i];
        }
        return goal_;
    }
};

// 负载和受阻误差只用于判断是否允许交还，不根据负载下降自动加力。
template <std::size_t N>
class GraspGuard {
    static constexpr std::uint64_t release_ns = 80'000'000;
    std::array<std::uint64_t, 5> last_contact_{}, weak_since_{};
    std::array<double, 5> peak_{}, initial_load_{};
    FingerMask protected_{}, required_{};
    bool waiting_ = false;
public:
    const FingerMask& fingers() const { return protected_; }
    bool waiting_for_contact() const { return waiting_; }

    void observe(const HandState<N>& state, const JointArray<N>& submitted) {
        const bool sim = state.load_source.find("mujoco-contact") != std::string::npos;
        const double load_on = sim ? .005 : state.load_unit == HandLoadUnit::ampere ? .12 : .045;
        FingerMask detected{};
        peak_.fill(0.);
        for (std::size_t j = 0; j < N; ++j) {
            const auto f = hand_finger<N>(j);
            const double load = state.has_load ? std::abs(state.load[j]) : 0.;
            peak_[f] = std::max(peak_[f], load);
            const double gap = std::abs(submitted[j] - state.position_rad[j]);
            const bool slow = !state.has_velocity || std::abs(state.velocity_rad_s[j]) < .2;
            detected[f] |= sim ? load >= load_on :
                (slow && ((gap >= .012 && load >= load_on) || gap >= .06 || load >= 2.5 * load_on));
        }
        for (std::size_t f = 0; f < protected_.size(); ++f) {
            if (detected[f]) last_contact_[f] = state.received_ns;
            protected_[f] = last_contact_[f] && state.received_ns - last_contact_[f] < release_ns;
        }
    }

    void begin_return() {
        required_ = protected_;
        initial_load_ = peak_;
        weak_since_.fill(0);
    }
    template<std::size_t G>
    const char* conflict(const JointArray<N>& anchor, const JointArray<N>& candidate,
                         std::uint64_t stamp, const ControlOptionsT<G>& options) {
        waiting_ = false;
        for (std::size_t f = 0; f < required_.size(); ++f) {
            if (!required_[f]) continue;
            if (!protected_[f]) return "contact_lost";
            if (last_contact_[f] == stamp && peak_[f] >= .35 * initial_load_[f]) {
                weak_since_[f] = 0;
            } else {
                waiting_ = true;
                if (!weak_since_[f]) weak_since_[f] = stamp;
                else if (stamp - weak_since_[f] >= release_ns) return "contact_lost";
            }
        }
        for (std::size_t j = 0; j < N; ++j) {
            const double delta = std::abs(candidate[j] - anchor[j]);
            const auto f = hand_finger<N>(j);
            if ((protected_[f] || required_[f]) && delta > options.handover_grasp_delta_rad)
                return "grasp_conflict";
        }
        return nullptr;
    }
};
} // namespace motorhand::native
