#pragma once

#include "common/hand.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <nlohmann/json.hpp>

namespace motorhand::native {

// 空载偏置只抵消同向读数。偏置消失时不能凭空生成反向负载。
inline double remove_load_bias(double sample, double bias) {
    return sample * bias > 0. ? std::copysign(std::max(0., std::abs(sample) - std::abs(bias)), sample)
                              : sample;
}

// 只增强当前采样和低通结果仍然一致的力，释放时不放大滤波残留。
template <std::size_t N>
struct FlexionSample {
    const JointArray<N>& fraction;
    JointArray<N> load{}, error{}, deadband{}, baseline{};
    std::array<bool, N> baseline_pending{};
    void observe(int joint, double live, double filtered, double lag) {
        if (live * filtered > 0.)
            load[joint] = std::copysign(std::min(std::abs(live), std::abs(filtered)), live);
        error[joint] = lag;
    }
};

// 16 轴手套四指屈伸及 Wuji 拇指、侧摆反馈。只在同指主轴持续受力时增强。
// 输入是灵巧手关节力矩或电流，输出是手套模型轴的名义指令，不能当作实测力矩。
class FlexionResponse {
    struct Contact {
        int direction{};
        std::uint64_t since{};
        int samples{};
        std::uint64_t sustained_since{};
    };
    std::array<Contact, 16> contacts_{};
    static constexpr std::uint64_t max_gap_ns = 60'000'000;
    static constexpr std::uint64_t dwell_ns = 30'000'000;
    bool enabled_{}, new_pair_{}, valid_{};
    bool simulated_{};
    bool abduction_{};
    double abduction_load_gain_{1.}, pinky_mcp_leverage_gain_{1.};
    std::uint64_t hand_ns_{}, glove_ns_{};
    using Knots = std::array<double, 5>;
    // 与固定腕部 nominal-fingers 的 J5–12 曲线一致。Wuji 真机另用安培刻度。
    static constexpr Knots torque_nm{.03, .08, .16, .27745119178421784, 1.};
    static constexpr Knots nominal{.03, 6.5, 10.5, 11.5, 14.25};
    Knots current_a_{}, abduction_current_a_{}, thumb_current_a_{};
    bool separate_abduction_curve_{}, small_gap_current_{};

    static Knots read_current_knots(const nlohmann::json& knots, double minimum = .12) {
        Knots values{};
        if (!knots.is_array() || knots.size() != values.size())
            throw std::invalid_argument("Wuji 电流曲线需提供五个锚点");
        double previous = 0.;
        for (std::size_t i = 0; i < values.size(); ++i) {
            const double x = knots[i].get<double>();
            if (!std::isfinite(x) || x <= previous || (i == 0 && x < minimum))
                throw std::invalid_argument("Wuji 电流锚点必须满足起始电流下限并严格递增");
            values[i] = previous = x;
        }
        return values;
    }

    static double blend(double value, double start, double end) {
        const double t = std::clamp((value - start) / (end - start), 0., 1.);
        return t * t * (3. - 2. * t);
    }

    static double map(double input, const Knots& knots) {
        double x = 0., y = 0.;
        for (std::size_t k = 0; k < knots.size(); ++k) {
            if (input <= knots[k])
                return y + (nominal[k] - y) * (input - x) / (knots[k] - x);
            x = knots[k];
            y = nominal[k];
        }
        return nominal.back();
    }

    bool handles(std::size_t row) const {
        if (row < 4) return small_gap_current_;
        return row < 16 && (row < 12 ? enabled_ : abduction_);
    }

    // 低速且同向压入时连续建力。静止保持、反向及大启动偏置不走小角差补偿。
    double current_evidence(const Contact& contact, double lag, double magnitude,
                            double baseline, bool lateral) const {
        const double angle = blend(lag, .004, lateral ? .043 : .054);
        const double duration = contact.sustained_since
            ? (hand_ns_ - contact.sustained_since) * 1e-9 : 0.;
        const double sustained = .55 * blend(duration, .04, .12) *
                                 blend(magnitude, .12, .24) * blend(lag, .004, .017);
        const double supported = angle + (1. - angle) * sustained;
        const double preload = blend(std::abs(baseline), .06, .10);
        return supported + preload * (blend(lag, .036, .060) - supported);
    }

    // 高载时逐渐趋近现有逐轴上限，保留继续压入的分辨率。
    static double soften_at_limit(double effort, double cap) {
        const double knee = .8 * cap;
        if (effort <= knee) return effort;
        const double headroom = cap - knee;
        return cap - headroom / (1. + (effort - knee) / headroom);
    }

public:
    enum class Source { current, torque, simulation };

    void configure(const nlohmann::json& profile, Source source) {
        simulated_ = source == Source::simulation;
        enabled_ = profile.value("fixed_wrist_flexion", false);
        if ((!enabled_ && !abduction_) || source != Source::current) return;
        current_a_ = read_current_knots(profile.at("flexion_current_anchors_a"));
        separate_abduction_curve_ = abduction_ && profile.contains("abduction_current_anchors_a");
        if (separate_abduction_curve_)
            abduction_current_a_ = read_current_knots(profile.at("abduction_current_anchors_a"));
    }

    void configure_wuji(const nlohmann::json& profile, Source source, double abduction_load_gain) {
        abduction_ = profile.value("fixed_wrist_abduction", false);
        abduction_load_gain_ = abduction_load_gain;
        pinky_mcp_leverage_gain_ = profile.value("pinky_mcp_leverage_gain", 1.);
        if (!std::isfinite(pinky_mcp_leverage_gain_) ||
            pinky_mcp_leverage_gain_ < 1. || pinky_mcp_leverage_gain_ > 2.)
            throw std::invalid_argument("Wuji 小指 MCP 投影补偿须在 [1, 2] 范围内");
        configure(profile, source);
        small_gap_current_ = source == Source::current && profile.contains("small_gap_current");
        if (small_gap_current_) {
            const auto& curve = profile.at("small_gap_current");
            thumb_current_a_ = read_current_knots(curve.at("thumb_anchors_a"), .08);
            current_a_ = read_current_knots(curve.at("flexion_anchors_a"), .08);
            abduction_current_a_ = read_current_knots(curve.at("abduction_anchors_a"), .08);
            separate_abduction_curve_ = true;
        }
    }

    void reset() {
        contacts_ = {};
        hand_ns_ = glove_ns_ = 0;
        new_pair_ = valid_ = false;
    }

    bool enabled() const { return enabled_; }
    bool small_gap_current() const { return small_gap_current_; }

    // 只在两端都有新数据时积累受阻时间或建力。重复帧仍可卸力。
    void begin_frame(std::uint64_t hand, std::uint64_t glove, std::uint64_t now, bool has_velocity) {
        if (!enabled_ && !abduction_ && !small_gap_current_) return;
        valid_ = has_velocity && now - std::min(hand, glove) <= max_gap_ns;
        new_pair_ = hand > hand_ns_ && glove > glove_ns_;
        if (!valid_ || (new_pair_ && (hand - hand_ns_ > max_gap_ns || glove - glove_ns_ > max_gap_ns)))
            contacts_ = {};
        if (new_pair_) {
            hand_ns_ = hand;
            glove_ns_ = glove;
        }
    }

    double rise_dt(std::size_t row, double elapsed) const {
        if (!handles(row)) return elapsed;
        return new_pair_ && valid_ ? std::min(elapsed, .020) : 0.;
    }

    // 只对有低速、同向跟踪误差的 MCP 放宽力矩死区。真实电流不参与此换算。
    double mcp_deadband_nm(double normal, double load, double error, double velocity) const {
        if (simulated_) return .01;
        if (!valid_) return normal;
        const double lag = load > 0. ? error : -error;
        const double blocked = blend(lag, .045, .060) * (1. - blend(std::abs(velocity), .15, .30));
        return normal + blocked * (std::min(normal, .03) - normal);
    }

    // 手指移动时只衰减一次。大负载允许慢速挤压，高速空挥仍要抑制。
    static double moving_weight(double along_speed, double load_nm) {
        const double loaded = blend(std::abs(load_nm), .14, .25);
        const double free = 1. - blend(along_speed, .36, 1.05);
        const double pressing = 1. - blend(along_speed, 1.2, 2.4);
        return free + loaded * (pressing - free);
    }

    template <std::size_t N>
    double apply(std::size_t row, double original, double net, const double* projection,
                 const FlexionSample<N>& sample, const JointArray<N>& velocity,
                 double gain, double hardness, double cap, double travel_rad = 1.,
                 double side_cap = 0., double side_weight = 1.) {
        static_assert(N == 20 || N == 22);
        if (!handles(row)) return original;

        const bool current = N == 20 && !simulated_;
        const bool thumb = row < 4;
        const bool lateral = row >= 12;
        const bool side_current = lateral && current && separate_abduction_curve_;
        const auto& current_knots = thumb ? thumb_current_a_ : side_current ? abduction_current_a_ : current_a_;
        const double leverage_gain = row == 10 ? pinky_mcp_leverage_gain_ :
                                     (small_gap_current_ && !thumb && !lateral ? 1.15 : 1.);
        const int finger = thumb ? 0 : lateral ? int(row - 12) : int(row - 4) / 2;
        const int mcp = N == 22 ? std::array<int, 4>{5, 9, 13, 18}[finger] : 4 + 4 * finger;
        const bool proximal = row % 2 == 0;
        const int joint = thumb ? int(row) : lateral ? mcp + 1 : (proximal ? mcp : mcp + 2);
        const int other = proximal ? mcp + 2 : mcp;
        auto& contact = contacts_[row];
        const double input = sample.load[joint];
        const int dir = input > 0. ? 1 : -1;
        const double magnitude = std::abs(input);
        const double leverage = projection[joint];
        const double lag = dir * sample.error[joint];
        const double speed = std::abs(velocity[joint]);
        const double slow = 1. - blend(speed, .15, .30);
        // 保留未配置小角差曲线时的原始响应，以及明显受阻时的位置补偿。
        const double stalled = slow * blend(lag, side_current ? .040 : .045, .060);
        // 侧摆主雅可比会随握姿变号。对齐角差仍用灵巧手负载方向，
        // 确认受阻和换向则用手套投影方向，不能把侧摆当作正传动屈伸轴。
        const int direction = leverage < 0. ? -dir : dir;
        const bool confirmed = contact.direction == direction && contact.samples >= 3 &&
                               hand_ns_ - contact.since >= dwell_ns;
        double evidence = current && !side_current && !confirmed && lag < .060 ? 0. : stalled;
        double side_boost = 0.;
        if (small_gap_current_) {
            evidence = slow * current_evidence(contact, lag, magnitude, sample.baseline[joint], lateral);
            if (side_current && side_cap > cap && contact.sustained_since && confirmed) {
                // 满档只给持续的同向侧推。保持电流、启动预载、近区减振时不抬高反馈。
                const double age = (hand_ns_ - contact.sustained_since) * 1e-9;
                const double stable = blend(age, .04, .14) * blend(side_weight, 0., 1.) *
                                      (1. - blend(std::abs(sample.baseline[joint]), .06, .10));
                const double supported = stable * blend(lag, .004, .030);
                evidence += (slow - evidence) * supported * blend(magnitude, .13, .17);
                side_boost = stable * blend(magnitude, .13, std::max(.17, current_knots[1]));
            }
        } else if (simulated_) {
            evidence = 1.;
        } else if (!current) {
            // Sharpa 能在几乎没有位置误差时压缩软物。另一屈伸关节同向受力
            // 或持续高于空载峰值，才允许这类接触使用更强的响应。
            const double paired = blend(dir * sample.load[other], proximal ? .030 : .055,
                                        proximal ? .045 : .080);
            const double sustained = proximal ? blend(magnitude, .15, .25) : 0.;
            evidence = std::max({stalled, paired, sustained});
        }
        const double threshold = current ? current_knots[0] : sample.deadband[joint];
        // 不用新曲线改变原投影方向，也不允许其他关节的交叉项单独触发增强。
        const double primary = leverage * sample.fraction[joint] * (lateral ? abduction_load_gain_ : 1.);
        // 拇指 J2 和侧摆允许负投影。接近过零点或外推末端时只保留基础反馈。
        if (lateral || thumb) {
            evidence *= blend(std::abs(leverage), .35, .58) * blend(travel_rad, 0., .020);
        }
        if (!valid_ || sample.baseline_pending[joint] || magnitude <= threshold || evidence <= 0. || lag < -.003 ||
            (!lateral && !thumb && leverage <= 0.) || net * primary <= 0. ||
            original * direction >= 0. || speed >= 2.4) {
            contact = {};
            return original;
        }
        if (direction != contact.direction) {
            contact = {};
            if (!new_pair_) return original;
            contact = {direction, hand_ns_, 1};
        } else if (new_pair_ && contact.samples < 3) {
            ++contact.samples;
        }
        if (small_gap_current_) {
            if (magnitude <= .12) contact.sustained_since = 0;
            else if (new_pair_ && !contact.sustained_since) contact.sustained_since = hand_ns_;
        }
        if (contact.samples < 3 || hand_ns_ - contact.since < dwell_ns) return original;

        // 同指其他关节反向抵消时，增强幅度也按净投影连续衰减。
        evidence *= std::min(1., net / primary);

        // 力矩按主轴雅可比投影。电流只用单独的经验曲线，不假定 N·m/A。
        const double authority = std::min(1., std::abs(leverage) * leverage_gain);
        const double value = current ? magnitude : magnitude * authority;
        const double mapped = map(value, current ? current_knots : torque_nm);
        // 固定腕部的高载段超过手套真机限额，压缩这一段以保留继续挤压的余量。
        const double resistance = std::min(mapped, 6.5 + .5 * (mapped - 6.5));
        const double onset_width = small_gap_current_ ? .050 : current ? (side_current ? .040 : .060) : .020;
        const double onset = blend(magnitude, threshold, threshold + onset_width);
        const double weight = blend(mapped, .03, 10.5);
        // 只在持续受阻且误差与负载同向时补偿，避免将追随延迟当成压入量。
        const double press = 3. * stalled * blend(lag, .045, .160) * weight;
        const double current_scale = current ? authority : 1.;
        double requested = std::min(cap, gain * (resistance + press) * current_scale);
        if (lateral) {
            requested = soften_at_limit(gain * abduction_load_gain_ * (mapped + press) * current_scale, cap);
            requested += side_boost * (side_cap - requested);
        } else if (small_gap_current_) {
            requested = soften_at_limit(gain * (mapped + press) * current_scale, cap);
        } else if (leverage_gain > 1.) {
            // 小指投影补偿从 1 起连续过渡，避免微调倍率时突然切换高载曲线。
            const double aligned = soften_at_limit(gain * (mapped + press) * current_scale, cap);
            requested += blend(leverage_gain, 1., 1.60) * (aligned - requested);
        }
        const double limit = hardness * requested;
        return std::copysign(std::abs(original) + onset * evidence *
                             std::max(0., limit - std::abs(original)), original);
    }
};

} // namespace motorhand::native
