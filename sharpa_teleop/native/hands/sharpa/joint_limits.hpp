#pragma once
#include "common/hand.hpp"

namespace motorhand::native::sharpa {

inline bool is_thumb_abduction(const std::string& name) {
    return name == "right_thumb_CMC_AA" || name == "right_thumb_MCP_AA" ||
           name == "left_thumb_CMC_AA" || name == "left_thumb_MCP_AA";
}

// 项目命令余量，独立于 SDK 报警阈值。所有端点均从原始物理范围计算。
inline JointLimits<22> safe_command_limits(const std::array<std::string,22>& names,
                                           const JointArray<22>& lower,
                                           const JointArray<22>& upper,
                                           const std::optional<JointLimits<22>>& configured = {}) {
    constexpr double margin = .035; // 约 2°，单向关节的零位端不收缩
    constexpr double thumb_limit = 0.2617993877991494; // 15°
    JointLimits<22> result;
    for (std::size_t i=0; i<names.size(); ++i) {
        if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) ||
            lower[i]>0 || upper[i]<0 || lower[i]>=upper[i])
            throw std::invalid_argument("Sharpa 物理区间无效或不含零位：" + names[i]);
        double lo = std::min(0., lower[i]+margin);
        double hi = std::max(0., upper[i]-margin);
        if (is_thumb_abduction(names[i])) {
            lo = std::max(lo, -thumb_limit);
            hi = std::min(hi, thumb_limit);
        }
        if (configured) {
            if (!std::isfinite(configured->lower[i]) || !std::isfinite(configured->upper[i]))
                throw std::invalid_argument("Sharpa 命令区间非有限：" + names[i]);
            lo = std::max(lo, configured->lower[i]);
            hi = std::min(hi, configured->upper[i]);
        }
        if (lo>0 || hi<0 || lo>=hi)
            throw std::invalid_argument("Sharpa 安全命令区间无效或不含零位：" + names[i]);
        result.lower[i] = lo;
        result.upper[i] = hi;
    }
    return result;
}

inline JointLimits<22> safe_command_limits(const HandDescriptor<22>& d) {
    return safe_command_limits(d.joint_names, d.lower_rad, d.upper_rad, d.command_limits);
}
} // namespace motorhand::native::sharpa
