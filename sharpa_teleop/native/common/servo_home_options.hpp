#pragma once
#include <set>
#include <stdexcept>
#include <string>

namespace motorhand::native {
// 单次回零独立于遥操、回放和录制，不接受能改变这些模式的参数。
class ServoHomeOptions {
    std::set<std::string> flags_;
public:
    void add(const std::string& flag) {
        static const std::set<std::string> allowed{
            "--help", "--root", "--hand", "--glove-model", "--mapping",
            "--execute", "--serial", "--approved-firmware", "--expected-pn",
            "--simulation", "--fake-glove"
        };
        if (!allowed.count(flag) || !flags_.insert(flag).second)
            throw std::invalid_argument("双端回零参数不支持或重复：" + flag);
    }

    template<class Options>
    void validate(const Options& o) const {
        if (o.help) return;
        if (o.simulation) {
            if (!o.fake_glove || o.execute || flags_.count("--serial") ||
                flags_.count("--approved-firmware") || flags_.count("--expected-pn"))
                throw std::invalid_argument("离线双端回零只允许仿真手和虚拟手套，不允许真机参数");
            return;
        }
        if (!o.execute || o.fake_glove || !flags_.count("--hand") ||
            !flags_.count("--glove-model") || !flags_.count("--approved-firmware") ||
            o.serial.empty() || o.firmware.empty() || o.mapping.empty())
            throw std::invalid_argument("真机双端回零必须显式提供 --execute、--serial、--hand、"
                                        "--glove-model、--mapping 和 --approved-firmware");
    }
};
} // namespace motorhand::native
