#pragma once
#include "common/servo_home_options.hpp"
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

namespace motorhand::native::wuji {
struct EntryOptions {
    std::string command, serial, firmware, feedback_mode = "driver-impedance", glove_model = "12dof";
    std::filesystem::path project_root, trajectory, output, mapping, retarget_config;
    bool left = false, execute = false, simulation = false, fake_glove = false, feedback = false,
         object = false, help = false, skip_glove_home = false, loop = false;
    int rate = 50, port = 8766, control_port = 0;
    double duration_s = 0, hardness = 1.0, takeover_at_s = -1;
};

inline EntryOptions parse_options(const std::vector<std::string>& args) {
    EntryOptions o;
    if (args.empty() || args[0] == "--help" || args[0] == "help") { o.help = true; return o; }
    o.command = args[0];
    const std::vector<std::string> commands = {
        "discover", "inspect", "servo-home", "teleop", "force-contact", "force-linear",
        "record", "replay", "takeover", "sim", "sim-teleop"
    };
    bool known = false;
    for (const auto& c : commands) known |= (c == o.command);
    if (!known) throw std::invalid_argument("未知Wuji命令: " + o.command);
    o.simulation = (o.command == "sim" || o.command == "sim-teleop");
    o.fake_glove = (o.command == "sim");
    o.feedback = (o.command == "force-contact" || o.command == "force-linear" || o.command == "takeover");
    ServoHomeOptions home;
    std::string expected_pn;
    for (std::size_t i = 1; i < args.size(); ++i) {
        const auto& a = args[i];
        if (o.command == "servo-home") home.add(a);
        auto value = [&]() {
            if (++i >= args.size()) throw std::invalid_argument("参数缺少值: " + a);
            return args[i];
        };
        if (a == "--execute") o.execute = true;
        else if (a == "--simulation") o.simulation = true;
        else if (a == "--fake-glove") o.fake_glove = true;
        else if (a == "--feedback") o.feedback = true;
        else if (a == "--no-object") o.object = false;
        else if (a == "--with-object") o.object = true;
        else if (a == "--no-glove-home") o.skip_glove_home = true;
        else if (a == "--loop") o.loop = true;
        else if (a == "--help") o.help = true;
        else if (a == "--serial" || a == "--wuji-serial") o.serial = value();
        else if (a == "--expected-pn") expected_pn = value();
        else if (a == "--approved-firmware") o.firmware = value();
        else if (a == "--feedback-mode") o.feedback_mode = value();
        else if (a == "--glove-model") {
            auto v = value();
            if (v != "12dof" && v != "16dof") throw std::invalid_argument("glove-model 必须是 12dof 或 16dof");
            o.glove_model = v;
        }
        else if (a == "--retarget-config") o.retarget_config = value();
        else if (a == "--hand") {
            auto v = value();
            if (v != "left" && v != "right") throw std::invalid_argument("hand必须是left或right");
            o.left = (v == "left");
        }
        else if (a == "--root") o.project_root = value();
        else if (a == "--mapping") o.mapping = value();
        else if (a == "--trajectory") o.trajectory = value();
        else if (a == "--output") o.output = value();
        else if (a == "--rate") o.rate = std::stoi(value());
        else if (a == "--curves-port") o.port = std::stoi(value());
        else if (a == "--control-port") o.control_port = std::stoi(value());
        else if (a == "--duration") o.duration_s = std::stod(value());
        else if (a == "--feedback-hardness") o.hardness = std::stod(value());
        else if (a == "--takeover-at") o.takeover_at_s = std::stod(value());
        else if (!a.empty() && a[0] != '-' && o.trajectory.empty()) o.trajectory = a;
        else throw std::invalid_argument("不支持的Wuji参数: " + a);
    }
    if (o.rate < 1 || o.rate > 200 || o.port < 0 || o.port > 65535 || o.control_port < 0 || o.control_port > 65535 ||
        !std::isfinite(o.duration_s) || o.duration_s < 0 || !std::isfinite(o.hardness) || o.hardness < 0 || o.hardness > 1)
        throw std::invalid_argument("Wuji频率、端口、时长或硬度非法");
    if (o.fake_glove && !o.simulation) throw std::invalid_argument("假手套仅用于仿真");
    if (o.feedback_mode != "driver-impedance" && o.feedback_mode != "torque" && o.feedback_mode != "linear")
        throw std::invalid_argument("反馈模式必须是driver-impedance、torque或linear");
    if ((o.command == "replay" || o.command == "takeover") && o.trajectory.empty())
        throw std::invalid_argument("回放/接管必须提供20轴轨迹");
    if (o.command == "servo-home") {
        home.validate(o);
        if (!expected_pn.empty() && expected_pn != (o.left ? "WujiHand2-L" : "WujiHand2-R"))
            throw std::invalid_argument("Wuji双端回零的型号与手侧不匹配");
    }
    return o;
}
} // namespace motorhand::native::wuji
