#include "common/driver_impedance_config.hpp"
#include "common/session.hpp"
#include "encos_driver.hpp"
#include "hands/wuji/feedback.hpp"
#include "hands/wuji/wuji_retarget.hpp"
#include "simulation/fake_glove.hpp"
#include "simulation/wuji_device.hpp"
#include <cassert>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <thread>

int main() {
    using namespace motorhand::native;
    namespace wj = motorhand::native::wuji;
    namespace sim = motorhand::native::simulation;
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
    auto fake = std::make_unique<sim::FakeGloveT<16>>(cal);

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

    auto fb = std::make_unique<wj::FeedbackT<16>>(contact_cfg, linear16_cfg, false, cal, desc.load_source, 0);
    ControlSession<20, 16> session(o, std::move(device), std::move(model), std::move(fb), std::move(fake));
    session.connect();
    session.enable();
    session.request_takeover(true);
    for (int i = 0; i < 12; ++i) {
        auto tick = session.step_takeover();
        assert(tick.hand.connected);
        for (double v : tick.hand.position_rad) assert(std::isfinite(v));
        for (double v : tick.hand_target) assert(std::isfinite(v));
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    session.stop();
    std::cout << "wuji_16dof_native_test PASS\n";
    return 0;
}
