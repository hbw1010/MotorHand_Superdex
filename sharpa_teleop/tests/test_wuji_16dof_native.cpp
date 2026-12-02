#include "common/driver_impedance_config.hpp"
#include "common/session.hpp"
#include "encos_driver.hpp"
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

class RecordingHandDevice final : public HandDevice<20> {
public:
    RecordingHandDevice(std::unique_ptr<HandDevice<20>> inner, std::vector<std::string>& log, std::mutex& m)
        : inner_(std::move(inner)), log_(log), mutex_(m) {}
    void connect() override { inner_->connect(); }
    HandState<20> read() override { return inner_->read(); }
    const HandDescriptor<20>& descriptor() const override { return inner_->descriptor(); }
    void enable() override { inner_->enable(); }
    void home(const std::atomic<bool>* stop_requested = nullptr) override { inner_->home(stop_requested); }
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
}  // namespace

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
