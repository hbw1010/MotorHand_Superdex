#include "common/driver_impedance_config.hpp"
#include "common/session.hpp"
#include "encos_driver.hpp"
#include "hands/wuji/device_adapter.hpp"
#include "hands/wuji/transport/transport.h"
#include "hands/wuji/entry_options.hpp"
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

struct IdleHandTransport final : real_hand::Transport {
    real_hand::Feedback state;
    std::atomic<bool> cancel{false};
    bool cancel_before_enable{}, cancel_during_confirmation{};
    int prepared{}, sent{}, enabled{}, stopped{}, cleared{};
    real_hand::Identity connect(const RealHandOptions& o) override {
        real_hand::Identity info{o.model, o.hand, o.serial_number, o.preflight_firmware_version};
        info.lower.fill(-1.);
        info.upper.fill(1.);
        state.complete = true;
        state.online.fill(1);
        return info;
    }
    real_hand::Feedback feedback() override {
        state.position_ns = state.diagnostics_ns = real_hand::monotonic_ns();
        if (cancel_during_confirmation && enabled) cancel = true;
        return state;
    }
    void prepare(const RealHandOptions&) override { ++prepared; }
    void send(const real_hand::Angles&) override {
        ++sent;
        if (cancel_before_enable) cancel = true;
    }
    void enable() override { ++enabled; state.enabled.fill(1); }
    void stop(bool) override { ++stopped; state.enabled.fill(0); }
    void clear_fault() override { ++cleared; state.errors.fill(0); }
    void release() override {}
};

void check_idle_home_preflight() {
    enum class Case { partial, fault, cancelled, waiting, warning, ordinary };
    for (auto scenario : {Case::partial, Case::fault, Case::cancelled, Case::waiting, Case::warning, Case::ordinary}) {
        auto transport = std::make_unique<IdleHandTransport>();
        auto* f = transport.get();
        if (scenario == Case::partial) f->state.enabled[17] = 1;
        if (scenario == Case::fault || scenario == Case::warning || scenario == Case::ordinary)
            f->state.errors[13] = 1;
        f->state.warnings[13] = scenario == Case::warning;
        f->cancel_before_enable = scenario == Case::cancelled;
        f->cancel_during_confirmation = scenario == Case::waiting;
        WujiHandDevice hand({"TEST", "fake", "2.13.1", false}, "2.13.1", {},
                            scenario != Case::ordinary, std::move(transport));
        hand.connect();
        if (scenario == Case::partial) {
            const auto state = hand.read();
            assert(state.enabled[17] && !state.enabled[0]);
        }
        if (scenario == Case::fault) {
            bool rejected = false;
            try { hand.read(); } catch (const std::exception&) { rejected = true; }
            assert(rejected);
        }
        bool failed = false;
        try {
            if (scenario == Case::ordinary) hand.enable();
            else hand.enable_for_home(&f->cancel);
        } catch (const std::exception&) { failed = true; }
        assert(failed == (scenario != Case::warning && scenario != Case::ordinary));
        if (!failed) hand.disable();
        hand.close();
        assert(f->cleared == (scenario == Case::ordinary ? 1 : 0));
        if (scenario == Case::partial || scenario == Case::fault)
            assert(!f->prepared && !f->sent && !f->enabled && !f->stopped);
        if (scenario == Case::cancelled) assert(f->sent == 1 && !f->enabled);
        if (scenario == Case::waiting) assert(f->enabled == 1 && f->stopped == 1);
        if (!failed) assert(f->enabled == 1);
    }
}

class RecordingHandDevice final : public HandDevice<20> {
public:
    RecordingHandDevice(std::unique_ptr<HandDevice<20>> inner, std::vector<std::string>& log, std::mutex& m)
        : inner_(std::move(inner)), log_(log), mutex_(m) {}
    void connect() override { inner_->connect(); }
    HandState<20> read() override { return inner_->read(); }
    const HandDescriptor<20>& descriptor() const override { return inner_->descriptor(); }
    void enable() override { inner_->enable(); }
    void home(const std::atomic<bool>* stop_requested = nullptr) override {
        { std::lock_guard<std::mutex> lock(mutex_); log_.push_back("hand.home"); }
        inner_->home(stop_requested);
        { std::lock_guard<std::mutex> lock(mutex_); log_.push_back("hand.homed"); }
    }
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

enum class ShutdownCase { idle_home, expired_command, external_fault };

void check_shutdown(ShutdownCase scenario, const std::filesystem::path& root,
                    const HandDescriptor<20>& descriptor,
                    const std::array<EncosMotorCalibration, 16>& calibration,
                    ControlOptionsT<16> options) {
    std::vector<std::string> events;
    std::mutex mutex;
    auto hand = std::make_unique<RecordingHandDevice>(
        std::make_unique<simulation::WujiSimDevice>(root / "assets/wuji-hand2/body", descriptor, false),
        events, mutex);
    auto glove = std::make_unique<RecordingGloveDevice>(
        std::make_unique<simulation::FakeGloveT<16>>(calibration), events, mutex);
    auto model = std::make_unique<WujiRetarget>(root / "config/retargeting/wuji/right_16dof.yaml", false);
    options.force_feedback = false;
    options.driver_impedance_feedback = false;
    options.glove_output = scenario != ShutdownCase::idle_home;
    ControlSession<20, 16> session(options, std::move(hand), std::move(model), nullptr, std::move(glove));
    session.connect();
    if (scenario == ShutdownCase::idle_home) {
        session.home_both_and_stop();
    } else {
        session.enable();
        const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const auto tick = session.step_direct_positions({}, {}, now);
        assert(tick.hand.enabled[0]);
        if (scenario == ShutdownCase::external_fault) {
            // 主循环在会话外遇到异常，直接请求故障停机。
            session.stop_on_fault();
        } else {
            bool rejected = false;
            try {
                session.step_direct_positions({}, {}, 0);
            } catch (const std::runtime_error& e) {
                rejected = std::string(e.what()).find("stale or future source timestamp") != std::string::npos;
            }
            assert(rejected);
        }
    }
    // 入口在异常收尾时可能再次请求停止，不能触发二次动作或关闭。
    const auto previous_events = events;
    session.stop();
    assert(events == previous_events);
    const auto once = [&](const std::string& event) {
        assert(std::count(events.begin(), events.end(), event) == 1);
        return std::find(events.begin(), events.end(), event);
    };
    const auto hand_disabled = once("hand.disable");
    const auto glove_disabled = once("glove.disable");
    // 仅允许一次机械手回零，故障用例中这一回发生在正常启动时。
    assert(once("hand.home") < once("hand.homed"));
    assert(once("hand.homed") < hand_disabled);
    assert(hand_disabled < once("hand.close"));
    assert(hand_disabled < once("glove.close"));
    assert(glove_disabled < once("glove.close"));
    if (scenario == ShutdownCase::idle_home) {
        assert(once("glove.home_soft") < glove_disabled);
    } else {
        assert(hand_disabled < glove_disabled);
        assert(std::find(events.begin(), events.end(), "glove.home_soft") == events.end());
    }
}
}  // namespace

int main() {
    check_idle_home_preflight();
    using namespace motorhand::native;
    namespace wj = motorhand::native::wuji;
    namespace sim = motorhand::native::simulation;
    const std::vector<std::string> home{"servo-home", "--execute", "--serial", "TEST-SN",
        "--hand", "right", "--glove-model", "16dof", "--mapping", "test.json", "--approved-firmware", "2.13.1"};
    const auto real_home = wj::parse_options(home);
    assert(real_home.execute && !real_home.simulation && !real_home.feedback && real_home.serial == "TEST-SN");
    const auto fake_home = wj::parse_options({"servo-home", "--simulation", "--fake-glove"});
    assert(fake_home.simulation && fake_home.fake_glove && !fake_home.execute);
    const auto reject_home = [](const std::vector<std::string>& args) {
        try { wj::parse_options(args); }
        catch (const std::invalid_argument&) { return; }
        assert(false && "缺少身份信息或混合仿真与硬件的回零请求必须被拒绝");
    };
    for (std::size_t i = 1; i < home.size(); i += i == 1 ? 1 : 2) {
        auto missing = home;
        missing.erase(missing.begin() + i, missing.begin() + i + (i == 1 ? 1 : 2));
        reject_home(missing);
    }
    reject_home({"servo-home", "--simulation"});
    reject_home({"servo-home", "--simulation", "--fake-glove", "--loop"});
    reject_home({"servo-home", "--simulation", "--fake-glove", "--feedback"});
    reject_home({"servo-home", "--simulation", "--fake-glove", "--trajectory", "foo"});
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

    check_shutdown(ShutdownCase::idle_home, root, desc, cal, o);
    check_shutdown(ShutdownCase::expired_command, root, desc, cal, o);
    check_shutdown(ShutdownCase::external_fault, root, desc, cal, o);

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
