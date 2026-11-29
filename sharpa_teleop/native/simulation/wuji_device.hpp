#pragma once
#include "common/hand.hpp"
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace motorhand::native::simulation {
inline constexpr const char* wuji_contact_load_source = "wuji-mujoco-contact-joint-torque";

struct WujiSnapshot {
    JointArray<20> position_rad{}, target_rad{}, contact_load_nm{};
    double simulation_time{};
    int contact_count{};
    std::vector<double> qpos;
    std::string scene_xml;
};

// 500 Hz WujiHand2 MuJoCo 动力学仿真器；read/snapshot 只复制缓存。
class WujiSimDevice final : public HandDevice<20> {
public:
    WujiSimDevice(std::filesystem::path asset_root, HandDescriptor<20> descriptor, bool with_object = true);
    ~WujiSimDevice();
    WujiSimDevice(const WujiSimDevice&) = delete;
    WujiSimDevice& operator=(const WujiSimDevice&) = delete;
    void connect() override;
    HandState<20> read() override;
    const HandDescriptor<20>& descriptor() const override;
    void enable() override;
    void home(const std::atomic<bool>* stop_requested = nullptr) override;
    void send(const JointArray<20>&, std::uint64_t original_deadline_ns) override;
    void disable() override;
    void close() override;
    WujiSnapshot snapshot() const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace motorhand::native::simulation
