#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace motorhand::native {

struct WujiIdentity {
    std::string serial;
    std::string address;
    std::string firmware;
    bool left{};
};

// 只读发现所有通过有线路由可达的 Wuji Hand2 设备（不使能、不回零、不下发控制指令）。
std::vector<WujiIdentity> discover_wuji(std::uint32_t timeout_ms = 1000);

// Read-only SDK discovery and identity preflight. No enable, homing or control.
// Multiple candidate hands or multiple wired routes are rejected, not guessed.
WujiIdentity inspect_wuji(const std::string& serial, bool left,
                          std::uint32_t timeout_ms = 1000);

} // namespace motorhand::native
