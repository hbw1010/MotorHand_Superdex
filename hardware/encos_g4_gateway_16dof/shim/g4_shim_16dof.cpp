// 16-DOF STM32G4 (LQS-GW02 v0.5.0) 驱动的 C ABI 包装（vendor/include/HandClientG4_16dof.hpp）。
// 热路径全程零堆分配：固定数组看门狗槽位 + 无锁 seqlock 快照读取。
#include "HandClientG4_16dof.hpp"
#include "g4_api_16dof.h"

#include <time.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <thread>

namespace {
int64_t MonotonicNs16() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return int64_t(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

struct Pending16 {
    int64_t deadline_ns = 0;
    int64_t disable_at_ns = 0;
    uint8_t bus = 0;
    uint16_t id = 0;
};

constexpr size_t kSlots16 = lqs::HandClientG4_16dof::kSlotCount;

size_t Slot16(uint8_t bus, uint16_t id) {
    if (bus < 1 || bus > lqs::HandClientG4_16dof::kMaxBus ||
        id < 1 || id > lqs::HandClientG4_16dof::kAxisCount) return kSlots16;
    return size_t(bus - 1) * lqs::HandClientG4_16dof::kAxisCount + size_t(id - 1);
}

struct Shim16 {
    lqs::HandClientG4_16dof client;
    std::mutex mutex;
    std::array<Pending16, kSlots16> pending{};
    std::atomic<bool> has_pending{false};
    std::atomic<bool> running{false};
    std::thread watchdog;
    uint64_t releases = 0;
    uint32_t disabled_mask = 0;

    void Limp(Pending16& p, int64_t now) {
        client.SetMitCommand(p.bus, p.id, 0.f, 0.f, 0.f, 0.f, 0.f);
        p.deadline_ns = 0;
        p.disable_at_ns = now + 25000000;  // 150 Hz 下 >= 3 个控制周期的零增益 MIT 软卸力
        ++releases;
    }

    void Loop() {
        while (running) {
            if (has_pending.load(std::memory_order_acquire)) {
                const int64_t now = MonotonicNs16();
                bool any_active = false;
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    for (auto& p : pending) {
                        if (p.deadline_ns) {
                            if (now >= p.deadline_ns) Limp(p, now);
                            else any_active = true;
                        }
                        if (p.disable_at_ns) {
                            if (now >= p.disable_at_ns) {
                                client.DisableJoint(p.bus, p.id);
                                p.disable_at_ns = 0;
                            } else {
                                any_active = true;
                            }
                        }
                    }
                    if (!any_active) has_pending.store(false, std::memory_order_release);
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

void* OpenGateway16(const char* port, int baud, unsigned hz, bool wait_for_first_packets) {
    auto* shim = new Shim16();
    if (!shim->client.Connect(port, baud, hz, false, wait_for_first_packets)) {
        delete shim;
        return nullptr;
    }
    shim->running = true;
    shim->watchdog = std::thread(&Shim16::Loop, shim);
    return shim;
}
}  // namespace

extern "C" {

uint32_t g4_16dof_joint_size(void) { return sizeof(G4Joint); }
uint32_t g4_16dof_axis_count(void) { return lqs::HandClientG4_16dof::kAxisCount; }
uint32_t g4_16dof_target_hz(void* h) {
    return h ? static_cast<Shim16*>(h)->client.TargetHz() : lqs::HandClientG4_16dof::kDefaultHz;
}
int64_t g4_16dof_now_ns(void) { return MonotonicNs16(); }

void* g4_16dof_open(const char* port, int baud, unsigned hz) {
    return OpenGateway16(port, baud, hz, true);
}
void* g4_16dof_open_fresh(const char* port, int baud, unsigned hz) {
    return OpenGateway16(port, baud, hz, false);
}
void* g4_16dof_open_reader(const char* port) {
    auto* shim = new Shim16();
    if (!shim->client.Connect(port, 921600, lqs::HandClientG4_16dof::kDefaultHz, true, true)) {
        delete shim;
        return nullptr;
    }
    return shim;
}

int g4_16dof_transport_lost(void* h) {
    if (!h) return true;
    const auto& client = static_cast<Shim16*>(h)->client;
    if (client.TransportLost()) return true;
    constexpr uint64_t silence_us = 3'000'000;
    const auto last = client.LastReplyUs();
    const auto now_us = gateway::NowUs();
    return last && now_us > last && now_us - last >= silence_us;
}

void g4_16dof_set_mit(void* h, uint32_t bus, uint32_t id, float deg, float kp, float kd, float vel,
                      float tor, int64_t deadline_ns) {
    auto* shim = static_cast<Shim16*>(h);
    std::lock_guard<std::mutex> lock(shim->mutex);
    const uint8_t b = bus == 0 ? shim->client.BusForId(uint16_t(id)) : uint8_t(bus);
    shim->client.SetMitCommand(b, uint16_t(id), deg, kp, kd, vel, tor);
    const size_t s = Slot16(b, uint16_t(id));
    if (s < kSlots16) {
        shim->pending[s] = Pending16{deadline_ns, 0, b, uint16_t(id)};
        shim->has_pending.store(true, std::memory_order_release);
    }
}

void g4_16dof_set_disabled_mask(void* h, uint32_t mask) {
    if (!h) return;
    auto* shim = static_cast<Shim16*>(h);
    std::lock_guard<std::mutex> lock(shim->mutex);
    shim->disabled_mask = mask;
    for (uint16_t id = 1; id <= lqs::HandClientG4_16dof::kAxisCount; ++id) {
        if (mask & (1u << (id - 1))) {
            const uint8_t bus = shim->client.BusForId(id);
            const size_t s = Slot16(bus, id);
            if (s < kSlots16) shim->pending[s] = Pending16{};
            shim->client.DisableJoint(bus, id);
        }
    }
}

int g4_16dof_renew_mit_batch(void* h, const float* commands, int count, int64_t deadline_ns,
                             int64_t previous_deadline_ns) {
    if (!h || !commands || count != int(lqs::HandClientG4_16dof::kAxisCount)) return -1;
    auto* shim = static_cast<Shim16*>(h);
    std::lock_guard<std::mutex> lock(shim->mutex);
    if (shim->client.TransportLost()) return -1;
    std::array<std::pair<lqs::JointKey, MotorCommand>, lqs::HandClientG4_16dof::kAxisCount> batch;
    for (int axis = 0; axis < count; ++axis) {
        const float* fields = commands + axis * 5;
        for (int field = 0; field < 5; ++field) {
            if (!std::isfinite(fields[field])) return -1;
        }
        auto& [key, command] = batch[axis];
        const uint16_t id = static_cast<uint16_t>(axis + 1);
        key = {shim->client.BusForId(id), id};
        if (shim->disabled_mask & (1u << axis)) {
            command.enabled = false;
            command.is_mit_mode = false;
        } else {
            command.enabled = true;
            command.is_mit_mode = true;
            command.target_angle = fields[0];
            command.mit_kp = fields[1];
            command.mit_kd = fields[2];
            command.mit_vel = fields[3];
            command.mit_tor = fields[4];
        }
    }
    if (previous_deadline_ns) {
        for (int axis = 0; axis < count; ++axis) {
            if (shim->disabled_mask & (1u << axis)) continue;
            const auto& key = batch[axis].first;
            const size_t s = Slot16(key.bus, key.id);
            if (s >= kSlots16 || shim->pending[s].deadline_ns != previous_deadline_ns) return 0;
        }
    }
    const auto submit_before = previous_deadline_ns ? std::min(previous_deadline_ns, deadline_ns) : deadline_ns;
    if (!shim->client.SetCommandBatchBefore(batch, submit_before)) return 0;
    for (int axis = 0; axis < count; ++axis) {
        const auto& key = batch[axis].first;
        const size_t s = Slot16(key.bus, key.id);
        if (s >= kSlots16) continue;
        if (shim->disabled_mask & (1u << axis)) {
            shim->pending[s] = Pending16{};
            continue;
        }
        shim->pending[s] = Pending16{deadline_ns, 0, key.bus, key.id};
    }
    shim->has_pending.store(true, std::memory_order_release);
    return 1;
}

int g4_16dof_set_mit_batch(void* h, const float* commands, int count, int64_t deadline_ns) {
    return g4_16dof_renew_mit_batch(h, commands, count, deadline_ns, 0);
}

int g4_16dof_homing_mit_batch(void* h, const float* commands, int count, uint32_t active_mask, int64_t deadline_ns) {
    if (!h || !commands || count != int(lqs::HandClientG4_16dof::kAxisCount)) return -1;
    auto* shim = static_cast<Shim16*>(h);
    std::lock_guard<std::mutex> lock(shim->mutex);
    if (shim->client.TransportLost()) return -1;
    const uint32_t effective_mask = active_mask & ~shim->disabled_mask;
    std::array<std::pair<lqs::JointKey, MotorCommand>, lqs::HandClientG4_16dof::kAxisCount> batch;
    for (int axis = 0; axis < count; ++axis) {
        const float* fields = commands + axis * 5;
        for (int field = 0; field < 5; ++field) {
            if (!std::isfinite(fields[field])) return -1;
        }
        auto& [key, command] = batch[axis];
        const uint16_t id = static_cast<uint16_t>(axis + 1);
        key = {shim->client.BusForId(id), id};
        if (effective_mask & (1u << axis)) {
            command.enabled = true;
            command.is_mit_mode = true;
            command.target_angle = fields[0];
            command.mit_kp = fields[1];
            command.mit_kd = fields[2];
            command.mit_vel = fields[3];
            command.mit_tor = fields[4];
        } else {
            command.enabled = false;
            command.is_mit_mode = false;
        }
    }
    if (!shim->client.SetCommandBatchBefore(batch, deadline_ns)) return 0;
    for (int axis = 0; axis < count; ++axis) {
        const auto& key = batch[axis].first;
        const size_t s = Slot16(key.bus, key.id);
        if (s >= kSlots16) continue;
        if (effective_mask & (1u << axis)) shim->pending[s] = Pending16{deadline_ns, 0, key.bus, key.id};
        else shim->pending[s] = Pending16{};
    }
    if (effective_mask) shim->has_pending.store(true, std::memory_order_release);
    return 1;
}

void g4_16dof_set_servo(void* h, uint32_t bus, uint32_t id, float deg, float spd, float cur, int64_t deadline_ns) {
    if (!h || !std::isfinite(deg) || !std::isfinite(spd) || !std::isfinite(cur)) return;
    auto* shim = static_cast<Shim16*>(h);
    std::lock_guard<std::mutex> lock(shim->mutex);
    if (shim->client.TransportLost()) return;
    if (id >= 1 && id <= lqs::HandClientG4_16dof::kAxisCount && (shim->disabled_mask & (1u << (id - 1)))) return;
    const uint8_t b = bus == 0 ? shim->client.BusForId(uint16_t(id)) : uint8_t(bus);
    shim->client.SetServoCommand(b, uint16_t(id), deg, spd, cur);
    const size_t s = Slot16(b, uint16_t(id));
    if (s < kSlots16) {
        shim->pending[s] = Pending16{deadline_ns, 0, b, uint16_t(id)};
        shim->has_pending.store(true, std::memory_order_release);
    }
}

void g4_16dof_release(void* h, uint32_t bus, uint32_t id) {
    auto* shim = static_cast<Shim16*>(h);
    std::lock_guard<std::mutex> lock(shim->mutex);
    const uint8_t target_bus = bus == 0 ? shim->client.BusForId(uint16_t(id)) : uint8_t(bus);
    const size_t s = Slot16(target_bus, uint16_t(id));
    if (id >= 1 && id <= lqs::HandClientG4_16dof::kAxisCount && (shim->disabled_mask & (1u << (id - 1)))) {
        if (s < kSlots16) shim->pending[s] = Pending16{};
        shim->client.DisableJoint(target_bus, uint16_t(id));
        return;
    }
    if (s < kSlots16) {
        shim->pending[s].bus = target_bus;
        shim->pending[s].id = uint16_t(id);
        shim->Limp(shim->pending[s], MonotonicNs16());
        shim->has_pending.store(true, std::memory_order_release);
    }
}

int g4_16dof_snapshots_with_current_time(void* h, G4Joint* out, int64_t* current_received_ns, int capacity) {
    if (!h || !out || capacity <= 0) return 0;
    auto* shim = static_cast<Shim16*>(h);
    std::array<TimedHandSnapshot, kSlots16> snaps{};
    const size_t count = shim->client.CopyTimedSnapshots(snaps.data(), std::min<size_t>(capacity, kSlots16));
    for (size_t i = 0; i < count; ++i) {
        const auto& timed = snaps[i];
        const auto& s = timed.state;
        if (current_received_ns) current_received_ns[i] = int64_t(timed.current_received_us) * 1000;
        G4Joint& j = out[i];
        j.bus = s.bus; j.id = s.id; j.valid = s.valid; j.error = s.error;
        j.angle_deg = s.angle_deg; j.current_a = s.current_a; j.temp_c = s.temp_c;
        j.speed_rpm = s.speed_rpm; j.hz = s.hz; j.samples = s.samples;
        j.received_ns = int64_t(timed.position_received_us) * 1000;
        j.board_timestamp_us = s.board_timestamp_us; j.max_board_gap_us = s.max_board_gap_us;
        j.max_host_gap_us = s.max_host_gap_us; j.tx_failures = s.tx_failures;
    }
    return int(count);
}

int g4_16dof_snapshots(void* h, G4Joint* out, int capacity) {
    return g4_16dof_snapshots_with_current_time(h, out, nullptr, capacity);
}

uint64_t g4_16dof_release_count(void* h) {
    auto* shim = static_cast<Shim16*>(h);
    std::lock_guard<std::mutex> lock(shim->mutex);
    return shim->releases;
}

void g4_16dof_close(void* h) {
    auto* shim = static_cast<Shim16*>(h);
    shim->running = false;
    if (shim->watchdog.joinable()) shim->watchdog.join();
    shim->client.Disconnect();
    delete shim;
}
}
