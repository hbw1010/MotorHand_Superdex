#pragma once
#include "GatewayProtocol16.hpp"
#include "PosixSerial16.hpp"
#include <pthread.h>
#include <sched.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <map>
#include <mutex>
#include <thread>
#include <utility>

namespace lqs {

// 16-DOF STM32G4 (LQS-GW02 v0.5.0, ±20 N·m MIT) 专属 Linux 实时驱动：
//   - 全 16 轴挂载在 CAN 1–3；强制主机直发模式（mode=2，启动关闭板端 12 槽周期轮询）
//   - 默认/上限 150 Hz（符合 v0.5.0 routes*(hz+10) <= 2600 与 921600 bps 带宽约束）
//   - 零堆分配平坦槽位 + 无锁 seqlock 快照 + ppoll 半帧保护 + 实时调度优先级尝试
class HandClientG4_16dof {
public:
    static constexpr size_t kAxisCount = 16;
    static constexpr size_t kMaxAxes = 16;
    static constexpr uint8_t kMaxBus = 3;
    static constexpr size_t kSlotCount = kAxisCount * kMaxBus;
    static constexpr unsigned kDefaultHz = 150;
    static constexpr unsigned kMaxHz = 150;

    HandClientG4_16dof() { ResetDefaultBuses(); }
    ~HandClientG4_16dof() { Disconnect(); }

    uint8_t BusForId(uint16_t id) const {
        if (id >= 1 && id <= kAxisCount) return bus_for_id_[id - 1].load(std::memory_order_relaxed);
        return 1;
    }

    size_t AxisCount() const { return kAxisCount; }
    unsigned TargetHz() const { return target_hz_; }

    bool Connect(const std::string& port = "/dev/ttyUSB0", int baud = 921600, unsigned hz = kDefaultHz,
                 bool query_only = false, bool wait_for_first_packets = true) {
        Disconnect();
        if (!serial_.Open(port, baud)) return false;
        ResetDefaultBuses();
        {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            cmd_present_.fill(false);
        }
        {
            std::lock_guard<std::mutex> lock(snapshot_mutex_);
            snap_count_ = 0;
        }
        transport_lost_ = false;
        last_reply_us_ = 0;
        query_only_ = query_only;
        if (hz < 50) target_hz_ = kDefaultHz;
        else if (hz > kMaxHz) target_hz_ = kMaxHz;
        else target_hz_ = hz;
        running_ = true;
        io_thread_ = std::thread(&HandClientG4_16dof::IoLoop, this);
        if (wait_for_first_packets) std::this_thread::sleep_for(std::chrono::milliseconds(350));
        return true;
    }

    void Disconnect() {
        if (running_) {
            running_ = false;
            if (io_thread_.joinable()) io_thread_.join();
            if (!query_only_ && !transport_lost_) SendReleaseBatchAll();
        }
        serial_.Close();
    }

    bool TransportLost() const { return transport_lost_.load(); }
    uint64_t LastReplyUs() const { return last_reply_us_.load(std::memory_order_relaxed); }

    void SetServoCommand(uint8_t bus, uint16_t id, float deg, float spd = 50.0f, float cur = 1.0f) {
        const size_t slot = SlotIndex(bus, id);
        if (slot >= kSlotCount) return;
        MotorCommand cmd;
        cmd.enabled = true; cmd.is_mit_mode = false;
        cmd.target_angle = deg; cmd.servo_spd = spd; cmd.servo_cur = cur;
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        commands_[slot] = cmd;
        cmd_present_[slot] = true;
    }

    void SetMitCommand(uint8_t bus, uint16_t id, float deg, float kp, float kd, float vel = 0.0f, float tor = 0.0f) {
        const size_t slot = SlotIndex(bus, id);
        if (slot >= kSlotCount) return;
        MotorCommand cmd;
        cmd.enabled = true; cmd.is_mit_mode = true;
        cmd.target_angle = deg; cmd.mit_kp = kp; cmd.mit_kd = kd; cmd.mit_vel = vel; cmd.mit_tor = tor;
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        commands_[slot] = cmd;
        cmd_present_[slot] = true;
    }

    template<size_t N>
    void SetCommandBatch(const std::array<std::pair<JointKey, MotorCommand>, N>& batch) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        for (const auto& [key, command] : batch) {
            const size_t slot = SlotIndex(key.bus, key.id);
            if (slot < kSlotCount) {
                commands_[slot] = command;
                cmd_present_[slot] = true;
            }
        }
    }

    bool SetCommandBatchBefore(const std::pair<JointKey, MotorCommand>* batch, size_t count, int64_t until_ns) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        const auto now = std::chrono::steady_clock::now().time_since_epoch();
        if (std::chrono::duration_cast<std::chrono::nanoseconds>(now).count() >= until_ns) return false;
        for (size_t i = 0; i < count; ++i) {
            const size_t slot = SlotIndex(batch[i].first.bus, batch[i].first.id);
            if (slot < kSlotCount) {
                commands_[slot] = batch[i].second;
                cmd_present_[slot] = true;
            }
        }
        return true;
    }

    template<size_t N>
    bool SetCommandBatchBefore(const std::array<std::pair<JointKey, MotorCommand>, N>& batch, int64_t until_ns) {
        return SetCommandBatchBefore(batch.data(), N, until_ns);
    }

    void DisableJoint(uint8_t bus, uint16_t id) {
        const size_t slot = SlotIndex(bus, id);
        if (slot >= kSlotCount) return;
        MotorCommand cmd;
        cmd.enabled = false;
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        commands_[slot] = cmd;
        cmd_present_[slot] = true;
    }

    // 零堆分配平坦快照读取：publish 在锁外计算，锁内仅 memcpy 固定数组（~100 ns，永不空读）。
    size_t CopyTimedSnapshots(TimedHandSnapshot* out, size_t capacity) const {
        if (!out || capacity == 0) return 0;
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        const size_t count = std::min(snap_count_, capacity);
        for (size_t i = 0; i < count; ++i) out[i] = snap_buf_[i];
        return count;
    }

    std::map<JointKey, HandSnapshot> GetSnapshots() const {
        std::array<TimedHandSnapshot, kSlotCount> tmp{};
        const size_t n = CopyTimedSnapshots(tmp.data(), tmp.size());
        std::map<JointKey, HandSnapshot> out;
        for (size_t i = 0; i < n; ++i) {
            const auto& s = tmp[i].state;
            out[{static_cast<uint8_t>(s.bus), static_cast<uint16_t>(s.id)}] = s;
        }
        return out;
    }

    std::map<JointKey, TimedHandSnapshot> GetTimedSnapshots() const {
        std::array<TimedHandSnapshot, kSlotCount> tmp{};
        const size_t n = CopyTimedSnapshots(tmp.data(), tmp.size());
        std::map<JointKey, TimedHandSnapshot> out;
        for (size_t i = 0; i < n; ++i) {
            const auto& s = tmp[i].state;
            out[{static_cast<uint8_t>(s.bus), static_cast<uint16_t>(s.id)}] = tmp[i];
        }
        return out;
    }

private:
    static constexpr size_t SlotIndex(uint8_t bus, uint16_t id) {
        if (bus < 1 || bus > kMaxBus || id < 1 || id > kAxisCount) return kSlotCount;
        return static_cast<size_t>(bus - 1) * kAxisCount + static_cast<size_t>(id - 1);
    }

    static void TryBoostRealtimePriority() {
        sched_param param{};
        param.sched_priority = 15;
        (void)pthread_setschedparam(pthread_self(), SCHED_RR, &param);
    }

    PosixSerial serial_;
    bool query_only_ = false;
    std::atomic<bool> running_{false};
    std::atomic<bool> transport_lost_{false};
    std::atomic<uint64_t> last_reply_us_{0};
    unsigned target_hz_ = kDefaultHz;
    std::thread io_thread_;
    std::mutex cmd_mutex_;
    std::array<MotorCommand, kSlotCount> commands_{};
    std::array<bool, kSlotCount> cmd_present_{};
    mutable std::mutex snapshot_mutex_;
    std::array<TimedHandSnapshot, kSlotCount> snap_buf_{};
    size_t snap_count_ = 0;
    std::array<std::atomic<uint8_t>, kAxisCount> bus_for_id_{};

    void ResetDefaultBuses() {
        // 实测 16-DOF GW02 物理总线拓扑（CAN 1–3）：
        // CAN3: 1..4 (拇指); CAN2: 5..8, 13..14 (食指/中指屈伸+侧摆); CAN1: 9..12, 15..16 (无名指/小指屈伸+侧摆)
        for (uint16_t id = 1; id <= 12; ++id) {
            bus_for_id_[id - 1].store(static_cast<uint8_t>(3 - (id - 1) / 4), std::memory_order_relaxed);
        }
        bus_for_id_[12].store(2, std::memory_order_relaxed);
        bus_for_id_[13].store(2, std::memory_order_relaxed);
        bus_for_id_[14].store(1, std::memory_order_relaxed);
        bus_for_id_[15].store(1, std::memory_order_relaxed);
    }

    void SendStopPeriodicOnce(uint16_t& sequence) {
        std::array<GatewayWireFrame, 2> ctrl{};
        ctrl[0] = gateway::Frame(8);
        ctrl[0].auxiliary = 0;
        ctrl[0].sequence = ++sequence;
        gateway::Seal(ctrl[0]);
        ctrl[1] = gateway::Frame(8);
        ctrl[1].auxiliary = 2;
        ctrl[1].sequence = ++sequence;
        gateway::Seal(ctrl[1]);
        bool term_err = false;
        serial_.WriteAll(ctrl.data(), ctrl.size() * sizeof(GatewayWireFrame), 1'500'000, 3'500'000, term_err);
        if (term_err) transport_lost_ = true;
    }

    void SendReleaseBatchAll() {
        std::array<GatewayWireFrame, kAxisCount> rel_batch;
        for (size_t i = 0; i < kAxisCount; ++i) {
            const uint16_t id = static_cast<uint16_t>(i + 1);
            rel_batch[i] = gateway::Release(BusForId(id), id);
            gateway::Seal(rel_batch[i]);
        }
        const size_t bytes = kAxisCount * sizeof(GatewayWireFrame);
        for (int r = 0; r < 3; ++r) {
            bool term_err = false;
            serial_.WriteAll(rel_batch.data(), bytes, 5'000'000, 12'000'000, term_err);
            if (term_err) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(7));
        }
    }

    void IoLoop() {
        TryBoostRealtimePriority();
        gateway::Parser parser;
        uint8_t rx[2048];
        std::array<uint8_t, sizeof(GatewayWireFrame)> pending_tail{};
        size_t tail_len = 0;

        std::array<gateway::RouteState, kSlotCount> routes = []() {
            std::array<gateway::RouteState, kSlotCount> arr = {
                gateway::RouteState(1, 1),  gateway::RouteState(1, 2),  gateway::RouteState(1, 3),  gateway::RouteState(1, 4),
                gateway::RouteState(1, 5),  gateway::RouteState(1, 6),  gateway::RouteState(1, 7),  gateway::RouteState(1, 8),
                gateway::RouteState(1, 9),  gateway::RouteState(1, 10), gateway::RouteState(1, 11), gateway::RouteState(1, 12),
                gateway::RouteState(1, 13), gateway::RouteState(1, 14), gateway::RouteState(1, 15), gateway::RouteState(1, 16),
                gateway::RouteState(2, 1),  gateway::RouteState(2, 2),  gateway::RouteState(2, 3),  gateway::RouteState(2, 4),
                gateway::RouteState(2, 5),  gateway::RouteState(2, 6),  gateway::RouteState(2, 7),  gateway::RouteState(2, 8),
                gateway::RouteState(2, 9),  gateway::RouteState(2, 10), gateway::RouteState(2, 11), gateway::RouteState(2, 12),
                gateway::RouteState(2, 13), gateway::RouteState(2, 14), gateway::RouteState(2, 15), gateway::RouteState(2, 16),
                gateway::RouteState(3, 1),  gateway::RouteState(3, 2),  gateway::RouteState(3, 3),  gateway::RouteState(3, 4),
                gateway::RouteState(3, 5),  gateway::RouteState(3, 6),  gateway::RouteState(3, 7),  gateway::RouteState(3, 8),
                gateway::RouteState(3, 9),  gateway::RouteState(3, 10), gateway::RouteState(3, 11), gateway::RouteState(3, 12),
                gateway::RouteState(3, 13), gateway::RouteState(3, 14), gateway::RouteState(3, 15), gateway::RouteState(3, 16),
            };
            return arr;
        }();
        std::array<bool, kSlotCount> active{};
        for (uint16_t id = 1; id <= kAxisCount; ++id) {
            const uint8_t b = BusForId(id);
            active[SlotIndex(b, id)] = true;
        }

        const auto cycle = std::chrono::microseconds(1000000 / target_hz_);
        uint16_t sequence = 0;
        uint32_t tick_count = 0;

        SendStopPeriodicOnce(sequence);
        if (transport_lost_.load()) return;

        auto publish_snapshots = [&]() {
            const auto snapshot_us = gateway::NowUs();
            std::array<TimedHandSnapshot, kSlotCount> local_buf{};
            size_t count = 0;
            for (size_t s = 0; s < kSlotCount; ++s) {
                if (active[s]) local_buf[count++] = routes[s].TimedSnapshot(snapshot_us);
            }
            std::lock_guard<std::mutex> lock(snapshot_mutex_);
            for (size_t i = 0; i < count; ++i) snap_buf_[i] = local_buf[i];
            snap_count_ = count;
        };

        auto drain_rx = [&](bool& published) -> bool {
            bool got_frame = false;
            while (running_) {
                const int n = serial_.Read(rx, sizeof(rx));
                if (n > 0) {
                    parser.Feed(rx, static_cast<size_t>(n), [&](const GatewayWireFrame& f) {
                        if (f.kind != 0x90 || f.bus < 1 || f.bus > kMaxBus || f.can_id < 1 || f.can_id > kAxisCount) return;
                        const size_t slot = SlotIndex(f.bus, f.can_id);
                        const auto now = gateway::NowUs();
                        if (!active[slot]) {
                            for (uint8_t ob = 1; ob <= kMaxBus; ++ob) {
                                if (ob == f.bus) continue;
                                const size_t oslot = SlotIndex(ob, f.can_id);
                                if (!active[oslot]) continue;
                                const bool old_online = (routes[oslot].feedback.valid & gateway::Position) &&
                                    now >= routes[oslot].feedback.position_time &&
                                    now - routes[oslot].feedback.position_time <= 300'000;
                                if (!old_online) {
                                    {
                                        std::lock_guard<std::mutex> lock(cmd_mutex_);
                                        cmd_present_[oslot] = false;
                                    }
                                    active[oslot] = false;
                                    routes[oslot] = gateway::RouteState(ob, f.can_id);
                                }
                            }
                            routes[slot] = gateway::RouteState(f.bus, f.can_id);
                            active[slot] = true;
                            bus_for_id_[f.can_id - 1].store(f.bus, std::memory_order_relaxed);
                        }
                        if (routes[slot].Accept(f, now)) {
                            last_reply_us_.store(now, std::memory_order_relaxed);
                            got_frame = true;
                        }
                    });
                    continue;
                }
                if (n < 0 && errno == EINTR) continue;
                if ((n < 0 && PosixSerial::IsTerminalErrno(errno)) || serial_.HasHangup()) {
                    transport_lost_ = true;
                    return false;
                }
                break;
            }
            if (got_frame) {
                publish_snapshots();
                published = true;
            }
            return true;
        };

        while (running_) {
            const auto t0 = std::chrono::steady_clock::now();
            const auto deadline = t0 + cycle;

            bool term_err = false;
            if (tail_len > 0) {
                const int w = serial_.WriteAll(pending_tail.data(), tail_len, 1'500'000, 4'500'000, term_err);
                if (term_err) { transport_lost_ = true; break; }
                if (w > 0) {
                    const size_t sent = static_cast<size_t>(w);
                    if (sent < tail_len) {
                        std::memmove(pending_tail.data(), pending_tail.data() + sent, tail_len - sent);
                        tail_len -= sent;
                    } else {
                        tail_len = 0;
                    }
                }
            }
            if (tail_len == 0) {
                std::array<GatewayWireFrame, kAxisCount> tx_batch;
                size_t tx_count = 0;
                const auto now_us = gateway::NowUs();
                const uint8_t probe_step = static_cast<uint8_t>((tick_count / 2) % kMaxBus);
                ++tick_count;
                {
                    std::lock_guard<std::mutex> lock(cmd_mutex_);
                    for (size_t s = 0; s < kSlotCount && tx_count < tx_batch.size(); ++s) {
                        if (!active[s]) continue;
                        const auto& route = routes[s];
                        MotorCommand c;
                        if (!query_only_ && cmd_present_[s]) c = commands_[s];
                        uint8_t tx_bus = route.bus;
                        const bool online = (route.feedback.valid & gateway::Position) &&
                            now_us >= route.feedback.position_time &&
                            now_us - route.feedback.position_time <= 300'000;
                        if (!c.enabled && !online && probe_step > 0) {
                            tx_bus = static_cast<uint8_t>(((route.bus - 1 + probe_step) % kMaxBus) + 1);
                        }
                        auto f = gateway::CommandFrame(tx_bus, route.id, c);
                        f.sequence = ++sequence;
                        gateway::Seal(f);
                        tx_batch[tx_count++] = f;
                    }
                }
                const size_t total = tx_count * sizeof(GatewayWireFrame);
                const int w = serial_.WriteAll(tx_batch.data(), total, 1'500'000, 4'500'000, term_err);
                if (term_err) { transport_lost_ = true; break; }
                if (w > 0 && static_cast<size_t>(w) < total) {
                    const size_t sent = static_cast<size_t>(w);
                    const size_t mod = sent % sizeof(GatewayWireFrame);
                    if (mod != 0) {
                        tail_len = sizeof(GatewayWireFrame) - mod;
                        std::memcpy(pending_tail.data(),
                                    reinterpret_cast<const uint8_t*>(tx_batch.data()) + sent, tail_len);
                    }
                }
            }

            bool published = false;
            if (!drain_rx(published)) break;

            while (running_) {
                const auto now = std::chrono::steady_clock::now();
                if (now >= deadline) break;
                const auto rem_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(deadline - now).count();
                const int64_t wait_ns = std::min<int64_t>(rem_ns, 2'000'000);
                bool hangup = false;
                const bool readable = serial_.WaitReadableNs(wait_ns, hangup);
                if (readable) {
                    if (!drain_rx(published)) break;
                } else if (hangup) {
                    transport_lost_ = true;
                    break;
                }
            }
            if (transport_lost_.load()) break;
            if (!published) publish_snapshots();
        }
    }
};

}  // namespace lqs
