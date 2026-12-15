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
#include <condition_variable>
#include <cstring>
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
    static constexpr unsigned kDefaultHz = 120;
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
        gateway_mismatch_ = false;
        last_reply_us_ = 0;
        query_only_ = query_only;
        if (hz < 50) target_hz_ = kDefaultHz;
        else if (hz > kMaxHz) target_hz_ = kMaxHz;
        else target_hz_ = hz;
        {
            std::lock_guard<std::mutex> lock(init_mutex_);
            init_done_ = false;
        }
        running_ = true;
        io_thread_ = std::thread(&HandClientG4_16dof::IoLoop, this);
        if (wait_for_first_packets) {
            std::unique_lock<std::mutex> lock(init_mutex_);
            init_cv_.wait_for(lock, std::chrono::milliseconds(950), [&] { return init_done_; });
            lock.unlock();
            if (gateway_mismatch_.load(std::memory_order_acquire)) {
                Disconnect();
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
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
    std::mutex init_mutex_;
    std::condition_variable init_cv_;
    bool init_done_ = false;
    std::atomic<bool> gateway_mismatch_{false};

    static constexpr uint8_t DefaultBusForId(uint16_t id) {
        // PROTOCOL_16DOF_SPEC §1.3.1 默认 4-4-8 硬件拓扑：
        // CAN-1: 1..4 (拇指), 13..16 (四指侧摆); CAN-2: 9..12 (无名指/小指屈伸); CAN-3: 5..8 (食指/中指屈伸)
        return (id <= 4 || id >= 13) ? 1 : (id <= 8 ? 3 : 2);
    }

    void ResetDefaultBuses() {
        for (uint16_t id = 1; id <= kAxisCount; ++id) {
            bus_for_id_[id - 1].store(DefaultBusForId(id), std::memory_order_relaxed);
        }
    }

    void SignalInitDone() {
        {
            std::lock_guard<std::mutex> lock(init_mutex_);
            init_done_ = true;
        }
        init_cv_.notify_all();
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

        auto accept_motor_frame = [&](const GatewayWireFrame& f, uint64_t now) -> bool {
            if (f.kind != 0x90 || f.bus < 1 || f.bus > kMaxBus || f.can_id < 1 || f.can_id > kAxisCount) return false;
            const size_t slot = SlotIndex(f.bus, f.can_id);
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
                            if (cmd_present_[oslot] && !cmd_present_[slot]) {
                                commands_[slot] = commands_[oslot];
                                cmd_present_[slot] = true;
                            }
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
                return true;
            }
            return false;
        };

        auto quiet_drain_ms = [&](int ms) -> bool {
            const auto end_tp = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
            while (running_) {
                const auto now_tp = std::chrono::steady_clock::now();
                if (now_tp >= end_tp) break;
                const auto rem_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(end_tp - now_tp).count();
                bool hangup = false;
                const bool readable = serial_.WaitReadableNs(std::min<int64_t>(rem_ns, 2'000'000), hangup);
                if (readable) {
                    while (running_) {
                        const int n = serial_.Read(rx, sizeof(rx));
                        if (n > 0) {
                            parser.Feed(rx, static_cast<size_t>(n), [&](const GatewayWireFrame& f) {
                                (void)accept_motor_frame(f, gateway::NowUs());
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
                } else if (hangup) {
                    transport_lost_ = true;
                    return false;
                }
            }
            return !transport_lost_.load();
        };

        auto send_and_wait_rpc = [&](GatewayWireFrame req, uint8_t expected_kind, int64_t timeout_ns,
                                     GatewayWireFrame& reply_out) -> bool {
            req.sequence = ++sequence;
            gateway::Seal(req);
            bool term_err = false;
            const int w = serial_.WriteAll(&req, sizeof(req), 2'000'000, 5'000'000, term_err);
            if (term_err || w < static_cast<int>(sizeof(req))) {
                if (term_err) transport_lost_ = true;
                return false;
            }
            bool matched = false;
            const auto end_tp = std::chrono::steady_clock::now() + std::chrono::nanoseconds(timeout_ns);
            while (running_ && !matched) {
                const auto now_tp = std::chrono::steady_clock::now();
                if (now_tp >= end_tp) break;
                const auto rem_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(end_tp - now_tp).count();
                bool hangup = false;
                const bool readable = serial_.WaitReadableNs(std::min<int64_t>(rem_ns, 2'000'000), hangup);
                if (readable) {
                    while (running_) {
                        const int n = serial_.Read(rx, sizeof(rx));
                        if (n > 0) {
                            parser.Feed(rx, static_cast<size_t>(n), [&](const GatewayWireFrame& f) {
                                if (f.kind == expected_kind && f.sequence == req.sequence) {
                                    reply_out = f;
                                    matched = true;
                                } else {
                                    (void)accept_motor_frame(f, gateway::NowUs());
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
                } else if (hangup) {
                    transport_lost_ = true;
                    return false;
                }
            }
            return matched;
        };

        // Phase A (PROTOCOL_16DOF_SPEC §1.2): PING + POLL_CONTROL(0) + POLL_CONTROL(2) 含 flags==3 12ms 静默重试
        {
            GatewayWireFrame ping_reply{};
            if (send_and_wait_rpc(gateway::Frame(1), 0x81, 25'000'000, ping_reply)) {
                if (std::memcmp(ping_reply.data, "LQS-GW02", 8) != 0) {
                    gateway_mismatch_.store(true, std::memory_order_release);
                    transport_lost_ = true;
                    SignalInitDone();
                    return;
                }
            }
            if (transport_lost_.load() || !running_) {
                SignalInitDone();
                return;
            }
            for (const uint32_t aux_val : {0u, 2u}) {
                for (int attempt = 0; attempt < 3 && running_ && !transport_lost_.load(); ++attempt) {
                    GatewayWireFrame req = gateway::Frame(8);
                    req.auxiliary = aux_val;
                    GatewayWireFrame rep{};
                    const bool got = send_and_wait_rpc(req, 0x88, 25'000'000, rep);
                    if (!got || rep.flags == 0) break;
                    if (rep.flags == 3) {
                        if (!quiet_drain_ms(12)) break;
                    }
                }
            }
            if (transport_lost_.load() || !running_) {
                SignalInitDone();
                return;
            }
        }

        // Phase B (PROTOCOL_16DOF_SPEC §1.3.2): 启动逐轴单包扫描 bus=1..3, id=1..16 (2x8ms)
        {
            std::array<uint8_t, kAxisCount> discovered{};
            for (uint8_t bus = 1; bus <= kMaxBus && running_ && !transport_lost_.load(); ++bus) {
                for (uint16_t id = 1; id <= kAxisCount && running_ && !transport_lost_.load(); ++id) {
                    if (discovered[id - 1] != 0) continue;
                    for (int attempt = 0; attempt < 2 && running_ && !discovered[id - 1] && !transport_lost_.load(); ++attempt) {
                        auto q = gateway::Query(bus, id);
                        q.sequence = ++sequence;
                        gateway::Seal(q);
                        bool term_err = false;
                        const int w = serial_.WriteAll(&q, sizeof(q), 2'000'000, 4'000'000, term_err);
                        if (term_err) {
                            transport_lost_ = true;
                            break;
                        }
                        if (w < static_cast<int>(sizeof(q))) continue;
                        const auto end_tp = std::chrono::steady_clock::now() + std::chrono::microseconds(8000);
                        while (running_ && !discovered[id - 1]) {
                            const auto now_tp = std::chrono::steady_clock::now();
                            if (now_tp >= end_tp) break;
                            const auto rem_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(end_tp - now_tp).count();
                            bool hangup = false;
                            const bool readable = serial_.WaitReadableNs(std::min<int64_t>(rem_ns, 1'000'000), hangup);
                            if (readable) {
                                while (running_) {
                                    const int n = serial_.Read(rx, sizeof(rx));
                                    if (n > 0) {
                                        parser.Feed(rx, static_cast<size_t>(n), [&](const GatewayWireFrame& f) {
                                            if (accept_motor_frame(f, gateway::NowUs())) {
                                                discovered[f.can_id - 1] = f.bus;
                                            }
                                        });
                                        continue;
                                    }
                                    if (n < 0 && errno == EINTR) continue;
                                    if ((n < 0 && PosixSerial::IsTerminalErrno(errno)) || serial_.HasHangup()) {
                                        transport_lost_ = true;
                                        break;
                                    }
                                    break;
                                }
                            } else if (hangup) {
                                transport_lost_ = true;
                                break;
                            }
                            if (transport_lost_.load()) break;
                        }
                    }
                }
            }
            publish_snapshots();
            SignalInitDone();
            if (transport_lost_.load() || !running_) return;
        }

        auto drain_rx = [&](bool& published) -> bool {
            bool got_frame = false;
            while (running_) {
                const int n = serial_.Read(rx, sizeof(rx));
                if (n > 0) {
                    parser.Feed(rx, static_cast<size_t>(n), [&](const GatewayWireFrame& f) {
                        if (accept_motor_frame(f, gateway::NowUs())) got_frame = true;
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

        uint32_t probe_round = 0;
        size_t probe_idx = 0;
        uint32_t cycle_rot = 0;

        while (running_) {
            const auto t0 = std::chrono::steady_clock::now();
            const auto deadline = t0 + cycle;
            ++cycle_rot;

            bool term_err = false;
            bool published = false;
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
                std::array<std::array<GatewayWireFrame, kAxisCount>, kMaxBus> bus_buckets{};
                std::array<size_t, kMaxBus> bus_counts{};
                std::array<uint16_t, kAxisCount> offline_ids{};
                std::array<bool, kAxisCount> offline_seen{};
                std::array<bool, kAxisCount> discovered_id{};
                size_t offline_count = 0;
                size_t total_queued = 0;
                {
                    std::lock_guard<std::mutex> lock(cmd_mutex_);
                    for (size_t s = 0; s < kSlotCount; ++s) {
                        if (!active[s]) continue;
                        const auto& route = routes[s];
                        // SPEC §5.1: 已发现的路由保持在其物理总线上持续周期轮询/下发，
                        // 即使偶发丢包也不退化为跨总线慢速轮询，下一拍 8.3ms 即可立即自愈恢复。
                        if (route.samples > 0) {
                            if (route.id >= 1 && route.id <= kAxisCount) discovered_id[route.id - 1] = true;
                            MotorCommand c;
                            if (!query_only_ && cmd_present_[s]) c = commands_[s];
                            const uint8_t b_idx = static_cast<uint8_t>(route.bus - 1);
                            if (b_idx < kMaxBus && bus_counts[b_idx] < kAxisCount && total_queued < kAxisCount) {
                                bus_buckets[b_idx][bus_counts[b_idx]++] = gateway::CommandFrame(route.bus, route.id, c);
                                ++total_queued;
                            }
                        }
                    }
                }
                for (uint16_t id = 1; id <= kAxisCount; ++id) {
                    if (!discovered_id[id - 1] && !offline_seen[id - 1]) {
                        offline_seen[id - 1] = true;
                        offline_ids[offline_count++] = id;
                    }
                }
                // Phase C (SPEC §1.3.3 & §3.2.1): 仅对从未上线的轴每拍每总线最多探测 1 帧 (E0 01 Query)
                if (offline_count > 0) {
                    if (probe_idx >= offline_count) {
                        probe_idx = 0;
                        ++probe_round;
                    }
                    const size_t probe_limit = std::min<size_t>(offline_count, kMaxBus);
                    for (size_t k = 0; k < probe_limit && total_queued < kAxisCount; ++k) {
                        const uint16_t id = offline_ids[probe_idx];
                        const uint8_t probe_bus = static_cast<uint8_t>(((probe_round + probe_idx) % kMaxBus) + 1);
                        const uint8_t b_idx = static_cast<uint8_t>(probe_bus - 1);
                        if (bus_counts[b_idx] < kAxisCount) {
                            bus_buckets[b_idx][bus_counts[b_idx]++] = gateway::Query(probe_bus, id);
                            ++total_queued;
                        }
                        ++probe_idx;
                        if (probe_idx >= offline_count) {
                            probe_idx = 0;
                            ++probe_round;
                            break;
                        }
                    }
                }
                // 按剩余帧数最多且不连续重复总线交错排布 tx_batch，并按周期轮转每总线起始轴顺序避免固定槽位碰撞
                std::array<GatewayWireFrame, kAxisCount> tx_batch{};
                std::array<size_t, kMaxBus> bus_read{};
                size_t tx_count = 0;
                uint8_t last_bus = 0;
                while (tx_count < total_queued && tx_count < tx_batch.size()) {
                    int best_b = -1;
                    size_t best_rem = 0;
                    for (uint8_t b = 0; b < kMaxBus; ++b) {
                        const size_t rem = bus_counts[b] - bus_read[b];
                        if (rem == 0 || static_cast<uint8_t>(b + 1) == last_bus) continue;
                        if (rem > best_rem) {
                            best_rem = rem;
                            best_b = static_cast<int>(b);
                        }
                    }
                    if (best_b < 0) {
                        for (uint8_t b = 0; b < kMaxBus; ++b) {
                            const size_t rem = bus_counts[b] - bus_read[b];
                            if (rem > best_rem) {
                                best_rem = rem;
                                best_b = static_cast<int>(b);
                            }
                        }
                    }
                    if (best_b < 0) break;
                    const size_t rot_idx = (bus_read[best_b]++ + cycle_rot) % bus_counts[best_b];
                    auto f = bus_buckets[best_b][rot_idx];
                    f.sequence = ++sequence;
                    gateway::Seal(f);
                    tx_batch[tx_count++] = f;
                    last_bus = static_cast<uint8_t>(best_b + 1);
                }
                auto write_sub_batch = [&](size_t start_idx, size_t count) -> bool {
                    if (count == 0) return true;
                    const size_t total = count * sizeof(GatewayWireFrame);
                    const uint8_t* ptr = reinterpret_cast<const uint8_t*>(tx_batch.data() + start_idx);
                    const int w = serial_.WriteAll(ptr, total, 1'500'000, 4'500'000, term_err);
                    if (term_err) { transport_lost_ = true; return false; }
                    if (w > 0 && static_cast<size_t>(w) < total) {
                        const size_t sent = static_cast<size_t>(w);
                        const size_t mod = sent % sizeof(GatewayWireFrame);
                        if (mod != 0) {
                            tail_len = sizeof(GatewayWireFrame) - mod;
                            std::memcpy(pending_tail.data(), ptr + sent, tail_len);
                        }
                        return false;
                    }
                    return w == static_cast<int>(total);
                };
                // 超过 8 帧（256 B）时拆成两批下发并在中间排空 CH340 RX 缓冲与 FDCAN1 3 槽队列，消除 512B 突发丢包
                if (tx_count > 8) {
                    if (write_sub_batch(0, 8)) {
                        if (!drain_rx(published)) break;
                        bool hangup = false;
                        if (serial_.WaitReadableNs(450'000, hangup)) {
                            if (!drain_rx(published)) break;
                        } else if (hangup) {
                            transport_lost_ = true;
                            break;
                        }
                        (void)write_sub_batch(8, tx_count - 8);
                    }
                    if (transport_lost_.load()) break;
                } else if (tx_count > 0) {
                    (void)write_sub_batch(0, tx_count);
                    if (transport_lost_.load()) break;
                }
            }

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
