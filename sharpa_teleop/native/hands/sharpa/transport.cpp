#include "transport.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <thread>
#ifdef MOTORHAND_WITH_SHARPA_SDK
#include <SharpaWaveSDK.h>
#include <mutex>
#endif
namespace motorhand::native::sharpa {
std::uint64_t Transport::monotonic_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
std::uint64_t Transport::system_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}
void Transport::sleep_ns(std::uint64_t dt) {
  std::this_thread::sleep_for(std::chrono::nanoseconds(dt));
}
#ifdef MOTORHAND_WITH_SHARPA_SDK
namespace {
std::mutex manager_mutex;
void check(const ::sharpa::Error &e) {
  if (e.code)
    throw std::runtime_error("Sharpa SDK: " + e.message);
}
DeviceInfo convert(const ::sharpa::DeviceInfo &i) {
  return {i.sn,
          i.pn,
          i.firmware_version,
          i.ip,
          i.hand_side == ::sharpa::HandSide::LEFT,
          i.device_type == ::sharpa::DeviceType::HAND,
          i.control_source == ::sharpa::ControlSource::SDK,
          i.control_mode == ::sharpa::ControlMode::POSITION};
}
class SdkTransport final : public Transport {
  ::sharpa::SharpaWave *wave_{};
  std::string fault_details_;
  bool logged_net_warning_ = false;
  bool has_good_packet_ = false;
  Packet last_good_packet_{};
  std::uint64_t torn_or_reordered_drops_ = 0;

  static bool same_state(const ::sharpa::State &a, const ::sharpa::State &b) {
    return a.timestamp == b.timestamp &&
           a.sequence == b.sequence &&
           a.host_recv_time_us == b.host_recv_time_us &&
           a.angles == b.angles &&
           a.velocities == b.velocities &&
           a.torques == b.torques;
  }

public:
  std::vector<DeviceInfo> discover() override {
    std::lock_guard<std::mutex> lock(manager_mutex);
    std::vector<DeviceInfo> out;
    for (const auto &i :
         ::sharpa::SharpaWaveManager::get_instance().get_all_devices())
      out.push_back(convert(i));
    return out;
  }
  void connect(const std::string &sn, bool tactile, bool sync) override {
    std::lock_guard<std::mutex> lock(manager_mutex);
    auto &m = ::sharpa::SharpaWaveManager::get_instance();
    if (m.is_connected(sn))
      throw std::runtime_error("Sharpa SN已由外部实例连接");
    ::sharpa::SharpaWaveConfig c;
    c.disable_tactile = tactile;
    c.disable_sync_time = sync;
    has_good_packet_ = false;
    last_good_packet_ = {};
    torn_or_reordered_drops_ = 0;
    wave_ = &m.connect(sn, c);
  }
  void start() override {
    has_good_packet_ = false;
    last_good_packet_ = {};
    torn_or_reordered_drops_ = 0;
    if (!wave_->start())
      throw std::runtime_error("Sharpa start失败");
    // 连接启动后自动清除历史网线拔插留下的 0x0907 粘滞锁存告警（不影响实时断网 0x0901 检测）。
    (void)wave_->clear_network_link_down_latch();
  }
  DeviceInfo device_info() override {
    return convert(wave_->get_device_info());
  }
  bool is_enabled() override {
    auto e = wave_->get_enable_state();
    check(e.first);
    return e.second;
  }
  bool has_fault() override {
    std::ostringstream text;
    bool fault = false;
    const auto faults = wave_->get_fault_code();
    for (const auto &entry : faults) {
      if (entry.first == ::sharpa::FaultCode::NORMAL)
        continue;
      // 本链路显式关闭 180Hz 触觉图像流 (disable_tactile=true)，50Hz 关节控制带宽 <1Mbps；
      // 百兆协商/双工提示 (0x0902..0x0904) 与历史插拔粘滞告警 (0x0907) 仅记录日志，不误判为致命电机故障。
      if (entry.first == ::sharpa::FaultCode::ERROR_NETWORK_SPEED_ABNORMAL ||
          entry.first == ::sharpa::FaultCode::ERROR_NETWORK_DUPLEX_HALF ||
          entry.first == ::sharpa::FaultCode::ERROR_NETWORK_AUTONEG_ABNORMAL ||
          entry.first == ::sharpa::FaultCode::ERROR_NETWORK_LINK_DOWN_LATCHED) {
        if (!logged_net_warning_) {
          logged_net_warning_ = true;
          const auto wcode = static_cast<int>(entry.first);
          std::clog << "[Sharpa网络提示] 忽略非致命网口协商告警 0x" << std::hex
                    << std::setw(4) << std::setfill('0') << wcode << std::dec
                    << "（触觉流已关闭，不影响关节控制）\n";
        }
        continue;
      }
      if (fault)
        text << "; ";
      fault = true;
      const auto code = static_cast<int>(entry.first);
      text << "code=" << code << "(0x" << std::hex << std::setw(4)
           << std::setfill('0') << code << std::dec << "), joints=[";
      for (std::size_t index = 0; index < entry.second.size(); ++index) {
        if (index)
          text << ',';
        text << entry.second[index];
      }
      text << ']';
    }
    fault_details_ = text.str();
    return fault;
  }
  std::string fault_details() const override { return fault_details_; }
  void clear_network_link_down_latch() override {
    check(wave_->clear_network_link_down_latch());
  }
  Packet state() override {
    // Sharpa SDK (libsharpa-wave-sdk.so) 的 SharpaHand::get_states() 无互斥锁读取内部缓存，
    // 而 StateReceiver 线程以 SCHED_FIFO (priority=99) 并发写入关节数组、timestamp、host_recv_time_us 与 sequence；
    // 单次调用偶发读到新旧包拼接的撕裂头（例如新 timestamp + 旧 sequence），或内核突发收包出现同微秒接收时间。
    // 此处通过用户态 Seqlock 双读一致性校验 + 单帧乱序/同微秒消抖，过滤撕裂快照并保留 100ms 真实断流超时保护。
    ::sharpa::State s = wave_->get_states();
    bool coherent = false;
    for (int attempt = 0; attempt < 8; ++attempt) {
      ::sharpa::State next = wave_->get_states();
      if (same_state(s, next)) {
        coherent = true;
        break;
      }
      s = std::move(next);
      std::this_thread::yield();
    }
    if (!coherent && has_good_packet_) {
      ++torn_or_reordered_drops_;
      return last_good_packet_;
    }
    Packet cand{s.timestamp,
                s.host_recv_time_us,
                s.sequence,
                {s.angles.begin(), s.angles.end()},
                {s.velocities.begin(), s.velocities.end()},
                {s.torques.begin(), s.torques.end()}};
    if (cand.angles.size() != 22 ||
        (!cand.velocities.empty() && cand.velocities.size() != 22) ||
        (!cand.torques.empty() && cand.torques.size() != 22) ||
        !cand.timestamp || !cand.host_recv_time_us) {
      if (has_good_packet_) return last_good_packet_;
      return cand;
    }
    if (!has_good_packet_) {
      last_good_packet_ = cand;
      has_good_packet_ = true;
      return cand;
    }
    if (cand.timestamp == last_good_packet_.timestamp &&
        cand.sequence == last_good_packet_.sequence &&
        cand.host_recv_time_us == last_good_packet_.host_recv_time_us) {
      return last_good_packet_;
    }
    const auto delta = static_cast<std::uint16_t>(cand.sequence - last_good_packet_.sequence);
    if (cand.timestamp > last_good_packet_.timestamp && delta > 0 && delta < 32768) {
      if (cand.host_recv_time_us <= last_good_packet_.host_recv_time_us) {
        const std::uint64_t now_sys_us = system_ns() / 1000;
        if (last_good_packet_.host_recv_time_us - cand.host_recv_time_us <= 10'000 &&
            now_sys_us > last_good_packet_.host_recv_time_us) {
          cand.host_recv_time_us = last_good_packet_.host_recv_time_us + 1;
        } else {
          return last_good_packet_;
        }
      }
      last_good_packet_ = cand;
      return cand;
    }
    if (torn_or_reordered_drops_++ == 0) {
      std::clog << "[Sharpa通信消抖] 已过滤单帧SDK无锁撕裂或UDP乱序快照 (seq="
                << cand.sequence << ", last_seq=" << last_good_packet_.sequence
                << ", ts=" << cand.timestamp << ", last_ts=" << last_good_packet_.timestamp << ")\n";
    }
    return last_good_packet_;
  }
  void use_sdk_source() override {
    check(wave_->set_control_source(::sharpa::ControlSource::SDK));
  }
  void use_position_mode() override {
    check(wave_->set_control_mode(::sharpa::ControlMode::POSITION));
  }
  void set_enabled(bool b) override { check(wave_->set_enable_state(b)); }
  void set_positions(const JointArray<22> &q) override {
    check(wave_->set_joint_position({q.begin(), q.end()}, false));
  }
  void release(const std::string &sn) override {
    if (!wave_)
      return;
    if (!wave_->stop())
      throw std::runtime_error("Sharpa stop失败，保留句柄");
    wave_->destroy();
    std::lock_guard<std::mutex> lock(manager_mutex);
    ::sharpa::SharpaWaveManager::get_instance().disconnect(sn);
    wave_ = nullptr;
    has_good_packet_ = false;
    last_good_packet_ = {};
  }
};
} // namespace
void configure_sdk_file_logging(const std::string& path) {
  ::setup_cpp_logging(path, false);
}
std::unique_ptr<Transport> make_sdk_transport() {
  return std::make_unique<SdkTransport>();
}
#else
void configure_sdk_file_logging(const std::string&) {}
std::unique_ptr<Transport> make_sdk_transport() {
  throw std::runtime_error("构建未启用Sharpa官方SDK");
}
#endif
} // namespace motorhand::native::sharpa
