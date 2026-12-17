#include "encos_driver.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <nlohmann/json.hpp>

// 驱动 2: STM32G4 LQS-GW02 并列支持 12-DOF (200 Hz) 与 16-DOF (v0.5.0, ≤150 Hz) 独立驱动。
#include "HandClientG4_12dof.hpp"
#include "HandClientG4_16dof.hpp"

namespace motorhand::native {
namespace {
using Clock = std::chrono::steady_clock;
using json = nlohmann::json;
constexpr double pi = 3.14159265358979323846;
constexpr double half_lsb = encos_mit_torque_half_lsb;
constexpr double vel_half_lsb = 10.0 / 4095.0;
constexpr std::uint64_t feedback_age = 380000000;
template <std::size_t G>
constexpr auto joint_names_for() {
    if constexpr (G == 12) {
        return std::array<const char*, 12>{
            "thumb_cmc_flex", "thumb_cmc_abd", "thumb_mcp", "thumb_ip",
            "index_mcp_flex", "index_pip", "middle_mcp_flex", "middle_pip",
            "ring_mcp_flex", "ring_pip", "pinky_mcp_flex", "pinky_pip"};
    } else {
        static_assert(G == 16, "EncosDriverT supports 12 or 16 DOF");
        return std::array<const char*, 16>{
            "thumb_cmc_flex", "thumb_cmc_abd", "thumb_mcp", "thumb_ip",
            "index_mcp_flex", "index_pip", "middle_mcp_flex", "middle_pip",
            "ring_mcp_flex", "ring_pip", "pinky_mcp_flex", "pinky_pip",
            "index_mcp_abd", "middle_mcp_abd", "ring_mcp_abd", "pinky_mcp_abd"};
    }
}
std::uint64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
json load_json(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Cannot open Encos configuration: " + path);
    return json::parse(in);
}
std::string text_file(const std::filesystem::path& p) {
    std::ifstream f(p); std::string s; f >> s; return s;
}
using UsbIds = std::vector<std::pair<std::string, std::string>>;
const UsbIds canable_ids = {{"16d0", "117e"}};
// USB-serial bridges of the gateway board (vendor README: /dev/ttyUSB0 or ttyACM0).
const UsbIds gateway_ids = {{"1a86", "7523"}, {"1a86", "55d3"}, {"1a86", "55d4"}, {"0483", "5740"},
                            {"10c4", "ea60"}, {"0403", "6001"}, {"0403", "6015"}};
std::vector<std::string> discover(const UsbIds& ids = canable_ids) {
    std::vector<std::string> ports;
    for (const auto& e : std::filesystem::directory_iterator("/sys/class/tty")) {
        std::error_code ec;
        auto p = std::filesystem::canonical(e.path() / "device", ec);
        if (ec) continue;
        while (!p.empty() && p != p.root_path()) {
            const auto vid = text_file(p / "idVendor"), pid = text_file(p / "idProduct");
            if (!vid.empty() && std::find(ids.begin(), ids.end(), std::make_pair(vid, pid)) != ids.end()) {
                ports.push_back("/dev/" + e.path().filename().string()); break;
            }
            if (!vid.empty()) break;
            p = p.parent_path();
        }
    }
    std::sort(ports.begin(), ports.end());
    return ports;
}
std::array<unsigned char, 8> word_bytes(std::uint64_t w) {
    std::array<unsigned char, 8> b{};
    for (int i = 7; i >= 0; --i) { b[i] = static_cast<unsigned char>(w); w >>= 8; }
    return b;
}
std::array<unsigned char, 8> servo(double deg, double rpm, double amps) {
    float f = static_cast<float>(deg); std::uint32_t bits; std::memcpy(&bits, &f, sizeof(bits));
    auto speed = static_cast<std::uint64_t>(std::lround(std::clamp(rpm, 0.0, 3276.7) * 10));
    auto current = static_cast<std::uint64_t>(std::lround(std::clamp(amps, 0.0, 409.5) * 10));
    return word_bytes((1ULL << 61) | (std::uint64_t(bits) << 29) | (speed << 14) | (current << 2) | 2);
}
std::array<unsigned char, 8> mit(unsigned pos, double kp, double kd, unsigned torque) {
    auto k = static_cast<std::uint64_t>(std::lround(kp / 500.0 * 4095));
    auto d = static_cast<std::uint64_t>(std::lround(kd / 5.0 * 511));
    // Python's round uses ties-to-even: zero velocity encodes as 2048.
    return word_bytes((k << 49) | (d << 40) | (std::uint64_t(pos) << 24) | (2048ULL << 12) | torque);
}
// 零增益、零前馈力矩 MIT 软卸力帧（与厂商 GatewayProtocol::Release / Tab1&2 Limp 位级一致）。
// 保持全程 MIT 模式，避免真机演示 -> 人手接管及自由阻抗帧在 MIT 与 PackServo(angle, 0, 0) 间硬切。
std::array<unsigned char, 8> mit_release() {
    return mit(32768, 0.0, 0.0, 2048);
}
std::string describe_wire_command(const std::array<unsigned char, 8>& b) {
    std::uint64_t w = 0;
    for (auto x : b) w = (w << 8) | x;
    char buf[128];
    if ((w >> 61) == 1 && (w & 3) == 2) {
        std::uint32_t bits = static_cast<std::uint32_t>(w >> 29);
        float deg = 0.0f;
        std::memcpy(&deg, &bits, sizeof(deg));
        const double spd = static_cast<double>((w >> 14) & 0x7fff) / 10.0;
        const double cur = static_cast<double>((w >> 2) & 0xfff) / 10.0;
        std::snprintf(buf, sizeof(buf), "Servo(deg=%.1f,spd=%.1f,cur=%.1f)", deg, spd, cur);
        return buf;
    }
    if ((w >> 61) == 0) {
        const double kp = static_cast<double>((w >> 49) & 0xfff) * 500.0 / 4095.0;
        const double kd = static_cast<double>((w >> 40) & 0x1ff) * 5.0 / 511.0;
        const double rad = -5.0 + static_cast<double>((w >> 24) & 0xffff) * 10.0 / 65535.0;
        const double tor = -20.0 + static_cast<double>(w & 0xfff) * 40.0 / 4095.0;
        std::snprintf(buf, sizeof(buf), "MIT(deg=%.1f,kp=%.1f,kd=%.2f,tor=%.2f)",
                      rad * 180.0 / pi, kp, kd, tor);
        return buf;
    }
    return "unknown";
}
std::string frame(unsigned id, const unsigned char* bytes, unsigned size) {
    static constexpr char hex[] = "0123456789ABCDEF";
    std::string out; out.reserve(6 + size * 2); out += 't';
    out += hex[(id >> 8) & 15]; out += hex[(id >> 4) & 15]; out += hex[id & 15];
    out += hex[size];
    for (unsigned i = 0; i < size; ++i) { out += hex[bytes[i] >> 4]; out += hex[bytes[i] & 15]; }
    out += '\r'; return out;
}
// Our 8-byte Encos payloads -> the SDK's command fields.  The SDK re-packs them with the
// same wire format; the round trip is checked bit for bit so the gateway sends exactly
// the frame 驱动 1 would have sent.
bool to_sdk(const std::array<unsigned char, 8>& b, ::MotorCommand& c) {
    std::uint64_t w = 0;
    for (auto x : b) w = (w << 8) | x;
    c = {}; c.enabled = true;
    if ((w >> 61) == 1 && (w & 3) == 2) {
        std::uint32_t bits = std::uint32_t(w >> 29); float deg; std::memcpy(&deg, &bits, sizeof(deg));
        c.is_mit_mode = false; c.target_angle = deg;
        c.servo_spd = float((w >> 14) & 0x7fff) / 10.f; c.servo_cur = float((w >> 2) & 0xfff) / 10.f;
    } else if ((w >> 61) == 0) {
        c.is_mit_mode = true;
        c.mit_kp = float((w >> 49) & 0xfff) * 500.f / 4095.f;
        c.mit_kd = float((w >> 40) & 0x1ff) * 5.f / 511.f;
        const float rad = -5.f + float((w >> 24) & 0xffff) * 10.f / 65535.f;
        c.target_angle = rad * 180.f / 3.14159265f;   // SDK multiplies by the same float pi / 180
        c.mit_vel = -10.f + float((w >> 12) & 0xfff) * 20.f / 4095.f;
        c.mit_tor = -20.f + float(w & 0xfff) * 40.f / 4095.f;
    } else return false;
    std::uint8_t check[8]{};
    if (c.is_mit_mode)
        ::gateway::PackMit(c.target_angle * 3.14159265f / 180.f, c.mit_vel, c.mit_kp, c.mit_kd, c.mit_tor, check);
    else ::gateway::PackServo(c.target_angle, c.servo_spd, c.servo_cur, check);
    return std::memcmp(check, b.data(), 8) == 0;
}
int hex_digit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}
struct CanFrame { unsigned id = 0, size = 0; std::array<unsigned char, 8> data{}; };
bool parse(const std::string& s, CanFrame& f) {
    if (s.size() < 5 || s[0] != 't') return false;
    int a = hex_digit(s[1]), b = hex_digit(s[2]), c = hex_digit(s[3]), n = hex_digit(s[4]);
    if (a < 0 || b < 0 || c < 0 || n < 0 || n > 8 || s.size() < 5 + 2 * unsigned(n)) return false;
    f.id = (a << 8) | (b << 4) | c; f.size = n;
    for (int i = 0; i < n; ++i) {
        int hi = hex_digit(s[5 + 2*i]), lo = hex_digit(s[6 + 2*i]);
        if (hi < 0 || lo < 0) return false;
        f.data[i] = (hi << 4) | lo;
    }
    return true;
}
void send_text(int fd, const std::string& s) {
    // Nonblocking writes must be atomic: a partial SLCAN record is a failed channel.
    auto n = ::write(fd, s.data(), s.size());
    if (n != static_cast<ssize_t>(s.size())) throw std::runtime_error("Encos SLCAN serial write failed");
}
int open_port(const std::string& path) {
    int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) throw std::runtime_error("Cannot open Encos serial port " + path);
    try {
        termios t{};
        if (tcgetattr(fd, &t) != 0) throw std::runtime_error("Encos tcgetattr failed");
        cfmakeraw(&t); cfsetispeed(&t, B115200); cfsetospeed(&t, B115200);
        t.c_cflag |= CLOCAL | CREAD; t.c_cflag &= ~CRTSCTS;
        if (tcsetattr(fd, TCSANOW, &t) != 0) throw std::runtime_error("Encos tcsetattr failed");
        tcflush(fd, TCIOFLUSH);
        send_text(fd, "C\rS8\rO\r");
        return fd;
    } catch (...) { ::close(fd); throw; }
}
}

template <std::size_t G>
struct EncosDriverT<G>::Impl {
    static constexpr int kDof = static_cast<int>(G);
    struct Motor { int index{}; double zero{}, sign{}, scale{}, factor{}, min{}, max{}; };
    struct Feedback {
        double angle{}, current{};
        double temp_c = std::numeric_limits<double>::quiet_NaN();
        std::uint64_t stamp{}, current_stamp{};
        int error{};
    };
    struct Command {
        std::array<unsigned char, 8> data{};
        std::uint64_t deadline{};
        bool enabled{};
        std::uint64_t generation{};
        bool stop{};
    };
    struct Channel {
        int fd = -1; std::vector<int> ids; std::thread thread; std::string input;
        std::array<std::array<unsigned char, 8>, G> sent{};
        std::array<bool, G> has_sent{};
    };
    std::array<Motor, G> motors{};
    std::array<double, G> force_limits{};
    std::array<double, G> home_current{};
    bool has_force = false, calibrated = false, connected = false, homed = false, force = false;
    std::uint32_t ignore_overtemp_mask = 0;
    std::array<Feedback, G> feedback{};
    std::array<Command, G> commands{};
    std::array<std::array<unsigned char, 8>, G> last_sent{};
    std::array<bool, G> has_last_sent{};
    mutable bool fault_snapshot_logged = false;
    std::array<std::uint64_t, G> submitted_generation{}, submitted_ns{};
    std::uint64_t generation{};
    bool output_latched{}, submitting{}, owned{}, stopping{};
    std::array<Channel, 3> channels;
    // 驱动 2: 并列 12-DOF (200 Hz) 与 16-DOF (150 Hz) 独立 G4 网关驱动，全部挂载于 CAN 1–3。
    using GatewayClient = std::conditional_t<G == 16, lqs::HandClientG4_16dof, lqs::HandClientG4_12dof>;
    int driver_kind = 0;                       // 1: 3x CANable2 (SLCAN), 2: G4 gateway
    std::string gateway_port;
    std::unique_ptr<GatewayClient> gateway;
    std::thread gateway_thread;
#ifdef MOTORHAND_ENCOS_OFFLINE_TEST
    std::vector<std::string> offline_ports;
#endif
    mutable std::mutex mutex;
    std::condition_variable command_changed;
    std::atomic<bool> running{false};
    std::atomic<long long> slot_us{5000};  // set_slot
    double position_kp = 45.0;             // set_position_kp, under mutex
    std::string channel_error;

    Impl(const std::string& mapping_path, const std::string& limits_path, const std::string& limits_key = {}) {
        auto cfg = load_json(mapping_path);
        calibrated = cfg.value("calibrated", false) &&
                     cfg.value("id_order_confirmed", false) &&
                     cfg.value("direction_confirmed", false);
        if (cfg.contains("ignore_overtemp_motor_ids") && cfg.at("ignore_overtemp_motor_ids").is_array()) {
            for (const auto& item : cfg.at("ignore_overtemp_motor_ids")) {
                if (item.is_number_integer()) {
                    const int mid = item.get<int>();
                    if (mid >= 1 && mid <= kDof) ignore_overtemp_mask |= (1u << (mid - 1));
                }
            }
        }
        double default_current = cfg.value("home_current_a", 1.0);
        json overrides = cfg.value("home_current_a_by_motor", json::object());
        if (!overrides.is_object()) throw std::runtime_error("Encos homing current overrides must be an object");
        if (!cfg.contains("home_current_a") && !cfg.contains("home_current_a_by_motor"))
            overrides["1"] = 1.5;
        if (!std::isfinite(default_current) || default_current <= 0.0 || default_current > 409.5)
            throw std::runtime_error("Invalid Encos default homing current");
        for (auto it = overrides.begin(); it != overrides.end(); ++it) {
            bool known = false;
            for (int id = 1; id <= kDof; ++id) if (it.key() == std::to_string(id)) known = true;
            if (!known || !it.value().is_number())
                throw std::runtime_error("Invalid Encos homing current override");
        }
        for (int i = 0; i < kDof; ++i) {
            const auto key = std::to_string(i + 1);
            double current = overrides.contains(key) ? overrides.at(key).get<double>() : default_current;
            double expected = i == 0 ? 1.5 : 1.0;
            if (!std::isfinite(current) || current <= 0.0 || current > 409.5 ||
                std::abs(current - expected) > 1e-9)
                throw std::runtime_error("Encos homing current violates fixed J1/other-axis safety rule");
            home_current[i] = current;
        }
        const auto& m = cfg.at("motors");
        if (!m.is_object() || m.size() != G)
            throw std::runtime_error("Encos mapping must have " + std::to_string(kDof) + " motors");
        const auto names = joint_names_for<G>();
        std::array<bool, G> used{};
        for (int id = 1; id <= kDof; ++id) {
            const auto& v = m.at(std::to_string(id));
            std::string joint = v.at("joint").get<std::string>();
            auto it = std::find_if(names.begin(), names.end(), [&](const char* n) { return joint == n; });
            if (it == names.end()) throw std::runtime_error("Unknown Encos joint " + joint);
            auto idx = static_cast<int>(it - names.begin());
            if (used[idx]) throw std::runtime_error("Duplicate Encos joint");
            used[idx] = true;
            auto& x = motors[id - 1]; x.index = idx;
            x.zero = v.value("zero_deg", 0.0);
            double sign = v.value("sign", 1.0), scale = v.value("scale", 1.0);
            x.sign = sign; x.scale = scale; x.factor = sign * scale;
            x.min = v.value("min_deg", -360.0); x.max = v.value("max_deg", 360.0);
            double speed = v.value("speed_rpm", 30.0), current = v.value("current_limit_a", 0.8);
            if (!std::isfinite(x.zero) || !std::isfinite(x.factor) || x.factor == 0 ||
                !std::isfinite(x.min) || !std::isfinite(x.max) || x.min >= x.max ||
                !std::isfinite(speed) || speed < 0 || !std::isfinite(current) || current < 0)
                throw std::runtime_error("Invalid Encos motor calibration");
        }
        if (!limits_path.empty()) {
            auto limits = load_json(limits_path);
            if (!limits_key.empty() && limits.contains(limits_key)) limits = limits.at(limits_key);
            else if (limits.is_object() && limits.contains("glove_max_output_torque_nm")) limits = limits.at("glove_max_output_torque_nm");
            else if (limits.is_object() && limits.contains("force_torque_limits_nm")) limits = limits.at("force_torque_limits_nm");
            if ((!limits.is_array() && !limits.is_object()) || limits.size() != G)
                throw std::runtime_error("Encos force limits must cover " + std::to_string(kDof) + " raw axes");
            for (int i = 0; i < kDof; ++i) {
                double v = limits.is_array() ? limits.at(i).get<double>() : limits.at(std::to_string(i + 1)).get<double>();
                if (!std::isfinite(v) || v <= half_lsb || v > 20.0) throw std::runtime_error("Invalid Encos force limit");
                force_limits[i] = v;
            }
            has_force = true;
        }
    }
    void require_connected() const { if (!connected) throw std::runtime_error("Encos not connected"); }
    void require_calibrated() const { if (!calibrated) throw std::runtime_error("Encos mapping is not calibrated"); }
    void require_unlatched() const {
        if (output_latched) throw std::runtime_error("Encos output fault latched; reconnect required");
        if (stopping) throw std::runtime_error("Encos stop in progress");
    }
    void check_deadline(std::uint64_t deadline) {
        if (now_ns() >= deadline) {
            for (auto& cmd : commands) cmd.enabled = false;
            force = false; output_latched = true; command_changed.notify_all();
            throw std::runtime_error("Encos command deadline expired; output fault latched");
        }
    }
    void submit_and_wait(std::array<Command, G>& next, std::uint64_t deadline,
                         std::unique_lock<std::mutex>& lock) {
        check_deadline(deadline);
        if (submitting) throw std::runtime_error("Concurrent Encos frame submission");
        submitting = true;
        const auto serial = ++generation;
        for (auto& cmd : next) cmd.generation = serial;
        commands = next;
        auto complete = [&] {
            if (output_latched || stopping || !channel_error.empty() || !running.load()) return true;
            bool all_submitted = true;
            for (int i = 0; i < kDof; ++i) {
                if (commands[i].generation != serial || !commands[i].enabled) return true;
                if (submitted_generation[i] != serial) all_submitted = false;
            }
            return all_submitted;
        };
        const auto until = Clock::time_point(std::chrono::nanoseconds(deadline));
        command_changed.wait_until(lock, until, complete);
        bool success = !output_latched && !stopping && channel_error.empty() && running.load();
        for (int i = 0; i < kDof; ++i)
            success = success && commands[i].generation == serial && commands[i].enabled &&
                      submitted_generation[i] == serial && submitted_ns[i] < deadline;
        submitting = false;
        command_changed.notify_all();
        if (!success) {
            for (auto& cmd : commands) cmd.enabled = false;
            force = false;
            output_latched = true;
            command_changed.notify_all();
            throw std::runtime_error("Encos frame submission incomplete; all outputs cancelled and fault latched");
        }
    }
    std::string format_fault_detail(int idx) const {
        const auto& fb = feedback[idx];
        const auto& mot = motors[idx];
        const auto names = joint_names_for<G>();
        const char* jname = (mot.index >= 0 && mot.index < kDof) ? names[mot.index] : "unknown";
        char temp_buf[24];
        if (std::isfinite(fb.temp_c)) std::snprintf(temp_buf, sizeof(temp_buf), "%.1fC", fb.temp_c);
        else std::snprintf(temp_buf, sizeof(temp_buf), "N/A");
        char cur_buf[24];
        if (std::isfinite(fb.current)) std::snprintf(cur_buf, sizeof(cur_buf), "%.2fA", fb.current);
        else std::snprintf(cur_buf, sizeof(cur_buf), "N/A");
        const std::string cmd_str = has_last_sent[idx] ? describe_wire_command(last_sent[idx]) : "none";
        char buf[256];
        std::snprintf(buf, sizeof(buf), " (joint=%s, ang=%.1fdeg, cur=%s, temp=%s, cmd=%s)",
                      jname, fb.angle, cur_buf, temp_buf, cmd_str.c_str());
        return buf;
    }
    void log_fault_snapshot_once() const {
        if (fault_snapshot_logged) return;
        fault_snapshot_logged = true;
        std::string line = "[Encos故障快照]";
        for (int idx = 0; idx < kDof; ++idx) {
            const auto& fb = feedback[idx];
            char item[96];
            char temp_buf[16];
            if (std::isfinite(fb.temp_c)) std::snprintf(temp_buf, sizeof(temp_buf), "%.1fC", fb.temp_c);
            else std::snprintf(temp_buf, sizeof(temp_buf), "N/A");
            char cur_buf[16];
            if (std::isfinite(fb.current)) std::snprintf(cur_buf, sizeof(cur_buf), "%.2fA", fb.current);
            else std::snprintf(cur_buf, sizeof(cur_buf), "N/A");
            std::snprintf(item, sizeof(item), " J%d(err=%d,ang=%.1f,cur=%s,temp=%s)",
                          idx + 1, fb.error, fb.angle, cur_buf, temp_buf);
            line += item;
        }
        std::clog << line << std::endl;
    }
    GloveFrameT<G> frame_locked() const {
        require_connected();
        if (!channel_error.empty()) throw std::runtime_error(channel_error);
        GloveFrameT<G> out; out.oldest_ns = std::numeric_limits<std::uint64_t>::max();
        auto now = now_ns();
        for (int i = 0; i < kDof; ++i) {
            const auto& f = feedback[i]; const auto& m = motors[i];
            if (!f.stamp || f.stamp > now || now - f.stamp > feedback_age || f.error || !std::isfinite(f.angle)) {
                if (f.error) log_fault_snapshot_once();
                throw std::runtime_error("Encos motor " + std::to_string(i + 1) + " stale, missing, invalid or faulted: " +
                    (f.error ? "error code " + std::to_string(f.error) + format_fault_detail(i)
                     : !f.stamp ? std::string("never answered")
                     : f.stamp > now ? std::string("a reading from the future")
                     : now - f.stamp > feedback_age ? "no answer for " + std::to_string((now - f.stamp) / 1000000) + " ms"
                     : std::string("a non-finite reading")));
            }
            out.raw_degrees[m.index] = f.angle;
            out.motor_rad[m.index] = (f.angle - m.zero) * m.factor * pi / 180.0;
            out.measured_current_a[m.index] = std::isfinite(f.current) ? f.current : 0;
            out.current_received_ns[m.index] = std::isfinite(f.current) ? f.current_stamp : 0;
            out.received_ns[m.index] = f.stamp;
            out.oldest_ns = std::min(out.oldest_ns, f.stamp);
        }
        return out;
    }
    void receive(Channel& ch, int timeout_ms, bool scan, std::vector<int>* found = nullptr) {
        pollfd p{ch.fd, POLLIN, 0};
        int result = ::poll(&p, 1, timeout_ms);
        if (result < 0) { if (errno == EINTR) return; throw std::runtime_error("Encos serial poll failed"); }
        if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) throw std::runtime_error("Encos serial disconnected");
        if (!(p.revents & POLLIN)) return;
        char buffer[512]; auto n = ::read(ch.fd, buffer, sizeof(buffer));
        if (n < 0) { if (errno == EAGAIN || errno == EINTR) return; throw std::runtime_error("Encos serial read failed"); }
        if (n == 0) return;
        auto stamp = now_ns();
        for (ssize_t k = 0; k < n; ++k) {
            char c = buffer[k];
            if (c != '\r' && c != '\n') { if (ch.input.size() < 128) ch.input += c; else ch.input.clear(); continue; }
            CanFrame f; bool valid = parse(ch.input, f); ch.input.clear();
            if (!valid) continue;
            if (scan && f.id == 0x7ff && f.size >= 5 && f.data[0] == 0xff && f.data[1] == 0xff && f.data[2] == 1) {
                int id = (f.data[3] << 8) | f.data[4];
                if (id >= 1 && id <= kDof && std::find(found->begin(), found->end(), id) == found->end()) found->push_back(id);
                continue;
            }
            if (scan || f.id < 1 || f.id > static_cast<unsigned>(kDof) || f.size != 8 ||
                std::find(ch.ids.begin(), ch.ids.end(), int(f.id)) == ch.ids.end()) continue;
            int i = f.id - 1;
            if (ch.has_sent[i] && f.data == ch.sent[i]) continue;
            int type = f.data[0] >> 5; Feedback fb; fb.error = f.data[0] & 31;
            if (fb.error == 1 && (ignore_overtemp_mask & (1u << i))) fb.error = 0;
            fb.stamp = fb.current_stamp = stamp;
            if (type == 2) {
                std::uint32_t bits = (std::uint32_t(f.data[1]) << 24) | (std::uint32_t(f.data[2]) << 16) | (std::uint32_t(f.data[3]) << 8) | f.data[4];
                float angle; std::memcpy(&angle, &bits, sizeof(angle)); fb.angle = angle;
                int raw = (f.data[5] << 8) | f.data[6]; if (raw >= 32768) raw -= 65536;
                fb.current = raw / 100.0;
                if (f.data[7] >= 50 && f.data[7] <= 220) fb.temp_c = (int(f.data[7]) - 50) / 2.0;
            } else if (type == 1) {
                unsigned pos = (f.data[1] << 8) | f.data[2];
                fb.angle = (-5.0 + pos * 10.0 / 65535.0) * 180.0 / pi;
                fb.current = -2.0 + (((f.data[4] & 15) << 8) | f.data[5]) * 4.0 / 4095.0;
                if (f.data[6] >= 50 && f.data[6] <= 220) fb.temp_c = (int(f.data[6]) - 50) / 2.0;
            } else continue;
            std::lock_guard<std::mutex> lock(mutex); feedback[i] = fb; command_changed.notify_all();
        }
    }
    void run(Channel& ch) {
        try {
            std::size_t slot = 0;
            while (running.load()) {
                auto end = Clock::now() + std::chrono::microseconds(slot_us.load());
                int id = ch.ids[slot]; slot = (slot + 1) % ch.ids.size();
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    auto& cmd = commands[id - 1];
                    bool active = cmd.enabled && now_ns() < cmd.deadline && (!output_latched || cmd.stop);
                    if (active || !stopping) {
                        auto bytes = active ? cmd.data : mit_release();
                        auto packet = frame(id, bytes.data(), 8);
                        if (active && now_ns() >= cmd.deadline) {
                            active = false;
                            bytes = mit_release();
                            packet = frame(id, bytes.data(), 8);
                        }
                        if (active || !stopping) {
                            send_text(ch.fd, packet);
                            auto written = now_ns();
                            ch.sent[id - 1] = bytes; ch.has_sent[id - 1] = true;
                            last_sent[id - 1] = bytes; has_last_sent[id - 1] = true;
                            if (active && cmd.generation && submitted_generation[id - 1] != cmd.generation) {
                                submitted_generation[id - 1] = cmd.generation;
                                submitted_ns[id - 1] = written;
                                command_changed.notify_all();
                            }
                        }
                    }
                }
                while (running.load() && Clock::now() < end) {
                    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - Clock::now()).count();
                    receive(ch, static_cast<int>(std::max<std::int64_t>(0, ms)), false);
                    if (ms <= 0) std::this_thread::sleep_until(end);
                }
            }
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lock(mutex); channel_error = e.what();
            for (auto& cmd : commands) if (!cmd.stop) cmd.enabled = false;
            output_latched = true; force = false; command_changed.notify_all();
        }
    }
    std::uint8_t gateway_bus(int id) const {
        return gateway ? gateway->BusForId(static_cast<uint16_t>(id))
                       : static_cast<std::uint8_t>((id <= 4 || id >= 13) ? 1 : (id <= 8 ? 3 : 2));
    }
    void run_gateway() {
        try {
            std::uint64_t seen_generation = ~0ULL;
            std::array<::TimedHandSnapshot, GatewayClient::kSlotCount> snaps{};
            std::array<std::pair<lqs::JointKey, ::MotorCommand>, G> batch{};
            std::unique_lock<std::mutex> lock(mutex);
            while (running.load()) {
                lock.unlock();
                const std::size_t snap_count = gateway->CopyTimedSnapshots(snaps.data(), snaps.size());
                lock.lock();
                for (std::size_t idx = 0; idx < snap_count; ++idx) {
                    const auto& timed = snaps[idx];
                    const auto& snap = timed.state;
                    if (snap.id < 1 || snap.id > static_cast<uint16_t>(kDof) || snap.bus != gateway_bus(snap.id)) continue;
                    int i = snap.id - 1;
                    if (!snap.samples) continue;
                    if (!timed.position_received_us || timed.position_received_us > now_ns() / 1000)
                        throw std::runtime_error("Invalid G4 position receive timestamp");
                    Feedback fb; fb.stamp = timed.position_received_us * 1000;
                    fb.error = int(snap.error);
                    if (fb.error == 1 && (ignore_overtemp_mask & (1u << i))) fb.error = 0;
                    fb.angle = snap.angle_deg;
                    if ((snap.valid & ::gateway::Current) && timed.current_received_us) {
                        if (timed.current_received_us > now_ns() / 1000)
                            throw std::runtime_error("Invalid G4 current receive timestamp");
                        fb.current = snap.current_a;
                        fb.current_stamp = timed.current_received_us * 1000;
                    } else fb.current = std::numeric_limits<double>::quiet_NaN();
                    if (snap.valid & ::gateway::Temperature) fb.temp_c = snap.temp_c;
                    feedback[i] = fb;
                }
                const auto batch_now = now_ns();
                for (int id = 1; id <= kDof; ++id) {
                    auto& cmd = commands[id - 1];
                    bool active = cmd.enabled && batch_now < cmd.deadline && (!output_latched || cmd.stop);
                    auto bytes = active ? cmd.data : mit_release();
                    ::MotorCommand c;
                    if (!to_sdk(bytes, c)) throw std::runtime_error("Encos gateway: command not representable by SDK");
                    last_sent[id - 1] = bytes; has_last_sent[id - 1] = true;
                    batch[id - 1] = {{gateway_bus(id), static_cast<uint16_t>(id)}, c};
                    if (active && cmd.generation && submitted_generation[id - 1] != cmd.generation) {
                        submitted_generation[id - 1] = cmd.generation;
                        submitted_ns[id - 1] = batch_now;
                    }
                }
                gateway->SetCommandBatch(batch);
                command_changed.notify_all();
                seen_generation = generation;
                command_changed.wait_for(lock, std::chrono::milliseconds(1),
                                         [&] { return !running.load() || generation != seen_generation; });
            }
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lock(mutex); channel_error = e.what();
            for (auto& cmd : commands) if (!cmd.stop) cmd.enabled = false;
            output_latched = true; force = false; command_changed.notify_all();
        }
    }
    int choose_driver() const {
        if (const char* env = std::getenv("MOTORHAND_GLOVE_DRIVER"); env && *env) {
            std::string v = env;
            if (v == "1") return 1;
            if (v == "2") return 2;
            throw std::runtime_error("MOTORHAND_GLOVE_DRIVER must be 1 (3x CANable2) or 2 (G4 gateway)");
        }
        auto canables = discover(canable_ids).size();
        auto gateways = discover(gateway_ids).size();
        if (gateways == 1 && canables != 3) return 2;
        if (canables == 3 && gateways == 0) return 1;
        throw std::runtime_error("Cannot pick glove driver: found " + std::to_string(canables) + " CANable2 and " +
                                 std::to_string(gateways) + " gateway serial ports; set MOTORHAND_GLOVE_DRIVER=1 or 2");
    }
    void connect_gateway() {
        auto ports = discover(gateway_ids);
        if (const char* env = std::getenv("MOTORHAND_GLOVE_PORT"); env && *env) ports = {env};
        if (ports.size() != 1)
            throw std::runtime_error("Expected exactly one G4 gateway serial port, found " + std::to_string(ports.size()) +
                                     " (set MOTORHAND_GLOVE_PORT)");
        gateway_port = ports[0];
        gateway = std::make_unique<GatewayClient>();
        if (!gateway->Connect(gateway_port, 921600, GatewayClient::kDefaultHz, false, true))
            throw std::runtime_error("Cannot open Encos gateway serial port " + gateway_port);
        auto end = Clock::now() + std::chrono::milliseconds(700);
        std::array<bool, G> seen{};
        while (true) {
            for (const auto& [key, snap] : gateway->GetSnapshots())
                if (snap.samples && snap.id >= 1 && snap.id <= static_cast<uint16_t>(kDof) && key.bus == gateway_bus(snap.id))
                    seen[snap.id - 1] = true;
            if (std::find(seen.begin(), seen.end(), false) == seen.end()) break;
            if (Clock::now() >= end) {
                std::string missing;
                for (int i = 0; i < kDof; ++i) if (!seen[i]) missing += " " + std::to_string(i + 1);
                throw std::runtime_error("Encos gateway scan did not find all " + std::to_string(kDof) +
                                         " motors; missing:" + missing);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
};

template <std::size_t G>
EncosDriverT<G>::EncosDriverT(const std::string& mapping_path, const std::string& force_limits_path,
                             const std::string& limits_key)
    : impl_(std::make_unique<Impl>(mapping_path, force_limits_path, limits_key)) {}
#ifdef MOTORHAND_ENCOS_OFFLINE_TEST
template <std::size_t G>
EncosDriverT<G>::EncosDriverT(const std::string& mapping_path, const std::string& force_limits_path,
                              const OfflineTestPorts& ports, const std::string& limits_key)
    : EncosDriverT(mapping_path, force_limits_path, limits_key) {
    for (const auto& path : ports.paths) {
        const std::string prefix = "/dev/pts/";
        if (path.compare(0, prefix.size(), prefix) != 0 || path.size() == prefix.size() ||
            !std::all_of(path.begin() + prefix.size(), path.end(), [](char c) { return c >= '0' && c <= '9'; }) ||
            std::filesystem::canonical(path).string() != path)
            throw std::invalid_argument("Offline Encos tests require canonical /dev/pts/N paths");
        if (std::find(impl_->offline_ports.begin(), impl_->offline_ports.end(), path) != impl_->offline_ports.end())
            throw std::invalid_argument("Offline Encos PTY paths must be distinct");
        impl_->offline_ports.push_back(path);
    }
}
#endif

template <std::size_t G>
EncosDriverT<G>::~EncosDriverT() {
    try { close(); } catch (...) {}
}

template <std::size_t G>
void EncosDriverT<G>::connect() {
    auto& d = *impl_;
    if (d.connected || d.running.load()) throw std::runtime_error("Encos already connected");
    std::vector<std::string> ports;
#ifdef MOTORHAND_ENCOS_OFFLINE_TEST
    if (!d.offline_ports.empty()) { ports = d.offline_ports; d.driver_kind = 1; }
    else
#endif
    d.driver_kind = d.choose_driver();
    if (d.driver_kind == 1) {
        if (ports.empty()) ports = discover();
        if (ports.size() != 3) throw std::runtime_error("Expected exactly three CANable2 USB-CAN adapters");
    }
    try {
        std::array<bool, G> seen{};
        if (d.driver_kind == 2) d.connect_gateway();
        for (int i = 0; d.driver_kind == 1 && i < 3; ++i) {
            auto& ch = d.channels[i];
            ch.fd = open_port(ports[i]); ch.input.clear(); ch.ids.clear(); ch.has_sent.fill(false);
            const unsigned char probe[] = {0xff, 0xff, 0x00, 0x82};
            send_text(ch.fd, frame(0x7ff, probe, 4));
            auto end = Clock::now() + std::chrono::milliseconds(150);
            while (Clock::now() < end) d.receive(ch, 5, true, &ch.ids);
            std::sort(ch.ids.begin(), ch.ids.end());
            if (ch.ids.empty()) throw std::runtime_error("Encos USB-CAN channel has no motors");
            for (int id : ch.ids) {
                if (seen[id - 1]) throw std::runtime_error("Duplicate Encos motor ID across channels");
                seen[id - 1] = true;
            }
        }
        if (d.driver_kind == 1 && std::find(seen.begin(), seen.end(), false) != seen.end())
            throw std::runtime_error("Encos scan did not find all " + std::to_string(Impl::kDof) + " motors");
        {
            std::lock_guard<std::mutex> lock(d.mutex);
            d.channel_error.clear(); d.feedback = {}; d.commands = {};
            d.last_sent = {}; d.has_last_sent = {}; d.fault_snapshot_logged = false;
            d.output_latched = false; d.submitting = false; d.owned = false; d.stopping = false;
            d.submitted_generation = {}; d.submitted_ns = {};
            d.connected = true; d.homed = false; d.force = false;
        }
        d.running.store(true);
        if (d.driver_kind == 2) d.gateway_thread = std::thread([&d] { d.run_gateway(); });
        else for (auto& ch : d.channels) ch.thread = std::thread([&d, &ch] { d.run(ch); });
        auto end = Clock::now() + std::chrono::seconds(1);
        while (true) {
            try { read(); break; }
            catch (const std::exception&) {
                if (Clock::now() >= end) throw;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
        // G4 网关上电时，电机 3:1 多圈计数可能相对上次标零跳变 k×120°；与 Tab1/2 native_loop 保持完全一致的解卷绕规则：
        // 若 k=0 已在合法行程内（含 ±12° 容差）则不解卷绕，避免 130° PIP 轴（如 J6/J8/J10）或宽行程轴在 0° 张手态被误移 ±120°。
        if (d.driver_kind == 2 && d.calibrated) {
            constexpr double unwrap_period_deg = 120.0;
            constexpr double margin_deg = 12.0;
            std::lock_guard<std::mutex> lock(d.mutex);
            std::string adjusted;
            for (int i = 0; i < Impl::kDof; ++i) {
                auto& m = d.motors[i];
                const auto& f = d.feedback[i];
                if (!std::isfinite(f.angle)) continue;
                auto in_range_for = [&](int cand_k) {
                    const double shifted = f.angle - cand_k * unwrap_period_deg;
                    return shifted >= m.min - margin_deg && shifted <= m.max + margin_deg;
                };
                int k = 0;
                if (in_range_for(0)) {
                    k = 0;
                } else {
                    const int k_zero = static_cast<int>(std::llround((f.angle - m.zero) / unwrap_period_deg));
                    if (in_range_for(k_zero)) {
                        k = k_zero;
                    } else {
                        const double raw_center = 0.5 * (m.min + m.max);
                        k = static_cast<int>(std::llround((f.angle - raw_center) / unwrap_period_deg));
                    }
                }
                if (k != 0) {
                    const double shift = k * unwrap_period_deg;
                    m.zero += shift;
                    m.min += shift;
                    m.max += shift;
                    if (!adjusted.empty()) adjusted += ", ";
                    adjusted += "J" + std::to_string(i + 1) + "(" + (k > 0 ? "+" : "") +
                                std::to_string(k * 120) + "deg)";
                }
            }
            if (!adjusted.empty()) {
                std::clog << "上电零位 120° 自动解卷绕: " << adjusted << std::endl;
            }
        }
        std::clog << (d.driver_kind == 2
                          ? "手套驱动 2（G4 网关 " + d.gateway_port + "，SDK " +
                                std::to_string(Impl::GatewayClient::kDefaultHz) + " Hz，" +
                                std::to_string(Impl::kDof) + " 轴）"
                          : std::string("手套驱动 1（3×CANable2 SLCAN）"))
                  << std::endl;
    } catch (...) { close(); throw; }
}

template <std::size_t G>
GloveFrameT<G> EncosDriverT<G>::read() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->frame_locked();
}
template <std::size_t G>
std::array<EncosMotorCalibration, G> EncosDriverT<G>::calibration() const {
    const auto& d = *impl_;
    std::array<EncosMotorCalibration, G> result{};
    for (int i = 0; i < Impl::kDof; ++i) {
        const auto& m = d.motors[i];
        double a = (m.min - m.zero) * m.factor * pi / 180.0;
        double b = (m.max - m.zero) * m.factor * pi / 180.0;
        result[m.index] = {i + 1, m.zero, m.sign, m.scale, m.min, m.max,
                           std::min(a, b), std::max(a, b), d.force_limits[i], d.has_force};
    }
    return result;
}
template <std::size_t G>
std::array<std::uint64_t, G> EncosDriverT<G>::last_command_write_ns() const {
    const auto& d = *impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    std::array<std::uint64_t, G> result{};
    for (int i = 0; i < Impl::kDof; ++i) result[d.motors[i].index] = d.submitted_ns[i];
    return result;
}
template <std::size_t G>
void EncosDriverT<G>::home(double tolerance_rad, double timeout_s) {
    if (!std::isfinite(tolerance_rad) || tolerance_rad <= 0 || !std::isfinite(timeout_s) || timeout_s <= 0 ||
        timeout_s > 86400) throw std::invalid_argument("Invalid Encos homing tolerance or timeout");
    auto& d = *impl_;
    auto start = now_ns();
    auto finish = start + static_cast<std::uint64_t>(timeout_s * 1e9);
    try {
        {
            std::lock_guard<std::mutex> lock(d.mutex);
            d.require_calibrated(); d.require_unlatched(); d.frame_locked();
            if (d.submitting) throw std::runtime_error("Encos frame submission in progress");
            for (const auto& m : d.motors)
                if (m.zero < m.min || m.zero > m.max) throw std::runtime_error("Encos zero outside soft limits");
            d.homed = false; d.force = false;
            d.owned = true;
            for (int i = 0; i < Impl::kDof; ++i) {
                auto& c = d.commands[i]; auto& m = d.motors[i]; auto angle = d.feedback[i].angle;
                c.enabled = angle >= m.min && angle <= m.max;
                c.generation = 0; c.stop = false;
                c.data = servo(angle, 0, d.home_current[i]);
                c.deadline = std::min(finish, now_ns() + std::uint64_t{250000000});
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        auto motion_start = now_ns();
        while (true) {
            {
                std::lock_guard<std::mutex> lock(d.mutex);
                d.require_unlatched();
                if (!d.owned) throw std::runtime_error("Encos homing output was released");
                if (now_ns() >= finish) throw std::runtime_error("Encos homing timeout");
                auto f = d.frame_locked();
                bool arrived = f.oldest_ns >= motion_start;
                for (int i = 0; i < Impl::kDof; ++i) {
                    const auto& m = d.motors[i];
                    if (std::abs(d.feedback[i].angle - m.zero) * pi / 180.0 > tolerance_rad) arrived = false;
                    auto& c = d.commands[i];
                    c.data = servo(m.zero, 5.0, d.home_current[i]);
                    c.deadline = std::min(finish, now_ns() + std::uint64_t{250000000}); c.enabled = true;
                }
                if (arrived) { d.homed = true; return; }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    } catch (...) { disable(); throw; }
}
template <std::size_t G>
void EncosDriverT<G>::home_soft(double duration_s, double tolerance_rad,
                                const std::atomic<bool>* abort_requested) {
    if (!std::isfinite(duration_s) || duration_s <= 0.0) return;
    duration_s = std::min(duration_s, 10.0);
    if (!std::isfinite(tolerance_rad) || tolerance_rad <= 0.0) tolerance_rad = 0.045;
    auto& d = *impl_;
    std::array<double, Impl::kDof> start_deg{}, target_deg{}, speed_rpm{}, cur_limit{};
    bool any_far = false;
    const double ramp_s = std::max(0.2, duration_s * 0.875);
    {
        std::lock_guard<std::mutex> lock(d.mutex);
        d.require_calibrated();
        d.require_unlatched();
        d.frame_locked();
        if (!d.running.load() || d.submitting)
            throw std::runtime_error("手套伺服回零通道未就绪");
        for (int i = 0; i < Impl::kDof; ++i) {
            const auto& m = d.motors[i];
            const double cur = d.feedback[i].angle;
            if (!std::isfinite(m.zero) || m.zero < m.min || m.zero > m.max)
                throw std::runtime_error("手套标定零位超出软限位");
            const double diff = std::abs(m.zero - cur);
            if (diff > 180.0) throw std::runtime_error("手套回零行程异常");
            start_deg[i] = cur;
            target_deg[i] = m.zero;
            const double peak_rpm = (0.5 * pi * diff / ramp_s) / 6.0;
            speed_rpm[i] = std::clamp(peak_rpm * 1.5, 8.0, 30.0);
            cur_limit[i] = std::min(d.home_current[i], i == 0 ? 1.2 : 0.8);
            if (diff * pi / 180.0 > tolerance_rad) any_far = true;
        }
        if (!any_far) return;
        d.force = false;
        d.owned = true;
    }
    const auto begin_ns = now_ns();
    const auto end_ns = begin_ns + static_cast<std::uint64_t>(duration_s * 1e9);
    std::uint64_t settled_since = 0;
    try {
        while (true) {
            if (abort_requested && abort_requested->load()) throw std::runtime_error("手套伺服回零已取消");
            const auto now = now_ns();
            if (now >= end_ns) throw std::runtime_error("手套伺服回零超时，未确认全部到位");
            const double elapsed_s = static_cast<double>(now - begin_ns) * 1e-9;
            const double u = std::clamp(elapsed_s / ramp_s, 0.0, 1.0);
            const double alpha = 0.5 * (1.0 - std::cos(pi * u));
            bool all_arrived = true;
            {
                std::lock_guard<std::mutex> lock(d.mutex);
                d.require_unlatched();
                d.frame_locked();
                if (!d.running.load() || !d.owned)
                    throw std::runtime_error("手套伺服回零中断");
                for (int i = 0; i < Impl::kDof; ++i) {
                    auto& c = d.commands[i];
                    if (std::abs(d.feedback[i].angle - target_deg[i]) * pi / 180.0 > tolerance_rad)
                        all_arrived = false;
                    const double cmd_deg = start_deg[i] + (target_deg[i] - start_deg[i]) * alpha;
                    c.generation = 0;
                    c.stop = false;
                    c.data = servo(cmd_deg, speed_rpm[i], cur_limit[i]);
                    c.deadline = std::min(end_ns, now + std::uint64_t{250000000});
                    c.enabled = true;
                }
            }
            if (all_arrived && elapsed_s >= 0.2) {
                if (settled_since == 0) settled_since = now;
                else if (now - settled_since >= 80'000'000ULL) break;
            } else {
                settled_since = 0;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    } catch (...) {
        disable();
        throw;
    }
    disable();
}
template <std::size_t G>
void EncosDriverT<G>::mark_homed() {
    auto& d = *impl_; std::lock_guard<std::mutex> lock(d.mutex);
    d.require_calibrated(); d.require_unlatched(); d.frame_locked();
    if (d.submitting) throw std::runtime_error("Encos frame submission in progress");
    for (const auto& m : d.motors)
        if (m.zero < m.min || m.zero > m.max) throw std::runtime_error("Encos zero outside soft limits");
    d.homed = true; d.force = false;
}
template <std::size_t G>
void EncosDriverT<G>::set_slot(std::chrono::microseconds slot) {
    if (slot.count() <= 0 || slot > std::chrono::milliseconds(100)) throw std::invalid_argument("Invalid Encos CAN slot");
    impl_->slot_us.store(slot.count());
}
template <std::size_t G>
std::chrono::microseconds EncosDriverT<G>::slot() const { return std::chrono::microseconds(impl_->slot_us.load()); }
template <std::size_t G>
void EncosDriverT<G>::set_position_kp(double kp) {
    if (!std::isfinite(kp) || kp <= 0 || kp > 500) throw std::invalid_argument("Invalid Encos position kp");
    std::lock_guard<std::mutex> lock(impl_->mutex); impl_->position_kp = kp;
}
template <std::size_t G>
double EncosDriverT<G>::position_kp() const { std::lock_guard<std::mutex> lock(impl_->mutex); return impl_->position_kp; }
template <std::size_t G>
void EncosDriverT<G>::enable_force() {
    auto& d = *impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    d.require_calibrated(); d.require_unlatched(); d.frame_locked();
    if (d.submitting) throw std::runtime_error("Encos frame submission in progress");
    if (!d.homed) throw std::runtime_error("Encos force control requires homing");
    if (!d.has_force) throw std::runtime_error("Encos force control requires explicit torque limits");
    for (auto& c : d.commands) c.enabled = false;
    d.force = true;
    ++d.generation;
    d.command_changed.notify_all();
}
template <std::size_t G>
GloveVec<G> EncosDriverT<G>::write_position(const VecG& position, std::uint64_t deadline_ns) {
    auto& d = *impl_; std::unique_lock<std::mutex> lock(d.mutex);
    d.require_calibrated(); d.require_unlatched(); d.frame_locked(); d.check_deadline(deadline_ns);
    if (!d.homed) throw std::runtime_error("Encos position control requires homing");
    std::array<typename Impl::Command, G> next{}; VecG actual{};
    for (int i = 0; i < Impl::kDof; ++i) {
        const auto& m = d.motors[i]; double v = position[m.index];
        if (!std::isfinite(v)) throw std::invalid_argument("Non-finite Encos position");
        double low = std::max(-5.0, m.min * pi / 180.0), high = std::min(5.0, m.max * pi / 180.0);
        int low_code = static_cast<int>(std::ceil((low + 5.0) * 65535.0 / 10.0));
        int high_code = static_cast<int>(std::floor((high + 5.0) * 65535.0 / 10.0));
        if (low_code > high_code) throw std::runtime_error("Encos soft limits outside MIT position range");
        double raw = m.zero * pi / 180.0 + v / m.factor;
        int code = static_cast<int>(std::lround((std::clamp(raw, low, high) + 5.0) * 65535.0 / 10.0));
        code = std::clamp(code, low_code, high_code);
        double commanded = -5.0 + code * 10.0 / 65535.0;
        actual[m.index] = (commanded - m.zero * pi / 180.0) * m.factor;
        // 16-DOF 侧摆轴 (J13–J16) 机构行程小且负载轻，位置控制限制刚度上限（18 N·m/rad），
        // 避免贴近机械止挡或人手微抵触时高刚度堵转过温。
        const double axis_kp = (G == 16 && i >= 12) ? std::min(d.position_kp, 18.0) : d.position_kp;
        next[i] = {mit(code, axis_kp, 0.5, 2048), deadline_ns, true};
    }
    d.force = false; d.owned = true; d.submit_and_wait(next, deadline_ns, lock);
    return actual;
}
template <std::size_t G>
GloveVec<G> EncosDriverT<G>::write_torque(const VecG& torque, std::uint64_t deadline_ns) {
    return write_torque_damped(torque, VecG{}, deadline_ns);
}
template <std::size_t G>
GloveVec<G> EncosDriverT<G>::write_torque_damped(const VecG& torque, const VecG& damping_kd,
                                                 std::uint64_t deadline_ns) {
    auto& d = *impl_; std::unique_lock<std::mutex> lock(d.mutex);
    d.require_calibrated(); d.require_unlatched(); d.frame_locked(); d.check_deadline(deadline_ns);
    if (!d.homed || !d.force || !d.has_force) throw std::runtime_error("Encos force mode not enabled");
    std::array<typename Impl::Command, G> next{}; VecG actual{};
    for (int i = 0; i < Impl::kDof; ++i) {
        const auto& m = d.motors[i]; double v = torque[m.index];
        double kd_model = damping_kd[m.index];
        if (!std::isfinite(v) || !std::isfinite(kd_model) || kd_model < 0.0)
            throw std::invalid_argument("Non-finite Encos torque or damping");
        double cap = d.force_limits[i] - half_lsb;
        double raw = std::clamp(v * m.factor, -cap, cap);
        // 位置控制维持严格 [m.min, m.max] 不允许背伸；纯力矩前馈 (Kp=0) 下，若某端软限位恰好落在标定零点
        // （如 J1/J3/J4 大拇指屈伸轴零位即下限，而物理连杆仍有 >25° 余量），放宽 12° 零位反力窗口，
        // 避免伸直拇指对捏时张开方向的力反馈在 0° 被硬截断为零（J13–J16 侧摆轴 ±11° 不受影响）。
        const double torque_min = (std::abs(m.min - m.zero) < 0.5) ? (m.min - 12.0) : m.min;
        const double torque_max = (std::abs(m.max - m.zero) < 0.5) ? (m.max + 12.0) : m.max;
        if (d.feedback[i].angle <= torque_min) raw = std::max(raw, half_lsb);
        else if (d.feedback[i].angle >= torque_max) raw = std::min(raw, -half_lsb);
        int code = static_cast<int>(std::lround((raw + 20.0) * 4095.0 / 40.0));
        if (d.feedback[i].angle <= torque_min) code = std::max(code, 2048);
        if (d.feedback[i].angle >= torque_max) code = std::min(code, 2047);
        code = std::clamp(code, 0, 4095);
        while (code > 0 && -20.0 + code * 40.0 / 4095.0 > d.force_limits[i]) --code;
        while (code < 4095 && -20.0 + code * 40.0 / 4095.0 < -d.force_limits[i]) ++code;
        actual[m.index] = (-20.0 + code * 40.0 / 4095.0) / m.factor;
        const double kd_raw = std::clamp(kd_model * m.scale * m.scale, 0.0, 0.8);
        next[i] = {mit(32768, 0.0, kd_raw, code), deadline_ns, true};
    }
    d.owned = true; d.submit_and_wait(next, deadline_ns, lock);
    return actual;
}
template <std::size_t G>
DriverImpedanceSubmissionT<G> EncosDriverT<G>::write_impedance(const ImpedanceCmd& input, std::uint64_t deadline_ns) {
    if (!std::isfinite(input.torque_margin) || input.torque_margin <= 0 || input.torque_margin > 1)
        throw std::invalid_argument("Invalid Encos impedance torque margin");
    auto& d = *impl_; std::unique_lock<std::mutex> lock(d.mutex);
    d.require_calibrated(); d.require_unlatched(); d.frame_locked(); d.check_deadline(deadline_ns);
    if (!d.homed || !d.force || !d.has_force) throw std::runtime_error("Encos force mode not enabled");
    std::array<typename Impl::Command, G> next{}; ImpedanceSub out;
    out.command.torque_margin = input.torque_margin;
    for (int raw_id = 0; raw_id < Impl::kDof; ++raw_id) {
        const auto& m = d.motors[raw_id]; const int i = m.index; const double a = m.factor;
        auto& observed = out.observation[i];
        const double q = d.feedback[raw_id].angle * pi / 180., dq = input.velocity_rad_s[i] / a;
        out.estimate_received_ns[i] = d.feedback[raw_id].stamp;
        out.command.velocity_received_ns[i] = input.velocity_received_ns[i];
        double kp = input.kp[i] * a * a, kd = input.kd[i] * a * a, ff = input.feedforward_nm[i] * a;
        const double target = m.zero * pi / 180. + input.target_rad[i] / a;
        const int direction = input.blocked_direction[i] * (a > 0 ? 1 : -1);
        if (!std::isfinite(target) || !std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(ff) || !std::isfinite(dq) ||
            kp < 0 || kd < 0 || std::abs(input.blocked_direction[i]) > 1)
            throw std::invalid_argument("Invalid Encos impedance command");
        if (direction && ff != 0) throw std::invalid_argument("Contact impedance cannot add friction feedforward");
        const double low = std::max(-5., m.min * pi / 180.), high = std::min(5., m.max * pi / 180.);
        if (target < low || target > high) { observed.motion_limited = true; observed.add(ImpedanceReason::soft_limit_target); }
        const int low_code = static_cast<int>(std::ceil((low + 5.) * 65535. / 10.));
        const int high_code = static_cast<int>(std::floor((high + 5.) * 65535. / 10.));
        if (low_code > high_code) throw std::runtime_error("Encos soft limits outside MIT position range");
        const int pos = std::clamp(static_cast<int>(std::lround((std::clamp(target, low, high) + 5.) * 65535. / 10.)), low_code, high_code);
        const auto rounded_position = std::lround((std::clamp(target, low, high) + 5.) * 65535. / 10.);
        if (rounded_position < low_code || rounded_position > high_code) {
            observed.motion_limited = true; observed.add(ImpedanceReason::soft_limit_target);
        }
        const double qt = -5. + pos * 10. / 65535.;
        const double budget = input.torque_margin * d.force_limits[raw_id];
        if (kp > 500. || kd > 5.) { observed.torque_limited = true; observed.add(ImpedanceReason::sdk_gain_limited); }
        if (std::abs(ff) > budget) { observed.torque_limited = true; observed.add(ImpedanceReason::torque_budget_limited); }
        kp = std::min(kp, 500.); kd = std::min(kd, 5.); ff = std::clamp(ff, -budget, budget);
        bool accepted = false;
        for (int attempt = 0; attempt < 12; ++attempt) {
            if (kp == 0 && kd == 0 && std::abs(ff) < half_lsb) { observed.add(ImpedanceReason::sdk_zero_output); break; }
            const auto kcode = static_cast<unsigned>(std::lround(kp * 4095. / 500.));
            const auto dcode = static_cast<unsigned>(std::lround(kd * 511. / 5.));
            const double k = kcode * 500. / 4095., b = dcode * 5. / 511.;
            int tcode = std::clamp(static_cast<int>(std::lround((ff + 20.) * 4095. / 40.)), 0, 4095);
            if (direction && ff == 0) tcode = direction > 0 ? 2047 : 2048;
            const double f = -20. + tcode * 40. / 4095.;
            const double pd = k * (qt - q) + b * (vel_half_lsb - dq), nominal = pd + f;
            const double predicted = nominal - k * dq * .02;
            if ((direction && (direction * nominal > 0 || direction * predicted > 0)) ||
                (q <= low && nominal < 0) || (q >= high && nominal > 0)) {
                if (direction && (direction * nominal > 0 || direction * predicted > 0)) observed.add(ImpedanceReason::sdk_direction_release);
                if ((q <= low && nominal < 0) || (q >= high && nominal > 0)) {
                    observed.motion_limited = true; observed.add(ImpedanceReason::soft_limit_release);
                }
                break;
            }
            if (std::abs(nominal) <= budget) {
                observed.add(ImpedanceReason::sdk_output_accepted);
                next[raw_id] = {mit(pos, k, b, tcode), deadline_ns, true}; accepted = true;
                out.command.target_rad[i] = (qt - m.zero * pi / 180.) * a;
                out.command.kp[i] = k / (a * a); out.command.kd[i] = b / (a * a);
                out.command.feedforward_nm[i] = f / a; out.command.velocity_rad_s[i] = input.velocity_rad_s[i];
                out.command.blocked_direction[i] = input.blocked_direction[i];
                out.nominal_nm[i] = nominal / a; out.pd_nm[i] = pd / a; out.friction_nm[i] = direction ? 0 : f / a;
                break;
            }
            observed.torque_limited = true; observed.add(ImpedanceReason::torque_budget_limited);
            if (attempt == 11) observed.add(ImpedanceReason::sdk_budget_release);
            const double reduction = std::max(0., budget - half_lsb) * .98 / std::abs(nominal);
            kp *= reduction; kd *= reduction; ff *= reduction;
        }
        if (!accepted) {
            next[raw_id] = {mit_release(), deadline_ns, true};
            out.command.target_rad[i] = (q - m.zero * pi / 180.) * a;
        }
    }
    d.owned = true; d.submit_and_wait(next, deadline_ns, lock); return out;
}
template <std::size_t G>
void EncosDriverT<G>::disable() {
    auto& d = *impl_;
    std::unique_lock<std::mutex> lock(d.mutex);
    if (d.stopping) throw std::runtime_error("Encos stop already in progress");
    d.stopping = true;
    for (auto& cmd : d.commands) cmd.enabled = false;
    d.force = false;
    d.command_changed.notify_all();
    const auto deadline = now_ns() + std::uint64_t{100000000};
    const auto until = Clock::time_point(std::chrono::nanoseconds(deadline));
    if (!d.command_changed.wait_until(lock, until, [&] { return !d.submitting; })) {
        d.output_latched = true; d.stopping = false;
        throw std::runtime_error("Encos stop could not cancel in-flight frame before deadline");
    }
    if (!d.owned) {
        d.stopping = false;
        if (!d.channel_error.empty()) throw std::runtime_error("Encos channel failure: " + d.channel_error);
        return;
    }
    if (!d.connected || !d.running.load()) {
        d.output_latched = true; d.stopping = false;
        throw std::runtime_error("Encos stop failed: channel workers are not running");
    }
    const auto serial = ++d.generation;
    for (int i = 0; i < Impl::kDof; ++i) {
        d.commands[i] = {mit_release(), deadline, true, serial, true};
    }
    d.command_changed.wait_until(lock, until, [&] {
        for (int i = 0; i < Impl::kDof; ++i)
            if (d.submitted_generation[i] != serial) return false;
        return true;
    });
    bool complete = d.channel_error.empty();
    for (int i = 0; i < Impl::kDof; ++i)
        complete = complete && d.submitted_generation[i] == serial && d.submitted_ns[i] < deadline;
    for (auto& cmd : d.commands) cmd.enabled = false;
    d.stopping = false;
    if (!complete) {
        d.output_latched = true;
        throw std::runtime_error("Encos stop incomplete: zero-current serial submission failed or expired" +
                                 (d.channel_error.empty() ? std::string{} : ": " + d.channel_error));
    }
    d.owned = false;
}
template <std::size_t G>
void EncosDriverT<G>::close() {
    auto& d = *impl_;
    std::string errors;
    try { disable(); } catch (const std::exception& e) { errors = e.what(); }
    d.running.store(false);
    d.command_changed.notify_all();
    if (d.gateway_thread.joinable()) d.gateway_thread.join();
    if (d.gateway) {
        d.gateway->Disconnect();
        d.gateway.reset();
    }
    for (auto& ch : d.channels) {
        if (ch.thread.joinable()) ch.thread.join();
        if (ch.fd >= 0) {
            try { send_text(ch.fd, "C\r"); }
            catch (const std::exception& e) {
                if (!errors.empty()) errors += "; ";
                errors += std::string("Encos SLCAN close command failed: ") + e.what();
            }
            if (::close(ch.fd) != 0) {
                if (!errors.empty()) errors += "; ";
                errors += "Encos serial close failed";
            }
            ch.fd = -1;
        }
        ch.ids.clear();
    }
    {
        std::lock_guard<std::mutex> lock(d.mutex);
        d.connected = false; d.homed = false; d.force = false;
        d.feedback = {}; d.commands = {};
    }
    if (!errors.empty()) throw std::runtime_error(errors);
}

template class EncosDriverT<12>;
template class EncosDriverT<16>;
}  // namespace motorhand::native
