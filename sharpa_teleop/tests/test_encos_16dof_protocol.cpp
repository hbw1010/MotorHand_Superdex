#include "encos_driver.hpp"
#include "GatewayProtocol16.hpp"

#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <pty.h>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {
using namespace motorhand::native;
using Clock = std::chrono::steady_clock;

std::uint64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

std::string to_slcan(unsigned id, const std::uint8_t* data, unsigned len) {
    static constexpr char hex[] = "0123456789ABCDEF";
    std::string out;
    out.reserve(6 + len * 2);
    out += 't';
    out += hex[(id >> 8) & 15];
    out += hex[(id >> 4) & 15];
    out += hex[id & 15];
    out += hex[len];
    for (unsigned i = 0; i < len; ++i) {
        out += hex[data[i] >> 4];
        out += hex[data[i] & 15];
    }
    out += '\r';
    return out;
}

int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

bool parse_slcan(const std::string& line, unsigned& id, std::array<std::uint8_t, 8>& data, unsigned& len) {
    if (line.size() < 5 || line[0] != 't') return false;
    int a = hex_val(line[1]), b = hex_val(line[2]), c = hex_val(line[3]), n = hex_val(line[4]);
    if (a < 0 || b < 0 || c < 0 || n < 0 || n > 8 || line.size() < 5 + 2 * unsigned(n)) return false;
    id = unsigned((a << 8) | (b << 4) | c);
    len = unsigned(n);
    for (unsigned i = 0; i < len; ++i) {
        int hi = hex_val(line[5 + 2 * i]), lo = hex_val(line[6 + 2 * i]);
        if (hi < 0 || lo < 0) return false;
        data[i] = std::uint8_t((hi << 4) | lo);
    }
    return true;
}

std::uint64_t bytes_to_u64(const std::array<std::uint8_t, 8>& b) {
    std::uint64_t w = 0;
    for (auto x : b) w = (w << 8) | x;
    return w;
}

struct CapturedFrame {
    unsigned id{};
    std::array<std::uint8_t, 8> data{};
};

struct MockBus {
    int master_fd = -1;
    int slave_fd = -1;
    std::string slave_path;
    std::vector<int> motor_ids;
    std::atomic<bool> running{false};
    std::thread worker;
    std::mutex mutex;
    std::vector<CapturedFrame> captured;
    std::atomic<int> fault_motor_id{0};
    std::atomic<int> fault_code{0};
    std::atomic<int> fault_temp_raw{160};  // (160 - 50) / 2 = 55.0 C

    void start(std::vector<int> ids) {
        motor_ids = std::move(ids);
        char name_buf[128]{};
        if (::openpty(&master_fd, &slave_fd, name_buf, nullptr, nullptr) != 0)
            throw std::runtime_error("openpty failed");
        slave_path = std::filesystem::canonical(name_buf).string();
        termios t{};
        if (::tcgetattr(master_fd, &t) == 0) {
            ::cfmakeraw(&t);
            ::tcsetattr(master_fd, TCSANOW, &t);
        }
        if (::tcgetattr(slave_fd, &t) == 0) {
            ::cfmakeraw(&t);
            ::tcsetattr(slave_fd, TCSANOW, &t);
        }
        running.store(true);
        worker = std::thread([this] { loop(); });
    }

    void stop() {
        running.store(false);
        if (worker.joinable()) worker.join();
        if (master_fd >= 0) { ::close(master_fd); master_fd = -1; }
        if (slave_fd >= 0) { ::close(slave_fd); slave_fd = -1; }
    }

    ~MockBus() { stop(); }

    void write_all(const std::string& s) {
        const char* p = s.data();
        std::size_t rem = s.size();
        while (rem > 0 && running.load()) {
            ssize_t n = ::write(master_fd, p, rem);
            if (n > 0) { p += n; rem -= std::size_t(n); }
            else std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    void loop() {
        std::string line;
        char buf[512];
        while (running.load()) {
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(master_fd, &rfds);
            timeval tv{0, 5000};
            int r = ::select(master_fd + 1, &rfds, nullptr, nullptr, &tv);
            if (r <= 0) continue;
            ssize_t n = ::read(master_fd, buf, sizeof(buf));
            if (n <= 0) continue;
            for (ssize_t k = 0; k < n; ++k) {
                char ch = buf[k];
                if (ch != '\r' && ch != '\n') {
                    line += ch;
                    continue;
                }
                unsigned id = 0, len = 0;
                std::array<std::uint8_t, 8> data{};
                const bool ok = parse_slcan(line, id, data, len);
                line.clear();
                if (!ok) continue;
                if (id == 0x7FF && len == 4 && data[0] == 0xFF && data[1] == 0xFF && data[2] == 0x00 && data[3] == 0x82) {
                    for (int mid : motor_ids) {
                        std::uint8_t rep[5] = {0xFF, 0xFF, 0x01, std::uint8_t(mid >> 8), std::uint8_t(mid & 0xFF)};
                        write_all(to_slcan(0x7FF, rep, 5));
                    }
                    continue;
                }
                if (len == 8 && id >= 1 && id <= 16) {
                    {
                        std::lock_guard<std::mutex> lock(mutex);
                        captured.push_back({id, data});
                    }
                    // Reply with Type 1 MIT feedback: pos = 0 rad (32768), cur = +0.80A (2867), temp = 35C or injected fault.
                    const int err = (int(id) == fault_motor_id.load()) ? fault_code.load() : 0;
                    const std::uint8_t temp_byte = (int(id) == fault_motor_id.load() && err != 0)
                        ? std::uint8_t(fault_temp_raw.load())
                        : std::uint8_t(120);  // (120 - 50) / 2 = 35.0 C
                    const std::uint16_t pos_code = 32768;  // 0 rad -> 0 deg
                    const std::uint16_t cur_code = 2867;   // -2 + 2867/4095*4 ~= +0.80 A
                    std::uint8_t fb[8]{};
                    fb[0] = std::uint8_t((1u << 5) | (err & 31));
                    fb[1] = std::uint8_t(pos_code >> 8);
                    fb[2] = std::uint8_t(pos_code & 0xFF);
                    fb[3] = 0x80;
                    fb[4] = std::uint8_t((cur_code >> 8) & 0x0F);
                    fb[5] = std::uint8_t(cur_code & 0xFF);
                    fb[6] = temp_byte;
                    fb[7] = 0;
                    write_all(to_slcan(id, fb, 8));
                }
            }
        }
    }

    std::vector<CapturedFrame> take_captured() {
        std::lock_guard<std::mutex> lock(mutex);
        auto out = captured;
        captured.clear();
        return out;
    }
};
}  // namespace

int main() {
    const auto root = std::filesystem::current_path();
    const auto mapping16 = root.parent_path() / "hardware/encos_g4_gateway_16dof/config/right_sim_mapping_16dof.json";
    const auto linear16 = root / "config/feedback/wuji-max-torque-linear-right-16dof.json";

    // Canonical zero-gain zero-torque MIT release bytes from vendor GatewayProtocol16.
    std::array<std::uint8_t, 8> expected_release{};
    gateway::PackMit(0.f, 0.f, 0.f, 0.f, 0.f, expected_release.data());
    {
        // Verify bit-for-bit G4 gateway to_sdk() round-trip for mit_release() under -O3 Release float math.
        const std::uint64_t w = bytes_to_u64(expected_release);
        const float kp = float((w >> 49) & 0xfff) * 500.f / 4095.f;
        const float kd = float((w >> 40) & 0x1ff) * 5.f / 511.f;
        const float rad = -5.f + float((w >> 24) & 0xffff) * 10.f / 65535.f;
        const float target_angle = rad * 180.f / 3.14159265f;
        const float vel = -10.f + float((w >> 12) & 0xfff) * 20.f / 4095.f;
        const float tor = -20.f + float(w & 0xfff) * 40.f / 4095.f;
        std::array<std::uint8_t, 8> check{};
        gateway::PackMit(target_angle * 3.14159265f / 180.f, vel, kp, kd, tor, check.data());
        assert(check == expected_release);
    }

    std::array<MockBus, 3> buses;
    buses[0].start({1, 2, 3, 4});
    buses[1].start({5, 6, 7, 8, 13, 14});
    buses[2].start({9, 10, 11, 12, 15, 16});

    EncosDriver16::OfflineTestPorts ports{{buses[0].slave_path, buses[1].slave_path, buses[2].slave_path}};
    EncosDriver16 driver(mapping16.string(), linear16.string(), ports);
    driver.set_slot(std::chrono::microseconds(600));
    driver.connect();

    // 1. Idle frames right after connect() must all be zero-torque MIT release (never PackServo).
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    int idle_count = 0;
    for (auto& bus : buses) {
        for (const auto& f : bus.take_captured()) {
            assert(f.data == expected_release);
            ++idle_count;
        }
    }
    assert(idle_count >= 16);

    // 2. Simulate 真机演示 (write_position with MIT: J1..J12 kp=45, J13..J16 capped <=18 and clamped to ±11deg)
    //    -> 人手接管 (enable_force + write_impedance) -> disable().
    driver.mark_homed();
    GloveVec<16> demo_pos{};
    demo_pos[15] = -26.8 * 3.14159265358979323846 / 180.0;  // Exceeds ±11deg abduction soft limit
    const auto actual_pos = driver.write_position(demo_pos, now_ns() + 80'000'000ULL);
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    assert(actual_pos[15] * kRadToDeg >= -11.05 && actual_pos[15] * kRadToDeg <= -10.90);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    {
        bool saw_j1_stiff = false, saw_j16_soft = false;
        for (auto& bus : buses) {
            for (const auto& f : bus.take_captured()) {
                const std::uint64_t w = bytes_to_u64(f.data);
                assert((w >> 61) == 0);
                const double kp = static_cast<double>((w >> 49) & 0xfff) * 500.0 / 4095.0;
                if (f.id == 1 && kp > 40.0) saw_j1_stiff = true;
                if (f.id == 16 && kp > 15.0 && kp <= 18.5) saw_j16_soft = true;
            }
        }
        assert(saw_j1_stiff);
        assert(saw_j16_soft);
    }

    // Switch to 人手接管: enable_force() clears active commands; driver must release via MIT (NOT PackServo).
    driver.enable_force();
    std::this_thread::sleep_for(std::chrono::milliseconds(25));

    // First takeover tick: all free axes (kp=0, kd=0, ff=0 -> !accepted) must send MIT release.
    DriverImpedanceCommandT<16> free_cmd{};
    free_cmd.torque_margin = 0.95;
    driver.write_impedance(free_cmd, now_ns() + 80'000'000ULL);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    // Second takeover tick: friction feedforward active on J16 (index 15), free on J1..J15 -> ALL frames still MIT.
    DriverImpedanceCommandT<16> mixed_cmd{};
    mixed_cmd.torque_margin = 0.95;
    mixed_cmd.feedforward_nm[15] = 0.45;
    driver.write_impedance(mixed_cmd, now_ns() + 80'000'000ULL);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    // Verify EVERY single frame across write_position -> enable_force -> write_impedance was MIT (mode bits == 0), NEVER Servo!
    int total_frames = 0;
    int release_frames_j16 = 0;
    int active_ff_frames_j16 = 0;
    for (auto& bus : buses) {
        for (const auto& f : bus.take_captured()) {
            const std::uint64_t w = bytes_to_u64(f.data);
            assert((w >> 61) == 0);  // Strictly MIT mode, zero PackServo transitions!
            ++total_frames;
            if (f.id == 16) {
                if (f.data == expected_release) ++release_frames_j16;
                else if ((w & 0xfff) != 2048) ++active_ff_frames_j16;
            }
        }
    }
    assert(total_frames >= 64);
    assert(release_frames_j16 >= 1);
    assert(active_ff_frames_j16 >= 1);

    // 3. Inject motor 16 error code 1 with temp=55.0C and confirm rich telemetry in error message.
    buses[2].fault_temp_raw.store(160);  // 55.0 C
    buses[2].fault_code.store(1);
    buses[2].fault_motor_id.store(16);
    bool caught = false;
    std::string err_msg;
    for (int attempt = 0; attempt < 40 && !caught; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        try {
            (void)driver.read();
        } catch (const std::runtime_error& e) {
            caught = true;
            err_msg = e.what();
        }
    }
    assert(caught);
    assert(err_msg.find("Encos motor 16 stale, missing, invalid or faulted: error code 1") != std::string::npos);
    assert(err_msg.find("joint=pinky_mcp_abd") != std::string::npos);
    assert(err_msg.find("temp=55.0C") != std::string::npos);
    assert(err_msg.find("cmd=MIT(") != std::string::npos);

    // 故障反馈禁止启动伺服回零，不能被当作正常完成。
    bool home_rejected = false;
    try { driver.home_soft(.3, .045); }
    catch (const std::runtime_error&) { home_rejected = true; }
    assert(home_rejected);

    // Clear fault so disable()/close() can verify MIT-only stop frames cleanly.
    buses[2].fault_code.store(0);
    buses[2].fault_motor_id.store(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    for (auto& bus : buses) bus.take_captured();

    driver.disable();
    int disable_frames = 0;
    for (auto& bus : buses) {
        for (const auto& f : bus.take_captured()) {
            assert(f.data == expected_release);
            ++disable_frames;
        }
    }
    assert(disable_frames >= 16);

    driver.close();
    // 同一映射下，选用真机电流前馈限额。仅向上面的三条伪串口发送，
    // 正反向都必须能超过旧的 6.0，且实际 MIT 码不越过 7.0。
    EncosDriver16 current(mapping16.string(), linear16.string(), ports, "real_current_glove_limits");
    current.set_slot(std::chrono::microseconds(600));
    current.connect();
    current.mark_homed();
    current.enable_force();
    const auto cal = current.calibration();
    for (const double direction : {-1., 1.}) {
        for (auto& bus : buses) bus.take_captured();
        GloveVec<16> commands{};
        for (int i = 12; i < 16; ++i) commands[i] = direction * 8.;
        const auto applied = current.write_torque_damped(commands, {}, now_ns() + 80'000'000ULL);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        std::array<bool, 16> observed{};
        for (auto& bus : buses) {
            for (const auto& frame : bus.take_captured()) {
                if (frame.id < 13 || frame.id > 16) continue;
                const int i = frame.id - 1;
                const double torque = (bytes_to_u64(frame.data) & 0xfff) * 40. / 4095. - 20.;
                assert(std::abs(torque) <= 7.);
                const double model = torque / (cal[i].sign * cal[i].scale);
                if (direction * model > 6.98 && std::abs(model - applied[i]) < 1e-9)
                    observed[i] = true;
            }
        }
        for (int i = 12; i < 16; ++i) assert(observed[i]);
    }
    current.disable();
    current.close();
    for (auto& bus : buses) bus.stop();
    std::cout << "encos_16dof_protocol_test PASS\n";
    return 0;
}
