#include "common/driver_impedance_config.hpp"
#include "common/session.hpp"
#include "encos_driver.hpp"
#include "hands/wuji/device_adapter.hpp"
#include "hands/wuji/entry_options.hpp"
#include "hands/wuji/feedback.hpp"
#include "hands/wuji/motion.hpp"
#include "hands/wuji/wuji_identity.hpp"
#include "hands/wuji/wuji_retarget.hpp"
#include "playback_control.hpp"
#include "simulation/fake_glove.hpp"
#include "simulation/wuji_device.hpp"
#include <arpa/inet.h>
#include <fcntl.h>
#include <nlohmann/json.hpp>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <thread>

namespace {
using namespace motorhand::native;
namespace wj = motorhand::native::wuji;
namespace sim = motorhand::native::simulation;
using Clock = std::chrono::steady_clock;
using Json = nlohmann::json;
std::atomic<bool> stopped{false};
std::atomic<bool> force_stopped{false};
void signal_stop(int sig) {
    stopped.store(true);
    if (sig == SIGTERM) force_stopped.store(true);
}
std::uint64_t now_ns() { return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count(); }
std::string failure_text(const std::exception_ptr& p) {
    try { std::rethrow_exception(p); } catch (const std::exception& e) { return e.what(); } catch (...) { return "未知异常"; }
}

class Publisher {
public:
    explicit Publisher(int port) {
        if (port <= 0) return;
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) return;
        addr_.sin_family = AF_INET;
        addr_.sin_port = htons(static_cast<uint16_t>(port));
        inet_pton(AF_INET, "127.0.0.1", &addr_.sin_addr);
    }
    ~Publisher() { if (fd_ >= 0) ::close(fd_); }
    void send(const Json& j) {
        if (fd_ < 0) return;
        auto s = j.dump();
        ::sendto(fd_, s.data(), s.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&addr_), sizeof(addr_));
    }
private:
    int fd_ = -1;
    sockaddr_in addr_{};
};

class ControlListener {
    int fd_ = -1;
public:
    explicit ControlListener(int port) {
        if (!port) return;
        fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ < 0) throw std::runtime_error("无法创建控制命令端口");
        int reuse = 1;
        ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(port));
        inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
        if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            ::close(fd_); fd_ = -1;
            throw std::runtime_error("无法绑定Wuji控制端口");
        }
    }
    ~ControlListener() { if (fd_ >= 0) ::close(fd_); }
    std::string poll() {
        if (fd_ < 0) return {};
        char buf[512]{};
        const auto n = ::recv(fd_, buf, sizeof(buf) - 1, MSG_DONTWAIT);
        if (n <= 0) return {};
        std::string cmd(buf, static_cast<std::size_t>(n));
        while (!cmd.empty() && (cmd.back() == '\n' || cmd.back() == '\r' || cmd.back() == ' ')) cmd.pop_back();
        return cmd;
    }
};

template <std::size_t G>
struct FeedbackWindowT {
    std::size_t ticks{}, geometry_ticks{};
    std::array<double, G> peak_nm{}, peak_kp{}, peak_pd_nm{};
    std::array<double, 4> side_sum{};
    std::array<std::optional<double>, 4> side_peak_current{};
    double sum_nm{};
    void observe(const ControlTick<20, G>& tick, bool impedance) {
        ++ticks;
        geometry_ticks += tick.force_geometry_valid ? 1 : 0;
        for (std::size_t i = 0; i < G; ++i) {
            const double nm = std::abs(tick.glove_target[i]);
            peak_nm[i] = std::max(peak_nm[i], nm);
            sum_nm += nm;
            if constexpr (G == 16) {
                if (i >= 12) {
                    side_sum[i - 12] += nm;
                    // 电流独立于位置采样。两个峰值属于同一时间窗，不一定来自同一帧。
                    const auto stamp = tick.glove.current_received_ns[i];
                    const auto now = tick.cycle_completed_ns;
                    const double current = std::abs(tick.glove.measured_current_a[i]);
                    if (stamp && stamp <= now && now - stamp <= 60'000'000 && std::isfinite(current)) {
                        auto& peak = side_peak_current[i - 12];
                        peak = std::max(peak.value_or(0.), current);
                    }
                }
            }
            if (impedance) {
                peak_kp[i] = std::max(peak_kp[i], tick.glove_driver_kp[i]);
                peak_pd_nm[i] = std::max(peak_pd_nm[i], std::abs(tick.glove_driver_pd_nm[i]));
            }
        }
    }
    int peak_axis(int first, int end) const {
        int best = first;
        for (int i = first + 1; i < end; ++i) if (peak_nm[i] > peak_nm[best]) best = i;
        return best;
    }
    void print_axis(std::ostream& out, const char* label, int first, int end) const {
        const int i = peak_axis(first, end);
        out << label << " J" << i + 1 << " " << std::setprecision(2) << peak_nm[i] << " Nm";
        if (peak_kp[i] > 0) out << " (Kp " << std::setprecision(1) << peak_kp[i] << " PD " << std::setprecision(2) << peak_pd_nm[i] << ")";
    }
    void print_abduction(std::ostream& out) const {
        if (!ticks) return;
        out << " | 侧摆 指令峰/均/手套峰A" << std::fixed << std::setprecision(2);
        for (std::size_t i = 12; i < G; ++i) {
            out << " J" << i + 1 << "=" << peak_nm[i] << "/" << side_sum[i - 12] / ticks << "/";
            if (side_peak_current[i - 12]) out << *side_peak_current[i - 12];
            else out << "--";
        }
    }
    Json summary() const {
        Json axes = Json::array();
        for (std::size_t i = 0; i < G; ++i) {
            axes.push_back({{"轴", static_cast<int>(i) + 1}, {"峰值Nm", peak_nm[i]}, {"峰值Kp", peak_kp[i]}, {"峰值PD_Nm", peak_pd_nm[i]}});
            if (i >= 12 && ticks) {
                axes.back()["平均绝对指令"] = side_sum[i - 12] / ticks;
                const auto& current = side_peak_current[i - 12];
                axes.back()["手套峰值电流A"] = current ? Json(*current) : Json(nullptr);
            }
        }
        return {{"帧数", ticks}, {"几何有效帧", geometry_ticks},
                {"全手平均绝对Nm", ticks ? sum_nm / (double(ticks) * double(G)) : 0.},
                {"全手峰值轴", peak_axis(0, static_cast<int>(G)) + 1}, {"电机", axes}};
    }
};

// 输出线程异步提交。只比较连续请求的已提交指令，距离取观测时的手套姿态。
struct PinchJumpLog {
    struct Jump {
        double delta{}, before{}, after{}, elapsed{}, interval_ms{}, distance_mm{};
        int axis{}, finger{};
        void print(std::ostream& out) const {
            static constexpr const char* fingers[] = {"食指", "中指", "无名指", "小指"};
            out << "J" << axis << " Δ" << std::fixed << std::setprecision(2) << delta
                << " MIT " << fingers[finger] << "约" << std::lround(distance_mm) << "mm";
        }
    } window, peak;
    std::array<double, 4> previous{};
    std::uint64_t request{}, submitted{};

    void observe(const ControlTick<20, 16>& tick, double elapsed) {
        if (!tick.takeover || !tick.force_commanded || !tick.feedback_request_id ||
            tick.glove_submit_ns <= submitted || tick.feedback_request_id <= request) return;
        const double dt = (tick.glove_submit_ns - submitted) * 1e-6;
        const bool adjacent = request && tick.feedback_request_id == request + 1;
        for (int i = 0; i < 4; ++i) {
            const double raw = tick.glove_target[i];
            const double value = std::abs(raw) <= encos_mit_torque_half_lsb + 1e-12 ? 0. : raw;
            const double delta = std::abs(value - previous[i]);
            if (adjacent && (!window.axis || delta > window.delta)) {
                const auto& p = tick.glove_pose.points_m;
                window = {delta, previous[i], value, elapsed, dt, 0., i + 1, 0};
                for (int f = 0; f < 4; ++f) {
                    const int k = 24 + 12 * f;
                    const double mm = 1000. * std::hypot(p[12] - p[k], p[13] - p[k + 1], p[14] - p[k + 2]);
                    if (f == 0 || mm < window.distance_mm) {
                        window.finger = f;
                        window.distance_mm = mm;
                    }
                }
                if (!peak.axis || delta > peak.delta) peak = window;
            }
            previous[i] = value;
        }
        request = tick.feedback_request_id;
        submitted = tick.glove_submit_ns;
    }

    void print_window(std::ostream& out) {
        if (!window.axis) return;
        out << " | 拇指跳变 ";
        window.print(out);
        window = {};
    }
    void print_peak(std::ostream& out) const {
        if (!peak.axis) return;
        out << "本次拇指最大跳变 t=" << std::fixed << std::setprecision(2) << peak.elapsed << "s ";
        peak.print(out);
        out << " " << peak.before << "→" << peak.after << " 间隔" << std::lround(peak.interval_ms)
            << "ms" << std::endl;
    }
};

std::filesystem::path retarget_yaml_for(const wj::EntryOptions& a, bool is_16dof) {
    if (!a.retarget_config.empty()) return a.retarget_config;
    const auto dir = a.project_root / "config/retargeting/wuji";
    if (is_16dof) {
        const auto p16 = dir / (a.left ? "left_16dof.yaml" : "right_16dof.yaml");
        if (std::filesystem::exists(p16)) return p16;
    }
    return dir / (a.left ? "left.yaml" : "right.yaml");
}

HandDescriptor<20> describe(const WujiRetarget& model, const wj::EntryOptions& a) {
    HandDescriptor<20> d;
    d.identity = {"wuji", a.serial, a.firmware, a.left};
    d.joint_names = model.joint_names();
    d.lower_rad = model.lower_limits();
    d.upper_rad = model.upper_limits();
    d.load_unit = a.simulation ? HandLoadUnit::newton_metre : HandLoadUnit::ampere;
    d.load_source = a.simulation ? wj::sim_contact_load_source : wj::current_load_source;
    d.online_source = a.simulation ? HandStatusSource::complete_state_packet : HandStatusSource::per_joint;
    d.enabled_source = a.simulation ? HandStatusSource::device_report : HandStatusSource::per_joint;
    if (a.simulation) {
        d.identity.serial = a.left ? "SIM-WUJI-LEFT" : "SIM-WUJI-RIGHT";
        d.identity.firmware = "mujoco-4.0.0";
    }
    return d;
}

std::unique_ptr<HandDevice<20>> create_device(const wj::EntryOptions& a, const HandDescriptor<20>& d) {
    if (a.simulation) return std::make_unique<sim::WujiSimDevice>(a.project_root / "assets/wuji-hand2/body", d, a.object);
    auto identity = inspect_wuji(a.serial, a.left, 1500);
    const std::string approved = a.firmware.empty() ? identity.firmware : a.firmware;
    return std::make_unique<WujiHandDevice>(identity, approved, d,
                                            a.command == "inspect" || a.command == "servo-home");
}

Json state_json(const HandState<20>& s, bool inspecting = false) {
    // 体检时任何一轴已使能都不能视为整手空闲，运行中仍要求全轴使能。
    const auto enabled = std::count(s.enabled.begin(), s.enabled.end(), true);
    return Json{
        {"robot", "wuji"}, {"hand", s.identity.left ? "left" : "right"},
        {"serial", s.identity.serial}, {"firmware", s.identity.firmware},
        {"position_rad", s.position_rad},
        {"velocity_rad_s", s.has_velocity ? Json(s.velocity_rad_s) : Json(nullptr)},
        {"load_nm", s.has_load ? Json(s.load) : Json(nullptr)},
        {"load_unit", s.load_unit == HandLoadUnit::ampere ? "A" : "Nm"},
        {"load_source", s.load_source}, {"received_ns", s.received_ns},
        {"sequence", s.sequence}, {"fault", s.fault},
        {"enabled", inspecting ? enabled != 0 : enabled == 20}
    };
}

int inspect_or_record(const wj::EntryOptions& a) {
    const auto yaml = retarget_yaml_for(a, a.glove_model == "16dof");
    WujiRetarget model(yaml, a.left);
    auto d = describe(model, a);
    auto device = create_device(a, d);
    try {
        device->connect();
        d = device->descriptor();
        if (a.command == "inspect") {
            std::cout << state_json(device->read(), true).dump() << '\n';
            device->close();
            return 0;
        }
        auto output = a.output.empty() ? a.trajectory : a.output;
        if (output.empty()) throw std::invalid_argument("record需要--output路径");
        wj::MotionRecorder recorder(output, d);
        const auto start = Clock::now();
        while (!stopped.load()) {
            auto begin = Clock::now();
            auto s = device->read();
            validate_hand_state(s, d, now_ns(), false);
            recorder.append(s);
            if (a.duration_s > 0 && std::chrono::duration<double>(Clock::now() - start).count() >= a.duration_s) break;
            std::this_thread::sleep_until(begin + std::chrono::nanoseconds(1000000000 / a.rate));
        }
        device->close();
        recorder.finish();
        std::cout << "已保存WujiHand2实测轨迹：" << output << '\n';
        return 0;
    } catch (...) {
        auto original = std::current_exception();
        try { device->close(); } catch (...) {
            throw std::runtime_error(failure_text(original) + "；连接关闭未确认：" + failure_text(std::current_exception()));
        }
        std::rethrow_exception(original);
    }
}

template <std::size_t G>
int run_for_glove(const wj::EntryOptions& a) {
    constexpr bool is_16dof = (G == 16);
    const bool replay = (a.command == "replay" || a.command == "takeover");
    const bool output_hardware = !a.simulation || (!a.fake_glove && (a.feedback || replay));
    if (output_hardware && !a.execute) throw std::invalid_argument("此入口会控制真实设备；需显式添加--execute");

    const bool linear = (a.command == "force-linear" || a.feedback_mode == "linear");
    const bool stabilize_pinch = is_16dof && !a.left && !a.simulation && !replay && a.feedback && linear;
    auto model = std::make_unique<WujiRetarget>(retarget_yaml_for(a, is_16dof), a.left,
                                                stabilize_pinch ? a.rate : 0);
    auto descriptor = describe(*model, a);
    auto device = create_device(a, descriptor);
    auto* simulation = dynamic_cast<sim::WujiSimDevice*>(device.get());
    std::optional<wj::Motion> motion;
    if (replay) motion = wj::Motion::load(a.trajectory, descriptor);

    const std::filesystem::path mapping = !a.mapping.empty()
        ? a.mapping
        : (a.project_root.parent_path() / "hardware" /
           (is_16dof ? "encos_g4_gateway_16dof/config/right_sim_mapping_16dof.json"
                     : "encos_g4_gateway_12dof/config/right_sim_mapping_12dof.json"));
    const auto fb_dir = a.project_root / "config/feedback";
    const auto contact_path = fb_dir / "wuji-contact-impedance-right.json";
    const auto linear_path = fb_dir / (is_16dof ? "wuji-max-torque-linear-right-16dof.json"
                                                : "wuji-max-torque-linear-right.json");
    // 普通真机电流前馈的标定和实发共用同一驱动，避免实发仍截在默认侧摆限额。
    EncosDriverT<G> driver(mapping.string(), linear_path.string(), stabilize_pinch ? wj::real_current_limits : "");
    const auto calibration = driver.calibration();
    std::unique_ptr<GloveDeviceT<G>> glove;
    sim::FakeGloveT<G>* fake_ptr = nullptr;
    if (a.fake_glove) {
        auto p = std::make_unique<sim::FakeGloveT<G>>(calibration);
        fake_ptr = p.get();
        glove = std::move(p);
    } else if (stabilize_pinch) {
        glove = std::make_unique<EncosGloveT<G>>(driver);
    }

    ControlOptionsT<G> o;
    if constexpr (is_16dof) {
        o.asset_root = a.project_root / "assets/hand_motor_16dof";
    } else {
        const auto ve40_root = a.project_root / "assets/hand_motor_ve40";
        const auto ve40_side = ve40_root / (a.left ? "hand_motor_ve40_L" : "hand_motor_ve40_R");
        o.asset_root = std::filesystem::exists(ve40_side / "hand_tree_only.urdf")
                           ? ve40_root
                           : (a.project_root / "assets/hand_motor_ve33");
    }
    o.glove_mapping = mapping;
    o.left = a.left;
    o.linear_feedback = linear_path;
    o.force_feedback = a.feedback;
    o.glove_output = a.feedback || replay;
    o.linear_force_feedback = linear;
    o.driver_impedance_feedback = a.feedback && !o.linear_force_feedback && a.feedback_mode == "driver-impedance";
    if (o.driver_impedance_feedback) {
        const auto imp_file = is_16dof ? "wuji-driver-impedance-right-16dof.json" : "wuji-driver-impedance-right.json";
        auto impedance = load_driver_impedance_config_for<G>((fb_dir / imp_file).string());
        impedance.torque_margin = .95;
        impedance.joint_gain.fill(2.7);
        impedance.surface_rate = .25;
        impedance.surface_acceleration = 5.;
        o.driver_impedance_override = impedance;
    }
    o.feedback_hardness = a.hardness;
    o.zero_aligned_start = false;
    if (replay) o.takeover_motor_deadband_rad = 0.002;
    else o.takeover_offset_motion_rad = 0;
    o.home_hand_on_enable = true;
    o.skip_glove_home = a.skip_glove_home;
    o.stop_requested = &stopped;
    o.force_stop_requested = &force_stopped;

    std::unique_ptr<HandFeedback<20, G>> feedback;
    if (a.feedback) {
        feedback = std::make_unique<wj::FeedbackT<G>>(
            contact_path, linear_path, linear, calibration, descriptor.load_source,
            replay ? 0 : o.transition_ns, a.hardness, stabilize_pinch);
    }
    ControlSession<20, G> session(o, std::move(device), std::move(model), std::move(feedback), std::move(glove));
    Publisher publisher(a.port);
    ControlListener control_rx(a.control_port);
    TerminalKeys keys;
    bool manual_demo_axes_active = false;
    GloveVec<G> manual_demo_axes{};
    PinchJumpLog pinch_jumps;
    try {
        const auto actual = session.connect();
        std::optional<wj::MotionRecorder> recorder;
        const auto servo_home = [&] {
            std::cout << "MOTORHAND_DUAL_HOME_STARTED" << std::endl;
            session.home_both_and_stop();
            if (recorder) recorder->finish();
            if (stopped.load()) throw std::runtime_error("双端回零已取消");
            std::cout << "MOTORHAND_DUAL_HOME_OK" << std::endl;
            if (stabilize_pinch) pinch_jumps.print_peak(std::cout);
            return 0;
        };
        if (a.command == "servo-home") return servo_home();
        if (!a.output.empty()) recorder.emplace(a.output, actual, wj::MotionTargetSource::submitted);
        std::filesystem::path scene_path = a.project_root / "assets/wuji-hand2/body/mjcf" / (a.left ? "left.xml" : "right.xml");
        if (simulation) {
            auto snapshot = simulation->snapshot();
            scene_path = a.project_root / ".cache" / ("wuji-scene-" + std::to_string(getpid()) + ".xml");
            std::filesystem::create_directories(scene_path.parent_path());
            std::ofstream scene(scene_path);
            scene << snapshot.scene_xml;
        }
        std::cout << "启动回零：" << (a.simulation ? "虚拟WujiHand2" : "真实WujiHand2")
                  << " (" << (is_16dof ? "16-DOF" : "12-DOF") << " 手套)" << std::endl;
        session.enable();
        if (!replay) session.request_takeover(true);
        const auto start = Clock::now();
        auto fake_takeover_start = start;
        auto last_print = start;
        std::optional<PlaybackClock> playback;
        if (replay && motion) playback.emplace(motion->duration_ns(), now_ns(), 0, a.loop);
        bool takeover = !replay, playback_paused = false, inverse_ready = false, automatic_takeover = false;
        enum class HomingAction { none, stop, hold };
        HomingAction homing_action = HomingAction::none;
        bool homed_hold = false;
        std::uint64_t home_start_ns = 0;
        constexpr double kHomeRampS = 1.6;
        constexpr double kHomeSettleS = 0.25;
        Vec20 home_hand_start{}, last_hand_target{};
        GloveVec<G> home_glove_start{}, last_glove_pos{};
        bool has_last_pose = false;
        FeedbackWindowT<G> feedback_window;

        while (!stopped.load()) {
            const auto begin = Clock::now();
            const auto ns = now_ns();
            const double elapsed = std::chrono::duration<double>(begin - start).count();
            bool toggle = false, req_servo_home = false;
            bool req_pause = false;
            bool req_resume = false;
            bool req_home_stop = false;
            bool req_home_hold = false;
            for (auto key = keys.read(); key != KeyEvent::none; key = keys.read()) {
                if (key == KeyEvent::quit) stopped.store(true);
                if (key == KeyEvent::toggle) toggle = true;
            }
            for (auto cmd = control_rx.poll(); !cmd.empty(); cmd = control_rx.poll()) {
                if (cmd == "stop" || cmd == "quit") stopped.store(true);
                else if (cmd == "servo_home" && (!a.simulation || a.fake_glove)) req_servo_home = true;
                else if (cmd == "toggle") toggle = true;
                else if (cmd == "takeover" && !takeover) toggle = true;
                else if (cmd == "replay" && takeover) toggle = true;
                else if (cmd == "pause") req_pause = true;
                else if (cmd == "resume") req_resume = true;
                else if (cmd == "home_stop") req_home_stop = true;
                else if (cmd == "home_takeover" || cmd == "home_hold") req_home_hold = true;
                else if (cmd == "axes auto") manual_demo_axes_active = false;
                else if (cmd.rfind("axes ", 0) == 0) {
                    std::istringstream iss(cmd.substr(5));
                    GloveVec<G> parsed{};
                    std::size_t count = 0;
                    double val = 0;
                    while (count < G && (iss >> val)) {
                        if (!std::isfinite(val)) break;
                        parsed[count++] = val;
                    }
                    if (count == G) {
                        manual_demo_axes = parsed;
                        manual_demo_axes_active = true;
                    }
                }
            }
            if (stopped.load()) break;
            if (req_servo_home) return servo_home();
            if (replay && a.takeover_at_s >= 0 && !automatic_takeover && elapsed >= a.takeover_at_s) {
                toggle = true; automatic_takeover = true;
            }
            const bool actively_ramping = (homing_action == HomingAction::stop) ||
                                          (homing_action == HomingAction::hold && !homed_hold);
            if (req_home_hold && !actively_ramping && !homed_hold && (replay || o.glove_output)) {
                if (takeover) {
                    takeover = false;
                    session.request_takeover(false);
                }
                playback_paused = true;
                if (playback && playback->playing()) playback->pause(ns, inverse_ready);
                homing_action = HomingAction::hold;
                homed_hold = false;
                home_start_ns = ns;
                home_hand_start = has_last_pose
                    ? last_hand_target
                    : (motion ? motion->sample(playback ? playback->position(ns, inverse_ready) : 0) : Vec20{});
                home_glove_start = last_glove_pos;
                std::cout << "收到双端同步回零待接管指令，开始平滑回零并零位保位…" << std::endl;
            } else if (replay && !takeover && !actively_ramping) {
                if (req_home_stop && (playback_paused || homed_hold)) {
                    homing_action = HomingAction::stop;
                    homed_hold = false;
                    home_start_ns = ns;
                    home_hand_start = has_last_pose ? last_hand_target : motion->sample(playback ? playback->position(ns, inverse_ready) : 0);
                    home_glove_start = last_glove_pos;
                    std::cout << "收到暂停态双端同步回零指令，开始平滑回零并退出演示…" << std::endl;
                } else if (req_pause && !playback_paused && !homed_hold) {
                    playback_paused = true;
                    if (playback && playback->playing()) playback->pause(ns, inverse_ready);
                } else if (req_resume && (playback_paused || homed_hold)) {
                    const bool from_homed_hold = homed_hold;
                    homing_action = HomingAction::none;
                    homed_hold = false;
                    playback_paused = false;
                    if (from_homed_hold && a.loop && motion) {
                        // 从零位保位恢复循环演示时从 t=0（零位张手态）平滑续播，避免阶跃跳变。
                        playback.emplace(motion->duration_ns(), ns, 0, a.loop);
                    } else if (playback && !playback->playing()) {
                        playback->resume(ns);
                    }
                    inverse_ready = false;
                }
            }
            if (replay && toggle && !actively_ramping) {
                takeover = !takeover;
                homing_action = HomingAction::none;
                homed_hold = false;
                playback_paused = false;
                if (takeover) fake_takeover_start = begin;
                if (playback) playback->set_takeover(takeover, ns, inverse_ready);
                session.request_takeover(takeover);
            }
            if (fake_ptr && takeover && homing_action == HomingAction::none) {
                GloveVec<G> target{};
                if (manual_demo_axes_active) {
                    for (std::size_t i = 0; i < G; ++i) {
                        const int raw = calibration[i].raw_motor_id - 1;
                        target[i] = std::clamp(manual_demo_axes[raw], calibration[i].model_min_rad, calibration[i].model_max_rad);
                    }
                } else {
                    const double fake_elapsed = std::chrono::duration<double>(begin - fake_takeover_start).count();
                    const double phase = fake_elapsed * 2 * 3.141592653589793 / 6.0;
                    const double fraction = .5 - .5 * std::cos(phase);
                    const double spread = .5 + .5 * std::cos(phase);
                    GloveVec<G> raw_demo{};
                    if constexpr (is_16dof) {
                        raw_demo = {.20, .15, .5, .5, .8, 1.2, .8, 1.2, .8, 1.2, .8, 1.2, .26, .10, -.10, -.26};
                    } else {
                        raw_demo = {.20, .15, .5, .5, .8, 1.2, .8, 1.2, .8, 1.2, .8, 1.2};
                    }
                    for (std::size_t i = 0; i < G; ++i) {
                        const int raw = calibration[i].raw_motor_id - 1;
                        const double w = (raw < 12) ? fraction : spread;
                        target[i] = std::clamp(raw_demo[raw] * w, calibration[i].model_min_rad, calibration[i].model_max_rad);
                    }
                }
                fake_ptr->set_manual_target(target);
            }
            const auto position = playback ? playback->position(ns, inverse_ready) : std::uint64_t{0};
            double homing_progress = 0.0;
            bool homing_stop_done = false;
            ControlTick<20, G> tick{};
            if (homing_action != HomingAction::none) {
                const double t_home = ns >= home_start_ns ? static_cast<double>(ns - home_start_ns) * 1e-9 : 0.0;
                const double u = homed_hold ? 1.0 : std::clamp(t_home / kHomeRampS, 0.0, 1.0);
                homing_progress = u;
                const double u2 = u * u;
                const double alpha = u2 * u * (10.0 + u * (-15.0 + 6.0 * u));
                const double keep = homed_hold ? 0.0 : (1.0 - alpha);
                Vec20 hand_cmd{};
                for (std::size_t i = 0; i < 20; ++i) hand_cmd[i] = home_hand_start[i] * keep;
                GloveVec<G> glove_cmd{};
                for (std::size_t i = 0; i < G; ++i) glove_cmd[i] = home_glove_start[i] * keep;
                tick = session.step_direct_positions(hand_cmd, glove_cmd, ns);
                last_hand_target = tick.hand_target;
                last_glove_pos = tick.glove.motor_rad;
                has_last_pose = true;
                if (t_home >= kHomeRampS + kHomeSettleS) {
                    if (homing_action == HomingAction::stop) {
                        homing_stop_done = true;
                    } else if (homing_action == HomingAction::hold && !homed_hold) {
                        homed_hold = true;
                        std::cout << "双端已同步回零并保持在零位，等待手动点击「人手接管」。" << std::endl;
                    }
                }
            } else {
                tick = takeover ? session.step_takeover() : session.step_inference(motion->sample(position), ns);
                last_hand_target = tick.hand_target;
                last_glove_pos = tick.glove.motor_rad;
                has_last_pose = true;
            }
            const bool homing_to_stop = (homing_action == HomingAction::stop);
            const bool homing_to_takeover = (homing_action == HomingAction::hold && !homed_hold);
            inverse_ready = tick.inverse_fresh;
            if (recorder) recorder->append(tick.hand, tick.hand_target);
            if (tick.takeover && tick.force_commanded) feedback_window.observe(tick, o.driver_impedance_feedback);
            if constexpr (G == 16) {
                if (stabilize_pinch) pinch_jumps.observe(tick, elapsed);
            }

            auto j = state_json(tick.hand);
            j["schema_version"] = 2;
            j["glove_model"] = is_16dof ? "16dof" : "12dof";
            j["glove_dof"] = static_cast<int>(G);
            j["t_s"] = elapsed;
            j["joint_names"] = actual.joint_names;
            j["hand_target_rad"] = tick.hand_target;
            j["target_rad"] = tick.hand_target;
            j["takeover"] = tick.takeover;
            j["filtered_load_nm"] = tick.filtered_load;
            j["virtual_hand_nm"] = tick.virtual_hand_nm;
            j["load_fraction"] = tick.load_fraction;
            j["glove_motor_rad"] = tick.glove.motor_rad;
            j["glove_raw_deg"] = tick.glove.raw_degrees;
            Json glove_current = Json::array();
            for (std::size_t i = 0; i < G; ++i)
                glove_current.push_back(tick.glove.current_received_ns[i] ? Json(tick.glove.measured_current_a[i]) : Json(nullptr));
            j["glove_current_a"] = glove_current;
            j["glove_tree_order"] = is_16dof ? "hand16_closure_independent_dependent" : "ve33_closure_independent_dependent";
            j["glove_tree_rad"] = tick.glove_pose.tree_rad;
            j["glove_received_ns"] = tick.glove.oldest_ns;
            j["glove_nominal_nm"] = tick.takeover && tick.force_commanded ? Json(tick.glove_target) : Json(nullptr);
            j["glove_driver_target_rad"] = tick.takeover && tick.force_commanded && o.driver_impedance_feedback ? Json(tick.glove_driver_target_rad) : Json(nullptr);
            j["glove_driver_kp"] = tick.takeover && tick.force_commanded && o.driver_impedance_feedback ? Json(tick.glove_driver_kp) : Json(nullptr);
            j["glove_driver_kd"] = tick.takeover && tick.force_commanded && (o.driver_impedance_feedback || o.linear_force_feedback) ? Json(tick.glove_driver_kd) : Json(nullptr);
            j["glove_driver_pd_nm"] = tick.takeover && tick.force_commanded && o.driver_impedance_feedback ? Json(tick.glove_driver_pd_nm) : Json(nullptr);
            j["feedback_mode"] = a.feedback ? (o.driver_impedance_feedback ? "driver-impedance" : (o.linear_force_feedback ? "linear" : "torque")) : "off";
            j["glove_motor_target_rad"] = !tick.takeover && tick.glove_submit_ns ? Json(tick.glove_target) : Json(nullptr);
            j["inverse_fresh"] = !tick.takeover && tick.inverse_fresh;
            j["hand_submit_ns"] = tick.hand_submit_ns;
            j["glove_submit_ns"] = tick.glove_submit_ns;
            j["jacobian_source_ns"] = tick.jacobian_source_ns;
            j["force_commanded"] = tick.force_commanded;
            j["force_geometry_valid"] = tick.force_geometry_valid;
            j["contact"] = tick.contact;
            j["scene_path"] = scene_path.string();
            j["simulated"] = a.simulation;
            j["mode"] = homing_to_stop ? "homing_stop"
                      : homing_to_takeover ? "homing_takeover"
                      : homed_hold ? "homed_hold"
                      : (replay ? (takeover ? "takeover" : (playback_paused ? "paused" : "replay")) : a.command);
            j["can_takeover"] = replay && !homing_to_stop && !homing_to_takeover;
            j["playback_paused"] = replay && !takeover && (playback_paused || homed_hold) && !homing_to_stop && !homing_to_takeover;
            j["homing_to_stop"] = homing_to_stop;
            j["homing_to_takeover"] = homing_to_takeover;
            j["homed_hold"] = homed_hold;
            j["homing_progress"] = homing_progress;
            j["playback_loop"] = a.loop;
            j["playback_position_s"] = static_cast<double>(position) * 1e-9;
            j["playback_duration_s"] = motion ? static_cast<double>(motion->duration_ns()) * 1e-9 : 0.0;
            j["demo_axes_active"] = manual_demo_axes_active;
            if (simulation) {
                auto s = simulation->snapshot();
                j["qpos"] = s.qpos;
                j["simulation_time"] = s.simulation_time;
                j["contact_count"] = s.contact_count;
            }
            if (std::chrono::duration<double>(begin - last_print).count() >= 1.0) {
                std::ostringstream status;
                status << std::fixed << std::setprecision(1)
                       << "t=" << elapsed << "s mode=" << (replay ? (takeover ? "接管" : "回放") : "遥操");
                if (feedback_window.ticks) {
                    const int peak = feedback_window.peak_axis(0, static_cast<int>(G));
                    j["feedback_window"] = feedback_window.summary();
                    status << " | 几何 " << feedback_window.geometry_ticks << '/' << feedback_window.ticks
                           << " 帧 | 名义峰值 J" << peak + 1 << " "
                           << std::setprecision(2) << feedback_window.peak_nm[peak] << " MIT";
                    if constexpr (G == 16) {
                        if (!a.simulation && o.linear_force_feedback)
                            feedback_window.print_abduction(status);
                    }
                }
                if (stabilize_pinch) pinch_jumps.print_window(status);
                feedback_window = {};
                std::cout << status.str() << std::endl;
                last_print = begin;
            }
            publisher.send(j);
            if (homing_stop_done) {
                std::cout << "双端同步回零完成，安全退出演示。" << std::endl;
                break;
            }
            if (a.duration_s > 0 && elapsed >= a.duration_s) break;
            if (replay && !takeover && !playback_paused && !a.loop && inverse_ready && position >= motion->duration_ns()) break;
            std::this_thread::sleep_until(begin + std::chrono::nanoseconds(1000000000 / a.rate));
        }
        session.stop();
        if (stabilize_pinch) pinch_jumps.print_peak(std::cout);
        if (recorder) recorder->finish();
        return 0;
    } catch (...) {
        auto original = std::current_exception();
        try { session.stop_on_fault(); } catch (...) {
            throw std::runtime_error(failure_text(original) + "；停止未确认：" + failure_text(std::current_exception()));
        }
        if (stabilize_pinch) pinch_jumps.print_peak(std::cout);
        std::rethrow_exception(original);
    }
}

int run(const wj::EntryOptions& a) {
    if (a.glove_model == "16dof") return run_for_glove<16>(a);
    return run_for_glove<12>(a);
}
} // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, signal_stop);
    std::signal(SIGTERM, signal_stop);
    try {
        auto a = wj::parse_options(std::vector<std::string>(argv + 1, argv + argc));
        if (a.help) {
            std::cout << "WujiHand2: discover | inspect | servo-home | teleop | force-contact | force-linear | record | replay | takeover | sim | sim-teleop\n"
                      << "双端回零 servo-home --execute --serial SN --approved-firmware VERSION --hand right|left --glove-model 12dof|16dof --mapping FILE，离线用 servo-home --simulation --fake-glove\n"
                      << "--glove-model 12dof|16dof --serial SN --hand right|left --approved-firmware VERSION --execute --feedback --with-object --curves-port 8766\n";
            return 0;
        }
        if (a.project_root.empty()) a.project_root = MOTORHAND_PROJECT_ROOT;
        a.project_root = std::filesystem::absolute(a.project_root);
        if (a.command == "discover") {
            Json devices = Json::array();
            for (const auto& d : discover_wuji(1500)) {
                devices.push_back({
                    {"serial", d.serial}, {"address", d.address},
                    {"pn", d.left ? "WujiHand2-L" : "WujiHand2-R"},
                    {"firmware", d.firmware}, {"hand", d.left ? "left" : "right"}
                });
            }
            std::cout << devices.dump() << '\n';
            return 0;
        }
        if (a.command == "inspect" || a.command == "record") return inspect_or_record(a);
        return run(a);
    } catch (const std::exception& e) {
        std::cerr << "WujiHand2失败：" << e.what() << '\n';
        return 1;
    }
}
