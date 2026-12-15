#include "entry_options.hpp"
#include "motion.hpp"
#include "model.hpp"
#include "device.hpp"
#include "feedback.hpp"
#include "common/session.hpp"
#include "common/handover.hpp"
#include "common/preflight.hpp"
#include "encos_driver.hpp"
#include "playback_control.hpp"
#include "simulation/fake_glove.hpp"
#include "simulation/sharpa_device.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <thread>
using namespace motorhand::native;
namespace sh = motorhand::native::sharpa;
namespace sim = motorhand::native::simulation;
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
namespace {
std::atomic<bool> stopped{false};
std::atomic<bool> force_stopped{false};
static_assert(std::atomic<bool>::is_always_lock_free);
void signal_stop(int sig) {
    stopped.store(true);
    if (sig == SIGTERM) force_stopped.store(true);
}
std::uint64_t now_ns() { return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count(); }
std::string failure_text(std::exception_ptr error) { try { std::rethrow_exception(error); } catch (const std::exception& e) { return e.what(); } catch (...) { return "未知错误"; } }
class Publisher {
    int fd_ = -1; sockaddr_in address_{};
public:
    explicit Publisher(int port) {
        if (!port) return;
        fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ < 0) throw std::runtime_error("无法创建只读遥测端口");
        address_.sin_family = AF_INET; address_.sin_port = htons(port); inet_pton(AF_INET, "127.0.0.1", &address_.sin_addr);
    }
    ~Publisher() { if (fd_ >= 0) ::close(fd_); }
    void send(const Json& j) {
        if (fd_ < 0) return; auto s = j.dump(); if (s.size() > 60000) return;
        sendto(fd_, s.data(), s.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&address_), sizeof(address_));
    }
};
class ControlListener {
    int fd_ = -1;
public:
    explicit ControlListener(int port) {
        if (!port) return;
        fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ < 0) throw std::runtime_error("无法创建控制命令端口");
        int reuse = 1; setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        sockaddr_in addr{}; addr.sin_family = AF_INET; addr.sin_port = htons(port); inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
        if (bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) { ::close(fd_); fd_ = -1; throw std::runtime_error("无法绑定Sharpa控制端口"); }
    }
    ~ControlListener() { if (fd_ >= 0) ::close(fd_); }
    std::string poll() {
        if (fd_ < 0) return {};
        char buf[512]{};
        const auto n = recv(fd_, buf, sizeof(buf) - 1, MSG_DONTWAIT);
        if (n <= 0) return {};
        std::string cmd(buf, static_cast<std::size_t>(n));
        while (!cmd.empty() && (cmd.back() == '\n' || cmd.back() == '\r' || cmd.back() == ' ')) cmd.pop_back();
        return cmd;
    }
};

template <std::size_t G>
struct FeedbackWindowT {
    std::size_t ticks{}, geometry_ticks{};
    std::array<std::size_t, G> impedance_ticks{};
    GloveVec<G> peak_nm{};
    std::array<std::optional<double>, G> peak_current_a{};

    void observe(const ControlTick<22, G>& tick, const std::array<EncosMotorCalibration, G>& calibration) {
        if (!tick.takeover) return;
        ++ticks;
        geometry_ticks += tick.force_geometry_valid;
        const auto now = tick.cycle_completed_ns;
        for (std::size_t i = 0; i < calibration.size(); ++i) {
            const auto& axis = calibration[i];
            const auto raw = axis.raw_motor_id - 1;
            if (tick.force_commanded) {
                const double contact_nm = tick.linear_force ? tick.glove_driver_pd_nm[i] : tick.glove_target[i];
                peak_nm[raw] = std::max(peak_nm[raw], std::abs(contact_nm * axis.sign * axis.scale));
                if (tick.glove_driver_kp[i] > 0) ++impedance_ticks[raw];
            }
            const auto received = tick.glove.current_received_ns[i];
            if (received && received <= now && now - received < hand_timeout_ns) {
                const auto current = std::abs(tick.glove.measured_current_a[i]);
                peak_current_a[raw] = std::max(peak_current_a[raw].value_or(0), current);
            }
        }
    }

    int peak_axis(int first, int end) const {
        return static_cast<int>(std::distance(peak_nm.begin(), std::max_element(peak_nm.begin() + first, peak_nm.begin() + end)));
    }

    void print_axis(std::ostream& out, const char* finger, int first, int end) const {
        const int raw = peak_axis(first, end);
        out << finger << " J" << (raw + 1) << " " << std::setprecision(2) << peak_nm[raw]
            << " Nm · " << impedance_ticks[raw] << " 帧 · ";
        if (peak_current_a[raw]) out << *peak_current_a[raw] << " A";
        else out << "无电流读数";
    }

    Json summary() const {
        Json axes = Json::object();
        for (std::size_t raw = 0; raw < G; ++raw) {
            axes["J" + std::to_string(raw + 1)] = {
                {"名义峰值Nm", peak_nm[raw]},
                {"阻抗帧", impedance_ticks[raw]},
                {"实测电流峰值A", peak_current_a[raw] ? Json(*peak_current_a[raw]) : Json(nullptr)}};
        }
        return {{"接管帧", ticks}, {"几何有效帧", geometry_ticks},
                {"全手峰值轴", peak_axis(0, static_cast<int>(G)) + 1}, {"电机", axes}};
    }
};

void start_sdk_log(const std::filesystem::path& project_root) {
    try {
        const auto path = project_root / ".cache" / "sharpa-logs" / ("sdk-" + std::to_string(getpid()) + ".log");
        std::filesystem::create_directories(path.parent_path());
        sh::configure_sdk_file_logging(path.string());
        std::cout << "Sharpa SDK 详情 " << path.string() << std::endl;
    } catch (const std::exception& error) {
        std::cerr << "Sharpa SDK 日志文件不可用，保留终端日志。" << error.what() << '\n';
    }
}
std::filesystem::path retarget_config(const sh::EntryOptions& a) {
    if (!a.retarget_config.empty() || a.glove_model != "16dof") return a.retarget_config;
    // 左手没有 16 轴遥操配置，只读检查和实测录制仍可使用默认左手模型。
    if (a.left && (a.command == "inspect" || a.command == "record")) return {};
    return a.project_root / "config/retargeting/sharpa" / (a.left ? "left_16dof.yaml" : "right_16dof.yaml");
}
HandDescriptor<22> describe(sh::Model& model, const sh::EntryOptions& a) {
    HandDescriptor<22> d; d.identity = {"sharpa", a.serial, a.firmware, a.left};
    d.joint_names = model.joint_names(); d.lower_rad = model.lower_limits(); d.upper_rad = model.upper_limits();
    d.command_limits = model.command_limits();
    d.load_unit = HandLoadUnit::newton_metre; d.load_source = a.simulation ? sim::sharpa_contact_load_source : sh::torque_source;
    d.online_source = HandStatusSource::complete_state_packet; d.enabled_source = HandStatusSource::device_report;
    if (a.simulation) { d.identity.serial = a.left ? "SIM-SHARPA-LEFT" : "SIM-SHARPA-RIGHT"; d.identity.firmware = "mujoco-4.0.0"; }
    return d;
}
std::vector<sh::DeviceInfo> discover_hands_with_timeout(std::chrono::seconds timeout = std::chrono::seconds(3)) {
    auto transport = sh::make_sdk_transport();
    std::vector<sh::DeviceInfo> hands;
    const auto until = Clock::now() + timeout;
    do {
        hands.clear();
        for (const auto& info : transport->discover()) {
            if (info.is_hand) hands.push_back(info);
        }
        if (!hands.empty() || stopped.load()) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    } while (Clock::now() < until);
    return hands;
}
std::unique_ptr<HandDevice<22>> create_device(const sh::EntryOptions& a, const HandDescriptor<22>& d) {
    if (a.simulation) return std::make_unique<sim::SharpaDevice>(a.project_root / "assets/sharpa-hand", d, a.object);
    sh::DeviceOptions o; o.serial = a.serial; o.left = a.left; o.expected_pn = a.pn; o.approved_firmware = a.firmware;
    if (o.serial.empty()) {
        const auto hands = discover_hands_with_timeout();
        if (hands.empty()) throw std::runtime_error("网口未发现任何 Sharpa WaveSE 设备，请检查网线与供电");
        std::vector<sh::DeviceInfo> matched;
        for (const auto& info : hands) {
            if (info.left == a.left) matched.push_back(info);
        }
        const auto& pool = matched.empty() ? hands : matched;
        if (pool.size() != 1) throw std::runtime_error("发现多台 Sharpa WaveSE，请在网页选择对应设备或指定 --serial");
        o.serial = pool[0].serial;
        o.left = pool[0].left;
        if (o.expected_pn.empty()) o.expected_pn = pool[0].pn;
        if (o.approved_firmware.empty()) o.approved_firmware = pool[0].firmware;
    }
    return std::make_unique<sh::Device>(o, d);
}
Json state_json(const HandState<22>& s) {
    return Json{{"robot", "sharpa"}, {"hand", s.identity.left ? "left" : "right"}, {"serial", s.identity.serial},
        {"firmware", s.identity.firmware}, {"position_rad", s.position_rad}, {"velocity_rad_s", s.has_velocity ? Json(s.velocity_rad_s) : Json(nullptr)},
        {"load_nm", s.has_load ? Json(s.load) : Json(nullptr)}, {"load_source", s.load_source},
        {"received_ns", s.received_ns}, {"sequence", s.sequence}, {"fault", s.fault},
        {"enabled", std::all_of(s.enabled.begin(), s.enabled.end(), [](bool x) { return x; })}};
}
int inspect_or_record(const sh::EntryOptions& a) {
    sh::Model model(a.project_root / "assets/sharpa-hand", a.left, retarget_config(a));
    auto d = describe(model, a); auto device = create_device(a, d);
    try {
        device->connect(); d = device->descriptor();
        if (a.command == "inspect") { std::cout << state_json(device->read()).dump() << '\n'; device->close(); return 0; }
        auto output = a.output.empty() ? a.trajectory : a.output;
        if (output.empty()) throw std::invalid_argument("record需要--output路径");
        sh::MotionRecorder recorder(output, d); const auto start = Clock::now();
        while (!stopped.load()) {
            auto begin = Clock::now(); auto s = device->read(); validate_hand_state(s, d, now_ns(), false); recorder.append(s);
            if (a.duration_s > 0 && std::chrono::duration<double>(Clock::now() - start).count() >= a.duration_s) break;
            std::this_thread::sleep_until(begin + std::chrono::nanoseconds(1000000000 / a.rate));
        }
        device->close(); recorder.finish(); std::cout << "已保存Sharpa实测轨迹：" << output << '\n'; return 0;
    } catch (...) {
        auto original = std::current_exception();
        try { device->close(); } catch (...) { throw std::runtime_error(failure_text(original) + "；连接关闭未确认：" + failure_text(std::current_exception())); }
        std::rethrow_exception(original);
    }
}

template <std::size_t G>
int run_for_glove(const sh::EntryOptions& a) {
    constexpr bool is_16dof = (G == 16);
    const bool replay = a.command == "replay" || a.command == "takeover";
    bool use_fake_glove = a.fake_glove;
    if (a.simulation && !use_fake_glove && !a.feedback && !replay) {
        const char* env_port = std::getenv("MOTORHAND_GLOVE_PORT");
        bool has_hw_glove = false;
        std::error_code ec;
        if (env_port && *env_port) {
            has_hw_glove = std::filesystem::exists(env_port, ec);
        } else {
            for (const auto& entry : std::filesystem::directory_iterator("/dev", ec)) {
                const auto name = entry.path().filename().string();
                if (name.rfind("ttyUSB", 0) == 0 || name.rfind("ttyACM", 0) == 0) {
                    has_hw_glove = true;
                    break;
                }
            }
        }
        if (!has_hw_glove) {
            use_fake_glove = true;
            std::cout << "未检测到物理手套串口，离线仿真自动切换为虚拟手套 (FakeGlove)" << std::endl;
        }
    }
    const bool output_hardware = !a.simulation || (!use_fake_glove && (a.feedback || replay));
    if (output_hardware && !a.execute) throw std::invalid_argument("此入口会控制真实设备；需显式添加--execute");
    if (!a.simulation) start_sdk_log(a.project_root);

    auto model = std::make_unique<sh::Model>(a.project_root / "assets/sharpa-hand", a.left, retarget_config(a));
    auto descriptor = describe(*model, a); auto device = create_device(a, descriptor);
    auto* simulation = dynamic_cast<sim::SharpaDevice*>(device.get());
    std::optional<sh::Motion> motion;
    if (replay) motion = sh::Motion::load(a.trajectory, descriptor);

    const std::filesystem::path mapping = !a.mapping.empty()
        ? a.mapping
        : (a.project_root.parent_path() / "hardware" /
           (is_16dof ? "encos_g4_gateway_16dof/config/right_sim_mapping_16dof.json"
                     : "encos_g4_gateway_12dof/config/right_sim_mapping_12dof.json"));
    const std::filesystem::path feedback_path = a.project_root / "config/feedback" /
        (is_16dof ? (a.left ? "sharpa-left-16dof.json" : "sharpa-right-16dof.json")
                  : (a.left ? "sharpa-left.json" : "sharpa-right.json"));
    const auto wuji_feedback = a.project_root / "config/feedback";
    const bool linear = a.command == "force-linear" || a.feedback_mode == "linear";
    EncosDriverT<G> calibration_only(mapping.string(), feedback_path.string());
    const auto calibration = calibration_only.calibration();
    std::unique_ptr<GloveDeviceT<G>> fake;
    sim::FakeGloveT<G>* fake_ptr = nullptr;
    if (use_fake_glove) {
        auto p = std::make_unique<sim::FakeGloveT<G>>(calibration);
        fake_ptr = p.get();
        fake = std::move(p);
    }
    ControlOptionsT<G> o;
    o.free_motion_demo = motion && a.is_free_motion_demo(motion->demo_source());
    if constexpr (is_16dof) {
        o.asset_root = a.project_root / "assets/hand_motor_16dof";
    } else {
        const auto ve40_root = a.project_root / "assets/hand_motor_ve40";
        const auto ve40_side = ve40_root / (a.left ? "hand_motor_ve40_L" : "hand_motor_ve40_R");
        o.asset_root = std::filesystem::exists(ve40_side / "hand_tree_only.urdf")
                           ? ve40_root
                           : (a.project_root / "assets/hand_motor_ve33");
    }
    o.glove_mapping = mapping; o.left = a.left; o.linear_feedback = feedback_path; o.force_feedback = a.feedback;
    o.glove_output = a.feedback || replay; o.linear_force_feedback = linear;
    o.driver_impedance_feedback = a.feedback && !o.linear_force_feedback && a.feedback_mode == "driver-impedance";
    if (o.driver_impedance_feedback) {
        const auto imp_file = is_16dof ? "wuji-driver-impedance-right-16dof.json" : "wuji-driver-impedance-right.json";
        auto impedance = load_driver_impedance_config_for<G>((wuji_feedback / imp_file).string());
        impedance.torque_margin = .95;
        impedance.joint_gain.fill(2.7);
        impedance.surface_rate = .25;
        impedance.surface_acceleration = 5.;
        o.driver_impedance_override = impedance;
    }
    o.feedback_hardness = a.hardness; o.zero_aligned_start = false;
    o.takeover_motor_deadband_rad = .002;
    o.home_hand_on_enable = true; o.skip_glove_home = a.skip_glove_home; o.stop_requested = &stopped;
    o.force_stop_requested = &force_stopped;
    std::unique_ptr<HandFeedback<22, G>> feedback;
    if (a.feedback) feedback = std::make_unique<sh::FeedbackT<G>>(
        feedback_path, wuji_feedback, linear, calibration, descriptor.load_source, replay ? 0 : o.transition_ns, a.hardness);
    ControlSession<22, G> session(o, std::move(device), std::move(model), std::move(feedback), std::move(fake));
    Publisher publisher(a.port); ControlListener control_rx(a.control_port); TerminalKeys keys;
    bool manual_demo_axes_active = false;
    GloveVec<G> manual_demo_axes{};
    try {
        const auto actual = session.connect();
        std::optional<sh::MotionRecorder> recorder;
        const auto servo_home = [&] {
            std::cout << "MOTORHAND_DUAL_HOME_STARTED" << std::endl;
            session.home_both_and_stop();
            if (recorder) recorder->finish();
            if (stopped.load()) throw std::runtime_error("双端回零已取消");
            std::cout << "MOTORHAND_DUAL_HOME_OK" << std::endl;
            return 0;
        };
        if (a.command == "servo-home") return servo_home();
        if (!a.output.empty()) recorder.emplace(a.output, actual, sh::MotionTargetSource::submitted);
        std::filesystem::path scene_path = a.project_root / "assets/sharpa-hand" / (a.left ? "left.xml" : "right.xml");
        if (simulation) {
            auto snapshot = simulation->snapshot();
            scene_path = a.project_root / ".cache" / ("sharpa-scene-" + std::to_string(getpid()) + ".xml");
            std::filesystem::create_directories(scene_path.parent_path());
            std::ofstream scene(scene_path); scene << snapshot.scene_xml;
            if (!scene) throw std::runtime_error("无法保存只读仿真场景");
        }
        std::cout << "启动回零：" << (a.simulation ? "虚拟Sharpa" : "真实Sharpa")
                  << " (" << (is_16dof ? "16-DOF" : "12-DOF") << ")"
                  << (o.glove_output ? (use_fake_glove ? "与假手套" : "与真实Motorhand") : (use_fake_glove ? "；虚拟手套输入" : "；Motorhand仅输入")) << std::endl;
        session.enable(); bool takeover = !replay; session.request_takeover(takeover);
        const auto start = Clock::now(); auto last_print = start; bool inverse_ready = false, automatic_takeover = false;
        FeedbackWindowT<G> feedback_window;
        // 与 Wuji 共用播放时钟。平滑过渡只在 ControlSession 内计算一次。
        std::optional<PlaybackClock> playback;
        if (motion) playback.emplace(motion->duration_ns(), now_ns(), 0, a.loop);
        bool playback_paused = false, hold_ready = false, handover_blending = false;
        FingerMask contacts{}, held_fingers{};
        JointArray<22> last_hand_target{};
        GloveVec<G> last_glove_position{};
        std::cout << (a.simulation ? "Sharpa仿真" : "Sharpa真机") << "已开始；手侧=" << (a.left ? "left" : "right")
                  << "，手套=" << (is_16dof ? "16dof" : "12dof")
                  << "，反馈=" << (a.feedback ? a.feedback_mode : "关闭") << "。"
                  << (replay ? "空格切换接管/回放，" : "") << "q或Ctrl+C退出。\n";
        while (!stopped.load()) {
            const auto begin = Clock::now(); const auto ns = now_ns();
            const double elapsed = std::chrono::duration<double>(begin - start).count();
            bool toggle = false, req_servo_home = false;
            std::optional<bool> pause_request;
            for (auto key = keys.read(); key != KeyEvent::none; key = keys.read()) {
                if (key == KeyEvent::quit) stopped.store(true);
                if (key == KeyEvent::toggle) toggle = true;
            }
            for (auto cmd = control_rx.poll(); !cmd.empty(); cmd = control_rx.poll()) {
                if (cmd == "stop" || cmd == "quit") stopped.store(true);
                else if (cmd == "servo_home" && (!a.simulation || use_fake_glove)) req_servo_home = true;
                else if (cmd == "toggle") toggle = true;
                else if (cmd == "takeover" && !takeover) toggle = true;
                else if (cmd == "replay" && takeover) toggle = true;
                else if (cmd == "pause") pause_request = true;
                else if (cmd == "resume") pause_request = false;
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
            if (replay && toggle) {
                takeover = !takeover;
                playback_paused = false;
                held_fingers = (takeover || o.free_motion_demo) ? FingerMask{} : contacts;
                playback->set_takeover(takeover, ns, inverse_ready);
                session.request_takeover(takeover);
            } else if (replay && !takeover && !handover_blending && pause_request) {
                if (*pause_request && playback->playing()) {
                    playback->pause(ns, false);
                    playback_paused = true;
                } else if (!*pause_request && playback_paused) {
                    playback->resume(ns);
                    playback_paused = false;
                    inverse_ready = false;
                }
            }
            if (replay && toggle) manual_demo_axes_active = false;
            if (fake_ptr && takeover && (!replay || manual_demo_axes_active)) {
                GloveVec<G> target{};
                if (manual_demo_axes_active) {
                    for (std::size_t i = 0; i < G; ++i) {
                        const int raw = calibration[i].raw_motor_id - 1;
                        target[i] = std::clamp(manual_demo_axes[raw], calibration[i].model_min_rad, calibration[i].model_max_rad);
                    }
                } else {
                    const double phase = elapsed * 2 * 3.141592653589793 / 6.0;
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
            // 预设动作直接按当前时刻采样。暂停时保留双端实发姿态，人工接管时保留力反馈。
            const bool hold = playback_paused && hold_ready;
            auto tick = [&]() -> ControlTick<22, G> {
                if (takeover) return session.step_takeover();
                if (hold) return session.step_direct_positions(last_hand_target, last_glove_position, ns);
                auto target = playback_paused ? last_hand_target : motion->at(position);
                // 与 WujiHand2 真机演示一致，空手交还后全部关节直接跟随当前轨迹。
                if (!o.free_motion_demo) target = preserve_grasp(target, last_hand_target, held_fingers);
                return session.step_inference(target, ns);
            }();
            if (replay) {
                if (fake_ptr && tick.takeover && (toggle || !takeover)) {
                    // 位置输出线程已退出位置模式。每次接管或交还被拒，从该帧实测姿态重新起步。
                    manual_demo_axes_active = false;
                    fake_ptr->set_manual_target(tick.glove.motor_rad);
                }
                if (!hold) {
                    last_hand_target = tick.hand_target;
                    last_glove_position = tick.glove.motor_rad;
                    hold_ready = tick.inverse_fresh && !tick.takeover && !tick.handover_blending;
                }
                contacts = tick.protected_fingers;
                takeover = tick.takeover;
                handover_blending = tick.handover_blending;
                if (takeover && playback->playing()) {
                    // 回正途中发生接触冲突，保住当前目标并将控制权退回人手。
                    playback->pause(ns, false);
                    held_fingers = {};
                }
            }
            inverse_ready = tick.inverse_fresh;
            if (recorder) recorder->append(tick.hand, tick.hand_target);
            if (a.feedback) feedback_window.observe(tick, calibration);
            auto j = state_json(tick.hand);
            j["schema_version"] = 2;
            j["handover_blocked"] = tick.handover_blocked;
            j["handover_mode"] = o.free_motion_demo ? "demo" : "grasp";
            j["held_fingers"] = held_fingers;
            j["handover_reason"] = tick.handover_reason;
            j["handover_blending"] = tick.handover_blending;
            j["protected_fingers"] = tick.protected_fingers;
            j["glove_model"] = is_16dof ? "16dof" : "12dof";
            j["glove_dof"] = G;
            j["joint_names"] = actual.joint_names;
            j["hand_target_rad"] = tick.hand_target;
            j["filtered_load_nm"] = tick.filtered_load;
            j["load_fraction"] = tick.load_fraction;
            j["glove_motor_rad"] = tick.glove.motor_rad;
            Json glove_current = Json::array();
            for (std::size_t i = 0; i < G; ++i)
                glove_current.push_back(tick.glove.current_received_ns[i] ? Json(tick.glove.measured_current_a[i]) : Json(nullptr));
            j["glove_current_a"] = glove_current;
            j["takeover"] = tick.takeover;
            j["glove_tree_order"] = is_16dof ? "hand16_closure_independent_dependent" : "ve33_closure_independent_dependent";
            j["glove_tree_rad"] = tick.glove_pose.tree_rad;
            j["glove_received_ns"] = tick.glove.oldest_ns;
            if (tick.takeover && tick.force_commanded) {
                if (o.linear_force_feedback) {
                    j["glove_applied_nm"] = tick.glove_driver_pd_nm;
                    auto sharpa_finger = [](int col) {
                        return col < 5 ? 0 : (col < 9 ? 1 : (col < 13 ? 2 : (col < 17 ? 3 : 4)));
                    };
                    auto glove_finger = [](std::size_t row) {
                        if (row < 4) return 0;
                        if (row < 12) return static_cast<int>((row - 4) / 2 + 1);
                        return static_cast<int>(row - 11);
                    };
                    std::array<double, 5> finger_peak{};
                    for (int col = 0; col < 22; ++col) {
                        const int f = sharpa_finger(col);
                        finger_peak[f] = std::max(finger_peak[f], std::abs(tick.load_fraction[col]));
                    }
                    GloveVec<G> scene_nom{};
                    for (std::size_t row = 0; row < G; ++row) {
                        const double scale = is_16dof ? ((row < 4 || row >= 12) ? (2.5 / 15.0) : (2.5 / 10.0)) : 1.0;
                        scene_nom[row] = (finger_peak[glove_finger(row)] >= 0.18)
                            ? (tick.glove_driver_pd_nm[row] * scale)
                            : 0.0;
                    }
                    j["glove_nominal_nm"] = scene_nom;
                } else {
                    j["glove_nominal_nm"] = tick.glove_target;
                }
                j["glove_friction_nm"] = tick.glove_friction_nm;
            } else {
                j["glove_nominal_nm"] = nullptr;
                j["glove_friction_nm"] = nullptr;
            }
            j["glove_driver_target_rad"] = tick.takeover && tick.force_commanded && o.driver_impedance_feedback ? Json(tick.glove_driver_target_rad) : Json(nullptr);
            j["glove_driver_kp"] = tick.takeover && tick.force_commanded && o.driver_impedance_feedback ? Json(tick.glove_driver_kp) : Json(nullptr);
            j["glove_driver_kd"] = tick.takeover && tick.force_commanded && (o.driver_impedance_feedback || o.linear_force_feedback) ? Json(tick.glove_driver_kd) : Json(nullptr);
            j["glove_driver_pd_nm"] = tick.takeover && tick.force_commanded && o.driver_impedance_feedback ? Json(tick.glove_driver_pd_nm) : Json(nullptr);
            j["feedback_mode"] = a.feedback ? (o.driver_impedance_feedback ? "driver-impedance" : (o.linear_force_feedback ? "linear" : "torque")) : "off";
            j["glove_motor_target_rad"] = !tick.takeover && tick.glove_submit_ns ? Json(tick.glove_target) : Json(nullptr);
            j["inverse_fresh"] = !tick.takeover && tick.inverse_fresh;
            j["hand_submit_ns"] = tick.hand_submit_ns; j["glove_submit_ns"] = tick.glove_submit_ns;
            j["jacobian_source_ns"] = tick.jacobian_source_ns;
            j["force_commanded"] = tick.force_commanded; j["force_geometry_valid"] = tick.force_geometry_valid;
            j["contact"] = o.linear_force_feedback ? decltype(tick.contact){} : tick.contact; j["scene_path"] = scene_path.string(); j["simulated"] = a.simulation;
            j["mode"] = replay ? (takeover ? "takeover" : (playback_paused ? "paused" : "replay")) : a.command;
            j["can_takeover"] = replay;
            j["playback_paused"] = playback_paused;
            j["playback_position_s"] = static_cast<double>(position) * 1e-9;
            j["playback_duration_s"] = motion ? static_cast<double>(motion->duration_ns()) * 1e-9 : 0.;
            j["playback_loop"] = a.loop;
            j["demo_axes_active"] = manual_demo_axes_active;
            if (simulation) {
                auto s = simulation->snapshot();
                j["qpos"] = s.qpos; j["simulation_time"] = s.simulation_time; j["contact_count"] = s.contact_count;
            }
            if (std::chrono::duration<double>(begin - last_print).count() >= 1) {
                std::ostringstream status;
                status << std::fixed << std::setprecision(1)
                       << "t=" << elapsed << "s mode=" << (replay ? (takeover ? "接管" : (playback_paused ? "暂停" : "回放")) : "遥操");
                if (feedback_window.ticks) {
                    const int peak = feedback_window.peak_axis(0, static_cast<int>(G));
                    j["feedback_window"] = feedback_window.summary();
                    status << " | 几何 " << feedback_window.geometry_ticks << '/' << feedback_window.ticks
                           << " 帧 | 名义峰值 J" << peak + 1 << " "
                           << std::setprecision(2) << feedback_window.peak_nm[peak] << " Nm\n  ";
                    feedback_window.print_axis(status, "拇指", 0, 4);
                    status << " | ";
                    feedback_window.print_axis(status, "食指", 4, 6);
                } else if (!takeover) {
                    status << " | 逆解" << (tick.inverse_fresh ? "有效" : "等待");
                }
                feedback_window = {};
                std::cout << status.str() << std::endl;
                last_print = begin;
            }
            publisher.send(j);
            if (a.duration_s > 0 && elapsed >= a.duration_s) break;
            if (replay && !takeover && !playback_paused && !a.loop && inverse_ready && !handover_blending && position >= motion->duration_ns()) break;
            std::this_thread::sleep_until(begin + std::chrono::nanoseconds(1000000000 / a.rate));
        }
        session.stop(); if (recorder) recorder->finish(); return 0;
    } catch (...) {
        auto original = std::current_exception();
        try { session.stop_on_fault(); } catch (...) { throw std::runtime_error(failure_text(original) + "；停止未确认：" + failure_text(std::current_exception())); }
        std::rethrow_exception(original);
    }
}

int run(const sh::EntryOptions& a) {
    if (a.glove_model == "16dof") return run_for_glove<16>(a);
    return run_for_glove<12>(a);
}
}
int main(int argc, char** argv) {
    std::signal(SIGINT, signal_stop); std::signal(SIGTERM, signal_stop);
    try {
        auto a = sh::parse_options(std::vector<std::string>(argv + 1, argv + argc));
        if (a.help) {
            std::cout << "Sharpa: discover | inspect | servo-home | teleop | force-contact | force-linear | record | replay | takeover | sim | sim-teleop\n"
                      << "双端回零 servo-home --execute --serial SN --approved-firmware VERSION --hand right|left --glove-model 12dof|16dof --mapping FILE，离线用 servo-home --simulation --fake-glove\n"
                      << "--glove-model 12dof|16dof --serial SN --hand right|left --approved-firmware VERSION --execute --feedback --duration 秒 --trajectory 文件 --output 文件 --curves-port 8766\n"
                      << "replay / takeover 可选 --loop 循环回放；暂停后保位，交还时边播放边平滑跟随当前轨迹。\n"
                      << "仿真默认无物体；--with-object可恢复抓握球。sharpa-viewer并排显示Motorhand与Sharpa。\n"
                      << "真机输出需--execute；sim不访问硬件；sim-teleop默认仅读取真实手套。\n";
            return 0;
        }
        if (a.project_root.empty()) a.project_root = MOTORHAND_PROJECT_ROOT;
        a.project_root = std::filesystem::absolute(a.project_root);
        if (a.command == "discover") {
            Json devices = Json::array();
            for (const auto& d : discover_hands_with_timeout()) {
                devices.push_back({{"serial", d.serial}, {"address", d.address}, {"pn", d.pn}, {"firmware", d.firmware}, {"hand", d.left ? "left" : "right"}});
            }
            std::cout << devices.dump() << '\n'; return 0;
        }
        if (a.command == "clear-link-latch") {
            if (a.serial.empty()) throw std::invalid_argument("clear-link-latch 必须指定 --serial");
            auto transport = sh::make_sdk_transport();
            const auto until = Clock::now() + std::chrono::seconds(3);
            bool found = false;
            do {
                for (const auto& d : transport->discover()) if (d.serial == a.serial) { found = true; break; }
                if (found || stopped.load()) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(30));
            } while (Clock::now() < until);
            if (!found) throw std::runtime_error("Sharpa未发现指定SN: " + a.serial);
            transport->connect(a.serial, true, true);
            try {
                transport->start();
                transport->clear_network_link_down_latch();
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                const bool fault = transport->has_fault();
                const auto details = transport->fault_details();
                transport->release(a.serial);
                std::cout << Json{{"serial", a.serial}, {"cleared", true}, {"has_fault", fault}, {"fault_details", details}}.dump() << '\n';
                return 0;
            } catch (...) { try { transport->release(a.serial); } catch (...) {} throw; }
        }
        if (a.command == "inspect" || a.command == "record") return inspect_or_record(a);
        return run(a);
    } catch (const PreflightRejected& e) {
        std::cerr << e.what() << '\n';
        return PreflightRejected::exit_code;
    } catch (const std::exception& e) { std::cerr << "Sharpa失败：" << e.what() << '\n'; return 1; }
}
