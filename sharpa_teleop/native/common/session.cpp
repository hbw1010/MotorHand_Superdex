#include "common/session.hpp"
#include "common/dual_home.hpp"
#include "common/handover.hpp"
#include "common/preflight.hpp"

#include "encos_driver.hpp"
#include "common/feedback.hpp"
#include "common/driver_impedance.hpp"
#include "common/glove_output.hpp"
#include "common/inverse_worker.hpp"
#include "common/jacobian_worker.hpp"
#include "ve33_model.hpp"

#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <fstream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace motorhand::native {
namespace {
// 16-DOF GW02 单串口 + Wuji UDP 50Hz(20ms) 主循环下，留足 200ms 传感器鲜度之外的 >=50ms 周期/IK 裕度，
// 同时严格小于 WujiDevice 500ms 硬件看门狗，真断连时仍在 <=250ms 内立即停机锁存。
constexpr std::uint64_t timeout_ns = 420'000'000;
constexpr std::uint64_t inverse_margin_ns = 30'000'000;
using Clock = std::chrono::steady_clock;
std::uint64_t now_ns() {
    return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count());
}
std::uint64_t deadline(std::uint64_t source) {
    if (!source || source > std::numeric_limits<std::uint64_t>::max() - timeout_ns)
        throw std::runtime_error("invalid source timestamp");
    return source + timeout_ns;
}
void require_fresh(std::uint64_t stamp, std::uint64_t now) {
    if (!stamp || stamp > now || now - stamp >= timeout_ns) throw std::runtime_error("stale or future source timestamp");
}
void require_deadline(std::uint64_t until) {
    if (now_ns() >= until) throw std::runtime_error("original control command deadline expired");
}
template<class A> bool finite(const A& a) {
    return std::all_of(a.begin(), a.end(), [](double x) { return std::isfinite(x); });
}
nlohmann::json json_file(const std::filesystem::path& path) {
    std::ifstream stream(path);
    if (!stream) throw std::runtime_error("cannot open configuration: " + path.string());
    nlohmann::json data; stream >> data; return data;
}
double smooth(std::uint64_t elapsed, std::uint64_t duration) {
    const double t = duration == 0 ? 1.0 : std::min(1.0, static_cast<double>(elapsed) / static_cast<double>(duration));
    return t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
}
template<std::size_t N>
std::array<double, N> blend(const std::array<double, N>& a, const std::array<double, N>& b, double x) {
    std::array<double, N> out{};
    for (std::size_t i = 0; i < N; ++i) {
        // 两端合法时，插值舍入不能越过端点，避免贴边回放或接管误停。
        out[i] = std::clamp(a[i] + x * (b[i] - a[i]), std::min(a[i], b[i]), std::max(a[i], b[i]));
    }
    if (!finite(out)) throw std::runtime_error("non-finite transition target");
    return out;
}
std::string describe(std::exception_ptr e) {
    if (!e) return {};
    try { std::rethrow_exception(e); } catch (const std::exception& ex) { return ex.what(); } catch (...) { return "unknown exception"; }
}
}

template <std::size_t N, std::size_t G>
struct ControlSession<N, G>::Impl {
    ControlOptionsT<G> options;
    std::unique_ptr<HandDevice<N>> hand;
    std::unique_ptr<GloveDeviceT<G>> glove;
    std::unique_ptr<GloveModelT<G>> model;
    std::unique_ptr<HandModel<N>> retarget;
    std::unique_ptr<CommonInverseWorker<N, G>> inverse;
    std::unique_ptr<CommonJacobianWorker<N, G>> jacobian;
    std::unique_ptr<HandFeedback<N, G>> force;
    std::unique_ptr<CommonDriverImpedancePlanner<N, G>> impedance;
    std::unique_ptr<CommonGloveOutputWorker<N, G>> output_worker;
    std::optional<GlovePoseT<G>> last_pose;
    std::optional<InverseWorkerResultT<G>> inverse_result;
    std::optional<CommonJacobianSnapshot<N, G>> jacobian_result;
    JointArray<N> lower{}, upper{}, last_hand_target{}, hand_anchor{};
    JointArray<N> takeover_offset{}, takeover_last_raw{};
    JointArray<N> takeover_goal{};
    GloveVec<G> takeover_last_motor{};
    JointArray<N> zero_reference{};
    bool takeover_has_raw = false;
    std::uint64_t takeover_offset_clock = 0;
    RelativeTakeover<N, G> relative;
    GraspGuard<N> grasp;
    bool relative_mode = false, returning = false, reanchor = false;
    std::string refusal;
    std::uint64_t manual_since = 0, last_hand_submit_ns = 0;
    GloveVec<G> glove_anchor{};
    bool connected = false, enabled = false, closed = false, fault = false;
    bool requested_takeover = false, mode_takeover = false, mode_initialized = false;
    bool has_hand_target = false, inverse_was_fresh = false, need_glove_anchor = true;
    bool glove_output_started = false, hand_output_started = false;
    std::uint64_t transition_duration = 0, transition_elapsed = 0, transition_clock = 0, glove_transition_start = 0;
    std::uint64_t inverse_submit_stamp = 0, inverse_last_id = 0, inverse_min_id = 0, inverse_consumed_id = 0;
    std::uint64_t inverse_wait_start = 0, jac_submit_stamp = 0;

    Impl(ControlOptionsT<G> o, std::unique_ptr<HandDevice<N>> device, std::unique_ptr<HandModel<N>> solver,
         std::unique_ptr<HandFeedback<N, G>> feedback, std::unique_ptr<GloveDeviceT<G>> injected_glove)
        : options(std::move(o)), hand(std::move(device)), glove(std::move(injected_glove)),
          retarget(std::move(solver)), force(std::move(feedback)) {
        if (!hand || !retarget || (options.force_feedback && !force))
            throw std::invalid_argument("共同会话缺少设备、模型或反馈策略");
        validate_control_options(options);
    }
    std::string cleanup() noexcept {
        std::string errors;
        auto attempt = [&](const char* name, auto&& action) {
            try { action(); } catch (...) {
                if (!errors.empty()) errors += "; ";
                errors += std::string(name) + ": " + describe(std::current_exception());
            }
        };
        // 故障时不等待手套线程、逆解或文件收尾，先撤掉机械手使能。
        if (hand && hand_output_started) attempt("机械手失能未确认", [&] { hand->disable(); });
        hand_output_started = false;
        if (output_worker) {
            attempt("Encos output worker close", [&] { output_worker->close(); });
            output_worker.reset();
        }
        if (glove && glove_output_started) attempt("Encos disable", [&] { glove->disable(); });
        glove_output_started = false;
        enabled = false;
        if (hand) attempt("机械手 close", [&] { hand->close(); });
        if (glove) attempt("Encos close", [&] { glove->close(); });
        jacobian.reset();
        inverse.reset();
        connected = false; closed = true;
        return errors;
    }
    [[noreturn]] void fail(std::exception_ptr original) {
        fault = true;
        const auto cause = describe(original);
        const auto cleanup_error = cleanup();
        throw std::runtime_error(cause + (cleanup_error.empty() ? "" : "; shutdown: " + cleanup_error));
    }
    HandState<N> read_hand(bool require_enabled) {
        auto result = hand->read();
        const auto& descriptor = hand->descriptor();
        validate_hand_state(result, descriptor, now_ns(), require_enabled);
        lower = descriptor.command_limits ? descriptor.command_limits->lower : descriptor.lower_rad;
        upper = descriptor.command_limits ? descriptor.command_limits->upper : descriptor.upper_rad;
        if (options.force_feedback && !result.has_load) throw std::runtime_error("机械手负载反馈不可用");
        return result;
    }
    GloveFrameT<G> read_glove() {
        auto frame = glove->read();
        const auto now = now_ns();
        require_fresh(frame.oldest_ns, now);
        std::uint64_t oldest = std::numeric_limits<std::uint64_t>::max();
        for (auto stamp : frame.received_ns) { require_fresh(stamp, now); oldest = std::min(oldest, stamp); }
        if (oldest != frame.oldest_ns || !finite(frame.motor_rad) || !finite(frame.raw_degrees) || !finite(frame.measured_current_a))
            throw std::runtime_error("invalid Encos feedback");
        return frame;
    }
    GlovePoseT<G> pose_for(const GloveFrameT<G>& frame) {
        try {
            auto pose = model->evaluate_motors(frame.motor_rad, last_pose ? &*last_pose : nullptr);
            last_pose = pose;
            return pose;
        } catch (const std::runtime_error& error) {
            if constexpr (N == 22) {
                const nlohmann::json sample{
                    {"source_ns", frame.oldest_ns},
                    {"motor_rad", frame.motor_rad},
                    {"encoder_deg", frame.raw_degrees},
                };
                throw std::runtime_error("Motorhand实测姿态闭链失败 " + sample.dump() + "：" + error.what());
            } else {
                throw;
            }
        }
    }
    static void check_range(const JointArray<N>& target, const JointArray<N>& lower,
                            const JointArray<N>& upper) {
        if (!finite(target)) throw std::invalid_argument("non-finite 机械手 target");
        for (std::size_t i = 0; i < N; ++i)
            if (target[i] < lower[i] || target[i] > upper[i])
                throw std::invalid_argument(
                    "机械手 target exceeds joint limits (axis " + std::to_string(i) +
                    " target=" + std::to_string(target[i]) +
                    " range=[" + std::to_string(lower[i]) + ", " + std::to_string(upper[i]) + "])");
    }
    void check_target(const JointArray<N>& target) const {
        check_range(target, lower, upper);
    }
    // 旧策略和外部直接目标可以落在安全余量内，物理越界仍是输入错误。
    JointArray<N> command_target(const JointArray<N>& input) const {
        const auto& d = hand->descriptor();
        check_range(input, d.lower_rad, d.upper_rad);
        return d.command_limits ? d.command_limits->project(input) : input;
    }
    JointArray<N> submit_position(const JointArray<N>& target, std::uint64_t until) {
        require_deadline(until);
        auto submitted = hand->submit_position(target, until);
        last_hand_submit_ns = now_ns();
        check_target(submitted);
        last_hand_target = submitted;
        has_hand_target = true;
        return submitted;
    }
    bool takeover_input_moved(const GloveFrameT<G>& frame) const {
        for (std::size_t i = 0; i < frame.motor_rad.size(); ++i)
            if (std::abs(frame.motor_rad[i] - takeover_last_motor[i]) >= options.takeover_motor_deadband_rad)
                return true;
        return false;
    }
    bool guard_grasp() const { return N == 22 && !options.free_motion_demo; }
    JointArray<N> measured_hold(const HandState<N>& frame) const {
        auto target = frame.position_rad;
        for (std::size_t i = 0; i < N; ++i) target[i] = std::clamp(target[i], lower[i], upper[i]);
        return target;
    }
    void enter_mode(bool takeover, const HandState<N>& hand_frame, const GloveFrameT<G>& glove_frame) {
        const bool was_takeover = mode_initialized && mode_takeover;
        relative_mode = N == 22 && takeover && mode_initialized && !mode_takeover;
        if (N == 22 && takeover) {
            manual_since = now_ns();
            jacobian_result.reset();
        }
        returning = N == 22 && !takeover && was_takeover;
        mode_takeover = takeover; mode_initialized = true;
        hand_anchor = has_hand_target ? last_hand_target : measured_hold(hand_frame);
        transition_duration = options.transition_ns;
        transition_elapsed = 0; transition_clock = now_ns();
        inverse_result.reset(); inverse_min_id = inverse_last_id; inverse_consumed_id = inverse_min_id;
        inverse_submit_stamp = 0; inverse_was_fresh = false; need_glove_anchor = true;
        glove_transition_start = 0; inverse_wait_start = 0;
        glove_anchor = glove_frame.motor_rad;
        if (takeover && options.force_feedback) {
            output_worker->enter_force();
            glove_output_started = true;
        } else if (!takeover && was_takeover && options.force_feedback) {
            const auto until = std::min(deadline(hand_frame.received_ns), deadline(glove_frame.oldest_ns));
            require_deadline(until);
            output_worker->enter_position(until);
        } else if (takeover && options.glove_output && !options.force_feedback) {
            output_worker->close();
            output_worker.reset();
            glove->disable();
        } else if (!takeover && options.glove_output && !output_worker) {
            output_worker = std::make_unique<CommonGloveOutputWorker<N, G>>(*glove, nullptr);
        }
    }
    void plan_return(const JointArray<N>& destination) {
        // 五次平滑曲线的最大斜率为 1.875。按最大角差统一延长各轴的加减速时间，
        // 避免大角差时靠逐帧截速追赶，临近目标却没有减速余量。
        double distance = 0.;
        for (std::size_t i = 0; i < N; ++i)
            distance = std::max(distance, std::abs(destination[i] - hand_anchor[i]));
        const double ns = std::ceil(1.875e9 * distance / options.handover_max_velocity_rad_s);
        if (!std::isfinite(ns) || ns >= static_cast<double>(std::numeric_limits<std::uint64_t>::max()))
            throw std::invalid_argument("交还过渡时间无效");
        transition_duration = std::max(options.transition_ns, static_cast<std::uint64_t>(ns));
    }
    double hand_blend(std::uint64_t now, bool advance) {
        if (now < transition_clock) throw std::runtime_error("transition clock moved backwards");
        if (advance) {
            auto dt = now - transition_clock;
            if (returning) dt = std::min<std::uint64_t>(dt, 40'000'000);
            transition_elapsed += std::min(dt, transition_duration - transition_elapsed);
        }
        transition_clock = now;
        return smooth(transition_elapsed, transition_duration);
    }
};

template <std::size_t N, std::size_t G>
ControlSession<N, G>::ControlSession(ControlOptionsT<G> options, std::unique_ptr<HandDevice<N>> hand,
    std::unique_ptr<HandModel<N>> model, std::unique_ptr<HandFeedback<N, G>> feedback,
    std::unique_ptr<GloveDeviceT<G>> injected_glove)
    : impl_(std::make_unique<Impl>(std::move(options), std::move(hand), std::move(model),
                                   std::move(feedback), std::move(injected_glove))) {}
template <std::size_t N, std::size_t G>
ControlSession<N, G>::~ControlSession() { if (impl_ && !impl_->closed) impl_->cleanup(); }

template <std::size_t N, std::size_t G>
const HandDescriptor<N>& ControlSession<N, G>::connect() {
    auto& s = *impl_;
    if (s.closed || s.fault || s.connected) throw std::runtime_error("session cannot connect in current state");
    try {
        const auto mapping_config = json_file(s.options.glove_mapping);
        if (!mapping_config.contains("calibrated") || mapping_config.at("calibrated") != true)
            throw std::runtime_error("Encos mapping is not calibrated");
        double jac_step = 0.01;
        if (s.options.force_feedback) {
            const auto cfg = json_file(s.options.linear_feedback);
            jac_step = cfg.value("jacobian_step_rad", 0.01);
        }
        if (!s.glove) s.glove = std::make_unique<EncosGloveT<G>>(s.options.glove_mapping.string(),
            s.options.force_feedback ? s.options.linear_feedback.string() : std::string{});
        const auto cal = s.glove->calibration();
        GloveVec<G> lo{}, hi{};
        std::array<bool, G> seen{};
        std::array<std::array<double, 2>, G> bounds{};
        for (std::size_t i = 0; i < G; ++i) {
            const auto& m = cal[i]; const int raw = m.raw_motor_id - 1;
            if (raw < 0 || raw >= static_cast<int>(G) || seen[raw] || !std::isfinite(m.sign) || !std::isfinite(m.scale) ||
                m.sign == 0 || m.scale == 0 || !std::isfinite(m.model_min_rad) || !std::isfinite(m.model_max_rad) ||
                m.model_min_rad >= m.model_max_rad || (s.options.force_feedback && !m.has_torque_limit))
                throw std::runtime_error("invalid Encos motor calibration");
            seen[raw] = true;
            lo[i] = m.model_min_rad; hi[i] = m.model_max_rad; bounds[i] = {lo[i], hi[i]};
        }
        s.model = std::make_unique<GloveModelT<G>>(s.options.asset_root, s.options.left);
        if (s.options.zero_aligned_start) {
            const auto zero = s.model->zero();
            for (int i = 0; i < 30; ++i) s.zero_reference = s.retarget->solve(zero.points_m);
        }
        if (s.options.force_feedback) {
            s.force->set_motor_limits(lo, hi);
            if (s.options.driver_impedance_feedback) {
                const auto config = s.options.driver_impedance_override
                    ? *s.options.driver_impedance_override
                    : load_driver_impedance_config_for<G>(s.options.driver_impedance_config.string());
                s.impedance = std::make_unique<CommonDriverImpedancePlanner<N, G>>(
                    config, s.options.feedback_hardness, cal);
            }
        }
        s.hand->connect();
        if (s.hand->descriptor().identity.left != s.options.left)
            throw std::runtime_error("机械手与手套手侧不匹配");
        s.glove->connect();
        s.read_hand(false);
        auto glove = s.read_glove();
        s.pose_for(glove);
        if (s.options.glove_output)
            s.inverse = std::make_unique<CommonInverseWorker<N, G>>(
                s.options.asset_root, [model = s.retarget.get()] { return model->create_solver(); }, s.options.left, bounds);
        if (s.options.force_feedback)
            s.jacobian = std::make_unique<CommonJacobianWorker<N, G>>(
                s.options.asset_root, [model = s.retarget.get()] { return model->create_solver(true); }, s.options.left, jac_step);
        s.connected = true;
        return s.hand->descriptor();
    } catch (const PreflightRejected& error) {
        s.fault = true;
        const auto errors = s.cleanup();
        if (!errors.empty()) throw std::runtime_error(std::string(error.what()) + "，清理失败：" + errors);
        throw;
    } catch (...) { s.fail(std::current_exception()); }
}

template <std::size_t N, std::size_t G>
HandState<N> ControlSession<N, G>::read_hand_state() {
    auto& s = *impl_;
    try {
        if (!s.connected || s.closed || s.fault) throw std::runtime_error("session is not connected");
        return s.read_hand(s.enabled);
    } catch (...) { s.fail(std::current_exception()); }
}

template <std::size_t N, std::size_t G>
void ControlSession<N, G>::enable() {
    auto& s = *impl_;
    if (!s.connected || s.enabled || s.closed || s.fault)
        throw std::runtime_error("session cannot enable in current state");
    try {
        if (s.options.stop_requested && s.options.stop_requested->load())
            throw std::runtime_error("启动已取消");
        if (s.options.glove_output) {
            s.glove_output_started = true;
            if (s.options.skip_glove_home) s.glove->mark_homed();
            else s.glove->home();
        }
        if (s.options.stop_requested && s.options.stop_requested->load())
            throw std::runtime_error("启动已取消");
        if (s.options.glove_output)
            s.output_worker = std::make_unique<CommonGloveOutputWorker<N, G>>(*s.glove, s.force.get(), s.impedance.get());
        s.hand_output_started = true; s.hand->enable();
        if (s.options.zero_aligned_start || s.options.home_hand_on_enable) s.hand->home(s.options.stop_requested);
        const auto h = s.read_hand(true); const auto g = s.read_glove();
        s.pose_for(g);
        s.last_hand_target = s.measured_hold(h); s.has_hand_target = false;
        s.mode_initialized = false; s.enabled = true;
    } catch (...) { s.fail(std::current_exception()); }
}

template <std::size_t N, std::size_t G>
void ControlSession<N, G>::request_takeover(bool takeover) {
    auto& s = *impl_;
    if (!s.enabled || s.closed || s.fault) throw std::runtime_error("session is not enabled");
    if (s.requested_takeover != takeover) s.refusal.clear();
    s.requested_takeover = takeover;
}

template <std::size_t N, std::size_t G>
ControlTick<N, G> ControlSession<N, G>::step_inference(const JointArray<N>& input, std::uint64_t source_ns,
                                                       std::uint64_t action_deadline_ns) {
    auto& s = *impl_;
    try {
        if (!s.enabled || s.closed || s.fault || s.requested_takeover) throw std::runtime_error("session is not in inference mode");
        const auto cycle_start = now_ns();
        const auto reject = [&](const char* reason) {
            // 拒绝时保持人工，不经过退出、回零、失能或自动重试。
            s.refusal = reason;
            s.requested_takeover = true;
            // 下一帧核对限速和手套运动，避免在交还被拒后继续追赶未完成的人工目标。
            s.reanchor = true;
            return step_takeover();
        };
        const bool handing_back = N == 22 && s.mode_initialized && s.mode_takeover;
        if (handing_back && (source_ns < s.manual_since || source_ns > cycle_start ||
                             (action_deadline_ns && cycle_start >= action_deadline_ns) ||
                             cycle_start - source_ns >= hand_timeout_ns))
            return reject("stale_action");
        require_fresh(source_ns, now_ns());
        const auto candidate = s.command_target(input);
        auto h = s.read_hand(true); auto g = s.read_glove(); auto pose = s.pose_for(g);
        if (s.guard_grasp() && s.has_hand_target) s.grasp.observe(h, s.last_hand_target);
        if (s.guard_grasp() && (handing_back || s.returning)) {
            if (handing_back) s.grasp.begin_return();
            const auto& anchor = handing_back ? s.last_hand_target : s.hand_anchor;
            if (auto reason = s.grasp.conflict(anchor, candidate, h.received_ns, s.options))
                return reject(reason);
        }
        if (!s.mode_initialized || s.mode_takeover) {
            s.enter_mode(false, h, g);
            if (s.returning) s.plan_return(candidate);
            h = s.read_hand(true); g = s.read_glove(); pose = s.pose_for(g);
        }
        bool fresh_inverse = !s.options.glove_output;
        if (s.inverse) {
            while (auto done = s.inverse->poll()) {
                if (done->request_id <= s.inverse_min_id || done->request_id <= s.inverse_consumed_id) continue;
                const auto now = now_ns();
                if (done->source_ns > h.received_ns || done->source_ns > now) throw std::runtime_error("inverse source timestamp invalid");
                s.inverse_consumed_id = done->request_id;
                if (now - done->source_ns >= timeout_ns) continue;
                if (!done->result.success) throw std::runtime_error("glove inverse failed: " + done->result.failure_reason);
                s.inverse_result = std::move(*done);
            }
            if (h.received_ns > s.inverse_submit_stamp) {
                HandState<N> source = h;
                if (s.options.inverse_follows_command && s.has_hand_target) source.position_rad = s.last_hand_target;
                s.inverse_last_id = s.inverse->submit(source, pose, h.received_ns);
                s.inverse_submit_stamp = h.received_ns;
            }
            auto now = now_ns();
            fresh_inverse = s.inverse_result && s.inverse_result->source_ns <= now &&
                now - s.inverse_result->source_ns < timeout_ns - inverse_margin_ns;
            if (!fresh_inverse) {
                if (!s.inverse_wait_start) s.inverse_wait_start = now;
                const auto wait_ns = now - s.inverse_wait_start;
                if (wait_ns >= 2'000'000'000ULL)
                    throw std::runtime_error("waiting for fresh glove inverse exceeded two seconds");
                // 仅在首次启动或连续断帧超过 150ms 时才重置 500ms S 曲线锚定；
                // 稳态跟踪中偶发 1~2 帧逆解稍晚不再放大成半秒冻结重插值。
                if (!s.glove_transition_start || wait_ns >= 150'000'000ULL) {
                    s.need_glove_anchor = true;
                }
            } else {
                const bool recovered_from_stale = (s.inverse_wait_start != 0);
                s.inverse_wait_start = 0;
                if (!s.need_glove_anchor && recovered_from_stale) {
                    const auto& solved_m = s.inverse_result->result.pose.motor_rad;
                    double max_gap = 0.0;
                    for (std::size_t i = 0; i < G; ++i)
                        max_gap = std::max(max_gap, std::abs(solved_m[i] - g.motor_rad[i]));
                    if (max_gap > 0.35) s.need_glove_anchor = true;
                }
                if (s.need_glove_anchor) {
                    g = s.read_glove(); pose = s.pose_for(g);
                    s.glove_anchor = g.motor_rad; s.glove_transition_start = now_ns(); s.need_glove_anchor = false;
                }
            }
        }
        auto now = now_ns();
        const bool wait_contact = s.guard_grasp() && s.returning && s.grasp.waiting_for_contact();
        const double alpha = s.hand_blend(now, fresh_inverse && s.inverse_was_fresh && !wait_contact);
        s.inverse_was_fresh = fresh_inverse;
        JointArray<N> target = fresh_inverse && !wait_contact ? blend(s.hand_anchor, candidate, alpha) :
            (s.has_hand_target ? s.last_hand_target : s.measured_hold(h));
        // 新计划可以与手动结束时的目标相距很远。限速从上一帧实发值开始，迟到的周期不补跳。
        bool limited = false;
        if (s.returning) {
            // 从上一次完成提交计时，避免驱动写入的耗时差异放大实际帧间速度。
            const double step = s.options.handover_max_velocity_rad_s *
                std::min(0.04, static_cast<double>(now - s.last_hand_submit_ns) * 1e-9);
            for (std::size_t i = 0; i < N; ++i) {
                const double delta = target[i] - s.last_hand_target[i];
                if (std::abs(delta) > step) {
                    target[i] = s.last_hand_target[i] + std::copysign(step, delta);
                    limited = true;
                }
            }
        }
        s.check_target(target);
        auto until = std::min({deadline(source_ns), deadline(h.received_ns), deadline(g.oldest_ns)});
        if (action_deadline_ns) until = std::min(until, action_deadline_ns);
        std::uint64_t glove_until = until;
        GloveVec<G> requested_glove{};
        if (s.inverse && fresh_inverse) {
            glove_until = std::min(glove_until, deadline(s.inverse_result->source_ns));
            const auto elapsed = now_ns() - s.glove_transition_start;
            double glove_alpha = smooth(elapsed, s.options.transition_ns);
            if (s.returning) glove_alpha = std::min(alpha, glove_alpha);
            requested_glove = blend(s.glove_anchor, s.inverse_result->result.pose.motor_rad, glove_alpha);
        }
        const auto completed = s.output_worker ? s.output_worker->poll() : std::nullopt;
        if (completed && completed->mode != GloveOutputMode::position)
            throw std::runtime_error("old glove output crossed mode barrier");
        require_deadline(until);
        if (s.inverse && fresh_inverse) require_deadline(glove_until);
        target = s.submit_position(target, until);
        const auto hand_submit = s.last_hand_submit_ns;
        if (s.inverse && fresh_inverse) {
            require_deadline(glove_until);
            const auto glove_source = std::min({source_ns, h.received_ns, g.oldest_ns, s.inverse_result->source_ns});
            s.output_worker->submit_position(requested_glove, glove_source, glove_until);
            s.glove_output_started = true;
        }
        const GloveVec<G> glove_target = completed ? completed->applied : GloveVec<G>{};
        const std::uint64_t glove_submit = completed ? completed->last_write_ns : 0;
        ControlTick<N, G> tick{h, g, target, glove_target, false, fresh_inverse, false, until};
        if (s.returning && !wait_contact && !limited && s.transition_elapsed >= s.transition_duration && fresh_inverse) {
            // 真机最后一级可能再次限速。只有实发目标到达后才让轨迹时钟恢复。
            s.returning = !std::equal(target.begin(), target.end(), candidate.begin(),
                [](double sent, double desired) { return std::abs(sent - desired) <= 1e-6; });
        }
        tick.handover_blending = s.returning;
        tick.protected_fingers = s.grasp.fingers();
        tick.glove_pose = pose;
        tick.force_commanded = false;
        tick.glove_output_source_ns = completed ? completed->source_ns : 0;
        tick.cycle_started_ns = cycle_start; tick.hand_submit_ns = hand_submit;
        tick.glove_submit_ns = glove_submit; tick.cycle_completed_ns = now_ns();
        return tick;
    } catch (...) { s.fail(std::current_exception()); }
}

template <std::size_t N, std::size_t G>
ControlTick<N, G> ControlSession<N, G>::step_direct_positions(const JointArray<N>& hand_target,
                                                              const GloveVec<G>& glove_target,
                                                              std::uint64_t source_ns) {
    auto& s = *impl_;
    try {
        if (!s.enabled || s.closed || s.fault || s.requested_takeover)
            throw std::runtime_error("session is not in position mode");
        const auto cycle_start = now_ns();
        require_fresh(source_ns, now_ns());
        auto target = s.command_target(hand_target);
        auto h = s.read_hand(true);
        auto g = s.read_glove();
        auto pose = s.pose_for(g);
        if (!s.mode_initialized || s.mode_takeover) {
            s.enter_mode(false, h, g);
            s.returning = false; // 显式双端位置/回零指令不属于恢复推理。
            h = s.read_hand(true);
            g = s.read_glove();
            pose = s.pose_for(g);
        }
        const auto cal = s.glove->calibration();
        GloveVec<G> clamped_glove{};
        for (std::size_t i = 0; i < G; ++i) {
            if (!std::isfinite(glove_target[i])) throw std::invalid_argument("non-finite glove home target");
            clamped_glove[i] = std::clamp(glove_target[i], cal[i].model_min_rad, cal[i].model_max_rad);
        }
        const auto completed = s.output_worker ? s.output_worker->poll() : std::nullopt;
        if (completed && completed->mode != GloveOutputMode::position)
            throw std::runtime_error("old glove output crossed mode barrier");
        const auto until = std::min({deadline(source_ns), deadline(h.received_ns), deadline(g.oldest_ns)});
        require_deadline(until);
        target = s.submit_position(target, until);
        const auto hand_submit = s.last_hand_submit_ns;
        if (s.output_worker) {
            require_deadline(until);
            s.output_worker->submit_position(clamped_glove, source_ns, until);
            s.glove_output_started = true;
        }
        const GloveVec<G> applied_glove = completed ? completed->applied : clamped_glove;
        const std::uint64_t glove_submit = completed ? completed->last_write_ns : 0;
        ControlTick<N, G> tick{h, g, target, applied_glove, false, true, false, until};
        tick.glove_pose = pose;
        tick.force_commanded = false;
        tick.glove_output_source_ns = completed ? completed->source_ns : source_ns;
        tick.cycle_started_ns = cycle_start;
        tick.hand_submit_ns = hand_submit;
        tick.glove_submit_ns = glove_submit;
        tick.cycle_completed_ns = now_ns();
        return tick;
    } catch (...) { s.fail(std::current_exception()); }
}

template <std::size_t N, std::size_t G>
ControlTick<N, G> ControlSession<N, G>::step_takeover() {
    auto& s = *impl_;
    try {
        if (!s.enabled || s.closed || s.fault || !s.requested_takeover) throw std::runtime_error("session is not in takeover mode");
        const auto cycle_start = now_ns();
        auto h = s.read_hand(true); auto g = s.read_glove(); auto pose = s.pose_for(g);
        const bool entering = !s.mode_initialized || !s.mode_takeover;
        if (entering) {
            s.enter_mode(true, h, g);
            h = s.read_hand(true); g = s.read_glove(); pose = s.pose_for(g);
            s.transition_clock = now_ns();
            s.takeover_has_raw = false;
        }
        // 人工姿态已稳定时保留最初的接管参考。否则重新求解时先验会变化，
        // 即使手套回到接管原位，灵巧手也可能无法回到原目标。
        if (s.reanchor && !entering && s.relative_mode &&
            s.relative.settled(g.motor_rad, s.last_hand_target, s.options.takeover_motor_deadband_rad))
            s.reanchor = false;
        if (entering || s.reanchor) {
            if (s.reanchor) {
                s.hand_anchor = s.last_hand_target;
                s.relative_mode = true;
                s.reanchor = false;
            }
            s.retarget->seed(s.options.zero_aligned_start && !s.relative_mode ? s.zero_reference : s.hand_anchor);
            if (s.relative_mode) {
                const auto raw = s.command_target(s.retarget->solve(pose.points_m));
                s.relative.begin(g.motor_rad, raw, s.hand_anchor);
            }
        }
        if (s.guard_grasp() && s.has_hand_target) s.grasp.observe(h, s.last_hand_target);
        if (s.jacobian) {
            if (auto completed = s.jacobian->poll(); completed && completed->source_ns >= s.manual_since)
                s.jacobian_result = std::move(*completed);
            if (g.oldest_ns > s.jac_submit_stamp) {
                s.jacobian->submit(pose, g.oldest_ns); s.jac_submit_stamp = g.oldest_ns;
            }
        }
        JointArray<N> target{};
        std::array<bool, N> saturated{};
        double zero_blend = 1.0;
        if (s.relative_mode) {
            target = s.relative.update(g.motor_rad, s.hand_anchor, s.lower, s.upper,
                s.options.takeover_motor_deadband_rad, [&] {
                    // 参考和新姿态使用同一先验，避免优化器热启动历史带来累积漂移。
                    s.retarget->seed(s.hand_anchor);
                    return s.command_target(s.retarget->solve(pose.points_m));
                });
        } else {
            const bool use_motor_motion = N == 20 && s.options.takeover_motor_deadband_rad > 0 &&
                s.options.takeover_offset_motion_rad > 0 && !s.options.zero_aligned_start;
            const bool hold_goal = use_motor_motion && s.takeover_has_raw && !s.takeover_input_moved(g);
            target = hold_goal ? s.takeover_goal : s.retarget->solve(pose.points_m);
            if (!s.options.zero_aligned_start) target = s.command_target(target);
            if (s.options.zero_aligned_start) {
                for (std::size_t i = 0; i < N; ++i) {
                    target[i] -= s.zero_reference[i];
                    saturated[i] = target[i] <= s.lower[i] || target[i] >= s.upper[i];
                    target[i] = std::clamp(target[i], s.lower[i], s.upper[i]);
                }
                zero_blend = s.hand_blend(now_ns(), true);
                target = blend(s.hand_anchor, target, zero_blend);
            } else if (N == 20 && !hold_goal && s.options.takeover_offset_motion_rad > 0) {
                const auto now = now_ns();
                const bool first_goal = !s.takeover_has_raw;
                if (first_goal) {
                    for (std::size_t i = 0; i < N; ++i) s.takeover_offset[i] = s.hand_anchor[i] - target[i];
                    s.takeover_has_raw = true;
                } else {
                    const double dt = now > s.takeover_offset_clock ? double(now - s.takeover_offset_clock) : 0.0;
                    const double time_decay = s.options.takeover_offset_tau_ns ?
                        std::exp(-dt / double(s.options.takeover_offset_tau_ns)) : 1.0;
                    for (std::size_t i = 0; i < N; ++i) {
                        const double delta = target[i] - s.takeover_last_raw[i];
                        const double motion = std::abs(delta);
                        const double next_offset = s.takeover_offset[i] *
                            time_decay * std::exp(-motion / s.options.takeover_offset_motion_rad);
                        if (use_motor_motion && delta * (next_offset - s.takeover_offset[i]) < 0)
                            s.takeover_offset[i] += std::copysign(
                                std::min(motion, std::abs(next_offset - s.takeover_offset[i])), -delta);
                        else
                            s.takeover_offset[i] = next_offset;
                    }
                }
                s.takeover_offset_clock = now;
                s.takeover_last_raw = target;
                for (std::size_t i = 0; i < N; ++i)
                    target[i] = std::clamp(target[i] + s.takeover_offset[i], s.lower[i], s.upper[i]);
                if (use_motor_motion) {
                    if (first_goal) target = s.hand_anchor;
                    s.takeover_goal = target;
                    s.takeover_last_motor = g.motor_rad;
                }
            } else if (!hold_goal) {
                target = blend(s.hand_anchor, target, s.hand_blend(now_ns(), true));
            }
        }
        s.check_target(target);
        const auto until = std::min(deadline(h.received_ns), deadline(g.oldest_ns));
        const auto completed = s.output_worker ? s.output_worker->poll() : std::nullopt;
        if (completed && completed->mode != GloveOutputMode::force)
            throw std::runtime_error("old glove output crossed mode barrier");
        require_deadline(until);
        target = s.submit_position(target, until);
        const auto hand_submit = s.last_hand_submit_ns;
        if (s.options.force_feedback) {
            require_deadline(until);
            auto effective_jacobian = s.jacobian_result;
            if (s.options.zero_aligned_start && !s.relative_mode && effective_jacobian) {
                for (std::size_t row = 0; row < N; ++row)
                    for (std::size_t col = 0; col < G; ++col)
                        effective_jacobian->jacobian[row * G + col] *= saturated[row] ? 0.0 : zero_blend;
            }
            s.output_worker->submit_force(target, h, g, pose, effective_jacobian, until);
        }
        const bool computed = completed && completed->force_computed;
        const FeedbackResult<N, G> feedback = computed ? completed->force : FeedbackResult<N, G>{};
        const GloveVec<G> actual = completed ? completed->applied : GloveVec<G>{};
        const std::uint64_t glove_submit = completed ? completed->last_write_ns : 0;
        ControlTick<N, G> tick{h, g, target, actual, true, true, computed && feedback.active, until};
        tick.handover_blocked = !s.refusal.empty();
        tick.handover_reason = s.refusal;
        tick.protected_fingers = s.grasp.fingers();
        tick.glove_pose = pose; tick.virtual_hand_nm = feedback.virtual_hand_nm; tick.contact = feedback.contact;
        tick.linear_force = s.options.linear_force_feedback;
        tick.load_fraction = feedback.load_fraction;
        tick.glove_projected_nm = feedback.projected_motor_nm;
        tick.glove_requested_nm = feedback.model_motor_nm;
        tick.driver_impedance = s.options.driver_impedance_feedback;
        if (completed) {
            tick.feedback_input_hand = completed->feedback_input_hand;
            tick.feedback_input_target = completed->feedback_input_target;
            tick.feedback_request_id = completed->request_id;
            tick.contact_evaluated_ns = completed->contact_evaluated_ns;
            tick.impedance_planned_ns = completed->impedance_planned_ns;
            tick.glove_feedforward_nm = completed->driver_impedance ?
                completed->impedance.command.feedforward_nm : completed->applied;
        }
        tick.feedback_hardness = s.options.feedback_hardness;
        if (completed && completed->driver_impedance) {
            tick.glove_impedance_observation = completed->impedance_observation;
            tick.glove_friction_nm = completed->impedance.friction_nm;
            tick.glove_driver_pd_nm = completed->impedance.pd_nm;
            tick.glove_driver_target_rad = completed->impedance.command.target_rad;
            tick.glove_driver_kp = completed->impedance.command.kp;
            tick.glove_driver_kd = completed->impedance.command.kd;
            tick.glove_driver_estimate_received_ns = completed->impedance.estimate_received_ns;
            tick.glove_driver_velocity_received_ns = completed->impedance.command.velocity_received_ns;
        } else if (completed) {
            tick.glove_driver_kd = feedback.model_motor_kd;
            tick.glove_friction_nm = feedback.model_friction_nm;
            tick.glove_driver_pd_nm = feedback.model_contact_nm;
        }
        tick.filtered_load = feedback.filtered_load;
        tick.contact_reflection_gain = feedback.reflection_gain;
        tick.hand_to_motor = feedback.hand_to_motor;
        tick.projection_load = feedback.projection_load;
        tick.projection_received_ns = feedback.projection_received_ns;
        tick.contact_phase = completed ? (computed ? feedback.phase : ContactPhase::waiting_geometry) :
                                         ContactPhase::not_configured;
        tick.force_commanded = completed.has_value();
        tick.glove_output_source_ns = completed ? completed->source_ns : 0;
        tick.jacobian_source_ns = completed ? completed->jacobian_source_ns : 0;
        tick.cycle_started_ns = cycle_start; tick.hand_submit_ns = hand_submit;
        tick.glove_submit_ns = glove_submit; tick.cycle_completed_ns = now_ns();
        return tick;
    } catch (...) { s.fail(std::current_exception()); }
}

template <std::size_t N, std::size_t G>
void ControlSession<N, G>::home_both_and_stop() {
    auto& s = *impl_;
    if (!s.connected || s.closed || s.fault) throw std::runtime_error("双端回零需要有效连接");
    // 本操作负责两端的最终卸力，异常退出不得再走普通停机时的单端回零。
    s.options.home_glove_on_stop = false;
    try {
        if (s.output_worker) {
            s.output_worker->close();
            s.output_worker.reset();
        }
        if (s.glove_output_started) s.glove->disable();
        const auto hand = s.read_hand(s.enabled);
        if (!s.enabled && std::any_of(hand.enabled.begin(), hand.enabled.end(), [](bool on){ return on; }))
            throw std::runtime_error("机械手已被外部使能，拒绝双端回零");
        const auto glove = s.read_glove();
        const auto cal = s.glove->calibration();
        for (std::size_t i = 0; i < G; ++i) {
            if (!std::isfinite(cal[i].zero_deg) || cal[i].model_min_rad > 0 || cal[i].model_max_rad < 0 ||
                std::abs(glove.raw_degrees[i] - cal[i].zero_deg) > 180.)
                throw std::runtime_error("手套零位或回零行程异常，拒绝双端回零");
        }
        if ((s.options.stop_requested && s.options.stop_requested->load()) ||
            (s.options.force_stop_requested && s.options.force_stop_requested->load()))
            throw std::runtime_error("双端回零已取消");
        if (!s.enabled) {
            s.hand_output_started = true;
            s.hand->enable_for_home(s.options.stop_requested);
        }
        s.glove_output_started = true;
        run_dual_home([&](const auto& cancel) {
            s.hand->servo_home(&cancel);
            // 设备 home 必须收到到位反馈才返回。立即失能，不等另一端耗尽看门狗期限。
            s.hand->disable();
            s.hand_output_started = false;
        }, [&](const auto& cancel) {
            s.glove->home_soft(2., .045, &cancel);
            if (!cancel) {
                const auto measured = s.read_glove();
                for (std::size_t i = 0; i < G; ++i)
                    if (std::abs(measured.motor_rad[i]) > .045)
                        throw std::runtime_error("手套回零未到位，电机 " + std::to_string(cal[i].raw_motor_id));
            }
            s.glove->disable();
            s.glove_output_started = false;
        }, s.options.stop_requested, s.options.force_stop_requested);
    } catch (...) { s.fail(std::current_exception()); }
    const auto errors = s.cleanup();
    if (!errors.empty()) throw std::runtime_error("双端回零卸力未确认：" + errors);
}

template <std::size_t N, std::size_t G>
void ControlSession<N, G>::stop_on_fault() {
    auto& s = *impl_;
    if (s.closed) return;
    s.fault = true;
    const auto errors = s.cleanup();
    if (!errors.empty()) throw std::runtime_error("故障停机异常：" + errors);
}

template <std::size_t N, std::size_t G>
void ControlSession<N, G>::stop() {
    auto& s = *impl_;
    if (s.closed) return;
    std::string pre_errors;
    if (!s.fault && s.connected && s.glove && s.options.home_glove_on_stop &&
        !(s.options.force_stop_requested && s.options.force_stop_requested->load()) &&
        std::isfinite(s.options.stop_home_duration_s) && s.options.stop_home_duration_s > 0.0) {
        if (s.output_worker) {
            try { s.output_worker->close(); }
            catch (...) { pre_errors = "手套输出故障：" + describe(std::current_exception()); }
            s.output_worker.reset();
        }
        // 先安全失能机械手再执行手套 2s 平滑回零，避免回零期间机械手超过 100ms 原始命令期限触发看门狗锁存。
        if (s.hand && s.hand_output_started) {
            try {
                s.hand->disable();
            } catch (...) {
                pre_errors += " 机械手失能未确认：" + describe(std::current_exception());
            }
            s.hand_output_started = false;
        }
        if (pre_errors.empty()) {
            try {
                s.glove_output_started = true;
                s.glove->home_soft(s.options.stop_home_duration_s, 0.045, s.options.force_stop_requested);
            } catch (...) { pre_errors = "手套回零未完成：" + describe(std::current_exception()); }
        }
    }
    const auto cleanup_errors = s.cleanup();
    std::string errors = pre_errors;
    if (!cleanup_errors.empty()) {
        if (!errors.empty()) errors += "; ";
        errors += cleanup_errors;
    }
    if (!errors.empty()) { s.fault = true; throw std::runtime_error("session shutdown: " + errors); }
}
template <std::size_t N, std::size_t G>
const HandDescriptor<N>& ControlSession<N, G>::descriptor() const {
    return impl_->hand->descriptor();
}
template class ControlSession<20, 12>;
template class ControlSession<20, 16>;
template class ControlSession<22, 12>;
template class ControlSession<22, 16>;
} // namespace motorhand::native
