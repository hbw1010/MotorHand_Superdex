#include "common/inverse_retarget.hpp"

#include "ve33_model.hpp"
#include "common/hand.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <nlopt.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>

namespace motorhand::native {
namespace {

constexpr double kJointBound = 2.65;
constexpr double kComputeBudgetSeconds = 0.070;
constexpr unsigned kMaxAttempts = 3;
constexpr double kRegularization = 1e-6;
constexpr double kMotorRoundoff = 1e-7;
constexpr double kJointRoundoff = 1e-6;
constexpr double kPinchOuterM = 0.045;
constexpr double kPinchInnerM = 0.012;
constexpr double kPinchRelWeight = 48.0;
constexpr double kPinchAbsSoften = 0.72;
// 16-DOF 外骨骼四指侧摆防干涉参数（motor[12..15] 正向朝拇指侧，相邻右指 - 左指 > 0 表示向内合拢干涉）。
constexpr double kMaxAdjacentConvergeRad = 0.02;
constexpr double kAdjacentSmoothEpsRad = 0.006;
constexpr double kAdjacentBarrierWeight = 0.45;
constexpr double kPinchAbdRegWeight = 0.030;
// 16-DOF 屈曲-侧摆耦合回零参数：手掌张开（mcp_flex <= 0.25 rad）时完全不限制侧摆；
// 随四指 MCP 屈曲加深（如握拳），自动将侧摆平滑收拢回 0°，保证四指在平行平面内卷曲、避免指尖斜向干涉。
constexpr double kFlexAbdStartRad = 0.25;
constexpr double kFlexAbdSmoothEpsRad = 0.05;
constexpr double kFlexAbdRegWeight = 0.055;
// 拇指末节朝向对齐权重：将 MotorHand J4 (thumb_ip) 末节方向与灵巧手拇指指腹方向对齐，让 J4 自然参与对指与握拳。
constexpr double kThumbDirWeight = 0.0055;

// 以指尖位置为核心的 21 点权重：降低与灵巧手存在固有结构差的 MCP 根部权重，突出 5 个指尖贴合度。
constexpr std::array<double, 21> kPointWeights = {
    1.0,                    // 0: wrist
    0.45, 0.90, 1.20, 3.80, // 1..4: thumb cmc, mcp, ip, tip
    0.45, 0.90, 1.20, 3.80, // 5..8: index mcp, pip, dip, tip
    0.45, 0.90, 1.20, 3.80, // 9..12: middle mcp, pip, dip, tip
    0.45, 0.90, 1.20, 3.80, // 13..16: ring mcp, pip, dip, tip
    0.45, 0.90, 1.20, 3.80, // 17..20: pinky mcp, pip, dip, tip
};

struct PinchConfig {
    std::array<double, 21> point_weights = kPointWeights;
    std::array<double, 4> pinch_s{};
    std::array<double, 4> rel_weights{};
    std::array<std::array<double, 3>, 4> rel_targets{};
    std::array<double, 3> thumb_dir_target{};
    bool has_thumb_dir = false;
};

PinchConfig compute_pinch_config(const Points& raw_target, const std::array<double, 21>& scales) noexcept {
    PinchConfig cfg{};
    const int th = 4 * 3;
    const int th_ip = 3 * 3;
    const double tdx = raw_target[th] - raw_target[th_ip];
    const double tdy = raw_target[th + 1] - raw_target[th_ip + 1];
    const double tdz = raw_target[th + 2] - raw_target[th_ip + 2];
    const double tnorm = std::sqrt(tdx * tdx + tdy * tdy + tdz * tdz);
    if (tnorm > 1e-6) {
        cfg.thumb_dir_target = {tdx / tnorm, tdy / tnorm, tdz / tnorm};
        cfg.has_thumb_dir = true;
    }
    double s_max = 0.0;
    for (int f = 0; f < 4; ++f) {
        const int fi = (8 + 4 * f) * 3;
        // 用拇指与目标指的平均缩放因子构造相对指尖目标，避免各指 segment_scaling 差异引入虚假对指间隙。
        const double mean_scale = 0.5 * (scales[4] + scales[8 + 4 * f]);
        const double inv_scale = mean_scale > 0.0 ? (1.0 / mean_scale) : 1.0;
        const double dx = (raw_target[fi] - raw_target[th]) * inv_scale;
        const double dy = (raw_target[fi + 1] - raw_target[th + 1]) * inv_scale;
        const double dz = (raw_target[fi + 2] - raw_target[th + 2]) * inv_scale;
        cfg.rel_targets[f] = {dx, dy, dz};
        const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double u = std::clamp((kPinchOuterM - dist) / (kPinchOuterM - kPinchInnerM), 0.0, 1.0);
        const double s = u * u * (3.0 - 2.0 * u);
        cfg.pinch_s[f] = s;
        cfg.rel_weights[f] = kPinchRelWeight * s;
        s_max = std::max(s_max, s);
        if (s > 0.0) {
            const double keep = 1.0 - kPinchAbsSoften * s;
            for (int j = 0; j < 4; ++j) cfg.point_weights[5 + 4 * f + j] *= keep;
        }
    }
    if (s_max > 0.0) {
        const double keep = 1.0 - kPinchAbsSoften * s_max;
        for (int j = 0; j < 4; ++j) cfg.point_weights[1 + j] *= keep;
    }
    return cfg;
}

template <typename T>
bool finite_array(const T& values) {
    for (double value : values) {
        if (!std::isfinite(value)) return false;
    }
    return true;
}

template <std::size_t G>
bool finite_pose(const GlovePoseT<G>& pose) {
    return finite_array(pose.joint_rad) && finite_array(pose.motor_rad) &&
           finite_array(pose.tree_rad) && finite_array(pose.points_m) &&
           finite_array(pose.point_jacobian) && finite_array(pose.motor_jacobian) &&
           std::isfinite(pose.max_gap_m);
}

template <std::size_t G>
struct EvaluationT {
    static constexpr unsigned kJoints = static_cast<unsigned>(G);
    static constexpr unsigned kConstraints = 2 * kJoints;
    using Bounds = std::array<std::array<double, 2>, G>;

    GloveModelT<G>& model;
    const Points& target;
    const GloveVec<G>& anchor;
    const Bounds& motor_bounds;
    PinchConfig pinch{};
    GlovePoseT<G> seed;
    GlovePoseT<G> pose{};
    GloveVec<G> last_q{};
    bool cached = false;
    bool valid = false;
    int evaluations = 0;
    std::array<char, 256> last_error{};

    bool evaluate(const double* q) noexcept {
        if (cached && std::equal(last_q.begin(), last_q.end(), q)) return valid;
        std::copy_n(q, kJoints, last_q.begin());
        cached = true;
        valid = false;
        ++evaluations;
        if (!finite_array(last_q)) {
            std::snprintf(last_error.data(), last_error.size(), "non-finite optimizer joint candidate");
            return false;
        }
        try {
            GlovePoseT<G> candidate = model.evaluate_joints(last_q, &seed);
            if (!finite_pose<G>(candidate)) {
                std::snprintf(last_error.data(), last_error.size(), "non-finite CAD candidate or derivatives");
                return false;
            }
            pose = candidate;
            seed = candidate;
            valid = true;
        } catch (const std::exception& error) {
            std::snprintf(last_error.data(), last_error.size(), "%s", error.what());
        } catch (...) {
            std::snprintf(last_error.data(), last_error.size(), "unknown CAD exception");
        }
        return valid;
    }
};

template <std::size_t G>
double objective_t(unsigned, const double* q, double* gradient, void* data) noexcept {
    constexpr unsigned kJoints = static_cast<unsigned>(G);
    auto& eval = *static_cast<EvaluationT<G>*>(data);
    if (!eval.evaluate(q)) {
        if (gradient) std::fill_n(gradient, kJoints, 0.0);
        return 1e30;
    }
    double sum = 0.0;
    if (gradient) std::fill_n(gradient, kJoints, 0.0);
    for (unsigned point = 0; point < 21; ++point) {
        const double w = eval.pinch.point_weights[point];
        for (unsigned axis = 0; axis < 3; ++axis) {
            const unsigned row = point * 3 + axis;
            const double residual = eval.pose.points_m[row] - eval.target[row];
            sum += w * residual * residual;
            if (gradient) {
                const double scale = 1000.0 * w * residual;
                for (unsigned col = 0; col < kJoints; ++col) {
                    gradient[col] += scale * eval.pose.point_jacobian[row * kJoints + col];
                }
            }
        }
    }
    // 动态对指相对向量闭合项：当目标 Wuji 拇指与某指指尖接近时，优先消除两指尖相对 gap。
    constexpr unsigned kThumbTip = 4;
    for (unsigned f = 0; f < 4; ++f) {
        const double w_rel = eval.pinch.rel_weights[f];
        if (w_rel <= 0.0) continue;
        const unsigned finger_tip = 8 + 4 * f;
        for (unsigned axis = 0; axis < 3; ++axis) {
            const unsigned row_th = kThumbTip * 3 + axis;
            const unsigned row_fn = finger_tip * 3 + axis;
            const double rel_pose = eval.pose.points_m[row_fn] - eval.pose.points_m[row_th];
            const double rel_tgt = eval.pinch.rel_targets[f][axis];
            const double diff = rel_pose - rel_tgt;
            sum += w_rel * diff * diff;
            if (gradient) {
                const double scale = 1000.0 * w_rel * diff;
                for (unsigned col = 0; col < kJoints; ++col) {
                    const double djac = eval.pose.point_jacobian[row_fn * kJoints + col] -
                                        eval.pose.point_jacobian[row_th * kJoints + col];
                    gradient[col] += scale * djac;
                }
            }
        }
    }
    // 拇指末节单位方向对齐项：利用 site[4]-site[3] 的精确解析雅可比激活 J4 (thumb_ip)。
    if (eval.pinch.has_thumb_dir && kThumbDirWeight > 0.0) {
        const double vx = eval.pose.points_m[12] - eval.pose.points_m[9];
        const double vy = eval.pose.points_m[13] - eval.pose.points_m[10];
        const double vz = eval.pose.points_m[14] - eval.pose.points_m[11];
        const double norm = std::sqrt(vx * vx + vy * vy + vz * vz);
        if (norm > 1e-6) {
            const double inv_norm = 1.0 / norm;
            const double ux = vx * inv_norm, uy = vy * inv_norm, uz = vz * inv_norm;
            const double dx = ux - eval.pinch.thumb_dir_target[0];
            const double dy = uy - eval.pinch.thumb_dir_target[1];
            const double dz = uz - eval.pinch.thumb_dir_target[2];
            sum += kThumbDirWeight * (dx * dx + dy * dy + dz * dz);
            if (gradient) {
                const double dot_du = dx * ux + dy * uy + dz * uz;
                const double gx = (dx - dot_du * ux) * inv_norm;
                const double gy = (dy - dot_du * uy) * inv_norm;
                const double gz = (dz - dot_du * uz) * inv_norm;
                const double scale = 1000.0 * kThumbDirWeight;
                for (unsigned col = 0; col < kJoints; ++col) {
                    const double jx = eval.pose.point_jacobian[12 * kJoints + col] - eval.pose.point_jacobian[9 * kJoints + col];
                    const double jy = eval.pose.point_jacobian[13 * kJoints + col] - eval.pose.point_jacobian[10 * kJoints + col];
                    const double jz = eval.pose.point_jacobian[14 * kJoints + col] - eval.pose.point_jacobian[11 * kJoints + col];
                    gradient[col] += scale * (gx * jx + gy * jy + gz * jz);
                }
            }
        }
    }
    if constexpr (G == 16) {
        // 16-DOF 外骨骼四指侧摆防干涉：
        // 1) 相邻手指不得向彼此大幅合拢（motor[13]-motor[12] 等 > kMaxAdjacentConvergeRad 时平滑加罚）；
        // 2) 对指激活时抑制大幅度手指侧摆，优先依靠拇指对掌与手指屈曲贴合指尖，避免手套自身连杆打架。
        for (unsigned p = 0; p < 3; ++p) {
            const unsigned m_left = 12 + p;
            const unsigned m_right = 13 + p;
            const double raw = eval.pose.motor_rad[m_right] - eval.pose.motor_rad[m_left] - kMaxAdjacentConvergeRad;
            // C∞ 光滑正部函数，避免 SLSQP 在 overlap=0 处因二阶导突变产生振荡导致 maxeval 不收敛。
            const double hypot = std::sqrt(raw * raw + kAdjacentSmoothEpsRad * kAdjacentSmoothEpsRad);
            const double overlap = 0.5 * (raw + hypot);
            if (overlap > 1e-7) {
                sum += kAdjacentBarrierWeight * overlap * overlap;
                if (gradient) {
                    const double doverlap_draw = 0.5 * (1.0 + raw / hypot);
                    const double scale = 1000.0 * kAdjacentBarrierWeight * overlap * doverlap_draw;
                    for (unsigned col = 0; col < kJoints; ++col) {
                        const double djac = eval.pose.motor_jacobian[m_right * kJoints + col] -
                                            eval.pose.motor_jacobian[m_left * kJoints + col];
                        gradient[col] += scale * djac;
                    }
                }
            }
        }
        for (unsigned f = 0; f < 4; ++f) {
            const double w_abd = kPinchAbdRegWeight * eval.pinch.pinch_s[f];
            if (w_abd <= 0.0) continue;
            const unsigned m_abd = 12 + f;
            const double val = eval.pose.motor_rad[m_abd];
            sum += w_abd * val * val;
            if (gradient) {
                const double scale = 1000.0 * w_abd * val;
                for (unsigned col = 0; col < kJoints; ++col) {
                    gradient[col] += scale * eval.pose.motor_jacobian[m_abd * kJoints + col];
                }
            }
        }
        // 屈曲-侧摆耦合回零项：仅在手指屈曲超过 kFlexAbdStartRad 时生效，握拳时自动收拢侧摆至 0°。
        for (unsigned f = 0; f < 4; ++f) {
            const unsigned m_mcp = 4 + 2 * f;
            const unsigned m_abd = 12 + f;
            const double raw = eval.pose.motor_rad[m_mcp] - kFlexAbdStartRad;
            const double hypot = std::sqrt(raw * raw + kFlexAbdSmoothEpsRad * kFlexAbdSmoothEpsRad);
            const double curl = 0.5 * (raw + hypot);
            if (curl > 1e-6) {
                const double abd = eval.pose.motor_rad[m_abd];
                const double prod = curl * abd;
                sum += kFlexAbdRegWeight * prod * prod;
                if (gradient) {
                    const double dcurl_dmcp = 0.5 * (1.0 + raw / hypot);
                    const double scale = 1000.0 * kFlexAbdRegWeight * prod;
                    for (unsigned col = 0; col < kJoints; ++col) {
                        const double dprod = dcurl_dmcp * eval.pose.motor_jacobian[m_mcp * kJoints + col] * abd +
                                             curl * eval.pose.motor_jacobian[m_abd * kJoints + col];
                        gradient[col] += scale * dprod;
                    }
                }
            }
        }
    }
    for (unsigned col = 0; col < kJoints; ++col) {
        const double delta = q[col] - eval.anchor[col];
        sum += kRegularization * delta * delta;
        if (gradient) gradient[col] += 1000.0 * kRegularization * delta;
    }
    return 500.0 * sum;
}

template <std::size_t G>
void constraints_t(unsigned, double* result, unsigned, const double* q,
                   double* gradient, void* data) noexcept {
    constexpr unsigned kJoints = static_cast<unsigned>(G);
    constexpr unsigned kConstraints = 2 * kJoints;
    auto& eval = *static_cast<EvaluationT<G>*>(data);
    if (!eval.evaluate(q)) {
        std::fill_n(result, kConstraints, 10.0);
        if (gradient) std::fill_n(gradient, kConstraints * kJoints, 0.0);
        return;
    }
    for (unsigned motor = 0; motor < kJoints; ++motor) {
        const double value = eval.pose.motor_rad[motor];
        const double roundoff = 64.0 * std::numeric_limits<double>::epsilon() *
            std::max({1.0, std::abs(value), std::abs(eval.motor_bounds[motor][0]),
                      std::abs(eval.motor_bounds[motor][1])});
        const auto clean = [roundoff](double residual) {
            return std::abs(residual) <= roundoff ? 0.0 : residual;
        };
        result[motor] = clean(eval.motor_bounds[motor][0] - value);
        result[kJoints + motor] = clean(value - eval.motor_bounds[motor][1]);
        if (gradient) {
            for (unsigned col = 0; col < kJoints; ++col) {
                const double derivative = eval.pose.motor_jacobian[motor * kJoints + col];
                gradient[motor * kJoints + col] = -derivative;
                gradient[(kJoints + motor) * kJoints + col] = derivative;
            }
        }
    }
}

template <std::size_t G>
bool inside_bounds_t(const GlovePoseT<G>& pose, const std::array<std::array<double, 2>, G>& motors) {
    for (std::size_t i = 0; i < G; ++i) {
        if (std::abs(pose.joint_rad[i]) > kJointBound ||
            pose.motor_rad[i] < motors[i][0] || pose.motor_rad[i] > motors[i][1]) return false;
    }
    return true;
}

template <std::size_t G>
void kkt_residual_t(EvaluationT<G>& eval, const GloveVec<G>& q, const GloveVec<G>& lower,
                    const GloveVec<G>& upper, double& stationarity, double& complementarity) {
    constexpr unsigned kJoints = static_cast<unsigned>(G);
    using Vector = Eigen::Matrix<double, G, 1>;
    constexpr double active_slack = 1e-8;
    std::array<Vector, 4 * G> columns;
    std::array<double, 4 * G> slacks{};
    std::array<double, 4 * G> multipliers{};
    unsigned count = 0;
    auto add = [&](const Vector& direction, double slack) {
        if (slack >= 0.0 && slack <= active_slack && direction.squaredNorm() > 1e-24) {
            columns[count] = direction;
            slacks[count++] = slack;
        }
    };
    for (unsigned i = 0; i < kJoints; ++i) {
        Vector axis = Vector::Zero();
        axis[i] = 1.0;
        add(-axis, q[i] - lower[i]);
        add(axis, upper[i] - q[i]);
        Vector motor;
        for (unsigned j = 0; j < kJoints; ++j)
            motor[j] = eval.pose.motor_jacobian[i * kJoints + j];
        add(-motor, eval.pose.motor_rad[i] - eval.motor_bounds[i][0]);
        add(motor, eval.motor_bounds[i][1] - eval.pose.motor_rad[i]);
    }
    GloveVec<G> gradient{};
    objective_t<G>(kJoints, q.data(), gradient.data(), &eval);
    if (!finite_array(gradient)) return;
    Vector residual = Eigen::Map<const Vector>(gradient.data());
    for (unsigned sweep = 0; sweep < 400; ++sweep) {
        double largest_change = 0.0;
        for (unsigned i = 0; i < count; ++i) {
            const double updated = std::max(0.0, multipliers[i] -
                columns[i].dot(residual) / columns[i].squaredNorm());
            const double change = updated - multipliers[i];
            residual += change * columns[i];
            multipliers[i] = updated;
            largest_change = std::max(largest_change, std::abs(change));
        }
        if (largest_change < 1e-14) break;
    }
    if (!residual.allFinite()) return;
    stationarity = residual.cwiseAbs().maxCoeff();
    complementarity = 0.0;
    for (unsigned i = 0; i < count; ++i)
        complementarity = std::max(complementarity, multipliers[i] * slacks[i]);
}

}  // namespace

template <std::size_t N, std::size_t G>
struct CommonInverseRetarget<N, G>::Optimizer {
    nlopt_opt value = nlopt_create(NLOPT_LD_SLSQP, static_cast<unsigned>(G));
    ~Optimizer() { if (value) nlopt_destroy(value); }
};

template <std::size_t N, std::size_t G>
CommonInverseRetarget<N, G>::CommonInverseRetarget(GloveModelT<G>& glove, HandModel<N>& hand,
                                                   std::array<std::array<double, 2>, G> motor_bounds, bool scale_aware)
    : optimizer_(std::make_unique<Optimizer>()), glove_(glove), hand_(hand), motor_bounds_(motor_bounds) {
    scales_.fill(1.0);
    if (scale_aware) scales_ = hand_.task_scales();
    for (double scale : scales_)
        if (!std::isfinite(scale) || scale <= 0) throw std::invalid_argument("retarget task scale must be positive");
    for (const auto& bounds : motor_bounds_) {
        if (!std::isfinite(bounds[0]) || !std::isfinite(bounds[1]) || bounds[0] >= bounds[1]) {
            throw std::invalid_argument("motor bounds must be finite and strictly ordered");
        }
    }
}

template <std::size_t N, std::size_t G>
CommonInverseRetarget<N, G>::~CommonInverseRetarget() = default;

template <std::size_t N, std::size_t G>
InverseResultT<G> CommonInverseRetarget<N, G>::solve(const JointArray<N>& actual_hand,
                                                     const GlovePoseT<G>& measured_seed) {
    constexpr unsigned kJoints = static_cast<unsigned>(G);
    constexpr unsigned kConstraints = 2 * kJoints;
    using Bounds = std::array<std::array<double, 2>, G>;

    const auto started = std::chrono::steady_clock::now();
    InverseResultT<G> result;
    result.pose = measured_seed;
    result.task_error_max_mm = std::numeric_limits<double>::infinity();
    result.task_error_rms_mm = std::numeric_limits<double>::infinity();
    auto fail = [&](std::string reason) {
        result.failure_reason = std::move(reason);
        return result;
    };
    if (!finite_array(actual_hand)) return fail("non-finite hand feedback");
    if (!finite_pose<G>(measured_seed)) return fail("non-finite measured glove pose or derivatives");

    try {
        const Points raw_target = hand_.hand_points(actual_hand);
        Points target = raw_target;
        for (int point = 0; point < 21; ++point)
            for (int axis = 0; axis < 3; ++axis) target[3 * point + axis] /= scales_[point];
        if (!finite_array(target)) return fail("hand forward kinematics produced non-finite points");
        const GlovePoseT<G>& initial = has_warm_pose_ ? warm_pose_ : measured_seed;
        const Bounds active = glove_.active_joint_bounds(initial);
        GloveVec<G> lower{}, upper{}, q{};
        for (unsigned i = 0; i < kJoints; ++i) {
            if (std::isnan(active[i][0]) || std::isnan(active[i][1]))
                return fail("non-finite active CAD bound at joint " + std::to_string(i));
            lower[i] = std::max(-kJointBound, active[i][0]);
            upper[i] = std::min(kJointBound, active[i][1]);
            if (!(lower[i] < upper[i]))
                return fail("empty active CAD/joint bound intersection at joint " + std::to_string(i));
            q[i] = std::clamp(initial.joint_rad[i], lower[i], upper[i]);
        }
        const PinchConfig pinch_cfg = compute_pinch_config(raw_target, scales_);
        EvaluationT<G> eval{glove_, target, measured_seed.joint_rad, motor_bounds_, pinch_cfg, initial};
        if (std::equal(q.begin(), q.end(), initial.joint_rad.begin())) {
            eval.last_q = q;
            eval.pose = initial;
            eval.cached = true;
            eval.valid = true;
        }

        if (has_warm_pose_ && eval.valid) {
            using Matrix = Eigen::Matrix<double, 63, G, Eigen::RowMajor>;
            using Vector = Eigen::Matrix<double, G, 1>;
            const Eigen::Map<const Matrix> jac(warm_pose_.point_jacobian.data());
            const Eigen::Map<const Eigen::Matrix<double, 63, 1>> now(target.data());
            const Eigen::Map<const Eigen::Matrix<double, 63, 1>> before(warm_target_.data());
            const Eigen::Map<const Vector> anchor(measured_seed.joint_rad.data());
            const Eigen::Map<const Vector> old_anchor(warm_anchor_.data());
            Eigen::Matrix<double, 63, 1> row_w;
            for (unsigned point = 0; point < 21; ++point) {
                for (unsigned axis = 0; axis < 3; ++axis) row_w[point * 3 + axis] = pinch_cfg.point_weights[point];
            }
            const Eigen::Matrix<double, 63, 1> delta_t = now - before;
            Eigen::Matrix<double, G, G> normal = jac.transpose() * row_w.asDiagonal() * jac;
            Vector rhs = jac.transpose() * (row_w.cwiseProduct(delta_t)) + kRegularization * (anchor - old_anchor);
            for (unsigned f = 0; f < 4; ++f) {
                const double w_rel = pinch_cfg.rel_weights[f];
                if (w_rel <= 0.0) continue;
                const unsigned row_th = 4 * 3;
                const unsigned row_fn = (8 + 4 * f) * 3;
                const Eigen::Matrix<double, 3, G> djac = jac.template block<3, G>(row_fn, 0) - jac.template block<3, G>(row_th, 0);
                const Eigen::Vector3d drel = delta_t.template segment<3>(row_fn) - delta_t.template segment<3>(row_th);
                normal.noalias() += w_rel * (djac.transpose() * djac);
                rhs.noalias() += w_rel * (djac.transpose() * drel);
            }
            normal.diagonal().array() += kRegularization;
            const Vector step = normal.ldlt().solve(rhs);
            if (step.allFinite()) {
                GloveVec<G> predicted = q;
                const double scale = std::max(1.0, step.cwiseAbs().maxCoeff() / 0.10);
                for (unsigned i = 0; i < kJoints; ++i)
                    predicted[i] = std::clamp(q[i] + step[i] / scale, lower[i], upper[i]);
                if (predicted != q && eval.evaluate(predicted.data()) &&
                    inside_bounds_t<G>(eval.pose, motor_bounds_)) {
                    q = predicted;
                } else {
                    eval.seed = initial;
                    eval.pose = initial;
                    eval.last_q = q;
                    eval.cached = true;
                    eval.valid = true;
                }
            }
        }

        nlopt_opt opt = optimizer_->value;
        if (!opt) return fail("could not create NLopt SLSQP optimizer");
        std::array<double, kConstraints> tolerance{};
        // 给 SLSQP 不等式约束微小数值容差，避免多轴同时贴近 0.0 下限位时在 1e-16 舍入处触发 ROUNDOFF_LIMITED；
        // 求解结束后仍按 motor_bounds_ 做严格投影，保证输出绝对不越界。
        tolerance.fill(1e-9);
        nlopt_result setup = nlopt_remove_inequality_constraints(opt);
        if (setup >= 0) setup = nlopt_set_lower_bounds(opt, lower.data());
        if (setup >= 0) setup = nlopt_set_upper_bounds(opt, upper.data());
        if (setup >= 0) setup = nlopt_set_min_objective(opt, objective_t<G>, &eval);
        if (setup >= 0) setup = nlopt_add_inequality_mconstraint(opt, kConstraints, constraints_t<G>, &eval, tolerance.data());
        // 2e-5 目标容差 + 2e-4 rad 步长容差（对齐 Encos 16-bit MIT 量化步进 1.5e-4 rad），消除握拳并发运动时无意义的微米级过拟合迭代。
        if (setup >= 0) setup = nlopt_set_ftol_abs(opt, 2e-5);
        if (setup >= 0) setup = nlopt_set_xtol_abs1(opt, 2e-4);
        if (setup >= 0) setup = nlopt_set_maxeval(opt, 120);
        if (setup < 0) {
            result.optimizer_status = static_cast<int>(setup);
            return fail("NLopt setup failed, status " + std::to_string(setup));
        }
        double minimum = 0.0;
        nlopt_result status = NLOPT_FAILURE;
        bool valid = false;
        bool converged = false;
        std::string retry_stop;
        double previous_feasible_objective = std::numeric_limits<double>::infinity();
        for (unsigned attempt = 0; attempt < kMaxAttempts; ++attempt) {
            const double elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - started).count();
            const double remaining = kComputeBudgetSeconds - elapsed;
            if (remaining <= 0.0) {
                retry_stop = "internal compute budget exhausted";
                break;
            }
            const nlopt_result time_setup = nlopt_set_maxtime(opt, remaining);
            if (time_setup < 0) {
                status = time_setup;
                retry_stop = "setting optimizer compute budget failed";
                break;
            }
            status = nlopt_optimize(opt, q.data(), &minimum);
            result.attempt_status[attempt] = static_cast<int>(status);
            ++result.optimizer_attempts;
            result.optimizer_status = static_cast<int>(status);
            converged = status == NLOPT_SUCCESS || status == NLOPT_STOPVAL_REACHED ||
                        status == NLOPT_FTOL_REACHED || status == NLOPT_XTOL_REACHED;
            valid = eval.evaluate(q.data());
            result.iterations = eval.evaluations;
            if (converged || (status != NLOPT_ROUNDOFF_LIMITED && status != NLOPT_MAXEVAL_REACHED))
                break;
            if (!valid || !std::isfinite(minimum)) {
                retry_stop = "restart candidate is not a finite CAD solution";
                break;
            }

            GlovePoseT<G> candidate = eval.pose;
            GloveVec<G> clamped_q = candidate.joint_rad;
            bool project_joint = false;
            bool feasible = true;
            for (unsigned i = 0; i < kJoints; ++i) {
                const double cq = std::clamp(clamped_q[i], lower[i], upper[i]);
                if (std::abs(cq - clamped_q[i]) > kJointRoundoff) feasible = false;
                if (cq != clamped_q[i]) { clamped_q[i] = cq; project_joint = true; }
            }
            if (feasible && project_joint) {
                candidate = glove_.evaluate_joints(clamped_q, &candidate);
                if (!finite_pose<G>(candidate)) feasible = false;
            }
            GloveVec<G> bounded = candidate.motor_rad;
            bool project = false;
            if (feasible) {
                for (unsigned i = 0; i < kJoints; ++i) {
                    bounded[i] = std::clamp(bounded[i], motor_bounds_[i][0], motor_bounds_[i][1]);
                    const double excess = std::abs(bounded[i] - candidate.motor_rad[i]);
                    if (excess > kMotorRoundoff) feasible = false;
                    project = project || excess > 0.0;
                }
            }
            if (!feasible) {
                retry_stop = "restart candidate violates joint or motor limits";
                break;
            }
            if (project) candidate = glove_.evaluate_motors(bounded, &candidate);
            if (!finite_pose<G>(candidate) || !inside_bounds_t<G>(candidate, motor_bounds_)) {
                retry_stop = "restart projection produced invalid or out-of-limit CAD pose";
                break;
            }
            for (unsigned i = 0; i < kJoints; ++i) {
                if (candidate.joint_rad[i] < lower[i] || candidate.joint_rad[i] > upper[i])
                    feasible = false;
            }
            if (!feasible) {
                retry_stop = "restart projection violates active joint bounds";
                break;
            }
            q = candidate.joint_rad;
            eval.seed = candidate;
            eval.pose = candidate;
            eval.last_q = q;
            eval.cached = true;
            eval.valid = true;
            const double feasible_objective = objective_t<G>(kJoints, q.data(), nullptr, &eval);
            if (!std::isfinite(feasible_objective)) {
                retry_stop = "non-finite objective at feasible restart candidate";
                break;
            }
            if (std::isfinite(previous_feasible_objective))
                result.objective_change = std::abs(feasible_objective - previous_feasible_objective);
            previous_feasible_objective = feasible_objective;
            if ((status == NLOPT_ROUNDOFF_LIMITED || status == NLOPT_MAXEVAL_REACHED) &&
                std::isfinite(result.objective_change)) {
                kkt_residual_t<G>(eval, q, lower, upper, result.kkt_stationarity,
                                  result.kkt_complementarity);
                if (result.objective_change <= 1e-5 && result.kkt_stationarity <= 5e-4 &&
                    result.kkt_complementarity <= 1e-8) {
                    result.kkt_converged = true;
                    converged = true;
                    minimum = feasible_objective;
                    break;
                }
            }
            if (attempt + 1 == kMaxAttempts) {
                retry_stop = "restart limit reached";
                break;
            }
        }
        result.optimizer_status = static_cast<int>(status);
        if (!converged || !valid || !std::isfinite(minimum)) {
            std::string reason = "NLopt status " + std::to_string(status);
            if (!converged) reason += " (not converged)";
            if (!valid) reason += "; final CAD candidate invalid";
            if (!std::isfinite(minimum)) reason += "; non-finite objective";
            if (!retry_stop.empty()) reason += "; " + retry_stop;
            if (std::isfinite(result.objective_change))
                reason += "; objective_change=" + std::to_string(result.objective_change) +
                          "; stationarity=" + std::to_string(result.kkt_stationarity) +
                          "; complementarity=" + std::to_string(result.kkt_complementarity);
            if (eval.last_error[0]) reason += "; last CAD error: " + std::string(eval.last_error.data());
            if (const char* message = nlopt_get_errmsg(opt)) reason += "; " + std::string(message);
            return fail(std::move(reason));
        }

        GlovePoseT<G> solved = eval.pose;
        GloveVec<G> clamped_q = solved.joint_rad;
        bool project_joint = false;
        for (unsigned i = 0; i < kJoints; ++i) {
            const double cq = std::clamp(clamped_q[i], lower[i], upper[i]);
            if (std::abs(cq - clamped_q[i]) > kJointRoundoff)
                return fail("solution outside active joint bounds at joint " + std::to_string(i));
            if (cq != clamped_q[i]) { clamped_q[i] = cq; project_joint = true; }
        }
        if (project_joint) {
            solved = glove_.evaluate_joints(clamped_q, &solved);
            if (!finite_pose<G>(solved)) return fail("projected joint CAD pose or derivatives are non-finite");
        }
        GloveVec<G> bounded = solved.motor_rad;
        bool project = false;
        for (unsigned i = 0; i < kJoints; ++i) {
            bounded[i] = std::clamp(bounded[i], motor_bounds_[i][0], motor_bounds_[i][1]);
            const double excess = std::abs(bounded[i] - solved.motor_rad[i]);
            if (excess > kMotorRoundoff)
                return fail("motor " + std::to_string(i) + " exceeds soft limit by " +
                            std::to_string(excess) + " rad");
            project = project || excess > 0.0;
        }
        if (project) solved = glove_.evaluate_motors(bounded, &solved);
        if (!finite_pose<G>(solved)) return fail("projected CAD pose or derivatives are non-finite");
        if (!inside_bounds_t<G>(solved, motor_bounds_))
            return fail("projected CAD pose violates joint or motor limits");

        double max_squared = 0.0;
        double sum_squared = 0.0;
        for (unsigned point = 0; point < 21; ++point) {
            double squared = 0.0;
            for (unsigned axis = 0; axis < 3; ++axis) {
                const double d = solved.points_m[point * 3 + axis] - target[point * 3 + axis];
                squared += d * d;
            }
            max_squared = std::max(max_squared, squared);
            sum_squared += squared;
        }
        result.task_error_max_mm = 1000.0 * std::sqrt(max_squared);
        result.task_error_rms_mm = 1000.0 * std::sqrt(sum_squared / 21.0);
        if (!std::isfinite(result.task_error_max_mm) || !std::isfinite(result.task_error_rms_mm))
            return fail("non-finite final task error");
        if (std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count()
            > kComputeBudgetSeconds)
            return fail("internal compute budget exhausted before result publication");
        result.pose = solved;
        result.success = true;
        warm_pose_ = solved;
        warm_target_ = target;
        warm_anchor_ = measured_seed.joint_rad;
        has_warm_pose_ = true;
    } catch (const std::exception& error) {
        return fail(std::string("inverse retarget exception: ") + error.what());
    } catch (...) {
        return fail("unknown inverse retarget exception");
    }
    return result;
}

template class CommonInverseRetarget<20, 12>;
template class CommonInverseRetarget<20, 16>;
template class CommonInverseRetarget<22, 12>;
template class CommonInverseRetarget<22, 16>;
}  // namespace motorhand::native
