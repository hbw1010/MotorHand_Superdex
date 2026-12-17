#include "wuji_retarget.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nlopt.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace motorhand::native {
namespace {
using V3 = Eigen::Vector3d;
using V20 = Eigen::Matrix<double, 20, 1>;
using J3 = Eigen::Matrix<double, 3, 20>;
using J6 = Eigen::Matrix<double, 6, 20>;
constexpr double eps = 1e-8;
constexpr std::array<const char*, 5> fingers = {"thumb", "index", "middle", "ring", "pinky"};

template <typename T>
T option(const YAML::Node& node, const char* key, T fallback) {
    return node && node[key] ? node[key].as<T>() : fallback;
}

double huber(double d, double delta) {
    return d <= delta ? 0.5 * d * d : delta * (d - 0.5 * delta);
}

double huber_grad(double d, double delta) { return std::min(d, delta); }

std::string expand(std::string pattern, const std::string& finger) {
    std::size_t pos = 0;
    while ((pos = pattern.find("{finger}", pos)) != std::string::npos) {
        pattern.replace(pos, 8, finger);
        pos += finger.size();
    }
    return pattern;
}

struct NloptDeleter { void operator()(nlopt_opt_s* p) const { if (p) nlopt_destroy(p); } };
using Opt = std::unique_ptr<nlopt_opt_s, NloptDeleter>;
void check(nlopt_result result, const char* operation) {
    if (result < 0) throw std::runtime_error(std::string("NLopt ") + operation + " failed: " + std::to_string(result));
}
}  // namespace

struct WujiRetarget::Impl {
    pinocchio::Model model;
    std::unique_ptr<pinocchio::Data> data;
    Opt opt;
    std::array<int, 20> semantic{};
    std::array<std::string, 20> semantic_names{};
    Vec20 semantic_lower{}, semantic_upper{};
    pinocchio::FrameIndex wrist{};
    std::array<pinocchio::FrameIndex, 5> tip{}, pip{}, dip{}, link1{};
    std::array<int, 5> pip_q{}, dip_q{};
    std::array<double, 20> lower{}, upper{};
    V20 last = V20::Zero();
    bool has_last = false;
    V20 initial_hint = V20::Zero();
    bool has_initial_hint = false;
    double delta, delta_dir, norm_delta, w_pos, w_dir, w_full, scaling;
    double w_tip_scale = 1.0, pinch_close_gain = 0.0, w_pad_oppose = 0.0;
    V3 task_axis_scale = V3::Ones(), wrist_offset = V3::Zero();
    V3 urdf_axis_scale = V3::Ones(), urdf_wrist_offset_cm = V3::Zero();
    V3 thumb_offset_urdf_cm = V3::Zero();
    double w_hyper, soft_min, w_couple, couple_ratio;
    bool thumb_skip;
    std::array<std::array<double, 3>, 5> segment{};
    std::array<double, 4> d1{}, d2{};
    double pinch_weight_max = 0.7;  // retarget.pinch_weight_max: the cap on a finger's pinch weight
    std::array<V3, 5> target_tip{}, target_dir{};
    std::array<std::array<V3, 3>, 5> target_full{};
    std::array<double, 5> alpha{};
    std::array<double, 4> pinch_s{};
    struct PinchSample {
        std::array<double, 4> distance_cm{};
        std::array<V3, 3> thumb{};
    };
    std::array<PinchSample, 32> pinch_history{};
    int window{}, cursor{}, samples{};
    double thumb_step{};
    std::optional<std::array<double, 4>> last_thumb;
    std::array<double, 5> pad_normal_sign{1.0, 1.0, 1.0, 1.0, 1.0};
    std::exception_ptr callback_error;

    Impl(const std::filesystem::path& yaml_path, bool left) {
        const auto root = YAML::LoadFile(yaml_path.string());
        const auto config = root["optimizer"];
        const auto ret = root["retarget"];
        if (const auto geometry = root["geometry"]) {
            const auto scales = geometry["task_axis_scale"].as<std::vector<double>>();
            const auto offset = geometry["wrist_offset_m"].as<std::vector<double>>();
            if (scales.size() != 3 || offset.size() != 3)
                throw std::runtime_error("Wuji geometry requires 3-axis task_axis_scale and wrist_offset_m");
            for (int k = 0; k < 3; ++k) {
                if (!std::isfinite(scales[k]) || scales[k] <= 0 || !std::isfinite(offset[k]))
                    throw std::runtime_error("Wuji geometry must be finite and positive scale");
                task_axis_scale[k] = scales[k];
                wrist_offset[k] = offset[k];
            }
            // Canonical (-y, x, z) <-> URDF (x, y, z): canon_x = -urdf_y, canon_y = urdf_x, canon_z = urdf_z
            urdf_axis_scale = V3(task_axis_scale.y(), task_axis_scale.x(), task_axis_scale.z());
            urdf_wrist_offset_cm = 100.0 * V3(wrist_offset.y(), -wrist_offset.x(), wrist_offset.z());
        }
        if (!config || !config["urdf_path"])
            throw std::runtime_error("Hand2 retarget config requires urdf_path");
        if (option<std::string>(config, "type", "AdaptiveOptimizerAnalytical") != "AdaptiveOptimizerAnalytical")
            throw std::runtime_error("unsupported retarget optimizer type");
        auto urdf = std::filesystem::path(config["urdf_path"].as<std::string>());
        if (urdf.is_relative()) urdf = std::filesystem::absolute(yaml_path).parent_path() / urdf;
        pinocchio::urdf::buildModel(urdf.lexically_normal().string(), model);
        if (model.nq != 20 || model.nv != 20)
            throw std::runtime_error("Hand2 URDF must have exactly 20 scalar joints");
        data = std::make_unique<pinocchio::Data>(model);
        const std::string side = left ? "l_" : "r_";
        std::vector<std::string> names = {side + "thumb_cmc_flex", side + "thumb_cmc_abd", side + "thumb_mcp", side + "thumb_ip"};
        for (int i = 1; i < 5; ++i) {
            const std::string prefix = side + fingers[i] + (i == 4 ? "_" : "_finger_");
            for (const char* suffix : {"mcp_flex", "mcp_abd", "pip", "dip"}) names.push_back(prefix + suffix);
        }
        std::set<int> indices;
        for (int i = 0; i < 20; ++i) {
            if (!model.existJointName(names[i])) throw std::runtime_error("missing Hand2 joint: " + names[i]);
            const auto id = model.getJointId(names[i]);
            const auto& joint = model.joints[id];
            if (joint.nq() != 1 || joint.nv() != 1 || joint.idx_q() != joint.idx_v())
                throw std::runtime_error("Hand2 joint is not scalar: " + names[i]);
            semantic[i] = joint.idx_q();
            indices.insert(semantic[i]);
        }
        if (indices.size() != 20) throw std::runtime_error("duplicate Hand2 joint indices");
        for (int i = 0; i < 20; ++i) {
            lower[i] = model.lowerPositionLimit[i];
            upper[i] = model.upperPositionLimit[i];
            if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) || lower[i] > upper[i])
                throw std::runtime_error("invalid Hand2 URDF limits");
        }
        for (int i = 0; i < 20; ++i) {
            semantic_names[i] = names[i];
            semantic_lower[i] = lower[semantic[i]];
            semantic_upper[i] = upper[semantic[i]];
        }
        const auto naming = config["link_naming"];
        const auto prefix = option<std::string>(naming, "prefix", "");
        const auto finger_names = option<std::vector<std::string>>(
            naming, "fingers", {"finger1", "finger2", "finger3", "finger4", "finger5"});
        if (finger_names.size() != 5) throw std::runtime_error("link_naming.fingers must have five entries");
        auto frame = [&](const std::string& name) {
            auto id = model.getFrameId(name, pinocchio::BODY);
            if (id >= model.nframes)
                id = model.getFrameId(std::string(left ? "left_" : "right_") + name, pinocchio::BODY);
            if (id >= model.nframes) throw std::runtime_error("missing Hand2 body frame: " + name);
            return id;
        };
        wrist = frame(prefix + option<std::string>(naming, "palm", "palm_link"));
        std::set<int> flex_indices;
        for (int i = 0; i < 5; ++i) {
            auto get = [&](const char* key, const char* fallback) {
                return frame(prefix + expand(option<std::string>(naming, key, fallback), finger_names[i]));
            };
            tip[i] = get("tip", "{finger}_tip_link");
            pip[i] = get("pip", "{finger}_link3");
            dip[i] = get("dip", "{finger}_link4");
            link1[i] = get("link1", "{finger}_link1");
            pad_normal_sign[i] = model.frames[tip[i]].placement.translation().y() < 0.0 ? -1.0 : 1.0;
            auto parent_index = [&](pinocchio::FrameIndex f) {
                const auto& j = model.joints[model.frames[f].parentJoint];
                if (j.nq() != 1 || j.nv() != 1) throw std::runtime_error("PIP/DIP frame has non-scalar parent");
                return j.idx_q();
            };
            pip_q[i] = parent_index(pip[i]); dip_q[i] = parent_index(dip[i]);
            flex_indices.insert(pip_q[i]); flex_indices.insert(dip_q[i]);
        }
        if (flex_indices.size() != 10) throw std::runtime_error("duplicate PIP/DIP parent joints");
        delta = option<double>(ret, "huber_delta", 2.0);
        delta_dir = option<double>(ret, "huber_delta_dir", 0.5);
        norm_delta = option<double>(ret, "norm_delta", 0.04);
        w_pos = option<double>(ret, "w_pos", 1.0);
        w_dir = option<double>(ret, "w_dir", 10.0);
        w_full = option<double>(ret, "w_full_hand", 1.0);
        w_tip_scale = option<double>(ret, "w_tip_scale", 1.0);
        if (!std::isfinite(w_tip_scale) || w_tip_scale <= 0)
            throw std::runtime_error("w_tip_scale must be positive");
        pinch_close_gain = option<double>(ret, "pinch_close_gain", 0.0);
        if (!std::isfinite(pinch_close_gain) || pinch_close_gain < 0 || pinch_close_gain > 1)
            throw std::runtime_error("pinch_close_gain must be in [0, 1]");
        w_pad_oppose = option<double>(ret, "w_pad_oppose", 0.0);
        if (!std::isfinite(w_pad_oppose) || w_pad_oppose < 0)
            throw std::runtime_error("w_pad_oppose must be non-negative");
        if (ret && ret["thumb_offset_cm"]) {
            const auto off = ret["thumb_offset_cm"].as<std::vector<double>>();
            if (off.size() != 3) throw std::runtime_error("thumb_offset_cm must have 3 elements");
            for (int k = 0; k < 3; ++k)
                if (!std::isfinite(off[k])) throw std::runtime_error("non-finite thumb_offset_cm");
            // 规范系 (x, y, z) 转到 Wuji URDF 求解系 (y, -x, z)
            thumb_offset_urdf_cm = V3(off[1], -off[0], off[2]);
        }
        scaling = option<double>(ret, "scaling", 1.0);
        w_hyper = option<double>(ret, "w_hyper", 0.0);
        soft_min = option<double>(ret, "soft_min", 0.0);
        w_couple = option<double>(ret, "w_couple", 0.0);
        couple_ratio = option<double>(ret, "couple_ratio", 0.7);
        thumb_skip = option<bool>(ret, "thumb_skip_pip", false);
        pinch_weight_max = option<double>(ret, "pinch_weight_max", 0.7);
        if (!std::isfinite(pinch_weight_max) || pinch_weight_max <= 0 || pinch_weight_max > 1)
            throw std::runtime_error("pinch_weight_max must be in (0, 1]");
        const auto scales = ret ? ret["segment_scaling"] : YAML::Node();
        const auto thresholds = ret ? ret["pinch_thresholds"] : YAML::Node();
        for (int i = 0; i < 5; ++i) {
            segment[i] = {1.0, 1.0, 1.0};
            if (scales && scales[fingers[i]]) {
                const auto values = scales[fingers[i]].as<std::vector<double>>();
                if (values.size() != 3 && values.size() != 4) throw std::runtime_error("invalid segment scaling");
                for (int k = 0; k < 3; ++k) segment[i][k] = values[k + (values.size() == 4 ? 1 : 0)];
            }
            if (i) {
                const auto t = thresholds ? thresholds[fingers[i]] : YAML::Node();
                d1[i-1] = option<double>(t, "d1", 2.0);
                d2[i-1] = option<double>(t, "d2", 4.0);
            }
        }
        const auto fixed = ret ? ret["fixed_joints"] : YAML::Node();
        if (fixed && !fixed.IsNull()) {
            if (!fixed.IsMap()) throw std::runtime_error("fixed_joints must be a mapping");
            for (const auto& entry : fixed) {
                const auto name = entry.first.as<std::string>();
                const auto it = std::find(names.begin(), names.end(), name);
                if (it == names.end()) throw std::runtime_error("unknown fixed joint: " + name);
                const int index = semantic[std::distance(names.begin(), it)];
                const double value = entry.second.as<double>();
                if (!std::isfinite(value) || value < lower[index] || value > upper[index])
                    throw std::runtime_error("invalid fixed joint value: " + name);
                lower[index] = upper[index] = value;
            }
        }
        const bool allow_free_aa = option<bool>(ret, "allow_free_finger_aa", false);
        if (!allow_free_aa) {
            // 12-DOF 手套无四指侧摆输入，默认锁死 4 个四指 mcp_abd 轴。
            for (int i : {5, 9, 13, 17}) {
                const int j = semantic[i];
                if (lower[j] > 0 || upper[j] < 0) throw std::runtime_error("abduction cannot be fixed at zero");
                lower[j] = upper[j] = 0;
            }
        }
        opt.reset(nlopt_create(NLOPT_LD_SLSQP, 20));
        if (!opt) throw std::runtime_error("cannot create NLopt optimizer");
        check(nlopt_set_lower_bounds(opt.get(), lower.data()), "lower bounds");
        check(nlopt_set_upper_bounds(opt.get(), upper.data()), "upper bounds");
        check(nlopt_set_maxeval(opt.get(), 50), "maxeval");
        check(nlopt_set_ftol_abs(opt.get(), 1e-4), "ftol");
        check(nlopt_set_min_objective(opt.get(), &objective, this), "objective");
    }

    static double objective(unsigned n, const double* x, double* grad, void* context) noexcept {
        auto& self = *static_cast<Impl*>(context);
        try {
            if (n != 20) throw std::runtime_error("unexpected NLopt dimension");
            Eigen::Map<const V20> q(x);
            V20 g = V20::Zero();
            const double result = self.loss(q, g);
            if (!std::isfinite(result) || !g.allFinite()) throw std::runtime_error("non-finite retarget objective");
            if (grad) {
                Eigen::Map<V20> mapped_grad(grad);
                mapped_grad = g;
            }
            return result;
        } catch (...) {
            self.callback_error = std::current_exception();
            nlopt_force_stop(self.opt.get());
            return 0;
        }
    }

    double loss(const V20& q, V20& gradient) {
        pinocchio::computeJointJacobians(model, *data, q);
        pinocchio::updateFramePlacements(model, *data);
        auto position = [&](pinocchio::FrameIndex f) -> V3 { return 100.0 * data->oMf[f].translation(); };
        auto jacobian = [&](pinocchio::FrameIndex f) -> J3 {
            J6 j = J6::Zero();
            pinocchio::getFrameJacobian(model, *data, f, pinocchio::LOCAL_WORLD_ALIGNED, j);
            return 100.0 * j.topRows<3>();
        };
        const V3 wrist_p = position(wrist);
        const J3 wrist_j = jacobian(wrist);
        auto task_pos = [&](pinocchio::FrameIndex f) -> V3 {
            return (position(f) - wrist_p - urdf_wrist_offset_cm).cwiseQuotient(urdf_axis_scale);
        };
        auto task_jac = [&](pinocchio::FrameIndex f) -> J3 {
            J3 j = jacobian(f) - wrist_j;
            for (int r = 0; r < 3; ++r) j.row(r) /= urdf_axis_scale[r];
            return j;
        };
        double total = 0;
        for (int i = 0; i < 5; ++i) {
            const V3 tp = task_pos(tip[i]), pp = task_pos(pip[i]), dp = task_pos(dip[i]);
            const J3 tj = task_jac(tip[i]), pj = task_jac(pip[i]), dj = task_jac(dip[i]);
            auto vector_loss = [&](const V3& diff, const J3& jac, double weight, double threshold) {
                const double d = diff.norm();
                total += weight * huber(d, threshold);
                gradient.noalias() += weight * huber_grad(d, threshold) / (d + eps) * jac.transpose() * diff;
            };
            vector_loss(tp - target_tip[i], tj, alpha[i] * w_pos, delta);
            const V3 v = tp - dp;
            const double norm = v.norm();
            const V3 u = v / (norm + eps);
            const V3 diff = u - target_dir[i];
            const double dist = diff.norm();
            const double weight = alpha[i] * w_dir;
            total += weight * huber(dist, delta_dir);
            const Eigen::Matrix3d norm_j = (Eigen::Matrix3d::Identity() - u * u.transpose()) / (norm + eps);
            gradient.noalias() += weight * huber_grad(dist, delta_dir) / (dist + eps) * (tj - dj).transpose() * norm_j * diff;
            const double full_weight = (1.0 - alpha[i]) * w_full / ((i == 0 && thumb_skip) ? 2.0 : 3.0);
            if (!(i == 0 && thumb_skip)) vector_loss(pp - target_full[i][0], pj, full_weight, delta);
            vector_loss(dp - target_full[i][1], dj, full_weight, delta);
            vector_loss(tp - target_full[i][2], tj, full_weight * w_tip_scale, delta);
        }
        if (w_pad_oppose > 0.0) {
            auto pad_normal = [&](int idx) -> V3 {
                const auto pj = model.frames[tip[idx]].parentJoint;
                return data->oMi[pj].rotation() * V3(0.0, pad_normal_sign[idx], 0.0);
            };
            auto ang_jac = [&](int idx) -> J3 {
                J6 j = J6::Zero();
                pinocchio::getFrameJacobian(model, *data, tip[idx], pinocchio::LOCAL_WORLD_ALIGNED, j);
                return j.bottomRows<3>();
            };
            const V3 n0 = pad_normal(0);
            const J3 j0 = ang_jac(0);
            for (int i = 1; i < 5; ++i) {
                const double w = w_pad_oppose * pinch_s[i - 1];
                if (w <= 0.0) continue;
                const V3 ni = pad_normal(i);
                const J3 ji = ang_jac(i);
                total += w * (1.0 + n0.dot(ni));
                gradient.noalias() += w * (j0.transpose() * n0.cross(ni) + ji.transpose() * ni.cross(n0));
            }
        }
        if (has_last) {
            total += norm_delta * (q - last).squaredNorm();
            gradient += 2.0 * norm_delta * (q - last);
        }
        for (int i = 0; i < 5; ++i) {
            for (int j : {pip_q[i], dip_q[i]}) {
                const double penalty = std::max(soft_min - q[j], 0.0);
                total += w_hyper * penalty * penalty;
                gradient[j] -= 2.0 * w_hyper * penalty;
            }
            const double diff = q[dip_q[i]] - couple_ratio * q[pip_q[i]];
            total += w_couple * diff * diff;
            gradient[dip_q[i]] += 2.0 * w_couple * diff;
            gradient[pip_q[i]] -= 2.0 * w_couple * couple_ratio * diff;
        }
        return total;
    }

    double pinch_distance(int finger, double cm) {
        if (!window) return cm;
        pinch_history[cursor].distance_cm[finger] = cm;
        double sum = 0.;
        const int count = std::min(samples + 1, window);
        for (int k = 0; k < count; ++k) sum += pinch_history[k].distance_cm[finger];
        // 真正拉开或合拢时，权重对应距离最多落后 3 mm。
        return std::clamp(sum / count, cm - .30, cm + .30);
    }

    void stabilize_thumb(std::array<V3, 21>& p, double opposition) {
        // 只稳定对指区的拇指任务点。三个点共用同一插值比例，避免放大指腹朝向抖动。
        std::array<V3, 3> move;
        const int count = std::min(samples + 1, window);
        double displacement = 0.;
        for (int i = 0; i < 3; ++i) {
            auto& sample = pinch_history[cursor].thumb[i];
            sample = p[i + 2] - p[0];
            V3 sum = V3::Zero();
            for (int k = 0; k < count; ++k) sum += pinch_history[k].thumb[i];
            move[i] = sum / count - sample;
            displacement = std::max(displacement, move[i].norm());
        }
        // 大动作不累积整窗延迟，完全分开时直接跟随。输入与手套回读保持原样。
        const double u = std::min(1., opposition / .15);
        const double weight = u * u * (3. - 2. * u) * std::min(1., .003 / (displacement + eps));
        for (int i = 0; i < 3; ++i) p[i + 2] += weight * move[i];
        cursor = (cursor + 1) % window;
        samples = count;
    }

    Vec20 solve(const Points& points) {
        std::array<V3, 21> p;
        for (int i = 0; i < 21; ++i) {
            const double x = points[3*i], y = points[3*i+1], z = points[3*i+2];
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) throw std::invalid_argument("non-finite canonical point");
            p[i] = V3(y, -x, z);
        }
        pinch_s.fill(0.0);
        std::array<double, 4> pinch_u{};
        double s_max = 0.0;
        for (int i = 1; i < 5; ++i) {
            const double distance = pinch_distance(i-1, 100.0 * (p[4 + 4*i] - p[4]).norm());
            const double t = std::clamp((d2[i-1] - distance) / (d2[i-1] - d1[i-1] + eps), 0.0, 1.0);
            const double s = t * t * (3.0 - 2.0 * t);
            alpha[i] = std::min(t, pinch_weight_max);
            pinch_s[i-1] = s;
            s_max = std::max(s_max, s);
            // C1 smoothstep 轻度对指补偿，避免远距离明显吸附。
            pinch_u[i-1] = pinch_close_gain * s;
        }
        alpha[0] = *std::max_element(alpha.begin() + 1, alpha.end());
        if (window) stabilize_thumb(p, alpha[0]);
        for (int i = 0; i < 5; ++i) {
            const int base = 4*i;
            target_tip[i] = 100.0 * scaling * (p[base+4] - p[0]);
            V3 direction = p[base+4] - p[base+3];
            target_dir[i] = direction / (direction.norm() + eps);
            for (int j = 0; j < 3; ++j) target_full[i][j] = 100.0 * segment[i][j] * (p[base+2+j] - p[0]);
        }
        if (thumb_offset_urdf_cm.squaredNorm() > 0.0) {
            // 补偿手套与 WujiHand2 拇指根部结构高度/掌深差异，保证伸直手掌零位平整；进入对指区间平滑淡出。
            const V3 faded = (1.0 - s_max) * thumb_offset_urdf_cm;
            for (int j = 0; j < 3; ++j) target_full[0][j] += faded;
            target_tip[0] += faded;
        }
        if (pinch_close_gain > 0.0) {
            const V3 raw_thumb = target_tip[0];
            double u_sum = 0.0;
            double u_max = 0.0;
            for (int i = 0; i < 4; ++i) {
                u_sum += pinch_u[i];
                u_max = std::max(u_max, pinch_u[i]);
            }
            if (u_sum > 1e-12) {
                V3 thumb_pull = V3::Zero();
                for (int i = 1; i < 5; ++i) {
                    const double ui = pinch_u[i-1];
                    if (ui <= 0.0) continue;
                    const V3 mid = 0.5 * (raw_thumb + target_tip[i]);
                    target_tip[i] = (1.0 - ui) * target_tip[i] + ui * mid;
                    thumb_pull += (ui / u_sum) * mid;
                }
                target_tip[0] = (1.0 - u_max) * raw_thumb + u_max * thumb_pull;
            }
        }
        std::array<double, 20> q;
        for (int i = 0; i < 20; ++i) {
            const double initial = has_initial_hint ? initial_hint[i] :
                has_last ? last[i] : (lower[i] + upper[i]) * 0.5;
            q[i] = std::clamp(initial, lower[i], upper[i]);
        }
        callback_error = nullptr;
        check(nlopt_set_force_stop(opt.get(), 0), "reset force stop");
        double cost = 0;
        const auto status = nlopt_optimize(opt.get(), q.data(), &cost);
        if (callback_error) std::rethrow_exception(callback_error);
        if (status <= 0) throw std::runtime_error("WujiRetarget optimization failed: " + std::to_string(status));
        if (!std::isfinite(cost)) throw std::runtime_error("non-finite retarget result");
        V20 next;
        for (int i = 0; i < 20; ++i) {
            if (!std::isfinite(q[i])) throw std::runtime_error("non-finite retarget joint");
            // 沿用 float32 量化并严格投影回双精度限位，避免 ±1e-8 rad 舍入越界触发超限停机。
            next[i] = std::clamp(static_cast<double>(static_cast<float>(q[i])), lower[i], upper[i]);
        }
        Vec20 output{};
        for (int i = 0; i < 20; ++i) output[i] = next[semantic[i]];
        last = next;
        has_last = true;
        if (thumb_step > 0.) {
            // 和真机跟踪限速一致。按最大分量等比缩小拇指步长，避免各轴独立截断改变对指方向。
            // 优化器仍以上一次解作先验，限速只影响发出的目标。
            if (last_thumb) {
                double step = 0.;
                for (int i = 0; i < 4; ++i)
                    step = std::max(step, std::abs(output[i] - (*last_thumb)[i]));
                if (step > thumb_step) {
                    for (int i = 0; i < 4; ++i)
                        output[i] = (*last_thumb)[i] + thumb_step / step * (output[i] - (*last_thumb)[i]);
                }
            }
            last_thumb = {output[0], output[1], output[2], output[3]};
        }
        return output;
    }

    Points hand_points(const Vec20& actual, bool task_domain = true) {
        V20 q = V20::Zero();
        for (int i = 0; i < 20; ++i) {
            if (!std::isfinite(actual[i])) throw std::invalid_argument("non-finite Hand2 joint");
            q[semantic[i]] = actual[i];
        }
        pinocchio::forwardKinematics(model, *data, q);
        pinocchio::updateFramePlacements(model, *data);
        const V3 origin = data->oMf[wrist].translation();
        Points out{};
        for (int i = 0; i < 5; ++i) {
            const std::array<pinocchio::FrameIndex, 4> frames = {link1[i], pip[i], dip[i], tip[i]};
            for (int j = 0; j < 4; ++j) {
                const V3 v = data->oMf[frames[j]].translation() - origin;
                V3 canon(-v.y(), v.x(), v.z());
                if (task_domain) canon = (canon - wrist_offset).cwiseQuotient(task_axis_scale);
                const int k = 3 * (1 + 4*i + j);
                out[k] = canon.x(); out[k+1] = canon.y(); out[k+2] = canon.z();
            }
        }
        return out;
    }
};

WujiRetarget::WujiRetarget(const std::filesystem::path& yaml_path, bool left, int pinch_rate_hz)
    : yaml_path_(yaml_path), left_(left),
      impl_(std::make_unique<Impl>(yaml_path, left)) {
    if (pinch_rate_hz < 0 || pinch_rate_hz > 200)
        throw std::invalid_argument("对指控制频率超出范围");
    // 现场抖动约 6.2 Hz，取一个周期。50 Hz 控制时使用 8 帧。
    impl_->window = static_cast<int>(std::lround(.16 * pinch_rate_hz));
    if (pinch_rate_hz) impl_->thumb_step = 4.0 / pinch_rate_hz;
}
WujiRetarget::~WujiRetarget() = default;
WujiRetarget::WujiRetarget(WujiRetarget&&) noexcept = default;
WujiRetarget& WujiRetarget::operator=(WujiRetarget&&) noexcept = default;
Vec20 WujiRetarget::solve(const Points& points) { return impl_->solve(points); }
Points WujiRetarget::hand_points(const Vec20& actual) { return impl_->hand_points(actual, true); }
Points WujiRetarget::physical_hand_points(const Vec20& actual) { return impl_->hand_points(actual, false); }
void WujiRetarget::reset() {
    impl_->has_last = false;
    impl_->cursor = impl_->samples = 0;
    impl_->last_thumb.reset();
}
const std::array<std::string, 20>& WujiRetarget::joint_names() const { return impl_->semantic_names; }
const Vec20& WujiRetarget::lower_limits() const { return impl_->semantic_lower; }
const Vec20& WujiRetarget::upper_limits() const { return impl_->semantic_upper; }
std::array<double, 21> WujiRetarget::task_scales() const {
    std::array<double, 21> scales;
    scales.fill(1.0);
    for (int i = 0; i < 5; ++i)
        for (int j = 0; j < 3; ++j) scales[4 * i + 2 + j] = impl_->segment[i][j];
    return scales;
}
void WujiRetarget::seed(const Vec20& joint_rad) {
    impl_->cursor = impl_->samples = 0;
    impl_->last_thumb.reset();
    for (int i = 0; i < 20; ++i) {
        if (!std::isfinite(joint_rad[i])) throw std::invalid_argument("non-finite retarget seed");
        const int k = impl_->semantic[i];
        impl_->last[k] = std::clamp(joint_rad[i], impl_->lower[k], impl_->upper[k]);
    }
    impl_->has_last = true;
}
void WujiRetarget::configure_differentiation() {
    check(nlopt_set_ftol_abs(impl_->opt.get(), 1e-11), "differentiation ftol");
    check(nlopt_set_maxeval(impl_->opt.get(), 200), "differentiation maxeval");
}
void WujiRetarget::set_initial_hint(const Vec20* hint) {
    if (!hint) {
        impl_->has_initial_hint = false;
        return;
    }
    for (int i = 0; i < 20; ++i) {
        if (!std::isfinite((*hint)[i])) throw std::invalid_argument("non-finite retarget initial hint");
        impl_->initial_hint[impl_->semantic[i]] = (*hint)[i];
    }
    impl_->has_initial_hint = true;
}

}  // namespace motorhand::native

namespace motorhand::native {
std::unique_ptr<HandModel<20>> WujiRetarget::create_solver(bool differentiation) const {
    // 逆解和力投影都采用原静态映射，微分的每一列不带控制线程的时间历史。
    auto solver=std::make_unique<WujiRetarget>(yaml_path_,left_);
    if(differentiation)solver->configure_differentiation();
    return solver;
}
}
