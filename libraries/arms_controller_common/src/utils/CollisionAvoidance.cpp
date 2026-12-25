#include "arms_controller_common/utils/CollisionAvoidance.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/collision/distance.hpp>

namespace arms_controller_common
{
    bool CollisionAvoidance::configure(const pinocchio::Model& model,
                                       const pinocchio::GeometryModel& geometry,
                                       const std::vector<std::string>& joint_names)
    {
        ready_ = false;
        pair_count_ = 0;

        if (model.nq <= 0 || geometry.collisionPairs.empty())
        {
            return false;
        }

        model_ = model;
        geometry_ = geometry;  // shallow copy：几何对象共享，只有 pair 列表是副本
        data_ = std::make_unique<pinocchio::Data>(model_);
        geometry_data_ = std::make_unique<pinocchio::GeometryData>(geometry_);

        // 必须**保留** signed distance（coal 默认 true）：
        //   * 只在穿透时多花 EPA —— 圆柱实测 5~10 µs、盒/网格在整体开销里可忽略；
        //     分离时与关闭完全一样（0.3~0.4 µs）。
        //   * 关掉它以后，穿透对的 min_distance 恒为 +0，且 nearest_points / normal
        //     全是 NaN（实测），拿不到任何方向 —— 约束既不能生成梯度，也就无法
        //     "按最大退让处理"，只能整场转 HOLD。
        //   * 打开后穿透给负数距离（真实穿透深度）与有效法向，梯度可用，退让有方向。
        for (auto& request : geometry_data_->distanceRequests)
        {
            request.enable_signed_distance = true;
        }
        q_ = pinocchio::neutral(model_);

        joint_q_index_.assign(joint_names.size(), -1);
        joint_v_index_.assign(joint_names.size(), -1);
        for (std::size_t i = 0; i < joint_names.size(); ++i)
        {
            if (!model_.existJointName(joint_names[i])) continue;
            const auto joint_id = model_.getJointId(joint_names[i]);
            const auto& joint = model_.joints[joint_id];
            // 只支持标量关节（本工作区全部是 revolute/prismatic）。
            if (joint.nq() != 1 || joint.nv() != 1) continue;
            joint_q_index_[i] = joint.idx_q();
            joint_v_index_[i] = joint.idx_v();
        }

        pair_count_ = geometry_.collisionPairs.size();

        // 预检：两端几何对象都必须挂在模型里存在的 frame 上，否则雅可比取不到。
        for (const auto& pair : geometry_.collisionPairs)
        {
            const auto& object1 = geometry_.geometryObjects[pair.first];
            const auto& object2 = geometry_.geometryObjects[pair.second];
            if (object1.parentFrame >= static_cast<pinocchio::FrameIndex>(model_.frames.size()) ||
                object2.parentFrame >= static_cast<pinocchio::FrameIndex>(model_.frames.size()))
            {
                return false;
            }
        }

        // 预计算每个几何对象的局部中心 + 包围球半径（以 parent frame 原点为中心）。
        object_center_local_.assign(geometry_.geometryObjects.size(), Eigen::Vector3d::Zero());
        object_radius_.assign(geometry_.geometryObjects.size(), 0.0);
        for (std::size_t i = 0; i < geometry_.geometryObjects.size(); ++i)
        {
            auto& object = const_cast<pinocchio::GeometryObject&>(geometry_.geometryObjects[i]);
            // 包围球：球心取 AABB 中心（几何自身坐标系），半径 = 半对角线。球间
            // 距离是真实距离的严格下界，用它做粗筛不会漏掉接触。
            object_center_local_[i] = Eigen::Vector3d::Zero();
            double radius = std::numeric_limits<double>::infinity();
            if (object.geometry)
            {
                object.geometry->computeLocalAABB();
                const auto& aabb = object.geometry->aabb_local;
                if (aabb.min_.allFinite() && aabb.max_.allFinite())
                {
                    object_center_local_[i] = aabb.center();
                    radius = (aabb.max_ - aabb.min_).norm() / 2.0;
                }
            }
            object_radius_[i] = radius;
        }

        ready_ = true;
        return true;
    }

    double CollisionAvoidance::predictDistance(const Eigen::VectorXd& gradient, double distance,
                                               const std::vector<double>& q_eval,
                                               const std::vector<double>& q_now) const
    {
        if (q_eval.empty() || q_now.empty() || gradient.size() <= 0) return distance;
        double delta = 0.0;
        const std::size_t n = std::min({q_eval.size(), q_now.size(), joint_q_index_.size()});
        for (std::size_t i = 0; i < n; ++i)
        {
            const auto v_index = joint_v_index_[i];
            if (v_index < 0 || v_index >= gradient.size()) continue;
            const double dq = q_now[i] - q_eval[i];
            if (!std::isfinite(dq)) continue;
            delta += gradient(v_index) * dq;
        }
        return distance + delta;
    }

    void CollisionAvoidance::setJointPositions(const std::vector<double>& positions)
    {
        if (!ready_) return;
        q_ = pinocchio::neutral(model_);
        const std::size_t count = std::min(positions.size(), joint_q_index_.size());
        for (std::size_t i = 0; i < count; ++i)
        {
            const auto index = joint_q_index_[i];
            if (index < 0) continue;
            const double value = positions[i];
            if (std::isfinite(value)) q_[index] = value;
        }
    }

    double CollisionAvoidance::evaluate(double activate_distance,
                                        std::size_t max_constraints,
                                        std::vector<Constraint>& out,
                                        std::size_t max_pairs,
                                        double budget_us)
    {
        out.clear();
        if (!ready_) return std::numeric_limits<double>::infinity();

        pinocchio::forwardKinematics(model_, *data_, q_);
        pinocchio::updateGeometryPlacements(model_, *data_, geometry_, *geometry_data_, q_);
        pinocchio::computeJointJacobians(model_, *data_, q_);

        // 粗筛：包围球间距是真实距离的严格下界。下界已超过激活距离的对不必跑
        // GJK；其余按下界从近到远排序，只取前 max_pairs 对（GJK/EPA 在深穿透
        // 构型下单对可达毫秒级，不能让控制周期被它拖死）。
        candidate_bounds_.clear();
        for (std::size_t k = 0; k < geometry_.collisionPairs.size(); ++k)
        {
            const auto& pair = geometry_.collisionPairs[k];
            const Eigen::Vector3d c1 = geometry_data_->oMg[pair.first].act(
                object_center_local_[pair.first]);
            const Eigen::Vector3d c2 = geometry_data_->oMg[pair.second].act(
                object_center_local_[pair.second]);
            const double bound = (c1 - c2).norm()
                - object_radius_[pair.first] - object_radius_[pair.second];
            if (bound > activate_distance) continue;   // 下界已超激活距离
            candidate_bounds_.emplace_back(bound, k);
        }
        std::sort(candidate_bounds_.begin(), candidate_bounds_.end(),
                  [](const std::pair<double, std::size_t>& a,
                     const std::pair<double, std::size_t>& b) { return a.first < b.first; });
        if (max_pairs > 0 && candidate_bounds_.size() > max_pairs)
            candidate_bounds_.resize(max_pairs);

        evaluated_pairs_last_ = 0;
        const auto start = std::chrono::steady_clock::now();
        double min_distance = std::numeric_limits<double>::infinity();
        for (const auto& candidate : candidate_bounds_)
        {
            // 时间预算：candidate 已按包围球下界升序，提前退出只会漏掉更远的
            // 对（本拍不参与约束，下一拍再算），不会漏掉最近的碰撞。
            if (budget_us > 0.0)
            {
                const double elapsed = std::chrono::duration<double, std::micro>(
                    std::chrono::steady_clock::now() - start).count();
                if (elapsed > budget_us) break;
            }
            const std::size_t k = candidate.second;
            const auto& pair = geometry_.collisionPairs[k];
            ++evaluated_pairs_last_;
            const auto& result = pinocchio::computeDistance(geometry_, *geometry_data_, k);
            const double distance = result.min_distance;
            if (!std::isfinite(distance)) continue;
            min_distance = std::min(min_distance, distance);
            if (distance >= activate_distance) continue;

            const auto& object1 = geometry_.geometryObjects[pair.first];
            const auto& object2 = geometry_.geometryObjects[pair.second];

            // 分离方向必须用 coal 的 result.normal，**不能**自己用 (p2−p1) 归一化：
            // coal 把它定义为 (p2 − p1)/d，穿透时 d < 0，所以 (p2−p1) 与真实梯度
            // 方向相反（实测：−10 cm 穿透时 (p2−p1) 指向 −z，而梯度是 +z）。只有
            // 除以带符号的 d 才能两种情形都对。最近点仍取 coal 的见证点作为雅可比
            // 的作用点；退化（EPA 失败/深穿透）时退回两几何体中心连线。
            Eigen::Vector3d normal = Eigen::Vector3d::Zero();
            Eigen::Vector3d point1 = result.nearest_points[0];
            Eigen::Vector3d point2 = result.nearest_points[1];
            if (result.normal.allFinite() && result.normal.squaredNorm() > 1e-12)
            {
                normal = result.normal.normalized();
            }
            else
            {
                const Eigen::Vector3d c1 = geometry_data_->oMg[pair.first].act(
                    object_center_local_[pair.first]);
                const Eigen::Vector3d c2 = geometry_data_->oMg[pair.second].act(
                    object_center_local_[pair.second]);
                const Eigen::Vector3d axis = c2 - c1;
                if (!axis.allFinite() || axis.norm() < 1e-9) continue;
                normal = axis.normalized();
            }
            if (!normal.allFinite()) continue;
            if (!point1.allFinite() || !point2.allFinite())
            {
                point1 = geometry_data_->oMg[pair.first].act(object_center_local_[pair.first]);
                point2 = geometry_data_->oMg[pair.second].act(object_center_local_[pair.second]);
            }

            // 同一连杆上可能有多个几何对象（最近点不同），因此不做帧级缓存。
            const Eigen::MatrixXd jacobian_first =
                pointJacobian(object1.parentFrame, point1);
            const Eigen::MatrixXd jacobian_second =
                pointJacobian(object2.parentFrame, point2);
            if (jacobian_first.cols() != model_.nv || jacobian_second.cols() != model_.nv)
            {
                continue;
            }

            Constraint constraint;
            constraint.gradient = (jacobian_second - jacobian_first).transpose() * normal;
            if (!constraint.gradient.allFinite() ||
                constraint.gradient.squaredNorm() < 1e-16)
            {
                continue;
            }
            constraint.distance = distance;
            constraint.first_object = object1.name;
            constraint.second_object = object2.name;
            out.push_back(std::move(constraint));
        }

        std::sort(out.begin(), out.end(), [](const Constraint& a, const Constraint& b) {
            return a.distance < b.distance;
        });
        if (out.size() > max_constraints) out.resize(max_constraints);
        return min_distance;
    }

    Eigen::MatrixXd CollisionAvoidance::pointJacobian(pinocchio::FrameIndex frame,
                                                      const Eigen::Vector3d& point)
    {
        // 帧原点处的 LOCAL_WORLD_ALIGNED 雅可比：v = J_v q̇, ω = J_w q̇。
        // 点在 r（相对帧原点，世界系），则 v_p = v + ω × r = (J_v − [r]× J_w) q̇。
        const Eigen::MatrixXd frame_jacobian =
            pinocchio::getFrameJacobian(model_, *data_, frame, pinocchio::LOCAL_WORLD_ALIGNED);
        const Eigen::Vector3d r = point - data_->oMf[frame].translation();
        Eigen::Matrix3d skew;
        skew <<     0.0, -r.z(),  r.y(),
                 r.z(),    0.0, -r.x(),
                -r.y(),  r.x(),    0.0;
        return frame_jacobian.topRows(3) - skew * frame_jacobian.bottomRows(3);
    }
} // namespace arms_controller_common
