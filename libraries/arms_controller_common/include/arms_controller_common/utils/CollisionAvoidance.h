//
// CollisionAvoidance — 自碰撞距离 + 距离梯度（供 IK/QP 的速度约束使用）
//
// 与 OCS2 的 selfCollision 用同一套 collisionLinkPairs（几何模型直接取自
// MobileManipulatorInterface），区别是这里在控制线程里对**当前指令构型**求
// 距离和梯度：
//
//     d_k(q)            第 k 对的最短距离 [m]
//     g_k = ∂d_k/∂q     [m/rad]（由最近点 + 帧雅可比解析得到）
//     ḋ_k = g_k · q̇
//
// 于是"不要撞上"就是一条速度线性约束 ḋ_k ≥ −ξ(d_k)，可以直接进逆解，
// 而不是等撞上了再停机。梯度用最近点速度投影得到（Pinocchio 4 已移除
// computeDistanceDerivatives）：
//
//     ḋ = nᵀ (v_{p2} − v_{p1}),  n = (p2 − p1)/d
//     v_p = J_v·q̇ + ω × r
//
// 单周期开销 = 一次 FK + 一次 FCL 距离（只算配置的对）+ 少量帧雅可比。
//
#pragma once

#include <Eigen/Dense>
#include <memory>
#include <string>
#include <vector>

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <pinocchio/multibody/model.hpp>

namespace arms_controller_common
{
    class CollisionAvoidance
    {
    public:
        /// 一条进入激活区的碰撞约束（梯度为模型速度空间，长度 = model.nv）。
        struct Constraint
        {
            Eigen::VectorXd gradient;
            double distance{0.0};
            std::string first_object;
            std::string second_object;
        };

        /**
         * @brief 用宿主控制器的模型/几何模型初始化。
         *
         * @param model      Pinocchio 模型（与 controller 的关节同名）
         * @param geometry   含 collisionPairs 的几何模型（可为 interface 的副本）
         * @param joint_names controller `joints` 参数（顺序即 hold_positions_ 顺序）
         * @return 至少存在一对碰撞且关节名能映射到模型时返回 true。
         */
        bool configure(const pinocchio::Model& model,
                       const pinocchio::GeometryModel& geometry,
                       const std::vector<std::string>& joint_names);

        bool ready() const { return ready_; }
        std::size_t pairCount() const { return pair_count_; }

        /** controller 顺序的关节位置 → 模型 q；未覆盖的关节保持中立位。 */
        void setJointPositions(const std::vector<double>& positions);

        /**
         * @brief 求当前构型下的最小距离，并把落入激活区的约束写入 out。
         *
         * 约束按距离升序排列，最多 max_constraints 条；返回全局最小距离
         * （未配置时返回 +inf）。
         *
         * @param max_pairs 本周期最多真正跑 FCL 的碰撞对数（0 = 不限）。
         *        网格/圆柱的 GJK 在深穿透构型下能慢到毫秒级，所以只按包围球
         *        下界从近到远取前 N 对——我们只需要最近的那几条约束。
         */
        double evaluate(double activate_distance, std::size_t max_constraints,
                        std::vector<Constraint>& out, std::size_t max_pairs = 0,
                        double budget_us = 0.0);

        /** controller 关节 → 模型速度索引（-1 表示模型中没有该关节）。 */
        const std::vector<Eigen::Index>& velocityMap() const { return joint_v_index_; }

        /**
         * @brief 一阶预测：把 evaluate() 时记录的距离推进到当前构型。
         *
         * 距离/梯度按 `compliance_collision_check_hz` 刷新，而逆解按控制频率跑。
         * 中间周期用
         *     d(q_now) ≈ d(q_eval) + g·(q_now − q_eval)
         * 修正，避免拿 20 ms 前的几何去约束当前构型（贴边一顿的直接来源）。
         *
         * @param gradient    模型速度空间的 ∂d/∂q（evaluate() 给出的那个）
         * @param distance    evaluate() 时刻的距离（**原始值**，不要传预测过的）
         * @param q_eval      evaluate() 时的 controller 顺序关节位置
         * @param q_now       当前 controller 顺序关节位置
         * @return 预测距离；输入不完整时原样返回 distance
         */
        double predictDistance(const Eigen::VectorXd& gradient, double distance,
                               const std::vector<double>& q_eval,
                               const std::vector<double>& q_now) const;

        /** 上一次 evaluate() 真正跑了 FCL 的对数 / 粗筛保留的候选数（诊断用）。 */
        std::size_t lastEvaluatedPairs() const { return evaluated_pairs_last_; }
        std::size_t lastCandidatePairs() const { return candidate_bounds_.size(); }

    private:
        /** 几何对象上任意点 p 的速度雅可比（3×nv）。 */
        Eigen::MatrixXd pointJacobian(pinocchio::FrameIndex frame,
                                      const Eigen::Vector3d& point);

        pinocchio::Model model_;
        pinocchio::GeometryModel geometry_;
        std::unique_ptr<pinocchio::Data> data_;
        std::unique_ptr<pinocchio::GeometryData> geometry_data_;

        std::vector<Eigen::Index> joint_q_index_;
        std::vector<Eigen::Index> joint_v_index_;
        Eigen::VectorXd q_;

        // 粗筛：每个几何对象的局部中心与包围球半径。用"包围球间距"作为距离下界，
        // 明显分离的对直接跳过 FCL —— 网格-网格的 GJK 在深穿透时能慢到几百毫秒，
        // 500 Hz 环路里绝对不能无条件跑。
        std::vector<Eigen::Vector3d> object_center_local_;
        std::vector<double> object_radius_;
        /** 本周期粗筛后待评估的 (包围球下界, pair 索引)，按下界升序。 */
        std::vector<std::pair<double, std::size_t>> candidate_bounds_;
        std::size_t evaluated_pairs_last_{0};

        bool ready_{false};
        std::size_t pair_count_{0};
    };
} // namespace arms_controller_common
