#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Geometry>
#include <tf2_ros/buffer.h>

namespace arms_controller_common::compliance_detail
{
// Both origins and the returned wrench are expressed in the control frame.
inline Eigen::Matrix<double, 6, 1> transformWrench(
    tf2_ros::Buffer& buffer, const std::string& control_frame,
    const std::string& sensor_frame, const Eigen::Vector3d& tcp_position,
    const Eigen::Matrix<double, 6, 1>& sensor_wrench)
{
    const auto tf = buffer.lookupTransform(control_frame, sensor_frame, tf2::TimePointZero);
    const auto& q = tf.transform.rotation;
    const auto& p = tf.transform.translation;
    const Eigen::Matrix3d rotation = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    const Eigen::Vector3d force = rotation * sensor_wrench.head<3>();
    Eigen::Matrix<double, 6, 1> result;
    result << force, rotation * sensor_wrench.tail<3>() +
        (Eigen::Vector3d(p.x, p.y, p.z) - tcp_position).cross(force);
    return result;
}

// A unique translational force axis defines the alignment normal in the control
// frame. Multiple selected axes do not define a unique surface normal.
inline int alignmentNormalAxis(const Eigen::Vector3d& selection)
{
    int axis = -1;
    for (int k = 0; k < 3; ++k)
    {
        if (selection(k) <= 0.5) continue;
        if (axis >= 0) return -1;
        axis = k;
    }
    return axis;
}

// Torque-admittance alignment mode: the selected force axis is the normal
// axis; alignment only rotates around the two perpendicular axes.
inline void constrainAlignment(Eigen::Vector3d& value, int normal_axis)
{
    if (normal_axis >= 0 && normal_axis < 3) value(normal_axis) = 0.0;
    else value.setZero();
}

// Use the measured contact-point sliding direction in base, including its slope.
// Projecting velocity onto the old tangent plane would hide curvature along the
// path. Reject standstill and pure normal approach (|vn| > vt, >45 deg), while
// permitting real ramps/slopes (e.g. 15-40 deg) relative to the prior normal.
inline Eigen::Matrix3d surfaceCorrection(const Eigen::Vector3d& normal,
                                         const Eigen::Vector3d& force,
                                         const Eigen::Vector3d& velocity,
                                         double min_force, double dt,
                                         double filter_tau = 0.060,
                                         double max_rate = 0.8,
                                         double deadband_rad = 0.0)
{
    const Eigen::Matrix3d hold = Eigen::Matrix3d::Identity();
    if (!normal.allFinite() || !velocity.allFinite() || !force.allFinite() ||
        !(dt > 0.0)) return hold;
    const double normal_norm = normal.norm();
    if (normal_norm < 1e-9) return hold;
    const Eigen::Vector3d n = normal / normal_norm;
    if (std::abs(force.dot(n)) < min_force) return hold;
    const double vn = n.dot(velocity);
    const double vt = (velocity - vn * n).norm();
    // Ignore standstill (<3 mm/s) and predominantly normal approach (>45 deg).
    // Note: a 20-35 deg ramp has |vn|/vt = tan(20..35 deg) = 0.36..0.70 relative
    // to the old normal before n catches up, so the ratio limit must be >= 1.0.
    if (vt < 0.003 || std::abs(vn) > 1.0 * vt) return hold;
    const Eigen::Vector3d tangent = velocity.normalized();
    Eigen::Vector3d measured = force - tangent * force.dot(tangent);
    if (measured.norm() < min_force) return hold;
    measured.normalize();
    if (measured.dot(n) < 0.0) measured = -measured;
    const Eigen::Vector3d axis = n.cross(measured);
    const double sine = axis.norm();
    if (sine < 1e-9) return hold;
    const double angle = std::atan2(sine, std::clamp(n.dot(measured), -1.0, 1.0));
    const double eff_angle = angle - std::max(0.0, deadband_rad);
    if (eff_angle <= 0.0) return hold;
    const double tau = std::max(1e-3, filter_tau);
    const double rate = std::max(0.0, max_rate);
    const double step = std::min(-std::expm1(-dt / tau) * eff_angle, rate * dt);
    return Eigen::AngleAxisd(step, axis / sine).toRotationMatrix();
}

// Alignment owns its integral; it must never borrow the force-axis integrator.
struct AlignmentState
{
    Eigen::Vector3d bias{Eigen::Vector3d::Zero()};
    Eigen::Vector3d integral{Eigen::Vector3d::Zero()};

    void reset() { bias.setZero(); integral.setZero(); }
    void release(double rate, double dt)
    {
        integral.setZero();
        bias *= std::max(0.0, 1.0 - rate * dt);
    }
};
/// 旋转矩阵 -> 轴角向量（|v| = 旋转角）。单位阵返回零向量，避免奇异轴污染遥测。
inline Eigen::Vector3d rotationVector(const Eigen::Matrix3d& rotation)
{
    if (!rotation.allFinite()) return Eigen::Vector3d::Zero();
    const Eigen::AngleAxisd aa(rotation);
    if (!std::isfinite(aa.angle()) || aa.angle() < 1e-12) return Eigen::Vector3d::Zero();
    const Eigen::Vector3d axis = aa.axis();
    if (!axis.allFinite()) return Eigen::Vector3d::Zero();
    return aa.angle() * axis;
}

// 阻尼最小二乘（DLS）：qdot = Jᵀ(JJᵀ + λ²I)⁻¹ v。
//
// 只提供奇异方向衰减（σ²/(σ²+λ²) 平滑下降），**不处理速度盒**——关节速度上限、
// URDF 限位软减速、6/7 轴耦合边界都不在它的输入里。若拿它当唯一求解器，速度盒
// 只能由调用者事后 std::clamp 截断，而截断会改变末端速度方向（顶到限位后表现为
// "v 非零、vach≈0"、sat 常驻、手腕顿挫）。
//
// 它有两个用途：① solveWithCollisionConstraints() 里**无速度盒**时的基线解（碰撞
// 约束照样由那里的 KKT 加进去，DLS 只是没有盒）；② 对照/调试。有速度盒时请用
// solveBoxQp()：变量只有该臂关节（n=nq），不需要联合求解。注意"分体模式"缺的是
// 腰（不需要联合），不是盒。
inline Eigen::VectorXd solveDls(const Eigen::MatrixXd& J, const Eigen::VectorXd& v,
                               double lambda)
{
    if (J.rows() <= 0 || J.cols() <= 0) return Eigen::VectorXd::Zero(std::max<Eigen::Index>(0, J.cols()));
    const Eigen::MatrixXd JJt = J * J.transpose();
    const Eigen::MatrixXd reg = JJt + lambda * lambda *
        Eigen::MatrixXd::Identity(JJt.rows(), JJt.cols());
    return J.transpose() * reg.ldlt().solve(v);
}

// 盒约束加权最小二乘（坐标下降，精确到 1e-9）：
//   min 0.5·xᵀ(JᵀJ + diag(λ)²)x − (Jᵀv)ᵀx
//   s.t. −vmax_dn ≤ x ≤ vmax_up
// 两种用法共用同一个求解器：
//   分体模式：x 只含单臂关节（n=nq），盒即该臂的关节速度/URDF 限位软减速；
//   全身模式：x 含腰部与双臂，共享的腰部列让两臂的任务在同一个问题里竞争，
//             分配由 λ（正则强度）与速度盒共同决定。
// 对 H 的条件数不敏感（坐标下降逐坐标精确投影，不依赖整体矩阵求逆）。
inline Eigen::VectorXd solveBoxQp(const Eigen::MatrixXd& J, const Eigen::VectorXd& v,
                                  const Eigen::VectorXd& lambda,
                                  const Eigen::VectorXd& vmax_up,
                                  const Eigen::VectorXd& vmax_dn)
{
    const Eigen::Index n = J.cols();
    if (n <= 0 || J.rows() <= 0) return Eigen::VectorXd::Zero(std::max<Eigen::Index>(0, n));

    Eigen::MatrixXd H = J.transpose() * J;
    for (Eigen::Index i = 0; i < n && i < lambda.size(); ++i)
        H(i, i) += lambda(i) * lambda(i);
    const Eigen::VectorXd c = -J.transpose() * v;
    const Eigen::VectorXd lo = -vmax_dn;
    const Eigen::VectorXd hi = vmax_up;

    Eigen::VectorXd x = H.ldlt().solve(-c);
    if (!x.allFinite()) x.setZero(n);
    x = x.cwiseMax(lo).cwiseMin(hi);

    for (int sweep = 0; sweep < 60; ++sweep)
    {
        double delta = 0.0;
        for (Eigen::Index i = 0; i < n; ++i)
        {
            double r = -c(i);
            for (Eigen::Index j = 0; j < n; ++j)
                if (j != i) r -= H(i, j) * x(j);
            const double xi = std::clamp(r / H(i, i), lo(i), hi(i));
            delta = std::max(delta, std::abs(xi - x(i)));
            x(i) = xi;
        }
        if (delta < 1e-9) break;
    }
    return x;
}
// ── 自碰撞速度约束 ────────────────────────────────────────────────────
//
// 碰撞对 k 的距离 d_k(q) 对关节速度的导数 ḋ_k = g_k·q̇，"不许撞上"就是
//
//     ḋ_k ≥ −ξ(d_k),  ξ(d) = clamp(approach·(d − safe)/(activate − safe), ±approach)
//
// 同一个入口服务 QP（传速度盒）与 DLS（传 nullptr，无盒）：
//   ① 先解不含碰撞约束的基线（有盒即盒约束 QP，无盒即 DLS）；
//   ② 违反的行当等式，用 KKT 重解 —— 任务在约束子空间里重新最优，而不是简单
//      减掉一维；夹盒后仍有违反，就按"间隙更小者优先"丢掉较远的一行重解；
//   ③ 约束集本身不可行（两对碰撞要求相反的退让方向）时保留最近的那条。
struct LinearizedConstraint
{
    Eigen::VectorXd a;
    double b{0.0};
    double distance{0.0};  // 当前间隙；冲突时越小越紧急
};

/// 把模型速度空间的约束投影到当前求解变量，右端 b = −ξ(d)。
/// ConstraintContainer 的元素只需有 .gradient（模型速度空间）与 .distance。
///
/// **软激活（ramp）**：硬约束在 d = activate 处凭空多出一行、右端还是非零的
/// −approach，于是 q̇ 会从"任务速度"一步跳到 −approach —— 这就是贴边时的一阶
/// 台阶。这里在 activate 内侧留出一条 band，用基线的实际接近速度 b_base 做插值：
///
///     w      = clamp((activate − d) / band, 0, 1)
///     b_soft = (1 − w)·b_base + w·(−ξ(d))
///
/// w = 0（d = activate）时约束恰好等于基线解 → **非绑定**，不会跳；
/// w = 1（d ≤ activate − band）时退化成原来的硬约束。
/// 只在基线本就会违反（b_base < −ξ(d)）时才生成行，否则这一行本来也不会被激活。
template <class ConstraintContainer>
inline std::vector<LinearizedConstraint> linearizeCollisionConstraints(
    const ConstraintContainer& constraints,
    const std::vector<Eigen::Index>& qp_to_model_v,
    double safe_distance, double activate_distance, double approach_vel,
    const Eigen::VectorXd* baseline = nullptr, double soft_band = 0.0)
{
    const double span = std::max(1e-6, activate_distance - safe_distance);
    const double gain = std::max(0.0, approach_vel);
    const Eigen::Index n = static_cast<Eigen::Index>(qp_to_model_v.size());
    const double band = std::clamp(soft_band, 0.0, std::max(0.0, span));

    std::vector<LinearizedConstraint> rows;
    rows.reserve(constraints.size());
    for (const auto& constraint : constraints)
    {
        LinearizedConstraint row;
        row.a.setZero(n);
        for (Eigen::Index i = 0; i < n; ++i)
        {
            const auto index = qp_to_model_v[static_cast<std::size_t>(i)];
            if (index < 0 || index >= constraint.gradient.size()) continue;
            row.a(i) = constraint.gradient[index];
        }
        if (row.a.squaredNorm() < 1e-12) continue;  // 该子系统动不了这对碰撞
        const double hard = std::clamp(gain * (constraint.distance - safe_distance) / span,
                                       -gain, gain);
        if (baseline && band > 1e-9 && baseline->size() == n)
        {
            const double by_baseline = row.a.dot(*baseline);  // 基线的实际接近速度
            if (by_baseline >= -hard - 1e-12) continue;       // 基线本就满足，不必加行
            const double w = std::clamp((activate_distance - constraint.distance) / band,
                                        0.0, 1.0);
            row.b = (1.0 - w) * by_baseline + w * (-hard);
        }
        else
        {
            row.b = -hard;
        }
        row.distance = constraint.distance;
        rows.push_back(std::move(row));
    }
    std::sort(rows.begin(), rows.end(), [](const LinearizedConstraint& a,
                                           const LinearizedConstraint& b) {
        return a.distance < b.distance;
    });
    return rows;
}

/// min 0.5·xᵀHx − gᵀx  s.t. A·x = b（KKT 直接解；退化时返回 false 由调用方丢行）。
inline bool solveEqualityConstrainedLsq(const Eigen::MatrixXd& H, const Eigen::VectorXd& g,
                                        const Eigen::MatrixXd& A, const Eigen::VectorXd& b,
                                        Eigen::VectorXd& x)
{
    const Eigen::Index n = H.rows();
    const Eigen::Index m = A.rows();
    if (n <= 0 || m <= 0) return false;

    Eigen::MatrixXd kkt = Eigen::MatrixXd::Zero(n + m, n + m);
    kkt.topLeftCorner(n, n) = H;
    kkt.topRightCorner(n, m) = A.transpose();
    kkt.bottomLeftCorner(m, n) = A;
    Eigen::VectorXd rhs(n + m);
    rhs.head(n) = g;
    rhs.tail(m) = b;

    const Eigen::VectorXd solution = kkt.ldlt().solve(rhs);
    if (!solution.allFinite()) return false;
    x = solution.head(n);
    // 行相关时 KKT 会给出发散解：交给调用方丢行重解，别把它灌进控制环。
    return x.allFinite() && x.norm() < 1e3;
}

/**
 * @brief 带碰撞速度约束的逆解（DLS 与 QP 共用）。
 *
 * H = JᵀJ + diag(λ²)，g = Jᵀv。vmax_up/vmax_dn 传 nullptr 表示**没有速度盒**
 * （DLS 路径），否则速度盒与碰撞约束一起参与。
 *
 * @param[out] applied 生效的约束条数（0 = 无冲突）。
 */
template <class ConstraintContainer>
inline Eigen::VectorXd solveWithCollisionConstraints(
    const Eigen::MatrixXd& J, const Eigen::VectorXd& v_des,
    const Eigen::VectorXd& lambda,
    const Eigen::VectorXd* vmax_up, const Eigen::VectorXd* vmax_dn,
    const std::vector<Eigen::Index>& qp_to_model_v,
    const ConstraintContainer& constraints,
    double safe_distance, double activate_distance, double approach_vel,
    int& applied, double soft_band = 0.0)
{
    applied = 0;
    const Eigen::Index n = J.cols();
    if (n <= 0 || J.rows() <= 0) return Eigen::VectorXd::Zero(std::max<Eigen::Index>(0, n));

    const bool box = vmax_up && vmax_dn;
    auto clamp_box = [&](Eigen::VectorXd& x) {
        if (!box) return;
        for (Eigen::Index i = 0; i < n; ++i)
        {
            const double hi = i < vmax_up->size() ? std::max(0.0, (*vmax_up)(i)) : 0.0;
            const double lo = i < vmax_dn->size() ? -std::max(0.0, (*vmax_dn)(i)) : 0.0;
            x(i) = std::clamp(x(i), lo, hi);
        }
    };

    Eigen::MatrixXd H = J.transpose() * J;
    for (Eigen::Index i = 0; i < n && i < lambda.size(); ++i)
        H(i, i) += lambda(i) * lambda(i);
    const Eigen::VectorXd g = J.transpose() * v_des;

    // ① 基线：有盒 → 盒约束 QP；无盒 → DLS（Jᵀ(JJᵀ+λ²)⁻¹，不在近奇异构型上
    //    走正规方程放大条件数）。
    Eigen::VectorXd x = box ? solveBoxQp(J, v_des, lambda, *vmax_up, *vmax_dn)
                            : solveDls(J, v_des, lambda.size() > 0 ? lambda(0) : 0.0);
    if (!x.allFinite()) x.setZero(n);
    clamp_box(x);

    // 基线解已经算出来了：用它做软激活的插值基准，消除 activate 处的一阶台阶。
    const std::vector<LinearizedConstraint> rows =
        linearizeCollisionConstraints(constraints, qp_to_model_v,
                                      safe_distance, activate_distance, approach_vel,
                                      &x, soft_band);
    if (rows.empty()) return x;

    // ② 活动集。rows 已按距离升序（最近在前）；active 也按"最近在前"维护，
    //    这样冲突时 pop_back() 丢掉的正好是最不紧急（最远）的那一条。
    std::vector<Eigen::Index> active;
    Eigen::MatrixXd A(0, n);
    Eigen::VectorXd b(0);
    auto build_active = [&]() {
        const Eigen::Index m = static_cast<Eigen::Index>(active.size());
        A.resize(m, n);
        b.resize(m);
        for (Eigen::Index i = 0; i < m; ++i)
        {
            const auto& row = rows[static_cast<std::size_t>(active[static_cast<std::size_t>(i)])];
            A.row(i) = row.a.transpose();
            b(i) = row.b;
        }
    };
    // 用 KKT 重解并把解写回 xv；行相关/发散时丢最不紧急的一行重试。
    auto try_resolve = [&](Eigen::VectorXd& xv) {
        Eigen::VectorXd candidate;
        bool ok = false;
        while (!active.empty())
        {
            build_active();
            if (solveEqualityConstrainedLsq(H, g, A, b, candidate))
            {
                clamp_box(candidate);
                ok = true;
                break;
            }
            active.pop_back();
        }
        if (ok) xv = candidate;
        return ok;
    };
    // active 里最紧的那条还差多少才满足（<=0 即满足）。
    auto active_shortfall = [&]() {
        double worst = 0.0;
        for (const auto index : active)
        {
            const auto& row = rows[static_cast<std::size_t>(index)];
            worst = std::max(worst, row.b - row.a.dot(x));
        }
        return worst;
    };

    for (int iteration = 0; iteration < 3; ++iteration)
    {
        // 把当前解仍违反的行加进活动集（最近的先加，保证 pop_back 丢最远的）。
        bool added = false;
        for (Eigen::Index k = 0; k < static_cast<Eigen::Index>(rows.size()); ++k)
        {
            if (std::find(active.begin(), active.end(), k) != active.end()) continue;
            if (rows[static_cast<std::size_t>(k)].a.dot(x) >= rows[static_cast<std::size_t>(k)].b - 1e-9)
                continue;
            active.push_back(k);
            added = true;
        }
        if (!added) break;
        if (!try_resolve(x)) break;

        // 夹盒可能把最近的约束又顶出去：丢更远的行重解，直到最近的满足或只剩它。
        while (active.size() > 1 && active_shortfall() > 1e-6)
        {
            active.pop_back();
            if (!try_resolve(x)) break;
        }
        if (active_shortfall() <= 1e-6) break;
    }
    applied = static_cast<int>(active.size());
    return x;
}
}
