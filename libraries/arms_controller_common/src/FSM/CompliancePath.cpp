#include "arms_controller_common/FSM/CompliancePath.h"

#include <algorithm>
#include <cmath>

namespace arms_controller_common::compliance_detail
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

Eigen::Vector3d unitOrZero(const Eigen::Vector3d& v)
{
    const double n = v.norm();
    return n > 1e-12 ? Eigen::Vector3d(v / n) : Eigen::Vector3d::Zero();
}

const char* kTooManySegments = "路径段数超过上限（角点太多或边太短）";
}  // namespace

double PathPlan::trapezoid_duration(double distance, double speed, double accel)
{
    if (distance <= 0.0 || speed <= 0.0) return 0.0;
    accel = std::max(accel, 1e-6);
    if (distance >= speed * speed / accel) return distance / speed + speed / accel;
    return 2.0 * std::sqrt(distance / accel);
}

double PathPlan::trapezoid_distance(double t, double distance, double speed, double accel)
{
    if (distance <= 0.0 || speed <= 0.0 || t <= 0.0) return 0.0;
    accel = std::max(accel, 1e-6);
    if (distance >= speed * speed / accel)
    {
        const double t_acc = speed / accel;
        const double d_acc = 0.5 * accel * t_acc * t_acc;
        if (t <= t_acc) return 0.5 * accel * t * t;
        const double t_cruise_end = t_acc + (distance - 2.0 * d_acc) / speed;
        if (t <= t_cruise_end) return d_acc + speed * (t - t_acc);
        const double t_dec = t - t_cruise_end;
        if (t_dec >= t_acc) return distance;
        return distance - d_acc + speed * t_dec - 0.5 * accel * t_dec * t_dec;
    }
    const double t_acc = std::sqrt(distance / accel);  // 加速到一半就减速
    if (t <= t_acc) return 0.5 * accel * t * t;
    if (t >= 2.0 * t_acc) return distance;
    const double t_dec = t - t_acc;
    return 0.5 * accel * t_acc * t_acc + accel * t_acc * t_dec - 0.5 * accel * t_dec * t_dec;
}

double PathPlan::trapezoid_speed(double t, double distance, double speed, double accel)
{
    if (distance <= 0.0 || speed <= 0.0 || t <= 0.0) return 0.0;
    accel = std::max(accel, 1e-6);
    if (distance >= speed * speed / accel)
    {
        const double t_acc = speed / accel;
        if (t <= t_acc) return accel * t;
        const double d_acc = 0.5 * accel * t_acc * t_acc;
        const double t_cruise_end = t_acc + (distance - 2.0 * d_acc) / speed;
        if (t <= t_cruise_end) return speed;
        const double t_dec = t - t_cruise_end;
        if (t_dec >= t_acc) return 0.0;
        return speed - accel * t_dec;
    }
    const double t_acc = std::sqrt(distance / accel);
    if (t <= t_acc) return accel * t;
    if (t >= 2.0 * t_acc) return 0.0;
    return accel * (2.0 * t_acc - t);
}

PathPlan::SCurveProfile PathPlan::makeSCurve(double length, double vmax, double amax, double jerk)
{
    SCurveProfile p;
    p.length = std::max(0.0, length);
    p.vmax = std::max(0.0, vmax);
    p.amax = std::max(1e-9, amax);
    p.jerk = std::max(1e-9, jerk);
    if (p.length <= 1e-12 || p.vmax <= 0.0) return p;

    // 加速段（0→v）的行程。对称 doubleS：d = 0.5·v·(2·t_j + t_a)。
    auto accel_distance = [&](double v) -> double
    {
        if (v <= 0.0) return 0.0;
        const double v_a = p.amax * p.amax / p.jerk;  // 两段 jerk 斜坡获得的速度
        if (v >= v_a)
        {
            const double t_j = p.amax / p.jerk;
            const double t_a = (v - v_a) / p.amax;
            return 0.5 * v * (2.0 * t_j + t_a);
        }
        const double t_j = std::sqrt(v / p.jerk);
        return v * t_j;
    };

    double v_peak = p.vmax;
    if (2.0 * accel_distance(v_peak) > p.length)
    {
        // 段太短，降峰值速度直到加减速行程正好填满。
        double lo = 0.0;
        double hi = p.vmax;
        for (int i = 0; i < 60; ++i)
        {
            const double mid = 0.5 * (lo + hi);
            if (2.0 * accel_distance(mid) <= p.length) lo = mid;
            else hi = mid;
        }
        v_peak = lo;
    }
    p.v_peak = v_peak;
    const double v_a = p.amax * p.amax / p.jerk;
    if (v_peak >= v_a)
    {
        p.t_j = p.amax / p.jerk;
        p.a_peak = p.amax;
        p.t_a = (v_peak - v_a) / p.amax;
    }
    else
    {
        p.t_j = std::sqrt(std::max(0.0, v_peak / p.jerk));
        p.a_peak = p.jerk * p.t_j;
        p.t_a = 0.0;
    }
    const double d_acc = accel_distance(v_peak);
    const double d_cruise = std::max(0.0, p.length - 2.0 * d_acc);
    p.t_cruise = v_peak > 1e-12 ? d_cruise / v_peak : 0.0;
    p.duration = 4.0 * p.t_j + 2.0 * p.t_a + p.t_cruise;
    return p;
}

void PathPlan::sampleSCurve(const SCurveProfile& p, double t, double& distance, double& speed)
{
    distance = 0.0;
    speed = 0.0;
    if (p.duration <= 1e-12)
    {
        distance = p.length;
        return;
    }
    double tr = std::clamp(t, 0.0, p.duration);
    double s = 0.0;
    double v = 0.0;
    double a = 0.0;

    auto jerk_step = [](double dt, double j, double a0, double v0, double s0,
                        double& a1, double& v1, double& s1)
    {
        const double a_initial = a0;
        const double v_initial = v0;
        const double s_initial = s0;
        a1 = a_initial + j * dt;
        v1 = v_initial + a_initial * dt + 0.5 * j * dt * dt;
        s1 = s_initial + v_initial * dt + 0.5 * a_initial * dt * dt +
             j * dt * dt * dt / 6.0;
    };
    auto const_step = [](double dt, double a0, double v0, double s0,
                         double& v1, double& s1)
    {
        const double v_initial = v0;
        const double s_initial = s0;
        v1 = v_initial + a0 * dt;
        s1 = s_initial + v_initial * dt + 0.5 * a0 * dt * dt;
    };

    // 1) jerk +j
    if (tr <= p.t_j)
    {
        jerk_step(tr, p.jerk, 0.0, 0.0, 0.0, a, v, s);
        distance = s;
        speed = v;
        return;
    }
    jerk_step(p.t_j, p.jerk, 0.0, 0.0, 0.0, a, v, s);
    tr -= p.t_j;

    // 2) 恒加速 +a_peak
    if (tr <= p.t_a)
    {
        const_step(tr, a, v, s, v, s);
        distance = s;
        speed = v;
        return;
    }
    const_step(p.t_a, a, v, s, v, s);
    tr -= p.t_a;

    // 3) jerk -j
    if (tr <= p.t_j)
    {
        jerk_step(tr, -p.jerk, a, v, s, a, v, s);
        distance = s;
        speed = v;
        return;
    }
    jerk_step(p.t_j, -p.jerk, a, v, s, a, v, s);
    tr -= p.t_j;

    // 4) 匀速
    if (tr <= p.t_cruise)
    {
        s += v * tr;
        distance = s;
        speed = v;
        return;
    }
    s += v * p.t_cruise;
    tr -= p.t_cruise;

    // 5) jerk -j（减速开始，a 从 0 往下）
    if (tr <= p.t_j)
    {
        jerk_step(tr, -p.jerk, 0.0, v, s, a, v, s);
        distance = s;
        speed = v;
        return;
    }
    jerk_step(p.t_j, -p.jerk, 0.0, v, s, a, v, s);
    tr -= p.t_j;

    // 6) 恒减速 -a_peak
    if (tr <= p.t_a)
    {
        const_step(tr, -p.a_peak, v, s, v, s);
        distance = s;
        speed = v;
        return;
    }
    const_step(p.t_a, -p.a_peak, v, s, v, s);
    tr -= p.t_a;

    // 7) jerk +j，回到 a=0、v=0
    const double dt = std::clamp(tr, 0.0, p.t_j);
    jerk_step(dt, p.jerk, a, v, s, a, v, s);
    distance = std::clamp(s, 0.0, p.length);
    speed = std::max(0.0, v);
}

std::string PathPlan::build(const std::vector<PathWaypoint>& waypoints,
                            const PathPlanLimits& limits)
{
    *this = PathPlan{};

    if (!std::isfinite(limits.speed) || limits.speed < 0.0) return "speed 不能为负";
    if (!std::isfinite(limits.accel) || limits.accel < 0.0) return "accel 不能为负";
    if (!std::isfinite(limits.blend_radius) || limits.blend_radius < 0.0)
        return "blend_radius 必须 >= 0";
    if (!std::isfinite(limits.lat_accel) || limits.lat_accel < 0.0)
        return "lat_accel 必须 >= 0";
    if (!std::isfinite(limits.dwell) || limits.dwell < 0.0)
        return "dwell 必须 >= 0";
    if (!std::isfinite(limits.jerk) || limits.jerk < 0.0)
        return "jerk 必须 >= 0";
    if (!std::isfinite(limits.duration) || limits.duration < 0.0)
        return "duration 必须 >= 0";

    closed_ = limits.closed;
    loops_ = std::max(1, limits.loops);
    dwell_ = limits.dwell;
    jerk_ = limits.jerk;

    // 去重：相邻重合点只保留一个；闭合时若首点被写了两遍则折掉尾部
    std::vector<PathWaypoint> pts;
    pts.reserve(waypoints.size());
    for (const auto& wp : waypoints)
    {
        if (!wp.position.allFinite() || !wp.orientation.coeffs().allFinite())
            return "角点含非有限值";
        // 零四元数 normalize() 之后是 NaN，会一路污染到下发指令 —— 提前拦掉。
        if (wp.orientation.coeffs().norm() < 1e-6)
            return "角点四元数长度为 0（应给单位四元数 0,0,0,1）";
        PathWaypoint item = wp;
        item.orientation.normalize();
        if (!pts.empty() && (item.position - pts.back().position).norm() < 1e-6)
        {
            pts.back().orientation = item.orientation;
            continue;
        }
        pts.push_back(item);
    }
    if (closed_ && pts.size() >= 2 &&
        (pts.front().position - pts.back().position).norm() < 1e-6)
        pts.pop_back();

    if (pts.size() < 2) return "角点去重后不足 2 个";
    if (closed_ && pts.size() < 3) return "闭合路径至少需要 3 个角点";
    if (pts.size() > kMaxWaypoints) return "角点太多（上限 128）";

    const std::size_t n = pts.size();
    // 显式圆弧（MoveC）：角点自带 via，直接建弓段，不做圆角过渡。
    // 第 0 个角点是路径起点，它的 kind 不参与建段；闭合路径的收尾段用它。
    bool explicit_arc = false;
    for (std::size_t k = (closed_ ? 0u : 1u); k < n; ++k)
    {
        if (pts[k].kind == 1)
        {
            if (!pts[k].via.allFinite()) return "圆弧 via 点含非有限值";
            explicit_arc = true;
        }
    }
    std::vector<Eigen::Vector3d> dir_in(n, Eigen::Vector3d::Zero());
    std::vector<Eigen::Vector3d> dir_out(n, Eigen::Vector3d::Zero());
    std::vector<double> turn(n, 0.0);
    std::vector<double> tangent(n, 0.0);
    std::vector<double> radii(n, 0.0);

    if (limits.blend_radius > 0.0 && !explicit_arc)
    {
        for (std::size_t k = 0; k < n; ++k)
        {
            if (!closed_ && (k == 0 || k + 1 == n)) continue;  // 开链两端不圆角
            const Eigen::Vector3d u_in =
                unitOrZero(pts[k].position - pts[(k + n - 1) % n].position);
            const Eigen::Vector3d u_out =
                unitOrZero(pts[(k + 1) % n].position - pts[k].position);
            if (u_in.isZero(1e-9) || u_out.isZero(1e-9)) continue;
            const double theta = std::acos(std::clamp(u_in.dot(u_out), -1.0, 1.0));
            if (theta < 1e-3 || theta > 170.0 * kPi / 180.0) continue;  // 共线 / 近反向
            dir_in[k] = u_in;
            dir_out[k] = u_out;
            turn[k] = theta;
            tangent[k] = limits.blend_radius * std::tan(0.5 * theta);
        }

        // 段长约束：两个角点的切线长之和不得超过边长的 kEdgeUse。
        // 取一个全局比例 —— 对称输入得到对称结果，且直线段一定保留。
        double scale = 1.0;
        const std::size_t edges = closed_ ? n : n - 1;
        for (std::size_t k = 0; k < edges; ++k)
        {
            const std::size_t nxt = (k + 1) % n;
            const double total = tangent[k] + tangent[nxt];
            if (total <= 0.0) continue;
            const double edge = (pts[nxt].position - pts[k].position).norm();
            scale = std::min(scale, kEdgeUse * edge / total);
        }
        scale = std::clamp(scale, 0.0, 1.0);
        for (std::size_t k = 0; k < n; ++k)
        {
            tangent[k] *= scale;
            if (tangent[k] <= 1e-12)
            {
                tangent[k] = 0.0;
                dir_in[k].setZero();
                dir_out[k].setZero();
                turn[k] = 0.0;
                continue;
            }
            const double r = tangent[k] / std::tan(0.5 * turn[k]);
            if (r < kMinRadius)
            {
                tangent[k] = 0.0;
                dir_in[k].setZero();
                dir_out[k].setZero();
                turn[k] = 0.0;
            }
            else
            {
                radii[k] = r;
            }
        }
    }

    std::vector<Eigen::Vector3d> entry(n, Eigen::Vector3d::Zero());
    std::vector<Eigen::Vector3d> exit(n, Eigen::Vector3d::Zero());
    for (std::size_t k = 0; k < n; ++k)
    {
        entry[k] = tangent[k] > 0.0 ? pts[k].position - dir_in[k] * tangent[k]
                                    : pts[k].position;
        exit[k] = tangent[k] > 0.0 ? pts[k].position + dir_out[k] * tangent[k]
                                   : pts[k].position;
    }

    auto add_line = [&](const Eigen::Vector3d& p0, const Eigen::Vector3d& p1,
                        const Eigen::Quaterniond& q0, const Eigen::Quaterniond& q1) -> bool {
        const double len = (p1 - p0).norm();
        if (len <= 1e-9) return true;  // 两段圆角贴在一起：直接跳过零长直线
        if (segment_count_ >= kMaxSegments) return false;
        Segment& seg = segments_[segment_count_++];
        seg.length = len;
        seg.kind = 0;
        seg.p0 = p0;
        seg.p1 = p1;
        seg.q0 = q0;
        seg.q1 = q1;
        // 段内姿态按 slerp 均分 → 角速度 = 轴 × (转角 / 段长)，与采样严格一致
        Eigen::Quaterniond rel = q1 * q0.conjugate();
        if (rel.w() < 0.0) rel.coeffs() *= -1.0;
        const double vec_norm = rel.vec().norm();
        const double angle = 2.0 * std::atan2(vec_norm, rel.w());
        if (angle > 1e-9 && vec_norm > 1e-12)
            seg.omega_per_meter = rel.vec() / vec_norm * (angle / len);
        return true;
    };

    auto add_arc = [&](std::size_t k) -> bool {
        if (segment_count_ >= kMaxSegments) return false;
        const Eigen::Vector3d u_in = dir_in[k];
        const Eigen::Vector3d u_out = dir_out[k];
        const double theta = turn[k];
        const double r = radii[k];
        const Eigen::Vector3d bisector = unitOrZero(u_out - u_in);
        const Eigen::Vector3d center =
            pts[k].position + bisector * (r / std::sin(0.5 * (kPi - theta)));
        Segment& seg = segments_[segment_count_++];
        seg.length = r * theta;
        seg.kind = 1;
        seg.center = center;
        seg.radius = r;
        seg.sweep = theta;
        seg.a0 = unitOrZero(entry[k] - center);
        seg.axis = unitOrZero(u_in.cross(u_out));
        seg.q0 = pts[k].orientation;
        seg.q1 = pts[k].orientation;
        return true;
    };

    /// MoveC：过 a、b、c 三点的圆弧（a = 上一角点，b = via，c = 本角点）。
    /// 三点共线时退化成直线。扫角始终为正（方向编码在 axis 里），且按轴侧
    /// 测角时 b 必在 c 之前，所以 b 一定落在 a → c 的这段弧上（劣弧/优弧由
    /// via 落在哪一侧自动决定）。
    /// 注意：**不能用一段圆弧表达整圆** —— c 与 a 重合时 ac=0，三点定不出圆，
    /// 上游的去重也会把重合点去掉；整圆请拆成 ≥2 段圆弧（例如两段半圆）。
    auto add_arc3 = [&](const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                        const Eigen::Vector3d& c, const Eigen::Quaterniond& q0,
                        const Eigen::Quaterniond& q1) -> bool {
        if (segment_count_ >= kMaxSegments) return false;
        const Eigen::Vector3d ab = b - a;
        const Eigen::Vector3d ac = c - a;
        const Eigen::Vector3d nrm = ab.cross(ac);
        const double nn = nrm.squaredNorm();
        if (nn < 1e-18) return add_line(a, c, q0, q1);   // 三点共线 → 直线
        // 外接圆心：三条中垂线的交点
        const Eigen::Vector3d center =
            a + (ac.squaredNorm() * nrm.cross(ab) + ab.squaredNorm() * ac.cross(nrm)) /
                    (2.0 * nn);
        const double radius = (a - center).norm();
        if (!(radius > kMinRadius)) return add_line(a, c, q0, q1);
        const Eigen::Vector3d u0 = unitOrZero(a - center);
        const Eigen::Vector3d axis = unitOrZero(nrm);
        // b、c 相对 a 的方位角，换到 [0, 2π) —— 保证 a → b → c 的先后顺序
        auto angle_of = [&](const Eigen::Vector3d& p) {
            const Eigen::Vector3d u = unitOrZero(p - center);
            double t = std::atan2(axis.dot(u0.cross(u)), u0.dot(u));
            if (t < 0.0) t += 2.0 * kPi;
            return t;
        };
        const double pb = angle_of(b);
        double pc = angle_of(c);
        if (pc <= pb + 1e-9) pc += 2.0 * kPi;
        const double sweep = pc;

        Segment& seg = segments_[segment_count_++];
        seg.length = radius * sweep;
        seg.kind = 1;
        seg.center = center;
        seg.radius = radius;
        seg.sweep = sweep;
        seg.a0 = u0;
        seg.axis = axis;
        seg.q0 = q0;
        seg.q1 = q1;
        // 圆弧段也可以带姿态变化：按弧长均分（与直线段的 omega_per_meter 一致）。
        Eigen::Quaterniond rel = q1 * q0.conjugate();
        if (rel.w() < 0.0) rel.coeffs() *= -1.0;
        const double vec_norm = rel.vec().norm();
        const double angle = 2.0 * std::atan2(vec_norm, rel.w());
        if (angle > 1e-9 && vec_norm > 1e-12 && seg.length > 1e-12)
            seg.omega_per_meter = rel.vec() / vec_norm * (angle / seg.length);
        return true;
    };

    /// 走到角点 k 的那一段：圆弧用 add_arc3，直线用 add_line（含圆角时的 entry）。
    auto add_edge = [&](std::size_t k, const Eigen::Vector3d& from) -> bool {
        const std::size_t prev = (k + n - 1) % n;
        if (pts[k].kind == 1)
            return add_arc3(from, pts[k].via, pts[k].position,
                            pts[prev].orientation, pts[k].orientation);
        return add_line(from, entry[k], pts[prev].orientation, pts[k].orientation);
    };

    if (closed_)
    {
        if (tangent[0] > 0.0 && !add_arc(0)) return kTooManySegments;
        Eigen::Vector3d cur = exit[0];
        for (std::size_t k = 1; k < n; ++k)
        {
            if (!add_edge(k, cur)) return kTooManySegments;
            if (tangent[k] > 0.0 && !add_arc(k)) return kTooManySegments;
            cur = exit[k];
        }
        if (tangent[0] <= 0.0)
        {
            if (!add_edge(0, cur)) return kTooManySegments;
        }
        else if (!add_line(cur, entry[0], pts[n - 1].orientation, pts[0].orientation))
            return kTooManySegments;
    }
    else
    {
        Eigen::Vector3d cur = pts[0].position;
        for (std::size_t k = 1; k < n; ++k)
        {
            if (!add_edge(k, cur)) return kTooManySegments;
            if (tangent[k] > 0.0 && !add_arc(k)) return kTooManySegments;
            cur = exit[k];
        }
    }

    for (std::size_t i = 0; i < segment_count_; ++i) length_ += segments_[i].length;
    if (!(length_ > 1e-9)) return "路径长度为 0";

    // 显式圆弧的曲率半径也是真实向心加速度约束：min_corner_radius 一并算上，
    // 这样 lat_accel 对圆弧同样生效（v ≤ √(a_lat·R)）。
    if (explicit_arc)
    {
        for (std::size_t i = 0; i < segment_count_; ++i)
        {
            if (segments_[i].kind != 1) continue;
            min_corner_radius_ = min_corner_radius_ > 0.0
                                     ? std::min(min_corner_radius_, segments_[i].radius)
                                     : segments_[i].radius;
        }
    }

    // 显式圆弧不做圆角过渡：若连接处切向不连续，必须段末停到 0，
    // 否则会在角点出现速度方向突变（不可执行）。相切连接则保持整条梯形。
    double max_joint_turn = 0.0;
    if (explicit_arc && segment_count_ >= 2)
    {
        auto tangent_at = [](const Segment& s, bool at_end) {
            if (s.kind == 0) return unitOrZero(s.p1 - s.p0);
            const double a = at_end ? s.sweep : 0.0;
            const Eigen::Vector3d perp = s.axis.cross(s.a0);
            return unitOrZero(-s.a0 * std::sin(a) + perp * std::cos(a));
        };
        const std::size_t joints = closed_ ? segment_count_ : segment_count_ - 1;
        for (std::size_t i = 0; i < joints; ++i)
        {
            const Eigen::Vector3d t0 = tangent_at(segments_[i], true);
            const Eigen::Vector3d t1 = tangent_at(segments_[(i + 1) % segment_count_], false);
            if (t0.isZero(1e-9) || t1.isZero(1e-9)) continue;
            max_joint_turn = std::max(
                max_joint_turn, std::acos(std::clamp(t0.dot(t1), -1.0, 1.0)));
        }
    }

    for (std::size_t k = 0; k < n; ++k)
    {
        if (!closed_ && (k == 0 || k + 1 == n)) continue;
        ++corner_count_;
        if (radii[k] > 0.0)
        {
            ++blended_corners_;
            min_corner_radius_ = min_corner_radius_ > 0.0
                                     ? std::min(min_corner_radius_, radii[k])
                                     : radii[k];
        }
    }

    // ── 速度规划 ──────────────────────────────────────────────────────
    // blend_radius <= 0：每段各自一条梯形曲线，段末速度归零 —— 角点停到 0
    //   再转向，速度方向不突变、法向加速度恒为 0。走折线用这个。
    // blend_radius >  0：保持原行为，整条路径一条梯形 + 圆弧过渡。
    stop_at_waypoints_ = !(limits.blend_radius > 0.0);
    if (explicit_arc && !stop_at_waypoints_ && max_joint_turn > 1e-3)
        stop_at_waypoints_ = true;

    const bool by_duration = std::isfinite(limits.duration) && limits.duration > 0.0;
    // dwell 只对“每段停到 0”且显式给定速度/加速度的路径有意义。
    // blend_radius>0 时整条路径一条梯形，duration 模式还要反解速度，均不插入停留。
    if (by_duration || !stop_at_waypoints_)
    {
        dwell_ = 0.0;
        jerk_ = 0.0;
    }
    double v_nom = limits.speed;
    double a_nom = limits.accel;
    if (by_duration)
    {
        // 给总时长时可以省略 speed/accel：用名义值起步，下面的等比缩放再调
        if (!(v_nom > 0.0)) v_nom = kDefaultSpeed;
        if (!(a_nom > 0.0)) a_nom = kDefaultAccel;
    }
    else
    {
        if (!(v_nom > 0.0)) return "speed 必须 > 0（或改给 duration）";
        if (!(a_nom > 0.0)) return "accel 必须 > 0（或改给 duration）";
    }

    // lat_accel 只约束圆角处的向心加速度，无圆角时无意义
    if (limits.lat_accel > 0.0 && min_corner_radius_ > 0.0)
        v_nom = std::min(v_nom, std::sqrt(limits.lat_accel * min_corner_radius_));
    if (!(v_nom > 1e-9)) return "速度上限为 0（lat_accel 与圆角半径不匹配）";

    // 单趟时长（给定 v/a 时）
    auto loop_time = [&](double v, double a) {
        if (!stop_at_waypoints_) return trapezoid_duration(length_, v, a);
        double t = 0.0;
        for (std::size_t i = 0; i < segment_count_; ++i)
            t += trapezoid_duration(segments_[i].length, v, a);
        return t;
    };

    // 时长控制：v→v/k、a→a/k² 时距离阈值 speed²/accel 不变，梯形形状（是否
    // 进入三角区）不变，每段时长严格变成 k 倍 —— 所以总时长也严格 k 倍。
    // 一次除法即可命中，不需要迭代。
    if (by_duration)
    {
        const double t_nom = loop_time(v_nom, a_nom);
        if (!(t_nom > 1e-12)) return "路径时长为 0（路径太短）";
        const double k = limits.duration / static_cast<double>(loops_) / t_nom;
        if (!(k > 1e-9)) return "duration 过小";
        v_nom /= k;
        a_nom /= (k * k);

        // 时长反解会把速度抬到任意值，必须再检查一次硬上限：
        // 前馈是开环量，规划速度必须与 QP 实际执行速度一致，不能事后夹。
        if (limits.max_speed > 0.0 && v_nom > limits.max_speed * (1.0 + 1e-9))
        {
            const double k_min = v_nom / limits.max_speed;
            const double t_min =
                loop_time(v_nom / k_min, a_nom / (k_min * k_min)) *
                static_cast<double>(loops_);
            char buf[256];
            std::snprintf(buf, sizeof(buf),
                          "duration %.2f s 太短：这条路径最短需要 %.2f s"
                          "（速度上限 %.0f mm/s，按此时长反解需 %.0f mm/s）",
                          limits.duration, t_min, limits.max_speed * 1000.0,
                          v_nom * 1000.0);
            return std::string(buf);
        }
    }

    if (!stop_at_waypoints_ && !closed_ && loops_ > 1)
    {
        // 整条路径一条梯形 → 圈边界处速度不为 0，无法掉头；旧实现会瞬移回起点。
        return "整条梯形（blend_radius>0）不支持开链多圈：会瞬移回起点；"
               "请用 blend_radius=0（每段停车，按往返执行）或设为 closed";
    }

    speed_ = v_nom;
    accel_ = a_nom;

    if (stop_at_waypoints_)
    {
        double t = 0.0;
        for (std::size_t i = 0; i < segment_count_; ++i)
        {
            seg_t0_[i] = t;
            if (jerk_ > 0.0)
            {
                segments_[i].scurve = makeSCurve(segments_[i].length, speed_, accel_, jerk_);
                t += segments_[i].scurve.duration;
            }
            else
            {
                t += trapezoid_duration(segments_[i].length, speed_, accel_);
            }
            t += dwell_;
        }
        seg_t0_[segment_count_] = t;   // 尾哨兵：单趟结束
        loop_duration_ = t;
        duration_ = loop_duration_ * static_cast<double>(loops_);
    }
    else
    {
        loop_duration_ = trapezoid_duration(length_, speed_, accel_);
        duration_ = trapezoid_duration(total_length(), speed_, accel_);
    }
    if (!(duration_ > 0.0)) return "路径时长为 0";
    return {};
}

void PathPlan::locate(double s, std::size_t& index, double& fraction) const
{
    double travelled = 0.0;
    for (std::size_t i = 0; i < segment_count_; ++i)
    {
        const double len = segments_[i].length;
        if (s <= travelled + len + 1e-12 || i + 1 == segment_count_)
        {
            index = i;
            const double local = std::clamp(s - travelled, 0.0, len);
            fraction = len > 1e-12 ? local / len : 0.0;
            return;
        }
        travelled += len;
    }
    index = segment_count_ > 0 ? segment_count_ - 1 : 0;
    fraction = 1.0;
}

void PathPlan::sample(double t, PathSample& out) const
{
    out = PathSample{};
    if (!valid()) return;

    std::size_t index = 0;
    double fraction = 0.0;
    double speed_now = 0.0;
    int loop = loops_ - 1;

    if (stop_at_waypoints_)
    {
        // 每段独立梯形：先按时刻定位段，再在段内解梯形。
        const double tc = std::clamp(t, 0.0, duration_);
        loop = loop_duration_ > 1e-12
                   ? std::clamp(static_cast<int>(tc / loop_duration_), 0, loops_ - 1)
                   : 0;
        double t_local = tc - static_cast<double>(loop) * loop_duration_;

        // 开链路径多圈 = 往返：奇数圈反向走。每段末速度都是 0（本轮就是
        // 按段独立梯形规划的），所以换向点两侧都静止，位置与速度都连续。
        // 旧实现每圈从 t_local=0 重来，等于在终点瞬移回起点。
        const bool reverse = !closed_ && (loop % 2 == 1);
        if (reverse) t_local = std::max(loop_duration_ - t_local, 0.0);

        for (std::size_t i = 0; i < segment_count_ - 1; ++i)
        {
            if (t_local < seg_t0_[i + 1]) { index = i; break; }
            index = i + 1;
        }
        const double tau = std::max(t_local - seg_t0_[index], 0.0);
        const double len = segments_[index].length;
        if (jerk_ > 0.0 && segments_[index].scurve.duration > 1e-12)
        {
            double dist = 0.0;
            double speed = 0.0;
            sampleSCurve(segments_[index].scurve, tau, dist, speed);
            fraction = len > 1e-12 ? std::clamp(dist / len, 0.0, 1.0) : 1.0;
            speed_now = speed;
        }
        else
        {
            fraction = len > 1e-12
                           ? std::clamp(trapezoid_distance(tau, len, speed_, accel_) / len, 0.0, 1.0)
                           : 1.0;
            speed_now = trapezoid_speed(tau, len, speed_, accel_);
        }
        if (reverse) speed_now = -speed_now;
    }
    else
    {
        const double total = total_length();
        const double s = trapezoid_distance(t, total, speed_, accel_);
        speed_now = trapezoid_speed(t, total, speed_, accel_);

        double s_local = length_;
        if (s < total - 1e-9)
        {
            s_local = std::fmod(std::max(s, 0.0), length_);
            loop = static_cast<int>(std::max(s, 0.0) / length_);
            loop = std::clamp(loop, 0, loops_ - 1);
        }

        locate(std::clamp(s_local, 0.0, length_), index, fraction);
    }
    if (segment_count_ == 0) return;

    const Segment& seg = segments_[index];
    if (seg.kind == 0)
    {
        out.position = seg.p0 + (seg.p1 - seg.p0) * fraction;
        out.orientation = seg.q0.slerp(fraction, seg.q1).normalized();
        const Eigen::Vector3d tangent = unitOrZero(seg.p1 - seg.p0);
        out.target_twist.head<3>() = tangent * speed_now;
        out.target_twist.tail<3>() = seg.omega_per_meter * speed_now;
    }
    else
    {
        const double angle = seg.sweep * fraction;
        const Eigen::Vector3d perp = seg.axis.cross(seg.a0);
        out.position =
            seg.center + (seg.a0 * std::cos(angle) + perp * std::sin(angle)) * seg.radius;
        // 圆弧段也可以带姿态变化（MoveC）：按弧长比例 slerp，与直线段一致。
        out.orientation = (seg.omega_per_meter.squaredNorm() > 0.0)
                              ? seg.q0.slerp(fraction, seg.q1).normalized()
                              : seg.q0;
        const Eigen::Vector3d tangent =
            unitOrZero(-seg.a0 * std::sin(angle) + perp * std::cos(angle));
        out.target_twist.head<3>() = tangent * speed_now;
        out.target_twist.tail<3>() = seg.omega_per_meter * speed_now;
    }
    out.loop = loop;
}

Eigen::Vector3d PathPlan::start_position() const
{
    PathSample s;
    sample(0.0, s);
    return s.position;
}

Eigen::Quaterniond PathPlan::start_orientation() const
{
    PathSample s;
    sample(0.0, s);
    return s.orientation;
}

Eigen::Vector3d PathPlan::end_position() const
{
    PathSample s;
    sample(duration_, s);
    return s.position;
}

std::vector<PathArcInfo> PathPlan::arcs() const
{
    std::vector<PathArcInfo> out;
    out.reserve(segment_count_);
    for (std::size_t i = 0; i < segment_count_; ++i)
    {
        const Segment& seg = segments_[i];
        if (seg.kind != 1) continue;
        PathArcInfo info;
        info.center = seg.center;
        info.radius = seg.radius;
        info.sweep = seg.sweep;
        const double ang = 0.5 * seg.sweep;
        info.mid = seg.center +
                   (seg.a0 * std::cos(ang) +
                    unitOrZero(seg.axis.cross(seg.a0)) * std::sin(ang)) *
                       seg.radius;
        out.push_back(info);
    }
    return out;
}
}  // namespace arms_controller_common::compliance_detail
