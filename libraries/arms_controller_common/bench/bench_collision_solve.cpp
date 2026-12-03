//
// bench_collision_solve — COMPLIANCE 每个控制周期的求解开销基准。
//
// 测四件事（全部用真实模型的碰撞对，不是合成数据）：
//   1) 碰撞检测          CollisionAvoidance::evaluate()      FK + FCL + 最近点雅可比
//   2) 单臂 QP           盒约束最小二乘（无碰撞约束）
//   3) 单臂 QP + 碰撞    活动集 KKT 重解（盒 + ḋ ≥ −ξ(d)）
//   4) 单臂 DLS + 碰撞   无速度盒的阻尼最小二乘 + KKT
//
// 用法：
//   bench_collision_solve <urdf> <task.info> [samples] [random|near_contact|near_home]
//                        [max_pairs] [budget_us]
//
//   random        关节限位内随机（含深穿透姿态，最坏情况）
//   near_contact  只保留最小距离落在 [safe, activate] 的构型（避让真正工作的区间）
//
//   urdf       : 控制器实际加载的规划 URDF（xacro 展开后）
//   task.info  : OCS2 任务文件，从中读 selfCollision.collisionLinkPairs
//
// 输出每个阶段的 mean/p50/p95/p99/max [µs]，以及与 500 Hz（2 ms）预算的占比。
//
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include "arms_controller_common/FSM/ComplianceSupport.h"
#include "arms_controller_common/utils/CollisionAvoidance.h"

namespace
{
    using SteadyClock = std::chrono::steady_clock;

    struct Stats
    {
        std::vector<double> us;
        void add(double value) { us.push_back(value); }
        void print(const char* name, double budget_us) const
        {
            if (us.empty()) return;
            std::vector<double> sorted = us;
            std::sort(sorted.begin(), sorted.end());
            auto at = [&sorted](double q) {
                const size_t i = std::min(sorted.size() - 1,
                    static_cast<size_t>(q * static_cast<double>(sorted.size() - 1)));
                return sorted[i];
            };
            double sum = 0.0;
            for (double v : sorted) sum += v;
            std::cout << std::left << std::setw(26) << name
                      << std::right << std::fixed << std::setprecision(1)
                      << std::setw(9) << sum / static_cast<double>(sorted.size())
                      << std::setw(9) << at(0.50)
                      << std::setw(9) << at(0.95)
                      << std::setw(9) << at(0.99)
                      << std::setw(9) << sorted.back()
                      << std::setw(9) << std::setprecision(2)
                      << 100.0 * (sum / static_cast<double>(sorted.size())) / budget_us << "%\n";
        }
    };

    struct Scene
    {
        pinocchio::Model model;
        pinocchio::GeometryModel geometry;
        std::vector<std::string> joint_names;
        std::vector<pinocchio::Index> q_index;
        Eigen::VectorXd lower;
        Eigen::VectorXd upper;
    };

    std::string trim(const std::string& s)
    {
        const auto begin = s.find_first_not_of(" \t\r\n");
        if (begin == std::string::npos) return {};
        const auto end = s.find_last_not_of(" \t\r\n");
        return s.substr(begin, end - begin + 1);
    }

    std::vector<std::pair<std::string, std::string>> loadLinkPairs(const std::string& info_path)
    {
        boost::property_tree::ptree pt;
        boost::property_tree::read_info(info_path, pt);
        std::vector<std::pair<std::string, std::string>> pairs;
        const auto& block = pt.get_child("selfCollision.collisionLinkPairs");
        for (const auto& kv : block)
        {
            const std::string data = kv.second.data();
            const auto comma = data.find(',');
            if (comma == std::string::npos) continue;
            pairs.emplace_back(trim(data.substr(0, comma)), trim(data.substr(comma + 1)));
        }
        return pairs;
    }

    // 控制器 joints 的顺序（与 ros2_control/common.yaml 一致）：腰 → 左臂 → 右臂 → 头。
    std::vector<std::string> controllerJointNames(const pinocchio::Model& model)
    {
        std::vector<std::string> names;
        auto add_series = [&](const char* prefix, int count) {
            for (int i = 1; i <= count; ++i)
            {
                const std::string candidate = std::string(prefix) + std::to_string(i);
                if (model.existJointName(candidate)) names.push_back(candidate);
            }
        };
        add_series("body_joint", 4);
        add_series("left_joint", 7);
        add_series("right_joint", 7);
        add_series("head_joint", 2);
        return names;
    }
}  // namespace

int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::cerr << "usage: " << argv[0] << " <urdf> <task.info> [samples]\n";
        return 2;
    }
    const std::string urdf_path = argv[1];
    const std::string info_path = argv[2];
    const int samples = argc > 3 ? std::max(1, std::atoi(argv[3])) : 2000;
    const std::string sampling = argc > 4 ? argv[4] : "random";
    const bool near_contact = sampling == "near_contact";
    const std::size_t max_pairs = argc > 5 ? static_cast<std::size_t>(std::max(0, std::atoi(argv[5]))) : 0;
    const double budget_us_param = argc > 6 ? std::max(0.0, std::atof(argv[6])) : 0.0;

    Scene scene;
    pinocchio::urdf::buildModel(urdf_path, scene.model);
    pinocchio::urdf::buildGeom(scene.model, urdf_path, pinocchio::COLLISION, scene.geometry);

    const auto link_pairs = loadLinkPairs(info_path);
    std::vector<std::pair<std::string, std::vector<pinocchio::GeomIndex>>> per_link;
    for (pinocchio::GeomIndex i = 0; i < scene.geometry.geometryObjects.size(); ++i)
    {
        const std::string& name = scene.geometry.geometryObjects[i].name;
        const auto underscore = name.rfind('_');
        const std::string link = underscore == std::string::npos ? name : name.substr(0, underscore);
        bool found = false;
        for (auto& entry : per_link)
        {
            if (entry.first == link) { entry.second.push_back(i); found = true; break; }
        }
        if (!found) per_link.emplace_back(link, std::vector<pinocchio::GeomIndex>{i});
    }
    auto lookup = [&per_link](const std::string& link) -> const std::vector<pinocchio::GeomIndex>* {
        for (const auto& entry : per_link)
            if (entry.first == link) return &entry.second;
        return nullptr;
    };
    size_t missing = 0;
    for (const auto& pair : link_pairs)
    {
        const auto* first = lookup(pair.first);
        const auto* second = lookup(pair.second);
        if (!first || !second) { ++missing; continue; }
        for (const auto a : *first)
            for (const auto b : *second)
                scene.geometry.addCollisionPair(
                    pinocchio::CollisionPair(std::min(a, b), std::max(a, b)));
    }

    scene.joint_names = controllerJointNames(scene.model);
    for (const auto& name : scene.joint_names)
    {
        const auto id = scene.model.getJointId(name);
        scene.q_index.push_back(scene.model.joints[id].idx_q());
    }
    scene.lower.resize(static_cast<Eigen::Index>(scene.joint_names.size()));
    scene.upper.resize(static_cast<Eigen::Index>(scene.joint_names.size()));
    for (size_t i = 0; i < scene.joint_names.size(); ++i)
    {
        scene.lower(static_cast<Eigen::Index>(i)) = scene.model.lowerPositionLimit(scene.q_index[i]);
        scene.upper(static_cast<Eigen::Index>(i)) = scene.model.upperPositionLimit(scene.q_index[i]);
    }

    arms_controller_common::CollisionAvoidance collision;
    if (!collision.configure(scene.model, scene.geometry, scene.joint_names))
    {
        std::cerr << "CollisionAvoidance::configure() failed\n";
        return 1;
    }

    std::cout << "\n=== scene ===\n"
              << "urdf            : " << urdf_path << "\n"
              << "task.info       : " << info_path << "\n"
              << "model nq/nv     : " << scene.model.nq << " / " << scene.model.nv << "\n"
              << "controller DOF  : " << scene.joint_names.size() << "\n"
              << "link pairs      : " << link_pairs.size() << " (missing links: " << missing << ")\n"
              << "collision pairs : " << collision.pairCount() << "\n"
              << "samples         : " << samples << " (" << sampling << ")\n"
              << "pairs per tick  : " << (max_pairs == 0 ? std::string("all") : std::to_string(max_pairs)) << "\n"
              << "FCL budget      : " << (budget_us_param > 0.0 ? std::to_string(budget_us_param) + " us" : std::string("unlimited")) << "\n";

    const double safe = 0.02, activate = 0.06, approach = 0.02;
    const Eigen::Index controller_dof = static_cast<Eigen::Index>(scene.joint_names.size());
    const std::vector<Eigen::Index> full_map = collision.velocityMap();

    // 采样构型：一半随机，一半往"手臂收进躯干"的方向偏置 —— 让约束真正进入
    // 活动集，测到的才是难例而不是空转。
    std::mt19937 rng(20261130u);
    std::vector<std::vector<double>> poses;
    poses.reserve(static_cast<size_t>(samples));
    for (int s = 0; s < samples; ++s)
    {
        std::vector<double> q(static_cast<size_t>(controller_dof));
        for (Eigen::Index i = 0; i < controller_dof; ++i)
        {
            const double lo = scene.lower(i), hi = scene.upper(i);
            const double span = std::max(1e-3, hi - lo);
            std::uniform_real_distribution<double> d(0.0, 1.0);
            const bool inward = near_contact || (s % 2) == 1;
            if (inward && i < 18)
                q[static_cast<size_t>(i)] = lo + std::clamp(0.55 + 0.25 * d(rng), 0.0, 1.0) * span;
            else
                q[static_cast<size_t>(i)] = lo + d(rng) * span;
        }
        poses.push_back(std::move(q));
    }

    // near_contact：拒绝采样，只保留避让真正介入的构型带。
    if (near_contact)
    {
        std::vector<std::vector<double>> selected;
        selected.reserve(poses.size());
        std::vector<arms_controller_common::CollisionAvoidance::Constraint> probe_rows;
        for (const auto& pose : poses)
        {
            collision.setJointPositions(pose);
            const double d = collision.evaluate(0.06, 4, probe_rows, max_pairs, budget_us_param);
            if (d >= 0.02 && d < 0.06) selected.push_back(pose);
        }
        std::cout << "near_contact : kept " << selected.size() << " / " << poses.size()
                  << " poses with 0.02 <= d < 0.06 m\n";
        if (!selected.empty()) poses = std::move(selected);
    }

    auto now_us = []() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   SteadyClock::now().time_since_epoch()).count() / 1000.0;
    };

    std::vector<arms_controller_common::CollisionAvoidance::Constraint> constraints;

    // 一条"路径"：split = 单臂 7 变量（分体模式），joint = 腰+双臂 15 变量（WBC 联合 QP）。
    struct Path
    {
        const char* name;
        Eigen::Index dof;
        std::vector<Eigen::Index> map;
        Eigen::MatrixXd J;
    };

    std::vector<Path> paths;
    {
        // 单臂：取左臂那 7 列（控制器顺序里 arm_offset=4，分体模式 arm_offset=0 同理）。
        Path arm_path;
        arm_path.name = "single arm (7)";
        arm_path.dof = 7;
        const size_t arm_first = scene.joint_names.size() > 18 ? 4 : 0;  // 有腰时手臂从 4 开始
        arm_path.map.assign(full_map.begin() + static_cast<long>(arm_first),
                            full_map.begin() + static_cast<long>(arm_first + 7));
        arm_path.J = Eigen::MatrixXd::Zero(6, arm_path.dof);
        for (Eigen::Index i = 0; i < arm_path.dof; ++i) arm_path.J(i % 6, i) = 1.0;
        paths.push_back(std::move(arm_path));

        Path joint_path;
        joint_path.name = scene.joint_names.size() >= 15 ? "wbc / waist+arms (15)"
                                                        : "split / both arms (14)";
        joint_path.dof = std::min<Eigen::Index>(15, controller_dof);
        joint_path.map.assign(full_map.begin(), full_map.begin() + joint_path.dof);
        joint_path.J = Eigen::MatrixXd::Zero(6, joint_path.dof);
        for (Eigen::Index i = 0; i < joint_path.dof; ++i) joint_path.J(i % 6, i) = 1.0;
        paths.push_back(std::move(joint_path));
    }

    // 预热：FCL / 内存池 / 缓存进入稳态
    for (int w = 0; w < 200; ++w)
    {
        collision.setJointPositions(poses[static_cast<size_t>(w % poses.size())]);
        collision.evaluate(activate, 4, constraints);
    }

    Stats eval_stats;
    int constraint_frames = 0;
    std::size_t fcl_pairs_total = 0;
    std::size_t candidate_total = 0;

    // ① 碰撞检测单独计时（与求解路径无关，只测一次）
    for (const auto& pose : poses)
    {
        const double t0 = now_us();
        collision.setJointPositions(pose);
        collision.evaluate(activate, 4, constraints, max_pairs, budget_us_param);
        eval_stats.add(now_us() - t0);
        fcl_pairs_total += collision.lastEvaluatedPairs();
        candidate_total += collision.lastCandidatePairs();
        if (!constraints.empty()) ++constraint_frames;
    }

    const double budget_us = 2000.0;  // 500 Hz
    std::cout << "\n=== per-call latency [us] ===\n"
              << std::left << std::setw(26) << "stage"
              << std::right << std::setw(9) << "mean"
              << std::setw(9) << "p50" << std::setw(9) << "p95"
              << std::setw(9) << "p99" << std::setw(9) << "max"
              << std::setw(9) << "of 2ms" << "\n";
    eval_stats.print("collision evaluate", budget_us);

    for (auto& path : paths)
    {
        const Eigen::VectorXd lambda = Eigen::VectorXd::Constant(path.dof, 0.1);
        const Eigen::VectorXd lambda_dls = Eigen::VectorXd::Constant(path.dof, 0.05);
        const Eigen::VectorXd vmax_up = Eigen::VectorXd::Constant(path.dof, 0.8);
        const Eigen::VectorXd vmax_dn = vmax_up;

        Stats qp_stats, qp_collision_stats, dls_collision_stats;
        int active_frames = 0;
        int conflict_frames = 0;
        int priority_failures = 0;

        for (const auto& pose : poses)
        {
            collision.setJointPositions(pose);
            collision.evaluate(activate, 4, constraints, max_pairs, budget_us_param);

            // 任务：**故意**以 5 cm/s 沿最近那对碰撞的距离梯度反方向推进，即
            // ḋ = -0.05 m/s。这是求解器的对头（所有受约束的构型都必须动用
            // 活动集），用来量"避让真正介入时"的开销；随机构型里的自然任务
            // 只有约 1/4 会真的顶到约束。
            Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, path.dof);
            Eigen::VectorXd v_des = Eigen::VectorXd::Zero(6);
            if (!constraints.empty())
            {
                Eigen::VectorXd g = Eigen::VectorXd::Zero(path.dof);
                for (Eigen::Index i = 0; i < path.dof &&
                     i < static_cast<Eigen::Index>(path.map.size()); ++i)
                {
                    const auto index = path.map[static_cast<size_t>(i)];
                    if (index < 0) continue;
                    g(i) = constraints.front().gradient[index];
                }
                const double gn = g.norm();
                if (gn > 1e-9)
                {
                    J.row(0) = (g / gn).transpose();
                    // 目标 ḋ = -3 cm/s：关节速度按 |∂d/∂q| 反算（多数碰撞对的
                    // 梯度只有 0.05~0.3 m/rad，直接用 5 cm/s 的关节速度根本
                    // 顶不到约束），并夹在速度盒内。
                    const double wanted = 0.03 / gn;
                    v_des(0) = -std::min(wanted, 0.8);
                }
                else
                {
                    J = path.J;
                    v_des(0) = 0.05;
                }
            }
            else
            {
                J = path.J;
                v_des(0) = 0.05;
            }

            // ② 盒约束 QP（无碰撞约束）：基线
            double t = now_us();
            const Eigen::VectorXd x_qp =
                arms_controller_common::compliance_detail::solveBoxQp(
                    J, v_des, lambda, vmax_up, vmax_dn);
            qp_stats.add(now_us() - t);
            if (!x_qp.allFinite())
            {
                std::cerr << "non-finite baseline QP\n";
                return 1;
            }

            if (constraints.empty())
            {
                // 无约束时带避让的路径与基线等价，直接复用基线耗时。
                qp_collision_stats.add(now_us() - t);
                dls_collision_stats.add(now_us() - t);
                continue;
            }

            // ③ QP + 碰撞约束（活动集 KKT）
            t = now_us();
            int applied = 0;
            const Eigen::VectorXd x_qc =
                arms_controller_common::compliance_detail::solveWithCollisionConstraints(
                    J, v_des, lambda, &vmax_up, &vmax_dn, path.map, constraints,
                    safe, activate, approach, applied);
            qp_collision_stats.add(now_us() - t);
            if (applied > 0) ++active_frames;

            // ④ DLS（无盒）+ 碰撞约束
            t = now_us();
            int applied_dls = 0;
            const Eigen::VectorXd x_dc =
                arms_controller_common::compliance_detail::solveWithCollisionConstraints(
                    J, v_des, lambda_dls, nullptr, nullptr, path.map, constraints,
                    safe, activate, approach, applied_dls);
            dls_collision_stats.add(now_us() - t);

            if (!x_qc.allFinite() || !x_dc.allFinite())
            {
                std::cerr << "non-finite solution\n";
                return 1;
            }

            // 约束集可能本身不可行：两对碰撞要求相反的退让方向时，任何速度都无法
            // 同时满足。此时按"间隙更小者优先"保留最近的那条 —— 所以只把"最近的
            // 那条仍被违反"算作求解器的问题，其余残差记为物理冲突。
            const auto linearized = arms_controller_common::compliance_detail::
                linearizeCollisionConstraints(constraints, path.map, safe, activate, approach);
            bool nearest_ok = true;
            int residual_rows = 0;
            for (std::size_t i = 0; i < linearized.size(); ++i)
            {
                if (linearized[i].a.dot(x_qc) >= linearized[i].b - 1e-6) continue;
                if (i == 0) nearest_ok = false;
                ++residual_rows;
            }
            if (!nearest_ok) ++priority_failures;
            if (residual_rows > 0) ++conflict_frames;
        }

        std::cout << "\n--- " << path.name << " ---\n";
        qp_stats.print("QP (box only)", budget_us);
        qp_collision_stats.print("QP + collision (KKT)", budget_us);
        dls_collision_stats.print("DLS + collision (KKT)", budget_us);
        std::cout << "active set engaged      : " << active_frames << " / "
                  << constraint_frames << " constrained frames\n"
                  << "conflicting rows        : " << conflict_frames
                  << " frames (physically inconsistent pair directions)\n"
                  << "nearest-pair prioritized : " << (priority_failures == 0 ? "yes" : "NO")
                  << " (" << priority_failures << " failures)\n";
    }

    // 500 Hz 里的摊薄成本：碰撞检测 50 Hz 刷新 + 每周期求解（用检测与基线的中位数）。
    std::vector<double> eval_us = eval_stats.us;
    std::sort(eval_us.begin(), eval_us.end());
    const double eval_median = eval_us.empty() ? 0.0 : eval_us[eval_us.size() / 2];
    std::cout << "\nbroadphase: " << (double)fcl_pairs_total / std::max<size_t>(1, poses.size())
              << " FCL pairs evaluated per tick ("
              << (double)candidate_total / std::max<size_t>(1, poses.size())
              << " candidates passed the sphere test, " << collision.pairCount()
              << " configured)\n"
              << "\nframes with constraints : " << constraint_frames << " / " << samples
              << std::fixed << std::setprecision(1)
              << "  (" << 100.0 * constraint_frames / std::max(1, samples) << "%)\n"
              << "\n500 Hz budget, collision refreshed at 50 Hz:\n"
              << "  evaluate = " << std::setprecision(2) << eval_median
              << " us, amortized /10 = " << eval_median / 10.0 << " us per cycle\n"
              << "  (add the solve row of interest above for the per-cycle total)\n";
    return 0;
}
