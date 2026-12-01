//
// MarkerScene 实现。
//
// 结构：所有 marker 走同一条路径（applyVisibility → showEntry / hideEntry），
// 差异全部来自 marker/MarkerSpec.h。本文件不出现"按 marker 名字"的分支，
// 只出现"按 MarkerKind"的分支（三种交互形态）。
//
// 关键点：
//   * 每次 rebuild 都会重新 insert（覆盖式），这样切换单次/连续时外形才会更新；
//     visible 标志只用于"首次显示要做点什么"的判定，不是"有没有插进去"。
//   * 提交（applyChanges）是节流的：一半间隔内立即提交，否则挂起到下一次 tick。
//
#include "arms_target_manager/marker/MarkerScene.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <utility>

#include <tf2/exceptions.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "arms_target_manager/detail/PoseFilters.h"

namespace arms_ros2_control::command
{
    namespace
    {
        /** 实测位姿刷新显示的节流：约 30 Hz。 */
        constexpr double kMeasuredThrottleSec = 1.0 / 30.0;
        /** 胸部关节目标"变化"的判定阈值。 */
        constexpr double kJointChangeThreshold = 1e-4;

        Eigen::Isometry3d toIsometry(const geometry_msgs::msg::Pose& pose)
        {
            Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
            tf.translation() =
                Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
            Eigen::Quaterniond q(
                pose.orientation.w, pose.orientation.x,
                pose.orientation.y, pose.orientation.z);
            if (!q.coeffs().allFinite() || q.norm() < 1e-9)
            {
                q = Eigen::Quaterniond::Identity();
            }
            else
            {
                q.normalize();
            }
            tf.linear() = q.toRotationMatrix();
            return tf;
        }

        geometry_msgs::msg::Pose toPose(const Eigen::Isometry3d& tf)
        {
            geometry_msgs::msg::Pose pose;
            pose.position.x = tf.translation().x();
            pose.position.y = tf.translation().y();
            pose.position.z = tf.translation().z();
            const Eigen::Quaterniond q(tf.linear());
            pose.orientation.w = q.w();
            pose.orientation.x = q.x();
            pose.orientation.y = q.y();
            pose.orientation.z = q.z();
            return pose;
        }

        /**
         * @brief 关节目标是否真的变了
         *
         * 第一帧只用于建立基准，不算变化：否则启动时会被当成一次用户操作。
         */
        bool jointTargetChanged(const std::vector<double>& previous,
                                const std::vector<double>& current)
        {
            if (previous.empty())
            {
                return false;
            }
            if (previous.size() != current.size())
            {
                return !current.empty();
            }
            for (std::size_t i = 0; i < current.size(); ++i)
            {
                if (std::abs(current[i] - previous[i]) > kJointChangeThreshold)
                {
                    return true;
                }
            }
            return false;
        }
    } // namespace

    MarkerScene::MarkerScene(rclcpp::Node::SharedPtr node,
                             std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                             std::string fixed_frame,
                             bool dual_arm,
                             double update_interval,
                             Ports ports)
        : node_(std::move(node))
          , tf_buffer_(std::move(tf_buffer))
          , fixed_frame_(std::move(fixed_frame))
          , update_interval_(update_interval)
          , ports_(std::move(ports))
          , builder_(fixed_frame_)
          , dual_arm_(dual_arm)
          , last_commit_time_(node_->now())
    {
        // 初始位姿与参数在构造期一次性就位：调用方在 start() 之前就会用
        // headEnabled() / exists() 做显示决策，这里不能留空。
        for (std::size_t i = 0; i < kMarkerCount; ++i)
        {
            const MarkerSpec& spec = kMarkerSpecs[i];
            Entry& e = entries_[i];

            e.pose.position.x = spec.default_position[0];
            e.pose.position.y = spec.default_position[1];
            e.pose.position.z = spec.default_position[2];
            e.pose.orientation.w = 1.0;

            if (spec.tf_link_param != nullptr)
            {
                if (!node_->has_parameter(spec.tf_link_param))
                {
                    node_->declare_parameter<std::string>(
                        spec.tf_link_param, spec.tf_link_default);
                }
                e.tf_link = node_->get_parameter(spec.tf_link_param).as_string();
            }

            if (spec.enable_param != nullptr)
            {
                if (!node_->has_parameter(spec.enable_param))
                {
                    node_->declare_parameter<bool>(spec.enable_param, false);
                }
                e.enabled = node_->get_parameter(spec.enable_param).as_bool();
            }
        }
    }

    // =====================================================================
    // 1. 启动与重建
    // =====================================================================

    void MarkerScene::start()
    {
        server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>(
            "arms_target_manager", node_);

        buildMenus();

        const Snapshot snapshot = currentSnapshot();
        applyVisibility(snapshot);
        applyMenus(snapshot);
        commit();

        const auto period = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::duration<double>(update_interval_));
        timer_ = node_->create_wall_timer(period, [this]() { tick(); });

        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ marker 场景已启动：%zu 个目标，固定系 %s，提交间隔 %.0f ms",
                    kMarkerCount, fixed_frame_.c_str(), update_interval_ * 1000.0);
    }

    void MarkerScene::rebuild()
    {
        if (!server_)
        {
            return;
        }
        const Snapshot snapshot = currentSnapshot();
        applyVisibility(snapshot);
        applyMenus(snapshot);
        commit();
    }

    // =====================================================================
    // 2. 快照与准入
    // =====================================================================

    MarkerScene::Snapshot MarkerScene::currentSnapshot() const
    {
        return ports_.snapshot ? ports_.snapshot() : Snapshot{};
    }

    bool MarkerScene::exists(MarkerId id) const
    {
        switch (id)
        {
            case MarkerId::ArmRight:
                return dual_arm_;
            case MarkerId::Head:
                return entry(MarkerId::Head).enabled;
            default:
                return true;
        }
    }

    bool MarkerScene::shouldShow(MarkerId id, const Snapshot& snapshot) const
    {
        return exists(id) && snapshot.show[markerIndex(id)];
    }

    bool MarkerScene::interactive(MarkerId id, const Snapshot& snapshot) const
    {
        // 胸部/底盘始终可拖：它们是遥操作的主目标，缩到不可见就没法调试了。
        return exists(id) && (markerSpec(id).always_live || snapshot.enable_interaction);
    }

    // =====================================================================
    // 3. 可见性
    // =====================================================================

    void MarkerScene::applyVisibility(const Snapshot& snapshot)
    {
        if (!server_)
        {
            return;
        }
        for (std::size_t i = 0; i < kMarkerCount; ++i)
        {
            const MarkerId id = static_cast<MarkerId>(i);
            if (shouldShow(id, snapshot))
            {
                showEntry(id, snapshot);
            }
            else
            {
                hideEntry(id);
            }
        }
    }

    void MarkerScene::showEntry(MarkerId id, const Snapshot& snapshot)
    {
        Entry& e = entry(id);
        const MarkerSpec& spec = markerSpec(id);

        if (!e.visible)
        {
            // 首次显示（或重新显示）：先对齐到"机器人现在在哪"，
            // 避免 marker 从上一轮的旧位姿跳过来。
            if (!e.tf_link.empty())
            {
                if (!syncFromTf(id))
                {
                    hideEntry(id);
                    return;
                }
            }
            else if (spec.refresh_on_show)
            {
                (void)refreshFromMeasured(id);
            }
        }

        auto marker = builder_.build(id, e.pose, snapshot.mode, interactive(id, snapshot));
        if (marker.controls.empty())
        {
            // 空 controls 会让 RViz 段错误：宁可不显示，也不能发出去。
            hideEntry(id);
            return;
        }

        server_->insert(marker);
        server_->setCallback(
            marker.name,
            [this](const FeedbackPtr& feedback)
            {
                if (ports_.on_feedback)
                {
                    ports_.on_feedback(feedback);
                }
            });
        if (e.menu)
        {
            e.menu->apply(*server_, marker.name);
        }
        e.visible = true;
    }

    void MarkerScene::hideEntry(MarkerId id)
    {
        Entry& e = entry(id);
        if (e.visible && server_)
        {
            server_->erase(markerName(id));
        }
        e.visible = false;
    }

    // =====================================================================
    // 4. 菜单
    // =====================================================================

    void MarkerScene::buildMenus()
    {
        for (std::size_t i = 0; i < kMarkerCount; ++i)
        {
            const MarkerId id = static_cast<MarkerId>(i);
            Entry& e = entries_[i];
            e.menu = std::make_shared<interactive_markers::MenuHandler>();

            e.send = e.menu->insert(
                "发送目标",
                [this, id](const FeedbackPtr& /*feedback*/)
                {
                    if (ports_.on_send)
                    {
                        ports_.on_send(id);
                    }
                });

            // 两个方向各一条，靠可见性切换——MenuHandler 不支持改标题，
            // 只放一条就得每次重建整个菜单。
            e.to_continuous = e.menu->insert(
                "切换到连续发布",
                [this](const FeedbackPtr& /*feedback*/)
                {
                    if (ports_.on_toggle_mode)
                    {
                        ports_.on_toggle_mode();
                    }
                });
            e.to_single = e.menu->insert(
                "切换到单次发布",
                [this](const FeedbackPtr& /*feedback*/)
                {
                    if (ports_.on_toggle_mode)
                    {
                        ports_.on_toggle_mode();
                    }
                });

            if (id == MarkerId::ArmLeft || id == MarkerId::ArmRight)
            {
                e.dual = e.menu->insert(
                    "发送双臂",
                    [this](const FeedbackPtr& /*feedback*/)
                    {
                        if (ports_.on_send_dual)
                        {
                            ports_.on_send_dual();
                        }
                    });
            }
        }
    }

    void MarkerScene::applyMenus(const Snapshot& snapshot)
    {
        if (!server_)
        {
            return;
        }

        const bool continuous = snapshot.mode == MarkerState::Continuous;
        const bool both_arms = entry(MarkerId::ArmLeft).visible &&
            entry(MarkerId::ArmRight).visible;

        for (std::size_t i = 0; i < kMarkerCount; ++i)
        {
            Entry& e = entries_[i];
            if (!e.menu)
            {
                continue;
            }

            // 连续模式下没有"发送"的必要；单次模式下才需要手动发一次。
            e.menu->setVisible(e.send, !continuous);
            e.menu->setVisible(e.to_single, !snapshot.movej && continuous);
            e.menu->setVisible(e.to_continuous, !snapshot.movej && !continuous);

            const MarkerId id = static_cast<MarkerId>(i);
            if (id == MarkerId::ArmLeft || id == MarkerId::ArmRight)
            {
                e.menu->setVisible(e.dual, dual_arm_ && !continuous && both_arms);
            }

            if (e.visible)
            {
                e.menu->reApply(*server_);
            }
        }
    }

    // =====================================================================
    // 5. 位姿写入与读取
    // =====================================================================

    void MarkerScene::setPose(MarkerId id, const geometry_msgs::msg::Pose& pose)
    {
        Entry& e = entry(id);
        e.pose = pose;
        if (server_ && e.visible)
        {
            pushPose(id, pose);
            commit();
        }
    }

    geometry_msgs::msg::Pose MarkerScene::pose(MarkerId id) const
    {
        return entry(id).pose;
    }

    void MarkerScene::pushPose(MarkerId id, const geometry_msgs::msg::Pose& pose)
    {
        if (!server_)
        {
            return;
        }
        std_msgs::msg::Header header;
        header.frame_id = fixed_frame_;
        // stamp=0：让 RViz 每帧重新换算到 Fixed Frame，避免拖动一个带动另一个。
        header.stamp.sec = 0;
        header.stamp.nanosec = 0;
        server_->setPose(markerName(id), pose, header);
    }

    void MarkerScene::commit()
    {
        if (!server_ || pending_)
        {
            return;
        }
        const auto now = node_->now();
        if ((now - last_commit_time_).seconds() >= update_interval_ * 0.5)
        {
            server_->applyChanges();
            last_commit_time_ = now;
            return;
        }
        pending_ = true;
    }

    void MarkerScene::tick()
    {
        if (!server_)
        {
            return;
        }

        const Snapshot snapshot = currentSnapshot();

        // 头部/底盘的首次显示依赖 TF：TF 晚到时也要能补上，否则会一直不出现。
        bool retried = false;
        for (const MarkerId id : {MarkerId::Head, MarkerId::Base})
        {
            if (!shouldShow(id, snapshot) || entry(id).visible)
            {
                continue;
            }
            showEntry(id, snapshot);
            retried = true;
        }
        if (retried)
        {
            applyMenus(snapshot);
        }

        if (pending_ || retried)
        {
            server_->applyChanges();
            last_commit_time_ = node_->now();
            pending_ = false;
        }
    }

    // =====================================================================
    // 6. 拖动反馈与坐标换算
    // =====================================================================

    geometry_msgs::msg::Pose MarkerScene::handleFeedback(
        MarkerId id,
        const FeedbackPtr& feedback,
        const std::string& source_frame)
    {
        if (!feedback)
        {
            return pose(id);
        }
        return transformToFrame(feedback->pose, source_frame);
    }

    geometry_msgs::msg::Pose MarkerScene::transformToFrame(
        const geometry_msgs::msg::Pose& pose,
        const std::string& source_frame) const
    {
        if (source_frame.empty() || source_frame == fixed_frame_)
        {
            return pose;
        }

        try
        {
            geometry_msgs::msg::PoseStamped input;
            input.header.frame_id = source_frame;
            input.header.stamp = rclcpp::Time(0);
            input.pose = pose;

            const geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform(
                    fixed_frame_, source_frame, tf2::TimePointZero);

            geometry_msgs::msg::PoseStamped output;
            tf2::doTransform(input, output, transform);
            return output.pose;
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 2000,
                "🕹️ marker 位姿无法从 '%s' 换算到 '%s': %s（沿用未换算值）",
                source_frame.c_str(), fixed_frame_.c_str(), ex.what());
            return pose;
        }
    }

    // =====================================================================
    // 7. 实测位姿
    // =====================================================================

    void MarkerScene::updateArmFromMeasured(
        bool is_left,
        const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
    {
        onMeasured(is_left ? MarkerId::ArmLeft : MarkerId::ArmRight, msg);
    }

    void MarkerScene::updateBodyFromMeasured(
        const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
    {
        onMeasured(MarkerId::Body, msg);
    }

    void MarkerScene::onMeasured(
        MarkerId id,
        const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
    {
        if (!msg)
        {
            return;
        }

        Entry& e = entry(id);

        // 手臂要留一份实测位姿：即使当前不允许自动更新，
        // 重新显示时也要能立刻对齐到机器人当前位置。
        if (id == MarkerId::ArmLeft || id == MarkerId::ArmRight)
        {
            e.measured = *msg;
            e.has_measured = true;
        }

        // 已经显示出来、并且正在被命令（或可被用户拖动）时，实测位姿不能覆盖它。
        //
        // 胸部与底盘是 always_live（任何状态都可拖），只按 always_live 判断会让实测
        // 位姿每帧把命令值抹掉：腰部摇杆的增量累积在 marker 位姿上，被覆盖后每帧只剩
        // 一帧的增量，`/body_target` 永远停在实测位姿附近（现象＝摇杆控不动腰）。
        // 隐藏时仍然跟随实测位姿，这样重新显示时 marker 已经在机器人当前位置。
        const Snapshot snapshot = currentSnapshot();
        if (interactive(id, snapshot) && shouldShow(id, snapshot))
        {
            return;
        }

        const auto now = std::chrono::steady_clock::now();
        if (e.last_measured.time_since_epoch().count() != 0 &&
            std::chrono::duration<double>(now - e.last_measured).count() <
                kMeasuredThrottleSec)
        {
            return;
        }
        e.last_measured = now;

        e.pose = transformToFrame(msg->pose, msg->header.frame_id);

        // 只有"始终可见"的目标才需要每帧推显示；手臂在允许自动更新的状态下
        // 本来就是不可见的，推了也看不到。
        if (markerSpec(id).always_live && e.visible)
        {
            pushPose(id, e.pose);
            commit();
        }
    }

    bool MarkerScene::refreshFromMeasured(MarkerId id)
    {
        Entry& e = entry(id);
        if (!e.has_measured || e.measured.header.frame_id.empty())
        {
            return false;
        }
        e.pose = transformToFrame(e.measured.pose, e.measured.header.frame_id);
        return true;
    }

    void MarkerScene::refreshArmsFromMeasured()
    {
        if (!server_)
        {
            return;
        }

        bool refreshed = false;
        for (const MarkerId id : {MarkerId::ArmLeft, MarkerId::ArmRight})
        {
            if (!entry(id).visible || !refreshFromMeasured(id))
            {
                continue;
            }
            pushPose(id, entry(id).pose);
            refreshed = true;
        }
        if (refreshed)
        {
            commit();
        }
    }

    // =====================================================================
    // 8. 双臂耦合跟随
    // =====================================================================

    void MarkerScene::followCoupled(MarkerId moved,
                                    const geometry_msgs::msg::Pose& old_moved,
                                    const geometry_msgs::msg::Pose& old_follower,
                                    const geometry_msgs::msg::Pose& new_moved)
    {
        const MarkerId follower =
            (moved == MarkerId::ArmLeft) ? MarkerId::ArmRight : MarkerId::ArmLeft;
        if (!exists(follower))
        {
            return;
        }

        const Eigen::Isometry3d new_follower = detail::followRelative(
            toIsometry(old_moved), toIsometry(old_follower), toIsometry(new_moved));

        Entry& e = entry(follower);
        e.pose = toPose(new_follower);

        if (server_ && interactive(follower, currentSnapshot()))
        {
            pushPose(follower, e.pose);
            commit();
        }
    }

    // =====================================================================
    // 9. TF 首次定位
    // =====================================================================

    bool MarkerScene::syncFromTf(MarkerId id)
    {
        Entry& e = entry(id);
        if (!e.enabled || e.tf_link.empty())
        {
            return false;
        }

        try
        {
            const geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform(
                    fixed_frame_, e.tf_link, tf2::TimePointZero);

            e.pose.position.x = transform.transform.translation.x;
            e.pose.position.y = transform.transform.translation.y;
            e.pose.position.z = transform.transform.translation.z;

            if (markerSpec(id).kind == MarkerKind::BaseLike)
            {
                // 底盘只有平面位姿：只保留偏航，否则 x/y 手柄会随本体倾斜，
                // 看起来像在拖 z 轴或绕 y 轴旋转。
                const double yaw = tf2::getYaw(transform.transform.rotation);
                e.pose.orientation.x = 0.0;
                e.pose.orientation.y = 0.0;
                e.pose.orientation.z = std::sin(yaw * 0.5);
                e.pose.orientation.w = std::cos(yaw * 0.5);
            }
            else
            {
                e.pose.orientation = transform.transform.rotation;
            }
            return true;
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 2000,
                "🕹️ marker '%s' 无法用 TF %s -> %s 定位: %s",
                markerName(id), fixed_frame_.c_str(), e.tf_link.c_str(), ex.what());
            return false;
        }
    }

    // =====================================================================
    // 10. 胸部关节目标 → 刷新双臂显示
    // =====================================================================

    void MarkerScene::watchBodyJointTarget(const std::string& body_controller,
                                           std::function<bool()> enabled)
    {
        const std::string topic = body_controller + "/current_target_joint";
        body_joint_sub_ =
            node_->create_subscription<std_msgs::msg::Float64MultiArray>(
                topic, 10,
                [this, enabled = std::move(enabled)](
                    const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg)
                {
                    if (!msg || (enabled && !enabled()))
                    {
                        return;
                    }
                    if (!jointTargetChanged(last_body_joint_targets_, msg->data))
                    {
                        // 第一帧只建基准，不当成一次变化。
                        if (last_body_joint_targets_.empty() && !msg->data.empty())
                        {
                            last_body_joint_targets_ = msg->data;
                        }
                        return;
                    }
                    last_body_joint_targets_ = msg->data;
                    refreshArmsFromMeasured();
                });
        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ 胸部关节目标订阅：%s（变化时刷新双臂显示）", topic.c_str());
    }

} // namespace arms_ros2_control::command
