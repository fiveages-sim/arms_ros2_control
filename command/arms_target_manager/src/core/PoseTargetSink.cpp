#include "arms_target_manager/core/PoseTargetSink.h"

#include <algorithm>
#include <utility>

#include <Eigen/Geometry>

namespace arms_ros2_control::command
{
    namespace
    {
        geometry_msgs::msg::Pose blend(const geometry_msgs::msg::Pose& from,
                                       const geometry_msgs::msg::Pose& to,
                                       double t)
        {
            geometry_msgs::msg::Pose out;
            out.position.x = from.position.x + (to.position.x - from.position.x) * t;
            out.position.y = from.position.y + (to.position.y - from.position.y) * t;
            out.position.z = from.position.z + (to.position.z - from.position.z) * t;

            Eigen::Quaterniond a(from.orientation.w, from.orientation.x,
                                 from.orientation.y, from.orientation.z);
            Eigen::Quaterniond b(to.orientation.w, to.orientation.x,
                                 to.orientation.y, to.orientation.z);
            if (a.norm() < 1e-9)
            {
                a.setIdentity();
            }
            if (b.norm() < 1e-9)
            {
                b.setIdentity();
            }
            const Eigen::Quaterniond q =
                a.normalized().slerp(std::clamp(t, 0.0, 1.0), b.normalized()).normalized();
            out.orientation.x = q.x();
            out.orientation.y = q.y();
            out.orientation.z = q.z();
            out.orientation.w = q.w();
            return out;
        }
    } // namespace

    PoseTargetSink::PoseTargetSink(std::string control_frame, std::string marker_frame)
        : control_frame_(std::move(control_frame))
          , marker_frame_(std::move(marker_frame))
    {
    }

    void PoseTargetSink::bind(
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pose_pub,
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr stamped_pub,
        TransformFn transform, rclcpp::Node* node)
    {
        pose_pub_ = std::move(pose_pub);
        stamped_pub_ = std::move(stamped_pub);
        transform_ = std::move(transform);
        node_ = node;
    }

    bool PoseTargetSink::publish(
        const geometry_msgs::msg::Pose& control_pose, bool stamped)
    {
        if (!hasPublisher())
        {
            return false;
        }

        geometry_msgs::msg::Pose out = control_pose;
        const auto now = std::chrono::steady_clock::now();
        if (has_handover_)
        {
            const double duration = std::chrono::duration<double>(handover_duration_).count();
            const double elapsed =
                std::chrono::duration<double>(now - handover_start_).count();
            const double t = duration > 1e-6 ? std::clamp(elapsed / duration, 0.0, 1.0) : 1.0;
            if (t >= 1.0)
            {
                has_handover_ = false;
            }
            else
            {
                out = blend(handover_from_, out, t);
            }
        }

        if (stamped)
        {
            if (!stamped_pub_)
            {
                return false;
            }
            geometry_msgs::msg::PoseStamped msg;
            msg.header.stamp = node_ ? node_->now() : rclcpp::Clock().now();
            msg.header.frame_id = control_frame_;
            msg.pose = out;
            stamped_pub_->publish(msg);
        }
        else
        {
            if (!pose_pub_)
            {
                return false;
            }
            pose_pub_->publish(out);
        }

        last_published_ = out;
        notifyView(out);
        return true;
    }

    bool PoseTargetSink::republish(bool stamped)
    {
        if (!last_command_)
        {
            return false;
        }
        return publish(*last_command_, stamped);
    }

    void PoseTargetSink::markPublished(const geometry_msgs::msg::Pose& control_pose)
    {
        last_published_ = control_pose;
        notifyView(control_pose);
    }

    void PoseTargetSink::recordCommand(const geometry_msgs::msg::Pose& control_pose)
    {
        last_command_ = control_pose;
        notifyView(control_pose);
    }

    /** 重置命令缓存、回显与交接状态，清空 last_published_ 以免后续交接引用上一阶段位姿。 */
    void PoseTargetSink::resetToPose(const geometry_msgs::msg::Pose& control_pose)
    {
        last_command_ = control_pose;
        last_published_.reset();
        last_reported_.reset();
        has_handover_ = false;
        echo_hold_until_ = std::chrono::steady_clock::time_point{};
        notifyView(control_pose);
    }

    void PoseTargetSink::startHandover(std::chrono::milliseconds duration)
    {
        if (duration.count() <= 0 || !last_published_)
        {
            has_handover_ = false;
            return;
        }
        handover_from_ = *last_published_;
        handover_start_ = std::chrono::steady_clock::now();
        handover_duration_ = duration;
        has_handover_ = true;
    }

    void PoseTargetSink::holdEcho(std::chrono::milliseconds duration)
    {
        if (duration.count() > 0)
        {
            echo_hold_until_ = std::chrono::steady_clock::now() + duration;
        }
    }

    void PoseTargetSink::onReported(const geometry_msgs::msg::PoseStamped& msg,
                                    bool allow_view_update)
    {
        last_reported_ = msg;
        if (!allow_view_update || std::chrono::steady_clock::now() < echo_hold_until_)
        {
            return;
        }
        if (!view_ || !transform_)
        {
            return;
        }
        geometry_msgs::msg::Pose marker_pose;
        if (!transform_(msg.pose, msg.header.frame_id, marker_frame_, marker_pose))
        {
            return;
        }
        view_(marker_pose);
    }

    bool PoseTargetSink::syncFromReported()
    {
        if (!last_reported_ || last_reported_->header.frame_id.empty() || !transform_)
        {
            return false;
        }
        geometry_msgs::msg::Pose control_pose;
        if (!transform_(last_reported_->pose, last_reported_->header.frame_id,
                        control_frame_, control_pose))
        {
            return false;
        }
        last_command_ = control_pose;
        echo_hold_until_ = std::chrono::steady_clock::time_point{};
        notifyView(control_pose);
        return true;
    }

    bool PoseTargetSink::refreshViewFromLastCommand()
    {
        if (!last_command_)
        {
            return false;
        }
        notifyView(*last_command_);
        return true;
    }

    void PoseTargetSink::invalidate()
    {
        last_command_.reset();
        last_published_.reset();
        last_reported_.reset();
        has_handover_ = false;
        echo_hold_until_ = std::chrono::steady_clock::time_point{};
    }

    void PoseTargetSink::notifyView(const geometry_msgs::msg::Pose& control_pose)
    {
        if (!view_ || !transform_)
        {
            return;
        }
        geometry_msgs::msg::Pose marker_pose;
        if (!transform_(control_pose, control_frame_, marker_frame_, marker_pose))
        {
            return;
        }
        view_(marker_pose);
    }

} // namespace arms_ros2_control::command
