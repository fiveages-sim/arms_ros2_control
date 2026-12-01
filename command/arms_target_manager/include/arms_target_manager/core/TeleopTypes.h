//
// 遥操作目标链路的公共类型。
//
// 作用：
//   定义整条链路上“谁在说什么”的基本词汇：
//     Channel     —— 哪条目标（左臂 / 右臂 / 头 / 胸）；
//     SourceId    —— 谁在提交（VR / RViz / 摇杆键盘 / 程序）；
//     Priority    —— 优先级，数值越大越优先；
//     Intent      —— 一次提交的全部参数（通道、来源、位姿、坐标系、租约）；
//     Verdict     —— 提交结果与拒绝原因；
//     ChannelPolicy —— 每个通道的租约、回显抑制与交接过渡时长。
//
// 注意：
//   这里只放词汇，不包含任何 ROS 调用，也不包含业务逻辑。
//
#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>

namespace arms_ros2_control::command
{
    /** 左右两侧。用于替代代码里到处出现的 "left"/"right" 字符串。 */
    enum class Side : uint8_t
    {
        Left = 0,
        Right = 1,
    };

    /** 可以被下发目标的位置。每个位置同一时刻只允许一个输入源在写。 */
    enum class Channel : uint8_t
    {
        ArmLeft = 0,
        ArmRight = 1,
        Head = 2,
        Body = 3,
        Base = 4,
        Count = 5,
    };

    /** 输入源。新增控制方式时在这里加一项。 */
    enum class SourceId : uint8_t
    {
        None = 0,
        Vr = 1,            // VR 手柄 / 全身骨架
        Rviz = 2,          // RViz 里拖动 marker 或菜单发送
        ControlInput = 3,  // 摇杆 / 键盘的 control_input 速度流
        External = 4,      // 其它程序化调用（兼容旧接口）
    };

    /**
     * 优先级只用于“绝对目标”之间的抢占，不用于速度叠加。
     * 高优先级可以打断低优先级；同级之间不允许互相打断。
     */
    enum class Priority : uint8_t
    {
        Low = 10,
        Normal = 20,
        High = 30,
    };

    /**
     * 一次目标提交。
     *
     * position/orientation 是绝对位姿；frame 为表达坐标系，留空表示控制坐标系。
     * lease 是这次控制权的有效期：期间其它低优先级来源会被拒绝；
     * 调用方每次下发都会续期，因此“停止下发”等于“自动交还”。
     */
    struct Intent
    {
        Channel channel{Channel::ArmLeft};
        SourceId source{SourceId::None};
        Priority priority{Priority::Normal};

        Eigen::Vector3d position{Eigen::Vector3d::Zero()};
        Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
        std::string frame;

        std::chrono::milliseconds lease{0};
        bool one_shot{false};
        /** false 表示只更新显示与内部记录，不真的发话题（兼容旧的“仅可视化”调用）。 */
        bool publish{true};
    };

    /**
     * 提交结果码。
     *
     * 业务判断只看 code；reason 是给人看的日志文本（可能变化，不要用它做分支）。
     * 这样上层（例如 vr/ 里的映射模块）不必知道“谁抢了控制权”这类仲裁细节。
     */
    enum class VerdictCode : uint8_t
    {
        Ok = 0,
        Preview,          ///< 只记录了预览目标，没有发布
        NoSource,         ///< 提交方没有声明来源
        Blocked,          ///< 该来源对这条通道被屏蔽
        Busy,             ///< 同级来源正持有控制权
        LowerPriority,    ///< 被更高优先级（自动源）占用
        ManualOverride,   ///< 被手动拖动（High 优先级）占用
        NoTransform,      ///< 源系到控制系的换算失败
        InvalidPose,      ///< 位姿含非有限值
        NoPublisher,      ///< 通道未绑定发布器
        PublishFailed,    ///< 发布器拒绝本次发送
        NoManager,        ///< 目标管理器缺失
        NoRouter,         ///< 目标汇聚器缺失
    };

    /** 提交结果。reason 直接写进日志，便于排查“为什么不动”。 */
    struct Verdict
    {
        bool accepted{false};
        VerdictCode code{VerdictCode::Ok};
        const char* reason{"ok"};

        explicit operator bool() const { return accepted; }
    };

    /** 被“别人正在写这条通道”拒绝（自动源让路场景），与格式/配置类错误区分。 */
    [[nodiscard]] inline bool isContentionVerdict(VerdictCode code)
    {
        return code == VerdictCode::Blocked ||
               code == VerdictCode::Busy ||
               code == VerdictCode::LowerPriority ||
               code == VerdictCode::ManualOverride;
    }

    /** 每个目标通道的策略。默认值与旧实现保持一致。 */
    struct ChannelPolicy
    {
        /** 一次提交默认获得多长的控制权。 */
        std::chrono::milliseconds lease{500};
        /** 手动拖动以后，多久之内不接受控制器回传的目标刷新显示。 */
        std::chrono::milliseconds echo_hold_after_manual{1000};
        /** 从手动拖动交还给自动控制时的过渡时间。 */
        std::chrono::milliseconds handover_ramp{400};
    };

    /** 当前谁在控制某个通道。 */
    struct Ownership
    {
        SourceId owner{SourceId::None};
        Priority priority{Priority::Low};
        std::chrono::steady_clock::time_point until{};
        bool active{false};
    };

} // namespace arms_ros2_control::command
