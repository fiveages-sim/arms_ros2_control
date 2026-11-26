//
// vr_test_env.h - VR 测试共用的 ROS 环境处理。
//
// 作用：
//   ① 惰性初始化 rclcpp（一个进程内多个用例共用一个 context）；
//   ② 在进程退出前显式 shutdown。
//
// 为什么必须显式 shutdown：
//   Zenoh RMW 注册了 atexit 钩子，进程退出时会再次调用 Zenoh API；此时 Tokio 的
//   线程局部存储已经销毁，钩子内部 panic 并 abort（退出码 134）。用例本身全绿，
//   却会让 ctest 判为失败。主动 shutdown 可以把这个钩子变成空操作。
//
// 用法：
//   在测试文件里包含本头文件，并加一行
//       static const int kRosGuard = vr_test::registerRosShutdownGuard();
//   之后即可使用 vr_test::ensureRosInitialized()。
//
#pragma once

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

namespace vr_test
{
    /** @brief 惰性初始化 rclcpp；重复调用无副作用。 */
    inline void ensureRosInitialized()
    {
        if (!rclcpp::ok())
        {
            rclcpp::init(0, nullptr);
        }
    }

    /**
     * @brief 全局测试环境：全部用例结束后关闭 rclcpp。
     *
     * 各用例自己持有节点，析构顺序由用例作用域保证，因此这里只需要关 context。
     */
    class RosShutdownGuard : public ::testing::Environment
    {
    public:
        void TearDown() override
        {
            if (rclcpp::ok())
            {
                rclcpp::shutdown();
            }
        }
    };

    /**
     * @brief 注册退出守卫（静态初始化期调用，早于 RUN_ALL_TESTS）
     * @return 恒为 0，便于写成静态常量初始化
     */
    inline int registerRosShutdownGuard()
    {
        ::testing::AddGlobalTestEnvironment(new RosShutdownGuard());
        return 0;
    }
} // namespace vr_test
