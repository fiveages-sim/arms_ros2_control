// 测试用 rclcpp 环境管理：惰性初始化并在退出前显式 shutdown，防止 Zenoh RMW atexit 钩子 abort。
#pragma once

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

namespace vr_test
{
    inline void ensureRosInitialized()
    {
        if (!rclcpp::ok())
        {
            rclcpp::init(0, nullptr);
        }
    }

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

    inline int registerRosShutdownGuard()
    {
        ::testing::AddGlobalTestEnvironment(new RosShutdownGuard());
        return 0;
    }
} // namespace vr_test
