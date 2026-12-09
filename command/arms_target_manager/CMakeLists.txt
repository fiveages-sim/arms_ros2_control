cmake_minimum_required(VERSION 3.14)
project(arms_target_manager)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(TARGET_MANAGER_INCLUDE_DEPENDS
        rclcpp
        geometry_msgs
        visualization_msgs
        interactive_markers
        arms_ros2_control_msgs
        arms_controller_common
        tf2_ros
        tf2_msgs
        tf2_geometry_msgs
        std_msgs
        nav_msgs
        controller_manager_msgs
        Eigen3
)

# find dependencies
find_package(ament_cmake REQUIRED)
foreach (Dependency IN ITEMS ${TARGET_MANAGER_INCLUDE_DEPENDS})
    find_package(${Dependency} REQUIRED)
endforeach ()

add_library(${PROJECT_NAME} SHARED
        # 根级组件：门面、VR 装配根、输入适配、入口参数
        src/ArmsTargetManager.cpp
        src/VrTeleopHandler.cpp
        src/ControlInputHandler.cpp
        src/NodeParams.cpp
        # core：与具体设备无关的公共能力
        src/core/TargetRouter.cpp
        src/core/ChannelOwnership.cpp
        src/core/InputHub.cpp
        src/core/PoseTargetSink.cpp
        src/core/MeasuredPoseBridge.cpp
        src/core/HandCommandBus.cpp
        src/core/FsmClient.cpp
        src/core/HumanoidModeClient.cpp
        # detail：与 ROS 无关的纯计算
        src/detail/PoseFilters.cpp
        # vr：类型/运行时 → 会话 → 映射 → 输入，单向依赖
        src/vr/VrRuntime.cpp
        src/vr/VrSession.cpp
        src/vr/VrMapping.cpp
        src/vr/VrInput.cpp
        # marker：消息构建 + 表驱动显示场景
        src/marker/MarkerBuilder.cpp
        src/marker/MarkerScene.cpp
)

target_include_directories(${PROJECT_NAME}
        PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
        PRIVATE
        src)

target_link_libraries(${PROJECT_NAME} PUBLIC
        ${rclcpp_TARGETS}
        ${geometry_msgs_TARGETS}
        ${visualization_msgs_TARGETS}
        ${interactive_markers_TARGETS}
        ${arms_ros2_control_msgs_TARGETS}
        arms_controller_common::arms_controller_common
        ${tf2_ros_TARGETS}
        ${tf2_msgs_TARGETS}
        ${tf2_geometry_msgs_TARGETS}
        ${std_msgs_TARGETS}
        ${nav_msgs_TARGETS}
        ${controller_manager_msgs_TARGETS}
        Eigen3::Eigen
)

add_executable(arms_target_manager_node src/arms_target_manager_node.cpp)
target_link_libraries(arms_target_manager_node ${PROJECT_NAME})
# 入口参数单元只给可执行文件使用，不进安装头文件。
target_include_directories(arms_target_manager_node PRIVATE src)

# Ensure the loader finds libarms_target_manager.so next to the executable (same dir as install).
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  set_target_properties(arms_target_manager_node PROPERTIES
    BUILD_RPATH "$ORIGIN"
    INSTALL_RPATH "$ORIGIN"
    BUILD_WITH_INSTALL_RPATH FALSE
  )
endif()

install(
        DIRECTORY include/
        DESTINATION include/${PROJECT_NAME}
)

install(
        TARGETS ${PROJECT_NAME}
        EXPORT export_${PROJECT_NAME}
        ARCHIVE DESTINATION lib/${PROJECT_NAME}
        LIBRARY DESTINATION lib/${PROJECT_NAME}
        RUNTIME DESTINATION bin
)

install(
        TARGETS arms_target_manager_node
        DESTINATION lib/${PROJECT_NAME}
)

# Launch files are now handled by robot_common_launch utilities
# No need to install launch directory anymore

install(
        DIRECTORY config/
        DESTINATION share/${PROJECT_NAME}/config
)

install(
        DIRECTORY doc/
        DESTINATION share/${PROJECT_NAME}/doc
)

ament_export_dependencies(${TARGET_MANAGER_INCLUDE_DEPENDS})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

# ---------------------------------------------------------------------------
# 测试：纯计算单测 + VR 遥操作端到端回归
#
#   test_vr_math     纯函数与模式规则，不需要 ROS，毫秒级；
#   test_vr_session  会话状态机：模式迁移、WBC 请求、单臂相位（真实节点，假控制器）；
#   test_vr_teleop   端到端：假 VR 输入 → 真 VrTeleopHandler → 断言目标话题。
#   test_marker      差异表、marker 消息形态、可见性策略与耦合跟随。
#
# 运行：colcon test --packages-select arms_target_manager
# 只看 VR：colcon test --packages-select arms_target_manager \
#          --ctest-args -R test_vr --output-on-failure
# ---------------------------------------------------------------------------
if (BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)

    ament_add_gtest(test_target_router test/test_target_router.cpp)
    target_link_libraries(test_target_router ${PROJECT_NAME})

    ament_add_gtest(test_vr_math test/test_vr_math.cpp)
    target_link_libraries(test_vr_math ${PROJECT_NAME})

    ament_add_gtest(test_vr_session test/test_vr_session.cpp)
    target_link_libraries(test_vr_session ${PROJECT_NAME})

    ament_add_gtest(test_vr_teleop test/test_vr_teleop.cpp)
    target_link_libraries(test_vr_teleop ${PROJECT_NAME})

    ament_add_gtest(test_marker test/test_marker.cpp)
    target_link_libraries(test_marker ${PROJECT_NAME})
endif ()

ament_package()
