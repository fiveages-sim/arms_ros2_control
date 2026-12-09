#include "arms_controller_common/utils/TrajectoryRecorder.h"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <rclcpp/rclcpp.hpp>

namespace arms_controller_common
{
TrajectoryRecorder& TrajectoryRecorder::instance()
{
    static TrajectoryRecorder inst;
    return inst;
}

bool TrajectoryRecorder::enabled() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
}

void TrajectoryRecorder::setEnabled(bool enabled, const std::string& out_dir)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (enabled && !enabled_)
    {
        // false -> true：开始新一段录制
        out_dir_ = out_dir;
        cal_left_.clear();
        cal_right_.clear();
        pred_left_.clear();
        pred_right_.clear();
        real_left_.clear();
        real_right_.clear();
        target_left_.clear();
        target_right_.clear();
        ik_left_.clear();
        ik_right_.clear();
        // 预留约 20 分钟 @ 25Hz = 30000 点（单缓冲 ~1.9MB，8 缓冲共 ~15MB）。
        // 超出后 vector 自动增长（不硬截断），仅可能触发一次 realloc。
        constexpr size_t kReserveSamples = 30000;
        cal_left_.reserve(kReserveSamples);
        cal_right_.reserve(kReserveSamples);
        pred_left_.reserve(kReserveSamples);
        pred_right_.reserve(kReserveSamples);
        real_left_.reserve(kReserveSamples);
        real_right_.reserve(kReserveSamples);
        target_left_.reserve(kReserveSamples);
        target_right_.reserve(kReserveSamples);
        ik_left_.reserve(kReserveSamples);
        ik_right_.reserve(kReserveSamples);
        enabled_ = true;
    }
    else if (!enabled && enabled_)
    {
        // true -> false：先关标志再落盘（落盘在持锁的非实时上下文）
        enabled_ = false;
        flushToDiskLocked();
    }
}

void TrajectoryRecorder::appendCal(const std::string& arm, const TrajSample& s)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_)
    {
        return;
    }
    if (arm == "right")
    {
        cal_right_.push_back(s);
    }
    else
    {
        cal_left_.push_back(s);
    }
}

void TrajectoryRecorder::appendPred(const std::string& arm, const TrajSample& s)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_)
    {
        return;
    }
    if (arm == "right")
    {
        pred_right_.push_back(s);
    }
    else
    {
        pred_left_.push_back(s);
    }
}

void TrajectoryRecorder::appendReal(const std::string& arm, const TrajSample& s)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_)
    {
        return;
    }
    if (arm == "right")
    {
        real_right_.push_back(s);
    }
    else
    {
        real_left_.push_back(s);
    }
}

void TrajectoryRecorder::appendTarget(const std::string& arm, const TrajSample& s)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_)
    {
        return;
    }
    if (arm == "right")
    {
        target_right_.push_back(s);
    }
    else
    {
        target_left_.push_back(s);
    }
}

void TrajectoryRecorder::appendIk(const std::string& arm, const TrajSample& s)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_)
    {
        return;
    }
    if (arm == "right")
    {
        ik_right_.push_back(s);
    }
    else
    {
        ik_left_.push_back(s);
    }
}

void TrajectoryRecorder::writeCsv(const std::string& path, const std::vector<TrajSample>& data)
{
    std::ofstream f(path);
    if (!f.is_open())
    {
        RCLCPP_ERROR(rclcpp::get_logger("trajectory_recorder"),
                     "Failed to open CSV for write: %s", path.c_str());
        return;
    }
    f << "timestamp_sec,timestamp_nanosec,position_x,position_y,position_z,"
      << "orientation_x,orientation_y,orientation_z,orientation_w\n";
    f << std::fixed << std::setprecision(9);
    for (const auto& s : data)
    {
        const int64_t sec = static_cast<int64_t>(s.stamp_sec);
        const int64_t nsec =
            static_cast<int64_t>((s.stamp_sec - static_cast<double>(sec)) * 1e9);
        f << sec << "," << nsec << "," << s.position[0] << "," << s.position[1] << ","
          << s.position[2] << "," << s.quat_xyzw[0] << "," << s.quat_xyzw[1] << ","
          << s.quat_xyzw[2] << "," << s.quat_xyzw[3] << "\n";
    }
}

void TrajectoryRecorder::flushToDiskLocked()
{
    std::error_code ec;
    std::filesystem::create_directories(out_dir_, ec);
    if (ec)
    {
        RCLCPP_ERROR(rclcpp::get_logger("trajectory_recorder"),
                     "Failed to create directory: %s (%s)", out_dir_.c_str(), ec.message().c_str());
        return;
    }
    if (!cal_left_.empty())
    {
        writeCsv(out_dir_ + "/cal_left.csv", cal_left_);
    }
    if (!cal_right_.empty())
    {
        writeCsv(out_dir_ + "/cal_right.csv", cal_right_);
    }
    if (!pred_left_.empty())
    {
        writeCsv(out_dir_ + "/pred_left.csv", pred_left_);
    }
    if (!pred_right_.empty())
    {
        writeCsv(out_dir_ + "/pred_right.csv", pred_right_);
    }
    if (!real_left_.empty())
    {
        writeCsv(out_dir_ + "/real_left.csv", real_left_);
    }
    if (!real_right_.empty())
    {
        writeCsv(out_dir_ + "/real_right.csv", real_right_);
    }
    if (!target_left_.empty())
    {
        writeCsv(out_dir_ + "/target_left.csv", target_left_);
    }
    if (!target_right_.empty())
    {
        writeCsv(out_dir_ + "/target_right.csv", target_right_);
    }
    if (!ik_left_.empty())
    {
        writeCsv(out_dir_ + "/ik_left.csv", ik_left_);
    }
    if (!ik_right_.empty())
    {
        writeCsv(out_dir_ + "/ik_right.csv", ik_right_);
    }
}
}  // namespace arms_controller_common
