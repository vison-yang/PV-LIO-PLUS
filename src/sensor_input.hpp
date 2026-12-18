/**
 * @file sensor_input.hpp
 * @brief 建图节点的传感器订阅与同步接口。
 */

#pragma once

#include <common_lib.h>
#include <livox_ros_driver/CustomMsg.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

#include <cstddef>
#include <deque>
#include <optional>

class Preprocess;

namespace pv_lio_plus
{
class Config;

/**
 * @brief 接收 LiDAR 与 IMU 消息，为建图主循环预处理并同步组帧。
 *
 * 回调由主线程的 ros::spinOnce() 执行，与 TrySync() 和 PrintSummary() 串行。
 */
class SensorInput
{
   public:
    SensorInput()                   = default;
    SensorInput(const SensorInput&) = delete;
    SensorInput& operator=(const SensorInput&) = delete;

    void Initialize(ros::NodeHandle& nh, const Config& config, Preprocess& preprocess);
    const MeasureGroup* TrySync();
    void PrintSummary() const;

   private:
    friend class SensorInputTest;

    /** @brief 已预处理的点云与对应的帧头时间。 */
    struct LidarFrame
    {
        PointCloudXYZI::Ptr cloud_;
        double beginTimeSec_;
    };

    void OnStandardCloud(const sensor_msgs::PointCloud2::ConstPtr& msg, Preprocess& preprocess, double offsetSec);
    void OnLivoxCloud(const livox_ros_driver::CustomMsg::ConstPtr& msg, Preprocess& preprocess, bool isTimeSyncEnabled);
    void OnImu(const sensor_msgs::Imu::ConstPtr& msg, bool isTimeSyncEnabled);
    void NoteLidarArrival(double beginTimeSec);
    double SelectScanDurationSec(const PointCloudXYZI& cloud);

    std::deque<LidarFrame> lidarQueue_;
    std::deque<sensor_msgs::Imu::ConstPtr> imuQueue_;
    MeasureGroup measures_;
    bool isLidarStaged_      = false;  // 队首帧的帧尾已计算，可能仍在等待 IMU。
    double lastLidarTimeSec_ = 0.0;
    double lastImuTimeSec_   = -1.0;
    std::optional<double> imuTimeShiftSec_;  // Livox 自同步得到的 IMU 时间修正量。
    double meanScanDurationSec_   = 0.0;
    int cntScanDurations_         = 0;
    std::size_t cntLidarReceived_ = 0;
    std::size_t cntImuReceived_   = 0;

    ros::Subscriber lidarSubscriber_;
    ros::Subscriber imuSubscriber_;
};

}  // namespace pv_lio_plus
