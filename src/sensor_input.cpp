/**
 * @file sensor_input.cpp
 * @brief 建图节点的传感器回调、时间同步和接收统计。
 */

#include "sensor_input.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <utility>

#include "config.hpp"
#include "preprocess.h"

namespace pv_lio_plus
{
namespace
{
constexpr std::uint32_t g_sensorQueueSize = 200000;
}  // namespace

/** @brief 按雷达类型订阅对应消息。预处理对象须在订阅期间保持有效。 */
void SensorInput::Initialize(ros::NodeHandle& nh, const Config& config, Preprocess& preprocess)
{
    const bool isTimeSyncEnabled = config.time_sync_en_;
    if (preprocess.lidar_type == AVIA)
    {
        lidarSubscriber_ = nh.subscribe<livox_ros_driver::CustomMsg>(
            config.lidar_topic_, g_sensorQueueSize,
            [this, &preprocess, isTimeSyncEnabled](const livox_ros_driver::CustomMsg::ConstPtr& msg) {
                OnLivoxCloud(msg, preprocess, isTimeSyncEnabled);
            });
    }
    else
    {
        const double offsetSec = config.lidar_time_offset_;
        lidarSubscriber_       = nh.subscribe<sensor_msgs::PointCloud2>(
            config.lidar_topic_, g_sensorQueueSize,
            [this, &preprocess, offsetSec](const sensor_msgs::PointCloud2::ConstPtr& msg) {
                OnStandardCloud(msg, preprocess, offsetSec);
            });
    }

    imuSubscriber_ = nh.subscribe<sensor_msgs::Imu>(
        config.imu_topic_, g_sensorQueueSize,
        [this, isTimeSyncEnabled](const sensor_msgs::Imu::ConstPtr& msg) { OnImu(msg, isTimeSyncEnabled); });
}

/** @brief 统计 LiDAR 回调，时间回跳时清理旧帧及其同步状态。 */
void SensorInput::NoteLidarArrival(double beginTimeSec)
{
    ++cntLidarReceived_;
    if (beginTimeSec < lastLidarTimeSec_)
    {
        ROS_ERROR("lidar loop back, clear buffer");
        // 回跳只清理 LiDAR 队列，IMU 样本仍按其自身时标消费。
        lidarQueue_.clear();
        isLidarStaged_ = false;
    }
}

/** @brief 预处理 PointCloud2 并保存应用配置偏移后的帧头时间。 */
void SensorInput::OnStandardCloud(const sensor_msgs::PointCloud2::ConstPtr& msg, Preprocess& preprocess,
                                  double offsetSec)
{
    const double beginTimeSec = msg->header.stamp.toSec() + offsetSec;
    NoteLidarArrival(beginTimeSec);

    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    preprocess.process(msg, cloud);
    lidarQueue_.push_back({std::move(cloud), beginTimeSec});
    lastLidarTimeSec_ = beginTimeSec;
}

/** @brief 用 Livox 原始帧头预处理并入队，按需估计一次 IMU 时间修正量。 */
void SensorInput::OnLivoxCloud(const livox_ros_driver::CustomMsg::ConstPtr& msg, Preprocess& preprocess,
                               bool isTimeSyncEnabled)
{
    const double beginTimeSec = msg->header.stamp.toSec();
    NoteLidarArrival(beginTimeSec);
    lastLidarTimeSec_ = beginTimeSec;

    const double timeGapSec = std::abs(beginTimeSec - lastImuTimeSec_);
    if (!isTimeSyncEnabled && timeGapSec > 10.0 && !imuQueue_.empty() && !lidarQueue_.empty())
    {
        ROS_WARN("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf", lastImuTimeSec_, beginTimeSec);
    }
    if (isTimeSyncEnabled && !imuTimeShiftSec_ && timeGapSec > 1.0 && !imuQueue_.empty())
    {
        // 以 LiDAR 帧头后 0.1 秒为对齐基准，只修正随后收到的 IMU 样本。
        imuTimeShiftSec_ = beginTimeSec + 0.1 - lastImuTimeSec_;
        ROS_INFO("Self sync IMU and LiDAR, time diff is %.10lf", *imuTimeShiftSec_);
    }

    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    preprocess.process(msg, cloud);
    lidarQueue_.push_back({std::move(cloud), beginTimeSec});
}

/** @brief 按修正后的时标检查 IMU 回跳，丢弃角速度任一分量超过 10 rad/s 的样本。 */
void SensorInput::OnImu(const sensor_msgs::Imu::ConstPtr& msg, bool isTimeSyncEnabled)
{
    ++cntImuReceived_;
    sensor_msgs::Imu::Ptr message(new sensor_msgs::Imu(*msg));
    if (isTimeSyncEnabled && imuTimeShiftSec_ && std::abs(*imuTimeShiftSec_) > 0.1)
    {
        message->header.stamp = ros::Time().fromSec(*imuTimeShiftSec_ + msg->header.stamp.toSec());
    }

    const double timeSec = message->header.stamp.toSec();
    if (timeSec < lastImuTimeSec_)
    {
        ROS_WARN("imu loop back, ignoring!!!");
        return;
    }
    if (std::abs(message->angular_velocity.x) > 10 || std::abs(message->angular_velocity.y) > 10 ||
        std::abs(message->angular_velocity.z) > 10)
    {
        ROS_WARN("Large IMU measurement!!! Drop Data!!!");
        return;
    }

    lastImuTimeSec_ = timeSec;
    imuQueue_.push_back(std::move(message));
}

/** @brief 从末点毫秒时标取扫描时长并更新均值，稀疏或过短的帧使用已有均值。 */
double SensorInput::SelectScanDurationSec(const PointCloudXYZI& cloud)
{
    if (cloud.points.size() <= 1) return meanScanDurationSec_;

    const double durationSec = cloud.points.back().curvature / 1000.0;
    if (durationSec < 0.5 * meanScanDurationSec_) return meanScanDurationSec_;

    ++cntScanDurations_;
    meanScanDurationSec_ += (durationSec - meanScanDurationSec_) / cntScanDurations_;
    return durationSec;
}

/** @brief 按帧尾消费 IMU，成功返回测量组供借用至下次调用，本轮无组返回空指针。 */
const MeasureGroup* SensorInput::TrySync()
{
    if (lidarQueue_.empty() || imuQueue_.empty()) return nullptr;

    // 等待 IMU 期间复用帧尾，避免一帧多次计入扫描时长均值。
    if (!isLidarStaged_)
    {
        const auto& frame        = lidarQueue_.front();
        measures_.lidar          = frame.cloud_;
        measures_.lidar_beg_time = frame.beginTimeSec_;
        measures_.lidar_end_time = frame.beginTimeSec_ + SelectScanDurationSec(*frame.cloud_);
        isLidarStaged_           = true;
    }

    const double endTimeSec = measures_.lidar_end_time;
    if (lastImuTimeSec_ < endTimeSec) return nullptr;

    measures_.imu.clear();
    while (!imuQueue_.empty() && imuQueue_.front()->header.stamp.toSec() <= endTimeSec)
    {
        measures_.imu.push_back(imuQueue_.front());
        imuQueue_.pop_front();
    }
    lidarQueue_.pop_front();
    isLidarStaged_ = false;
    // 帧尾之前没有可用 IMU 时丢弃本帧，之后的样本留给下一帧。
    return measures_.imu.empty() ? nullptr : &measures_;
}

/** @brief 打印过滤前的回调数，以及已入队、尚未消费的 LiDAR 帧数。 */
void SensorInput::PrintSummary() const
{
    std::printf("PV_LIO_INPUT_SUMMARY lidar_received=%zu imu_received=%zu pending_lidar=%zu\n", cntLidarReceived_,
                cntImuReceived_, lidarQueue_.size());
    std::fflush(stdout);
}

}  // namespace pv_lio_plus
