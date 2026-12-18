/**
 * @file sync_packages_tests.cpp
 * @brief 验证传感器回调、LiDAR 与 IMU 的同步边界及接收统计。
 */

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cstdint>

#include "../src/preprocess.h"
#include "../src/sensor_input.hpp"

namespace pv_lio_plus
{
namespace
{
constexpr double g_scanDurationSec   = 0.125;
constexpr double g_standardOffsetSec = 0.125;

/** @brief 回跳测试覆盖的两种 LiDAR 消息格式。 */
enum class LidarMessage
{
    PointCloud2,
    Livox,
};
}  // namespace

/** @brief 直接驱动生产回调与同步队列，无需创建 ROS 订阅。 */
class SensorInputTest : public testing::Test
{
   protected:
    /** @brief 放入带两个相对时标点的 SOLID 帧，点时间单位为秒。 */
    PointCloudXYZI::Ptr PushStandardCloud(double timeSec, float x = 2.0F, double offsetSec = 0.0,
                                          double durationSec = g_scanDurationSec)
    {
        preprocess_.lidar_type = SOLID;
        pcl::PointCloud<velodyne_ros::Point> cloud;
        cloud.resize(2);
        cloud[0].x    = x;
        cloud[1].x    = x + 1.0F;
        cloud[1].time = static_cast<float>(durationSec);
        sensor_msgs::PointCloud2::Ptr msg(new sensor_msgs::PointCloud2());
        pcl::toROSMsg(cloud, *msg);
        msg->header.stamp = ros::Time(timeSec);
        input_.OnStandardCloud(msg, preprocess_, offsetSec);
        return input_.lidarQueue_.back().cloud_;
    }

    /** @brief 放入有帧头时标的空 SOLID 帧。 */
    void PushEmptyCloud(double timeSec)
    {
        preprocess_.lidar_type = SOLID;
        sensor_msgs::PointCloud2::Ptr msg(new sensor_msgs::PointCloud2());
        msg->header.stamp = ros::Time(timeSec);
        input_.OnStandardCloud(msg, preprocess_, 0.0);
    }

    /** @brief 放入两点可通过预处理的 Livox 帧，点偏移单位为纳秒。 */
    void PushLivoxCloud(double timeSec, float x, bool isTimeSyncEnabled = false)
    {
        // Livox 预处理从第二个点开始，输入保留三个点的位置。
        livox_ros_driver::CustomMsg::Ptr msg(new livox_ros_driver::CustomMsg());
        msg->header.stamp = ros::Time(timeSec);
        msg->point_num    = 3;
        msg->points.resize(msg->point_num);
        msg->points[1].x           = x;
        msg->points[2].x           = x + 1.0F;
        msg->points[2].offset_time = static_cast<std::uint32_t>(g_scanDurationSec * 1e9);
        input_.OnLivoxCloud(msg, preprocess_, isTimeSyncEnabled);
    }

    /** @brief 放入带指定 X 轴角速度的 IMU 样本，角速度单位为 rad/s。 */
    void PushImu(double timeSec, double angularVelocityX = 0.0, bool isTimeSyncEnabled = false)
    {
        sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu());
        msg->header.stamp       = ros::Time(timeSec);
        msg->angular_velocity.x = angularVelocityX;
        input_.OnImu(msg, isTimeSyncEnabled);
    }

    const auto& PendingLidar() const
    {
        return input_.lidarQueue_;
    }

    const auto& PendingImu() const
    {
        return input_.imuQueue_;
    }

    const MeasureGroup& Measures() const
    {
        return input_.measures_;
    }

    bool IsLidarStaged() const
    {
        return input_.isLidarStaged_;
    }

    int ScanDurationCount() const
    {
        return input_.cntScanDurations_;
    }

    Preprocess preprocess_;
    SensorInput input_;
};

/** @brief 缺少可用 IMU 时丢弃 LiDAR 帧并清理复用的测量组。 */
TEST_F(SensorInputTest, RejectsScanWithoutEligibleImuAndResumesWithNextScan)
{
    const auto firstScan = PushStandardCloud(10.0);
    PushStandardCloud(10.125);
    const auto lastScan = PushStandardCloud(10.25);
    PushImu(10.125);
    PushImu(10.3125);
    PushImu(10.375);
    PushImu(10.5);

    const auto* measures = input_.TrySync();
    ASSERT_NE(measures, nullptr);
    ASSERT_EQ(measures->imu.size(), 1u);
    EXPECT_EQ(measures->lidar, firstScan);
    EXPECT_DOUBLE_EQ(measures->imu.front()->header.stamp.toSec(), 10.125);
    const auto futureImu = PendingImu();
    ASSERT_EQ(futureImu.size(), 3u);

    EXPECT_EQ(input_.TrySync(), nullptr);
    EXPECT_TRUE(Measures().imu.empty());
    EXPECT_FALSE(IsLidarStaged());
    EXPECT_EQ(PendingImu(), futureImu);
    ASSERT_EQ(PendingLidar().size(), 1u);
    EXPECT_EQ(PendingLidar().front().cloud_, lastScan);
    EXPECT_DOUBLE_EQ(PendingLidar().front().beginTimeSec_, 10.25);

    measures = input_.TrySync();
    ASSERT_NE(measures, nullptr);
    EXPECT_EQ(measures->lidar, lastScan);
    EXPECT_DOUBLE_EQ(measures->lidar_end_time, 10.375);
    ASSERT_EQ(measures->imu.size(), 2u);
    EXPECT_EQ(measures->imu[0], futureImu[0]);
    EXPECT_EQ(measures->imu[1], futureImu[1]);
    ASSERT_EQ(PendingImu().size(), 1u);
    EXPECT_EQ(PendingImu().front(), futureImu[2]);
    EXPECT_TRUE(PendingLidar().empty());
}

/** @brief 帧尾尚未收到时保留待同步帧及已到样本，等时样本到达后完成同步。 */
TEST_F(SensorInputTest, WaitsUntilImuReachesScanEnd)
{
    const auto scan = PushStandardCloud(20.0);
    PushImu(20.0625);
    const auto bufferedImu = PendingImu();
    ASSERT_EQ(bufferedImu.size(), 1u);

    EXPECT_EQ(input_.TrySync(), nullptr);
    EXPECT_EQ(input_.TrySync(), nullptr);
    EXPECT_TRUE(IsLidarStaged());
    EXPECT_EQ(Measures().lidar, scan);
    EXPECT_DOUBLE_EQ(Measures().lidar_end_time, 20.125);
    ASSERT_EQ(PendingLidar().size(), 1u);
    EXPECT_EQ(PendingLidar().front().cloud_, scan);
    EXPECT_DOUBLE_EQ(PendingLidar().front().beginTimeSec_, 20.0);
    EXPECT_EQ(PendingImu(), bufferedImu);

    PushImu(20.125);
    const auto* measures = input_.TrySync();
    ASSERT_NE(measures, nullptr);
    EXPECT_FALSE(IsLidarStaged());
    EXPECT_EQ(ScanDurationCount(), 1);
    EXPECT_EQ(measures->lidar, scan);
    ASSERT_EQ(measures->imu.size(), 2u);
    EXPECT_EQ(measures->imu.front(), bufferedImu.front());
    EXPECT_DOUBLE_EQ(measures->imu.back()->header.stamp.toSec(), 20.125);
    EXPECT_TRUE(PendingImu().empty());
    EXPECT_TRUE(PendingLidar().empty());
}

/** @brief 通过两路真实预处理和回调验证 LiDAR 的时间回跳。 */
class LidarLoopbackTest : public SensorInputTest, public testing::WithParamInterface<LidarMessage>
{
   protected:
    /** @brief 发送带可区分坐标的点云，便于核对同步结果的来源。 */
    void PushCloud(double timeSec, float x)
    {
        if (GetParam() == LidarMessage::PointCloud2)
        {
            PushStandardCloud(timeSec, x, g_standardOffsetSec);
        }
        else
        {
            PushLivoxCloud(timeSec, x);
        }
    }
};

/** @brief 回跳清理挂起帧和其余旧帧，新帧使用自己的帧头时间重新组帧。 */
TEST_P(LidarLoopbackTest, DropsPendingScansAndRestagesWithMatchingTime)
{
    PushCloud(20.0, 2.0F);
    PushCloud(21.0, 4.0F);
    PushImu(19.125);
    PushImu(19.5);
    ASSERT_EQ(PendingLidar().size(), 2u);
    const auto oldScan     = PendingLidar().front().cloud_;
    const auto bufferedImu = PendingImu();
    ASSERT_EQ(bufferedImu.size(), 2u);

    ASSERT_EQ(input_.TrySync(), nullptr);
    ASSERT_TRUE(IsLidarStaged());
    ASSERT_EQ(Measures().lidar, oldScan);

    PushCloud(19.0, 8.0F);
    const double beginTimeSec = GetParam() == LidarMessage::PointCloud2 ? 19.0 + g_standardOffsetSec : 19.0;
    EXPECT_FALSE(IsLidarStaged());
    EXPECT_EQ(PendingImu(), bufferedImu);
    ASSERT_EQ(PendingLidar().size(), 1u);
    const auto newScan = PendingLidar().front().cloud_;
    EXPECT_NE(newScan, oldScan);
    ASSERT_EQ(newScan->size(), 2u);
    EXPECT_FLOAT_EQ(newScan->points.front().x, 8.0F);
    EXPECT_DOUBLE_EQ(PendingLidar().front().beginTimeSec_, beginTimeSec);

    const auto* measures = input_.TrySync();
    ASSERT_NE(measures, nullptr);
    EXPECT_EQ(measures->lidar, newScan);
    EXPECT_DOUBLE_EQ(measures->lidar_beg_time, beginTimeSec);
    EXPECT_DOUBLE_EQ(measures->lidar_end_time, beginTimeSec + g_scanDurationSec);
    ASSERT_EQ(measures->imu.size(), 1u);
    EXPECT_EQ(measures->imu.front(), bufferedImu.front());
    ASSERT_EQ(PendingImu().size(), 1u);
    EXPECT_EQ(PendingImu().front(), bufferedImu.back());
    EXPECT_TRUE(PendingLidar().empty());
}

INSTANTIATE_TEST_SUITE_P(RosCallbacks, LidarLoopbackTest,
                         testing::Values(LidarMessage::PointCloud2, LidarMessage::Livox));

/** @brief 空帧和过短帧沿用已学习的扫描时长，仍按估计帧尾等待 IMU。 */
TEST_F(SensorInputTest, UsesMeanScanDurationForEmptyOrShortScans)
{
    PushStandardCloud(40.0);
    PushImu(40.125);
    ASSERT_NE(input_.TrySync(), nullptr);

    PushEmptyCloud(40.25);
    const auto shortScan = PushStandardCloud(40.5, 2.0F, 0.0, g_scanDurationSec / 4);
    PushImu(40.3125);
    EXPECT_EQ(input_.TrySync(), nullptr);

    PushImu(40.375);
    const auto* measures = input_.TrySync();
    ASSERT_NE(measures, nullptr);
    EXPECT_TRUE(measures->lidar->empty());
    EXPECT_DOUBLE_EQ(measures->lidar_end_time, 40.375);
    ASSERT_EQ(measures->imu.size(), 2u);

    PushImu(40.625);
    measures = input_.TrySync();
    ASSERT_NE(measures, nullptr);
    EXPECT_EQ(measures->lidar, shortScan);
    EXPECT_DOUBLE_EQ(measures->lidar_end_time, 40.625);
    EXPECT_EQ(ScanDurationCount(), 1);
}

/** @brief 回跳和超速 IMU 计入回调统计，最新有效样本及其时标保持原值。 */
TEST_F(SensorInputTest, CountsRejectedImuWithoutAdvancingItsTime)
{
    PushStandardCloud(60.0);
    PushImu(60.0625, 10.0);
    PushImu(60.03125);
    PushImu(60.5, -10.5);
    EXPECT_EQ(input_.TrySync(), nullptr);

    testing::internal::CaptureStdout();
    input_.PrintSummary();
    EXPECT_EQ(testing::internal::GetCapturedStdout(),
              "PV_LIO_INPUT_SUMMARY lidar_received=1 imu_received=3 pending_lidar=1\n");

    PushImu(60.125);
    const auto* measures = input_.TrySync();
    ASSERT_NE(measures, nullptr);
    ASSERT_EQ(measures->imu.size(), 2u);
    EXPECT_DOUBLE_EQ(measures->imu.front()->header.stamp.toSec(), 60.0625);
    EXPECT_DOUBLE_EQ(measures->imu.front()->angular_velocity.x, 10.0);
    EXPECT_DOUBLE_EQ(measures->imu.back()->header.stamp.toSec(), 60.125);
}

/** @brief Livox 自同步只估计一次修正量，已入队 IMU 保留原时标。 */
TEST_F(SensorInputTest, AppliesLivoxTimeShiftToNewImuOnly)
{
    PushImu(30.0, 0.0, true);
    PushLivoxCloud(32.0, 2.0F, true);
    ASSERT_EQ(input_.TrySync(), nullptr);

    PushImu(30.125, 0.0, true);
    const auto* measures = input_.TrySync();
    ASSERT_NE(measures, nullptr);
    ASSERT_EQ(measures->imu.size(), 1u);
    EXPECT_EQ(measures->imu.front()->header.stamp, ros::Time(30.0));
    EXPECT_DOUBLE_EQ(measures->lidar_end_time, 32.125);
    ASSERT_EQ(PendingImu().size(), 1u);
    EXPECT_EQ(PendingImu().front()->header.stamp, ros::Time(32.225));

    PushLivoxCloud(34.0, 4.0F, true);
    PushImu(32.0, 0.0, true);
    ASSERT_EQ(PendingImu().size(), 2u);
    EXPECT_EQ(PendingImu().back()->header.stamp, ros::Time(34.1));
}

}  // namespace pv_lio_plus
