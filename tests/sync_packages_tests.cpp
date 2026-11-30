/**
 * @file sync_packages_tests.cpp
 * @brief 验证 LiDAR 与 IMU 同步边界及 LiDAR 回跳后的队列状态。
 */
#include <gtest/gtest.h>

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>

#include "../src/preprocess.h"
#include "../src/utils.hpp"

namespace
{
constexpr double kScanDurationSec = 0.125;

/** @brief 按节点的调用方式保存并复用各传感器队列。 */
struct SyncState
{
    /** @brief 放入一帧已经预处理的点云，末点时间单位为毫秒。 */
    PointCloudXYZI::Ptr PushLidar(double beginTime)
    {
        PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
        cloud->resize(2);
        cloud->points.back().curvature = static_cast<float>(kScanDurationSec * 1000.0);
        lidarBuffer_.push_back(cloud);
        timeBuffer_.push_back(beginTime);
        return cloud;
    }

    /** @brief 使用 ROS 回调放入 IMU 样本，更新最新接收时刻。 */
    void PushImu(double time)
    {
        sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu());
        msg->header.stamp = ros::Time(time);
        imu_cbk(msg, false, 0.0, bufferMutex_, bufferCondition_, imuBuffer_, lastTimestampImu_);
    }

    /** @brief 以与发布订阅层相同的状态调用生产同步函数。 */
    bool Sync()
    {
        return sync_packages(measures_, lidarBuffer_, timeBuffer_, imuBuffer_, isLidarPushed_, lidarEndTime_,
                             lastTimestampImu_, lidarMeanScanTime_, scanNum_);
    }

    std::mutex bufferMutex_;
    std::condition_variable bufferCondition_;
    std::deque<PointCloudXYZI::Ptr> lidarBuffer_;
    std::deque<double> timeBuffer_;
    std::deque<sensor_msgs::Imu::ConstPtr> imuBuffer_;
    MeasureGroup measures_;
    bool isLidarPushed_         = false;
    double lidarEndTime_        = 0.0;
    double lastTimestampLidar_  = 0.0;
    double lastTimestampImu_    = -1.0;
    double lidarMeanScanTime_   = 0.0;
    bool isTimeDiffSet_         = false;
    double timeDiffLidarWrtImu_ = 0.0;
    int scanNum_                = 0;
    int scanCount_              = 0;
};

/** @brief 缺少可用 IMU 时丢弃 LiDAR 帧并清理复用的测量组。 */
TEST(SyncPackages, RejectsScanWithoutEligibleImuAndResumesWithNextScan)
{
    SyncState state;
    const auto firstScan = state.PushLidar(10.0);
    state.PushLidar(10.125);
    const auto lastScan = state.PushLidar(10.25);
    state.PushImu(10.125);
    state.PushImu(10.3125);
    state.PushImu(10.375);
    state.PushImu(10.5);

    ASSERT_TRUE(state.Sync());
    ASSERT_EQ(state.measures_.imu.size(), 1u);
    EXPECT_EQ(state.measures_.lidar, firstScan);
    EXPECT_DOUBLE_EQ(state.measures_.imu.front()->header.stamp.toSec(), 10.125);
    const auto futureImu = state.imuBuffer_;
    ASSERT_EQ(futureImu.size(), 3u);

    EXPECT_FALSE(state.Sync());
    EXPECT_TRUE(state.measures_.imu.empty());
    EXPECT_FALSE(state.isLidarPushed_);
    EXPECT_EQ(state.imuBuffer_, futureImu);
    ASSERT_EQ(state.lidarBuffer_.size(), 1u);
    ASSERT_EQ(state.timeBuffer_.size(), 1u);
    EXPECT_EQ(state.lidarBuffer_.front(), lastScan);
    EXPECT_DOUBLE_EQ(state.timeBuffer_.front(), 10.25);

    ASSERT_TRUE(state.Sync());
    EXPECT_EQ(state.measures_.lidar, lastScan);
    EXPECT_DOUBLE_EQ(state.measures_.lidar_end_time, 10.375);
    ASSERT_EQ(state.measures_.imu.size(), 2u);
    EXPECT_EQ(state.measures_.imu[0], futureImu[0]);
    EXPECT_EQ(state.measures_.imu[1], futureImu[1]);
    ASSERT_EQ(state.imuBuffer_.size(), 1u);
    EXPECT_EQ(state.imuBuffer_.front(), futureImu[2]);
    EXPECT_TRUE(state.lidarBuffer_.empty());
    EXPECT_TRUE(state.timeBuffer_.empty());
}

/** @brief 帧尾尚未收到时保留待同步帧及已到样本，等时样本到达后完成同步。 */
TEST(SyncPackages, WaitsUntilImuReachesScanEnd)
{
    SyncState state;
    const auto scan = state.PushLidar(20.0);
    state.PushImu(20.0625);
    const auto bufferedImu = state.imuBuffer_;
    ASSERT_EQ(bufferedImu.size(), 1u);

    EXPECT_FALSE(state.Sync());
    EXPECT_TRUE(state.isLidarPushed_);
    EXPECT_EQ(state.measures_.lidar, scan);
    EXPECT_DOUBLE_EQ(state.measures_.lidar_end_time, 20.125);
    ASSERT_EQ(state.lidarBuffer_.size(), 1u);
    ASSERT_EQ(state.timeBuffer_.size(), 1u);
    EXPECT_EQ(state.lidarBuffer_.front(), scan);
    EXPECT_DOUBLE_EQ(state.timeBuffer_.front(), 20.0);
    EXPECT_EQ(state.imuBuffer_, bufferedImu);

    state.PushImu(20.125);
    ASSERT_TRUE(state.Sync());
    EXPECT_FALSE(state.isLidarPushed_);
    EXPECT_EQ(state.scanNum_, 1);
    EXPECT_EQ(state.measures_.lidar, scan);
    ASSERT_EQ(state.measures_.imu.size(), 2u);
    EXPECT_EQ(state.measures_.imu.front(), bufferedImu.front());
    EXPECT_DOUBLE_EQ(state.measures_.imu.back()->header.stamp.toSec(), 20.125);
    EXPECT_TRUE(state.imuBuffer_.empty());
    EXPECT_TRUE(state.lidarBuffer_.empty());
    EXPECT_TRUE(state.timeBuffer_.empty());
}

/** @brief 两种 LiDAR 消息各自进入节点的生产回调。 */
enum class LidarMessage
{
    PointCloud2,
    Livox,
};

/** @brief 通过真实预处理和回调验证两路点云的时间回跳。 */
class LidarLoopbackTest : public testing::TestWithParam<LidarMessage>
{
   protected:
    /** @brief 发送带可区分坐标的点云，确保能识别同步结果的来源。 */
    void PushCloud(double time, float x)
    {
        if (GetParam() == LidarMessage::PointCloud2)
        {
            preprocess_.lidar_type = SOLID;
            pcl::PointCloud<velodyne_ros::Point> cloud;
            cloud.resize(2);
            cloud[0].x    = x;
            cloud[1].x    = x + 1.0F;
            cloud[1].time = static_cast<float>(kScanDurationSec);
            sensor_msgs::PointCloud2::Ptr msg(new sensor_msgs::PointCloud2());
            pcl::toROSMsg(cloud, *msg);
            msg->header.stamp = ros::Time(time);
            standard_pcl_cbk(msg, kStandardOffset_, state_.bufferMutex_, state_.bufferCondition_, state_.lidarBuffer_,
                             state_.timeBuffer_, state_.isLidarPushed_, state_.lastTimestampLidar_, state_.scanCount_,
                             preprocess_);
            return;
        }

        // Livox 预处理从第二个点开始保留，保证输出仍有两个点。
        livox_ros_driver::CustomMsg::Ptr msg(new livox_ros_driver::CustomMsg());
        msg->header.stamp = ros::Time(time);
        msg->point_num    = 3;
        msg->points.resize(msg->point_num);
        msg->points[1].x           = x;
        msg->points[2].x           = x + 1.0F;
        msg->points[2].offset_time = static_cast<std::uint32_t>(kScanDurationSec * 1e9);
        livox_pcl_cbk(msg, false, state_.bufferMutex_, state_.bufferCondition_, state_.lidarBuffer_, state_.timeBuffer_,
                      state_.isLidarPushed_, state_.imuBuffer_, state_.lastTimestampLidar_, state_.lastTimestampImu_,
                      state_.isTimeDiffSet_, state_.timeDiffLidarWrtImu_, state_.scanCount_, preprocess_);
    }

    static constexpr double kStandardOffset_ = 0.125;
    Preprocess preprocess_;
    SyncState state_;
};

/** @brief 回跳清理挂起帧和其余旧帧，新帧使用对应的时标重新组帧。 */
TEST_P(LidarLoopbackTest, DropsPendingScansAndRestagesWithMatchingTime)
{
    PushCloud(20.0, 2.0F);
    PushCloud(21.0, 4.0F);
    state_.PushImu(19.125);
    state_.PushImu(19.5);
    ASSERT_EQ(state_.lidarBuffer_.size(), 2u);
    ASSERT_EQ(state_.timeBuffer_.size(), 2u);
    const auto oldScan     = state_.lidarBuffer_.front();
    const auto bufferedImu = state_.imuBuffer_;
    ASSERT_EQ(bufferedImu.size(), 2u);

    ASSERT_FALSE(state_.Sync());
    ASSERT_TRUE(state_.isLidarPushed_);
    ASSERT_EQ(state_.measures_.lidar, oldScan);

    PushCloud(19.0, 8.0F);
    const double beginTime = GetParam() == LidarMessage::PointCloud2 ? 19.0 + kStandardOffset_ : 19.0;
    EXPECT_FALSE(state_.isLidarPushed_);
    EXPECT_EQ(state_.imuBuffer_, bufferedImu);
    ASSERT_EQ(state_.lidarBuffer_.size(), 1u);
    ASSERT_EQ(state_.timeBuffer_.size(), 1u);
    const auto newScan = state_.lidarBuffer_.front();
    EXPECT_NE(newScan, oldScan);
    ASSERT_EQ(newScan->size(), 2u);
    EXPECT_FLOAT_EQ(newScan->points.front().x, 8.0F);
    EXPECT_DOUBLE_EQ(state_.timeBuffer_.front(), beginTime);

    ASSERT_TRUE(state_.Sync());
    EXPECT_EQ(state_.measures_.lidar, newScan);
    EXPECT_DOUBLE_EQ(state_.measures_.lidar_beg_time, beginTime);
    EXPECT_DOUBLE_EQ(state_.measures_.lidar_end_time, beginTime + kScanDurationSec);
    ASSERT_EQ(state_.measures_.imu.size(), 1u);
    EXPECT_EQ(state_.measures_.imu.front(), bufferedImu.front());
    ASSERT_EQ(state_.imuBuffer_.size(), 1u);
    EXPECT_EQ(state_.imuBuffer_.front(), bufferedImu.back());
    EXPECT_TRUE(state_.lidarBuffer_.empty());
    EXPECT_TRUE(state_.timeBuffer_.empty());
}

INSTANTIATE_TEST_SUITE_P(RosCallbacks, LidarLoopbackTest,
                         testing::Values(LidarMessage::PointCloud2, LidarMessage::Livox));
}  // namespace
