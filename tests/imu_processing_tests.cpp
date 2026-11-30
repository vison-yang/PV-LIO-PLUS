/**
 * @file imu_processing_tests.cpp
 * @brief 验证 IMU 首轮传播及空雷达帧前后的时间连续性。
 */

#include <gtest/gtest.h>
#include <ros/ros.h>

#include <cmath>

#include "imu_processing.hpp"

namespace
{
using ImuFilter = esekfom::esekf<state_ikfom, 12, input_ikfom>;

/** @brief 构造带绝对秒时间戳和绕 Z 轴角速度的 IMU 采样。 */
sensor_msgs::ImuConstPtr MakeImu(double time, double angularZ)
{
    sensor_msgs::Imu::Ptr sample(new sensor_msgs::Imu);
    sample->header.stamp.fromSec(time);
    sample->angular_velocity.z    = angularZ;
    sample->linear_acceleration.z = G_m_s2;
    return sample;
}

/** @brief 创建给定起止时间的同步测量组，点云和 IMU 由用例填入。 */
MeasureGroup MakeGroup(double beginTime, double endTime)
{
    MeasureGroup group;
    group.lidar_beg_time = beginTime;
    group.lidar_end_time = endTime;
    return group;
}

/** @brief 以弧度核对实际滤波器的航向角。 */
void ExpectYaw(const ImuFilter& filter, double expectedYaw)
{
    const M3D rotation = filter.get_x().rot.toRotationMatrix();
    EXPECT_NEAR(std::atan2(rotation(1, 0), rotation(0, 0)), expectedYaw, 1e-12);
}

/** @brief 用连续帧验证姿态积分、空帧输出与随后恢复的点云补偿。 */
void CheckPropagationAcrossEmptyScan(bool isReusingOutput)
{
    ImuProcess imuProcess;
    imuProcess.set_acc_cov(V3D::Constant(0.1));
    imuProcess.set_gyr_cov(V3D::Constant(0.1));
    ImuFilter filter;
    double limits[state_ikfom::DOF] = {};
    filter.init_dyn_runtime_share(get_f, df_dx, df_dw, 1, limits);
    PointCloudXYZI::Ptr output(new PointCloudXYZI);

    // 初始化帧尾晚于最后一条 IMU，首轮积分须从最后一个采样起算。
    constexpr double startTime = 1'700'000'000.0;
    MeasureGroup initialization = MakeGroup(startTime - 0.25, startTime + 0.125);
    for (int index = 200; index >= 0; --index)
    {
        initialization.imu.push_back(MakeImu(startTime - index * 0.001, 0.0));
    }
    imuProcess.Process(initialization, filter, output);
    ASSERT_TRUE(output->empty());

    PointType point{};
    point.x         = 2.0F;
    point.curvature = 187.5F;  // 相对首点的采样时刻，单位毫秒。
    MeasureGroup first = MakeGroup(initialization.lidar_end_time, startTime + 0.375);
    first.lidar->push_back(point);
    first.imu = {MakeImu(startTime + 0.25, 1.0), MakeImu(first.lidar_end_time, 1.0)};
    imuProcess.Process(first, filter, output);
    ASSERT_EQ(output->size(), 1u);
    ExpectYaw(filter, 0.25);  // 0.5×0.25 + 1×0.125。

    // 同时覆盖沿用旧点云和新建零容量点云的调用方式。
    if (!isReusingOutput)
    {
        output.reset(new PointCloudXYZI);
    }
    MeasureGroup empty = MakeGroup(first.lidar_end_time, startTime + 0.75);
    empty.imu = {MakeImu(startTime + 0.5, 2.0), MakeImu(startTime + 0.625, 2.0)};
    imuProcess.Process(empty, filter, output);
    ASSERT_TRUE(output->empty());
    ExpectYaw(filter, 0.9375);  // 0.25 + 1.5×0.125 + 2×0.125 + 2×0.125（外推至帧尾）。

    // 首个区间同时取决于空帧最后一条 IMU 和已传播到的雷达帧尾。
    MeasureGroup next = MakeGroup(empty.lidar_end_time, startTime + 1.0);
    PointType frameStart = point;
    frameStart.curvature = 0.0F;
    next.lidar->push_back(frameStart);
    next.lidar->push_back(point);
    next.imu = {MakeImu(startTime + 0.875, 4.0), MakeImu(next.lidar_end_time, 4.0)};
    imuProcess.Process(next, filter, output);
    ExpectYaw(filter, 1.8125);  // 0.9375 + 3×0.125 + 4×0.125。
    ASSERT_EQ(output->size(), 2u);
    EXPECT_NEAR(output->points.back().x, 2.0 * std::cos(0.25), 1e-6);
    EXPECT_NEAR(output->points.back().y, -2.0 * std::sin(0.25), 1e-6);
}

TEST(ImuProcessTest, EmptyScanClearsReusedOutputAndContinuesPropagation)
{
    CheckPropagationAcrossEmptyScan(true);
}

TEST(ImuProcessTest, EmptyScanWithFreshOutputContinuesPropagation)
{
    CheckPropagationAcrossEmptyScan(false);
}
}  // namespace

/** @brief 初始化本地 ROS 时间并执行传感器链路回归测试。 */
int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "pv_lio_plus_sensor_chain_tests", ros::init_options::NoSigintHandler);
    ros::Time::init();
    return RUN_ALL_TESTS();
}
