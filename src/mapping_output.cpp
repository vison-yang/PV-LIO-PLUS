/**
 * @file mapping_output.cpp
 * @brief 发布建图状态和点云，保存轨迹及配准扫描。
 */

#include "mapping_output.hpp"

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_datatypes.h>
#include <visualization_msgs/MarkerArray.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "config.hpp"
#include "imu_processing.hpp"
#include "map_manager/map_config.h"

namespace pv_lio_plus
{
namespace
{
/** @brief 将滤波位姿转换为 ROS 位姿，按 xyzw 读取四元数系数。 */
geometry_msgs::Pose MakePose(const state_ikfom& state)
{
    const auto& coeffs = state.rot.coeffs();
    geometry_msgs::Pose pose;
    pose.position.x    = state.pos(0);
    pose.position.y    = state.pos(1);
    pose.position.z    = state.pos(2);
    pose.orientation.x = coeffs[0];
    pose.orientation.y = coeffs[1];
    pose.orientation.z = coeffs[2];
    pose.orientation.w = coeffs[3];
    return pose;
}

/** @brief 把 LiDAR 系点经 IMU 系转换到世界系，可筛除低强度点。 */
PointCloudXYZI MakeWorldCloud(const PointCloudXYZI& lidarCloud, const state_ikfom& state, bool shouldFilterIntensity)
{
    PointCloudXYZI worldCloud;
    worldCloud.reserve(lidarCloud.size());
    for (const auto& point : lidarCloud.points)
    {
        if (shouldFilterIntensity && point.intensity < 5) continue;
        const V3D pLidar(point.x, point.y, point.z);
        const V3D pWorld(state.rot * (state.offset_R_L_I * pLidar + state.offset_T_L_I) + state.pos);
        PointType worldPoint;
        worldPoint.x         = pWorld(0);
        worldPoint.y         = pWorld(1);
        worldPoint.z         = pWorld(2);
        worldPoint.intensity = point.intensity;
        worldCloud.push_back(worldPoint);
    }
    return worldCloud;
}

/** @brief 把 LiDAR 系点转换到 IMU 系，保留强度、curvature 和 normal_x。 */
PointCloudXYZI MakeBodyCloud(const PointCloudXYZI& lidarCloud, const state_ikfom& state)
{
    PointCloudXYZI bodyCloud(lidarCloud.size(), 1);
    for (std::size_t i = 0; i < lidarCloud.size(); ++i)
    {
        const auto& point = lidarCloud.points[i];
        auto& bodyPoint   = bodyCloud.points[i];
        const V3D pLidar(point.x, point.y, point.z);
        const V3D pBody(state.offset_R_L_I * pLidar + state.offset_T_L_I);
        bodyPoint.x         = pBody(0);
        bodyPoint.y         = pBody(1);
        bodyPoint.z         = pBody(2);
        bodyPoint.intensity = point.intensity;
        bodyPoint.curvature = point.curvature;
        bodyPoint.normal_x  = point.normal_x;
    }
    return bodyCloud;
}

/** @brief 将 PCL 点云转为指定坐标系和时间戳的 ROS 点云消息。 */
void PublishCloud(const ros::Publisher& publisher, const PointCloudXYZI& cloud, double stamp, const char* frameId)
{
    sensor_msgs::PointCloud2 message;
    pcl::toROSMsg(cloud, message);
    message.header.stamp    = ros::Time().fromSec(stamp);
    message.header.frame_id = frameId;
    publisher.publish(message);
}
}  // namespace

/** @brief 注册建图话题，设置累计路径的坐标系。 */
void MappingOutput::Initialize(ros::NodeHandle& nh, const Config& config)
{
    config_ = &config;

    cloudWorldPublisher_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 100000);
    cloudBodyPublisher_  = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered_body", 100000);
    cloudLidarPublisher_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered_lidar", 100000);
    mapPublisher_        = nh.advertise<sensor_msgs::PointCloud2>("/Laser_map", 100000);
    odometryPublisher_   = nh.advertise<nav_msgs::Odometry>("/Odometry", 100000);
    pathPublisher_       = nh.advertise<nav_msgs::Path>("/path", 100000);
    voxelMapPublisher_   = nh.advertise<visualization_msgs::MarkerArray>("/planes", 10000);

    path_.header.stamp    = ros::Time::now();
    path_.header.frame_id = "camera_init";
}

/** @brief 发布里程计、路径及当前扫描，同时记录轨迹和收敛次数。 */
void MappingOutput::PublishFrame(const FrameOutput& frame)
{
    const geometry_msgs::Pose pose = MakePose(frame.state_);
    PublishOdometry(frame, pose);

    const double stamp = frame.lidarEndTime_;
    if (config_->path_pub_en_)
    {
        geometry_msgs::PoseStamped bodyPose;
        bodyPose.header.stamp    = ros::Time().fromSec(stamp);
        bodyPose.header.frame_id = "camera_init";
        bodyPose.pose            = pose;
        path_.header.stamp       = bodyPose.header.stamp;
        path_.poses.push_back(bodyPose);
        pathPublisher_.publish(path_);
    }

    // 轨迹文件独立于路径话题，时间保留帧尾原始秒数。
    trajectory_.push_back({stamp, pose.position.x, pose.position.y, pose.position.z, pose.orientation.w,
                           pose.orientation.x, pose.orientation.y, pose.orientation.z});

    const PointCloudXYZI& lidarCloud = config_->scan_dense_pub_en_ ? frame.undistorted_ : frame.downsampled_;
    if (config_->scan_pub_en_)
    {
        PublishCloud(cloudWorldPublisher_, MakeWorldCloud(lidarCloud, frame.state_, true), stamp, "camera_init");
    }
    if (config_->pcd_save_en_)
    {
        AccumulateFrameCloud(frame);
    }
    if (config_->scan_pub_en_ && config_->scan_body_pub_en_)
    {
        PublishCloud(cloudBodyPublisher_, MakeBodyCloud(lidarCloud, frame.state_), stamp, "body");
    }
    if (config_->scan_pub_en_ && config_->scan_lidar_pub_en_)
    {
        PublishCloud(cloudLidarPublisher_, lidarCloud, stamp, "lidar");
    }

    if (frame.isConverged_)
    {
        ++cntConverged_;
    }
    else
    {
        ++cntNotConverged_;
    }
}

/** @brief 以帧尾时间发布世界系局部地图快照。 */
void MappingOutput::PublishMapSnapshot(const PointCloudXYZI& mapCloud, double stamp)
{
    PublishCloud(mapPublisher_, mapCloud, stamp, "camera_init");
}

/** @brief 地图后端借用此发布器输出体素平面。 */
const ros::Publisher& MappingOutput::VoxelMapPublisher() const
{
    return voxelMapPublisher_;
}

/** @brief 发布里程计以及 body 相对 camera_init、camera_init 相对 world 的 TF。 */
void MappingOutput::PublishOdometry(const FrameOutput& frame, const geometry_msgs::Pose& pose) const
{
    nav_msgs::Odometry odometry;
    odometry.header.frame_id = "camera_init";
    odometry.child_frame_id  = "body";
    odometry.header.stamp    = ros::Time().fromSec(frame.lidarEndTime_);
    odometry.pose.pose       = pose;

    // 协方差行列沿用 [3, 4, 5, 0, 1, 2] 的索引顺序。
    const auto& covariance = frame.kf_.get_P();
    for (int row = 0; row < 6; ++row)
    {
        const int stateRow = row < 3 ? row + 3 : row - 3;
        for (int col = 0; col < 6; ++col)
        {
            const int stateCol                      = col < 3 ? col + 3 : col - 3;
            odometry.pose.covariance[row * 6 + col] = covariance(stateRow, stateCol);
        }
    }
    odometryPublisher_.publish(odometry);

    static tf::TransformBroadcaster bodyBroadcaster;
    tf::Transform transform;
    transform.setOrigin(tf::Vector3(pose.position.x, pose.position.y, pose.position.z));
    transform.setRotation(
        tf::Quaternion(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w));
    bodyBroadcaster.sendTransform(tf::StampedTransform(transform, odometry.header.stamp, "camera_init", "body"));

    static tf::TransformBroadcaster worldBroadcaster;
    const auto& initialRotation = frame.imuProcess_.Initial_R_wrt_G;
    transform.setOrigin(tf::Vector3(0, 0, 0));
    transform.setRotation(
        tf::Quaternion(initialRotation.x(), initialRotation.y(), initialRotation.z(), initialRotation.w()));
    worldBroadcaster.sendTransform(tf::StampedTransform(transform, odometry.header.stamp, "world", "camera_init"));
}

/** @brief 累计完整去畸变扫描，到达帧数阈值后保存二进制 PCD。 */
void MappingOutput::AccumulateFrameCloud(const FrameOutput& frame)
{
    pendingCloud_ += MakeWorldCloud(frame.undistorted_, frame.state_, false);
    ++cntPendingScans_;
    const int interval = config_->pcd_save_interval_;
    if (interval <= 0 || cntPendingScans_ < interval || pendingCloud_.empty()) return;

    const std::string pcdDir = config_->root_dir_ + "PCD";
    std::filesystem::create_directories(pcdDir);
    const std::string path = pcdDir + "/scans_" + std::to_string(++pcdIndex_) + ".pcd";
    pcl::PCDWriter writer;
    writer.writeBinary(path, pendingCloud_);
    pendingCloud_.clear();
    cntPendingScans_ = 0;
}

/** @brief 退出时输出收敛统计，保存轨迹和未分批写入的点云。 */
void MappingOutput::SaveResults() const
{
    std::printf("[INFO}: converged %zu, not converged %zu \n", cntConverged_, cntNotConverged_);

    const std::string prefix = config_->root_dir_ + ResultFileStem(config_->map_manager_config().type);
    if (!trajectory_.empty())
    {
        const std::string path = prefix + "_pos.txt";
        std::ofstream output(path);
        output << std::fixed;
        for (const auto& pose : trajectory_)
        {
            for (const double value : pose)
            {
                output << value << "\t";
            }
            output << "\n";
        }
        std::cout << "save trajectory to " << path << "\n";
    }

    if (config_->pcd_save_en_ && !pendingCloud_.empty())
    {
        const std::string path = prefix + ".pcd";
        pcl::io::savePCDFileBinary(path, pendingCloud_);
        std::cout << "save point cloud to " << path << "\n";
    }
}

}  // namespace pv_lio_plus
