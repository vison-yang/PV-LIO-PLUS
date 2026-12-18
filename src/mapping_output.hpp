/**
 * @file mapping_output.hpp
 * @brief 建图结果的 ROS 发布与文件保存接口。
 */

#pragma once

#include <geometry_msgs/Pose.h>
#include <nav_msgs/Path.h>
#include <ros/node_handle.h>
#include <ros/publisher.h>

#include <array>
#include <cstddef>
#include <vector>

#include "common_lib.h"
#include "use-ikfom.hpp"

class ImuProcess;

namespace pv_lio_plus
{
class Config;

/** @brief 发布所需的当前帧数据，仅在本次调用内借用。 */
struct FrameOutput
{
    const PointCloudXYZI& undistorted_;
    const PointCloudXYZI& downsampled_;
    const state_ikfom& state_;
    const esekfom::esekf<state_ikfom, 12, input_ikfom>& kf_;
    const ImuProcess& imuProcess_;
    double lidarEndTime_;  ///< 帧尾时间，单位秒。
    bool isConverged_;
};

/** @brief 管理发布器和输出缓存，由建图主线程顺序调用。 */
class MappingOutput
{
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    void Initialize(ros::NodeHandle& nh, const Config& config);
    void PublishFrame(const FrameOutput& frame);
    void PublishMapSnapshot(const PointCloudXYZI& mapCloud, double stamp);
    const ros::Publisher& VoxelMapPublisher() const;
    void SaveResults() const;

   private:
    void PublishOdometry(const FrameOutput& frame, const geometry_msgs::Pose& pose) const;
    void AccumulateFrameCloud(const FrameOutput& frame);

    const Config* config_ = nullptr;  ///< 借用建图实例的启动配置。

    ros::Publisher cloudWorldPublisher_;
    ros::Publisher cloudBodyPublisher_;
    ros::Publisher cloudLidarPublisher_;
    ros::Publisher mapPublisher_;
    ros::Publisher odometryPublisher_;
    ros::Publisher pathPublisher_;
    ros::Publisher voxelMapPublisher_;
    nav_msgs::Path path_;

    std::vector<std::array<double, 8>> trajectory_;  ///< 每行依次为时间、xyz 和 wxyz。
    PointCloudXYZI pendingCloud_;                    ///< 尚未写盘的世界系去畸变点。
    int pcdIndex_                = 0;
    int cntPendingScans_         = 0;
    std::size_t cntConverged_    = 0;
    std::size_t cntNotConverged_ = 0;
};

}  // namespace pv_lio_plus
