// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

/*
 * PV-LIO-PLUS modifications retain the LOAM/Livox BSD-3-Clause notice above.
 * Local changes include MapManager dispatch, selectable local-map backends,
 * backend-specific residual construction, and result-file naming.
 * Modified: 2026-08-09; license notice updated: 2026-08-16.
 * See LICENSE and THIRD_PARTY_NOTICES.md.
 */

/**
 * @file mapping.cpp
 * @brief PV-LIO-PLUS node, observation models, and map-manager integration.
 */

#include "mapping.hpp"

#include <Python.h>
#include <geometry_msgs/Vector3.h>
#include <livox_ros_driver/CustomMsg.h>
#include <math.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <omp.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <so3_math.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_datatypes.h>
#include <unistd.h>

#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <mutex>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

#include "imu_processing.hpp"
#include "map_manager/hvox_observation.h"
#include "map_manager/map_manager.h"
#include "map_manager/point_plane_jacobian.h"
#include "map_manager/r_voxelmap_observation.h"
#include "observation/genz.h"
#include "observation/ig_lio_gicp.h"
#include "observation/measurement.h"
#include "observation/update_guard.h"
#include "preprocess.h"
#include "utils.hpp"
// The native PV map headers define non-inline functions.  Keep the manager
// implementation in this translation unit to avoid changing those headers.
#include "map_manager/map_manager.cpp"
#include "map_manager/native/voxelmap/voxel_map_util.hpp"
#include "map_manager/native/voxelmap_plus/voxelmapplus_util.hpp"

// Keep backend implementation and configuration in the same translation unit.
// The native map headers contain non-inline definitions by design.
#include "config.cpp"

constexpr double kInitTime = 0.1;

namespace pv_lio_plus
{
namespace
{
using TimingClock = std::chrono::steady_clock;

/** @brief 完整去畸变云以 double 变换到世界系；不用 PCL 世界坐标的 float 往返。 */
MapPointList MakeBievrPoints(const state_ikfom& state, const PointCloudXYZI& cloud)
{
    MapPointList points;
    points.reserve(cloud.size());
    for (const auto& point : cloud.points)
    {
        MapPoint converted;
        converted.point_lidar = V3D(point.x, point.y, point.z);
        converted.point_world =
            state.rot * (state.offset_R_L_I * converted.point_lidar + state.offset_T_L_I) + state.pos;
        points.push_back(converted);
    }
    return points;
}

/** @brief 外参和点来自同一滤波状态，保证地图点与 IMU 系量程逐项绑定。 */
MapUpdateContext MakeBievrContext(const state_ikfom& state)
{
    MapUpdateContext context;
    context.rotImuLidar_   = state.offset_R_L_I.toRotationMatrix();
    context.transImuLidar_ = V3D(state.offset_T_L_I);
    return context;
}

static_assert(TimingClock::is_steady, "Elapsed-time measurements require a monotonic clock");

double ElapsedMilliseconds(const TimingClock::time_point start)
{
    return std::chrono::duration<double, std::milli>(TimingClock::now() - start).count();
}

/** @brief 为显式校验输入域的点图保留逐帧拒绝路径，避免异常终止整个节点。 */
bool IsValidatedPointMap(const MapType type)
{
    return type == MapType::IOctree || type == MapType::IGLIOPlane;
}

/** @brief iG 仅恢复无突变的输入拒绝，资源异常必须向上传播，避免继续使用部分更新。 */
bool CanRejectPointMapFailure(const MapType type, const std::exception& error)
{
    return type == MapType::IOctree ||
           (type == MapType::IGLIOPlane && dynamic_cast<const std::invalid_argument*>(&error) != nullptr);
}

// The shared PCL cloud is float. i-Octree's query contract keeps the current
// world transform in double and quantizes map insertions once at its boundary.
void RestoreIOctreeWorldPoints(const state_ikfom& state, MapPointList& points)
{
    for (auto& point : points)
        point.point_world = state.rot * (state.offset_R_L_I * point.point_lidar + state.offset_T_L_I) + state.pos;
}

/** @brief 返回 i-Octree 诊断 CSV 中的阶段名称。 */
const char* IOctreeQueryStatusName(IOctreeQueryStatus status)
{
    switch (status)
    {
        case IOctreeQueryStatus::NoTree:
            return "no_tree";
        case IOctreeQueryStatus::InvalidQuery:
            return "invalid_query";
        case IOctreeQueryStatus::TooFewNeighbors:
            return "too_few_neighbors";
        case IOctreeQueryStatus::OutOfRange:
            return "out_of_range";
        case IOctreeQueryStatus::FitRejected:
            return "fit_rejected";
        case IOctreeQueryStatus::InvalidPlane:
            return "invalid_plane";
        case IOctreeQueryStatus::Matched:
            return "matched";
    }
    return "unknown";
}
}  // namespace

Mapping* Mapping::active_instance_ = nullptr;

/** @brief Creates the node-owned mapping state. */
Mapping::Mapping() : map_manager_(new pv_lio_plus::MapManager)
{
    active_instance_ = this;
}

/** @brief Releases the active mapping instance. */
Mapping::~Mapping()
{
    CloseTimingLog();
    if (active_instance_ == this)
    {
        active_instance_ = nullptr;
    }
}

/** @brief Bridges IKFoM's raw callback to the active Mapping instance. */
void Mapping::ObservationModelTrampoline(state_ikfom& state, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    if (active_instance_ != nullptr)
    {
        active_instance_->ObservationModel(state, ekfom_data);
    }
    else
    {
        ekfom_data.valid = false;
    }
}

/** @brief Transforms a LiDAR-frame cloud into the world frame. */
void Mapping::transformLidar2World(const state_ikfom& state_point_, const PointCloudXYZI::Ptr& input_cloud,
                                   PointCloudXYZI::Ptr& trans_cloud) const
{
    trans_cloud->clear();
    trans_cloud->reserve(input_cloud->size());
    for (std::size_t i = 0; i < input_cloud->size(); ++i)
    {
        pcl::PointXYZINormal p_c = input_cloud->points[i];
        Eigen::Vector3d p_lidar(p_c.x, p_c.y, p_c.z);
        Eigen::Vector3d p_world =
            state_point_.rot * (state_point_.offset_R_L_I * p_lidar + state_point_.offset_T_L_I) + state_point_.pos;

        PointType pi;
        pi.x         = p_world(0);
        pi.y         = p_world(1);
        pi.z         = p_world(2);
        pi.intensity = p_c.intensity;
        trans_cloud->points.push_back(pi);
    }
}

/** @brief Propagates LiDAR point covariance through extrinsics and pose. */
M3D Mapping::transformLidarCovToWorld(Eigen::Vector3d& p_lidar, const esekfom::esekf<state_ikfom, 12, input_ikfom>& kf_,
                                      const Eigen::Matrix3d& COV_lidar) const
{
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(p_lidar);
    auto state = kf_.get_x();

    // lidar到body的方差传播
    // 注意外参的var是先rot 后pos
    M3D il_rot_var = kf_.get_P().block<3, 3>(6, 6);
    M3D il_t_var   = kf_.get_P().block<3, 3>(9, 9);

    M3D COV_body = state.offset_R_L_I * COV_lidar * state.offset_R_L_I.conjugate() +
                   state.offset_R_L_I * (-point_crossmat) * il_rot_var * (-point_crossmat).transpose() *
                       state.offset_R_L_I.conjugate() +
                   il_t_var;

    // body的坐标
    V3D p_body = state.offset_R_L_I * p_lidar + state.offset_T_L_I;

    // body到world的方差传播
    // 注意pose的var是先pos 后rot
    point_crossmat << SKEW_SYM_MATRX(p_body);
    M3D rot_var = kf_.get_P().block<3, 3>(3, 3);
    M3D t_var   = kf_.get_P().block<3, 3>(0, 0);

    // Eq. (3)
    M3D COV_world = state.rot * COV_body * state.rot.conjugate() +
                    state.rot * (-point_crossmat) * rot_var * (-point_crossmat).transpose() * state.rot.conjugate() +
                    t_var;

    return COV_world;
    // Voxel map 真实实现
    //    M3D cov_world = R_body * COV_lidar * R_body.conjugate() +
    //          (-point_crossmat) * rot_var * (-point_crossmat).transpose() + t_var;
}

/**
 * @brief Converts synchronized LiDAR/world clouds to manager points.
 * @param points_lidar Points in the current LiDAR frame.
 * @param points_world The same points transformed to the world frame.
 * @param cov_lidar LiDAR-frame covariance for each point, when available.
 * @return Eigen-aligned points accepted by @ref pv_lio_plus::MapManager.
 */
std::vector<MapPoint, Eigen::aligned_allocator<MapPoint>> Mapping::make_manager_points(
    const PointCloudXYZI::Ptr& points_lidar, const PointCloudXYZI::Ptr& points_world,
    const std::vector<M3D>& cov_lidar) const
{
    const std::size_t point_count = std::min(points_lidar->size(), points_world->size());
    pv_lio_plus::MapPointList result;
    result.reserve(point_count);
    for (std::size_t i = 0; i < point_count; ++i)
    {
        pv_lio_plus::MapPoint point;
        point.point_lidar << points_lidar->points[i].x, points_lidar->points[i].y, points_lidar->points[i].z;
        point.point_world << points_world->points[i].x, points_world->points[i].y, points_world->points[i].z;
        if (i < cov_lidar.size())
        {
            point.cov_lidar = cov_lidar[i];
            V3D lidar_point = point.point_lidar;
            point.cov_world = transformLidarCovToWorld(lidar_point, kf_, point.cov_lidar);
        }
        result.emplace_back(point);
    }
    return result;
}

/**
 * @brief Computes LiDAR-frame covariance for the selected PV backend.
 * @param point Point coordinates in the LiDAR frame.
 * @return Covariance using the configured ranging and angular noise.
 */
/** @brief Computes sensor covariance using the selected backend convention. */
M3D Mapping::calc_lidar_cov_for_backend(const V3D& point) const
{
    V3D safe_point = point;
    if (safe_point.z() == 0.0)
    {
        safe_point.z() = 0.001;
    }
    if (config_.map_manager_config().type == pv_lio_plus::MapType::VoxelMapPlus)
    {
        return voxel_map_plus_ns::calcLidarCov(safe_point, config_.ranging_cov_, config_.angle_cov_);
    }
    return voxel_map_ns::calcLidarCov(safe_point, config_.ranging_cov_, config_.angle_cov_);
}

/* -------------------------------------------------------------------------- */
/*                                   model                                    */
/* -------------------------------------------------------------------------- */

/** @brief Builds the native VoxelMap residual model. */
void Mapping::ObservationModelVoxelMap(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    feats_with_correspondence_->clear();
    total_residual_ = 0.0;

    //* 1.用最新的位姿将点云转换到world地图系
    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    transformLidar2World(s, feats_undistort_down_, feats_world);

    //* 2.body系转world系
    std::vector<voxel_map_ns::pointWithCov> pv_list(feats_undistort_down_->size());
    for (std::size_t i = 0; i < feats_undistort_down_->size(); ++i)
    {
        // note: 每次迭代时，body系下的点云 pos 和 cov 不变
        voxel_map_ns::pointWithCov& pv = pv_list[i];
        pv.point_lidar << feats_undistort_down_->points[i].x, feats_undistort_down_->points[i].y,
            feats_undistort_down_->points[i].z;
        pv.point_world << feats_world->points[i].x, feats_world->points[i].y, feats_world->points[i].z;
        pv.cov_lidar = var_down_lidar_[i];
        pv.cov_world = transformLidarCovToWorld(pv.point_lidar, kf_, pv.cov_lidar);
        // pv_list[i] = pv;
    }

    const auto t0 = TimingClock::now();
    //* 3.查找最近点，计算残差
    std::vector<voxel_map_ns::ptpl> ptpl_list;
    std::vector<V3D> non_match_list;
    map_manager_->search(pv_list, ptpl_list, non_match_list);
    search_time_ += ElapsedMilliseconds(t0);

    //* 4.计算用于构建法方程的各矩阵向量，Computation of Measuremnt Jacobian matrix H and measurents vector
    // TODO 为什么不加上状态量对状态量误差的导数？？？？像quaternion那本书？
    effective_feature_num_ = ptpl_list.size();
    if (effective_feature_num_ < 1)
    {
        ekfom_data.valid = false;
        ROS_WARN("No Effective Points! \n");
        return;
    }
    ekfom_data.h_x = MatrixXd::Zero(effective_feature_num_,
                                    12);  //< 观测值对状态量的导数，点面距离只和位姿、外参有关，对其他状态量的导数都是0
    ekfom_data.h.resize(effective_feature_num_);
    ekfom_data.R.resize(effective_feature_num_, 1);  // note: 把R作为向量 用的时候转换成diag

#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
    for (int i = 0; i < effective_feature_num_; i++)
    {
        voxel_map_ns::ptpl& ptpl_i = ptpl_list[i];  // note: modified

        //* 点坐标及其反对称矩阵、法向量
        V3D point_this_be(ptpl_i.point);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);

        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_this);

        V3D norm_vec(ptpl_i.normal);

        //! 计算 Measuremnt Jacobian matrix H，即 h_x
        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() * norm_vec);
        V3D A(point_crossmat * C);
        if (config_.extrinsic_est_en_)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C);
            ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec.x(), norm_vec.y(), norm_vec.z(), VEC_FROM_ARRAY(A),
                VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            // 不估计外参，不需要求后六位的导数
            ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec.x(), norm_vec.y(), norm_vec.z(), VEC_FROM_ARRAY(A), 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0;
        }

        //! 计算 estimate measurement，其几何意义是 distance to the closest surface/corner
        ekfom_data.h(i) = -(norm_vec.dot(ptpl_i.point_world) + ptpl_i.d);

        // 这四行在 build_single_residual() 中有重复，可在 ptpl 中作记录以避免重复计算
        Eigen::Matrix<double, 1, 6> J_nq;
        J_nq.block<1, 3>(0, 0) = ptpl_i.point_world - ptpl_i.center;
        J_nq.block<1, 3>(0, 3) = -ptpl_i.normal;
        double sigma_l         = J_nq * ptpl_i.plane_cov * J_nq.transpose();

        // HACK 1. 因为是标量 所以求逆直接用1除
        // HACK 2. 不同分量的方差用加法来合成 因为公式(12)中的Sigma是对角阵，逐元素运算之后就是对角线上的项目相加
        // M3D cov         = s.rot * s.offset_R_L_I * ptpl_i.cov_lidar * s.offset_R_L_I.conjugate() * s.rot.conjugate();
        M3D cov         = ptpl_i.cov_world;
        ekfom_data.R(i) = 1.0 / (sigma_l + norm_vec.transpose() * cov * norm_vec);
    }

    res_mean_last_ = total_residual_ / effective_feature_num_;  //? 未使用，total_residual_ 未计算
}

/** @brief Builds the native VoxelMapPlus residual model. */
void Mapping::ObservationModelVoxelMapPlus(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    total_residual_ = 0.0;

    //* 1.用最新的位姿将点云转换到world地图系
    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    transformLidar2World(s, feats_undistort_down_, feats_world);

    //* 2.body系转world系
    std::vector<voxel_map_plus_ns::pointWithCov> pv_list(feats_undistort_down_->size());
    for (std::size_t i = 0; i < feats_undistort_down_->size(); ++i)
    {
        // note: 每次迭代时，body系下的点云 pos 和 cov 不变
        voxel_map_plus_ns::pointWithCov& pv = pv_list[i];
        pv.point_lidar << feats_undistort_down_->points[i].x, feats_undistort_down_->points[i].y,
            feats_undistort_down_->points[i].z;
        pv.point_world << feats_world->points[i].x, feats_world->points[i].y, feats_world->points[i].z;
        Eigen::Matrix3d& cov_lidar = var_down_lidar_[i];
        pv.cov_world               = transformLidarCovToWorld(pv.point_lidar, kf_, cov_lidar);
    }

    const auto t0 = TimingClock::now();
    //* 3.查找最近点，计算残差
    std::vector<voxel_map_plus_ns::ptpl> ptpl_list;
    std::vector<V3D> non_match_list;
    map_manager_->search(pv_list, ptpl_list, non_match_list);
    search_time_ += ElapsedMilliseconds(t0);

    //* 4.计算用于构建法方程的各矩阵向量，Computation of Measuremnt Jacobian matrix H and measurents vector
    // TODO 为什么不加上状态量对状态量误差的导数？？？？像quaternion那本书？
    effective_feature_num_ = ptpl_list.size();
    if (effective_feature_num_ < 1)
    {
        ekfom_data.valid = false;
        ROS_WARN("No Effective Points!");
        return;
    }
    ekfom_data.h_x = MatrixXd::Zero(effective_feature_num_,
                                    12);  //< 观测值对状态量的导数，点面距离只和位姿、外参有关，对其他状态量的导数都是0
    ekfom_data.h.resize(effective_feature_num_);
    ekfom_data.R.resize(effective_feature_num_, 1);  // note: 把R作为向量 用的时候转换成diag

#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
    for (int i = 0; i < effective_feature_num_; i++)
    {
        voxel_map_plus_ns::ptpl& ptpl_i = ptpl_list[i];  // note: modified

        //* 点坐标及其反对称矩阵、法向量
        const V3D norm_vec(ptpl_i.omega / ptpl_i.omega_norm);
        // ptpl_i.point is in the LiDAR frame. IKFoM applies right rotation
        // perturbations to both s.rot and s.offset_R_L_I.
        ekfom_data.h_x.block<1, 12>(i, 0) = VoxelMapPlusPointPlaneJacobian(
            ptpl_i.point, norm_vec, s.rot, s.offset_R_L_I, s.offset_T_L_I, config_.extrinsic_est_en_);

        //! 计算 estimate measurement，其几何意义是 distance to the closest surface/corner
        //! NOTE 赋值给 ekfom_data.h(i) 前需先强制转换为 float，否则误差会随着每次转角逐渐累积，导致最终漂移
        ekfom_data.h(i) = -float(ptpl_i.dist);

        Eigen::Matrix<double, 1, 3> J_abd;
        Eigen::Matrix<double, 1, 3> J_pw;
        V3D pw     = ptpl_i.point_world;
        double tmp = ptpl_i.dist / (ptpl_i.omega_norm * ptpl_i.omega_norm);
        if (ptpl_list[i].main_direction == 0)
        {  // Plane equation: ax+by+z+d = 0
            J_abd << pw(0) - ptpl_i.omega[0] * tmp, pw(1) - ptpl_i.omega[1] * tmp, 1;
        }
        else if (ptpl_list[i].main_direction == 1)
        {  // Plane equation: ax+y+bz+d = 0
            J_abd << pw(0) - ptpl_i.omega[0] * tmp, pw(2) - ptpl_i.omega[2] * tmp, 1;
        }
        else
        {  // Plane equation: x+ay+bz+d = 0
            J_abd << pw(1) - ptpl_i.omega[1] * tmp, pw(2) - ptpl_i.omega[2] * tmp, 1;
        }
        J_abd /= ptpl_i.omega_norm;
        double sigma_l = J_abd * ptpl_i.plane_cov * J_abd.transpose();
        J_pw           = ptpl_i.omega.transpose() / ptpl_i.omega_norm;

        // note: 原始 voxelmap++ 中，ptpl_i.point_cov 处使用 lidar 系的 cov，这是导致算法不稳定的一个原因
        ekfom_data.R(i) = 1.0 / (sigma_l + J_pw * ptpl_i.point_cov * J_pw.transpose());
    }

    res_mean_last_ = total_residual_ / effective_feature_num_;  //? 未使用，total_residual_ 未计算
}

/** @brief 以当前迭代状态查询点图，并由有效点面匹配构建滤波观测。 */
void Mapping::ObservationModelPointBackend(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    total_residual_ = 0.0;

    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    if (config_.map_manager_config().type == MapType::IOctree)
        feats_world = feats_undistort_down_;  // Temporary values; world coordinates are restored below.
    else
        transformLidar2World(s, feats_undistort_down_, feats_world);
    pv_lio_plus::MapPointList map_points = make_manager_points(feats_undistort_down_, feats_world, var_down_lidar_);
    if (config_.map_manager_config().type == MapType::IOctree) RestoreIOctreeWorldPoints(s, map_points);

    auto diagnostics = shouldLogIOctreeQueries_ ? PrepareIOctreeQueryLog(map_points.size()) : IOctreeQueryDiagnostics{};

    const auto t0 = TimingClock::now();
    pv_lio_plus::PlaneMatchList matches;
    std::vector<V3D> non_match_list;
    try
    {
        map_manager_->search(map_points, matches, non_match_list, diagnostics.empty() ? nullptr : &diagnostics);
    }
    catch (const std::exception& exception)
    {
        if (!CanRejectPointMapFailure(config_.map_manager_config().type, exception)) throw;
        search_time_ += ElapsedMilliseconds(t0);
        effective_feature_num_ = 0;
        ekfom_data.valid = false;
        ROS_WARN_THROTTLE(1.0, "%s query rejected: %s", MapTypeName(config_.map_manager_config().type),
                          exception.what());
        if (!diagnostics.empty())
            ROS_WARN("i-Octree query log omitted frame %zu callback %zu after failed search", scan_total_count_ + 1,
                     cntIOctreeQueryCallbacks_);
        return;
    }
    search_time_ += ElapsedMilliseconds(t0);
    if (!diagnostics.empty()) WriteIOctreeQueryLog(map_points, diagnostics);

    effective_feature_num_ = static_cast<int>(matches.size());
    if (effective_feature_num_ < 1)
    {
        ekfom_data.valid = false;
        ROS_WARN("No Effective Points!");
        return;
    }

    ekfom_data.h_x = MatrixXd::Zero(effective_feature_num_, 12);
    ekfom_data.h.resize(effective_feature_num_);
    ekfom_data.R.resize(effective_feature_num_, 1);

#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
    for (int i = 0; i < effective_feature_num_; ++i)
    {
        const pv_lio_plus::PlaneMatch& match = matches[static_cast<std::size_t>(i)];
        const V3D point_this_be              = match.point;
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);

        const V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_this);

        V3D norm_vec      = match.normal;
        const double norm = norm_vec.norm();
        if (norm > std::numeric_limits<double>::epsilon())
        {
            norm_vec /= norm;
        }

        const V3D C = s.rot.conjugate() * norm_vec;
        const V3D A = point_crossmat * C;
        if (config_.extrinsic_est_en_)
        {
            const V3D B = point_be_crossmat * s.offset_R_L_I.conjugate() * C;
            ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec.x(), norm_vec.y(), norm_vec.z(), VEC_FROM_ARRAY(A),
                VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec.x(), norm_vec.y(), norm_vec.z(), VEC_FROM_ARRAY(A), 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0;
        }

        ekfom_data.h(i) = -match.distance;

        Eigen::Matrix<double, 1, 6> J_nq;
        J_nq.block<1, 3>(0, 0)   = match.point_world - match.center;
        J_nq.block<1, 3>(0, 3)   = -match.normal;
        const double sigma_l     = (J_nq * match.plane_cov * J_nq.transpose())(0, 0);
        const double sigma_point = (norm_vec.transpose() * match.point_cov * norm_vec)(0, 0);
        double total_sigma       = sigma_l + sigma_point;
        if (!std::isfinite(total_sigma) || total_sigma <= 1e-9)
        {
            total_sigma = 1e-9;
        }
        ekfom_data.R(i) = 1.0 / total_sigma;
    }

    if (IsValidatedPointMap(config_.map_manager_config().type) &&
        (!ekfom_data.h_x.allFinite() || !ekfom_data.h.allFinite() || !ekfom_data.R.allFinite()))
    {
        effective_feature_num_ = 0;
        ekfom_data.valid = false;
        return;
    }
    // Accumulate diagnostics in row order after the parallel observation loop.
    for (int i = 0; i < effective_feature_num_; ++i)
        total_residual_ += std::abs(ekfom_data.h(i));
    res_mean_last_ = total_residual_ / effective_feature_num_;
}

/**
 * @brief Builds Super-LIO OctVox residuals with its fixed information weight.
 *
 * MapManager owns the native OctVox TopK lookup and its local five-neighbor
 * plane/range gates.  Unlike generic point-map observations, this model keeps
 * Super-LIO's constant measurement information of 1000.
 */
void Mapping::ObservationModelOctVox(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    total_residual_ = 0.0;

    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    transformLidar2World(s, feats_undistort_down_, feats_world);

    const std::size_t point_count = std::min(feats_undistort_down_->size(), feats_world->size());
    pv_lio_plus::MapPointList map_points;
    map_points.reserve(point_count);
    for (std::size_t index = 0; index < point_count; ++index)
    {
        pv_lio_plus::MapPoint point;
        point.point_lidar << feats_undistort_down_->points[index].x, feats_undistort_down_->points[index].y,
            feats_undistort_down_->points[index].z;
        point.point_world << feats_world->points[index].x, feats_world->points[index].y, feats_world->points[index].z;
        map_points.emplace_back(point);
    }

    const auto t0 = TimingClock::now();
    pv_lio_plus::PlaneMatchList matches;
    std::vector<V3D> non_match_list;
    map_manager_->search(map_points, matches, non_match_list);
    search_time_ += ElapsedMilliseconds(t0);

    effective_feature_num_ = static_cast<int>(matches.size());
    if (effective_feature_num_ < 1)
    {
        ekfom_data.valid = false;
        ROS_WARN("No Effective Points!");
        return;
    }

    ekfom_data.h_x = MatrixXd::Zero(effective_feature_num_, 12);
    ekfom_data.h.resize(effective_feature_num_);
    ekfom_data.R.resize(effective_feature_num_, 1);

#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
    for (int index = 0; index < effective_feature_num_; ++index)
    {
        const pv_lio_plus::PlaneMatch& match = matches[static_cast<std::size_t>(index)];
        const V3D point_this_be              = match.point;
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);

        const V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_this);

        // OctVox's native plane builder normalizes this vector before the
        // residual gate; do not replace it with a covariance-weighted model.
        const V3D& norm_vec = match.normal;
        const V3D C         = s.rot.conjugate() * norm_vec;
        const V3D A         = point_crossmat * C;
        if (config_.extrinsic_est_en_)
        {
            const V3D B = point_be_crossmat * s.offset_R_L_I.conjugate() * C;
            ekfom_data.h_x.block<1, 12>(index, 0) << norm_vec.x(), norm_vec.y(), norm_vec.z(), VEC_FROM_ARRAY(A),
                VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(index, 0)
                << norm_vec.x(), norm_vec.y(), norm_vec.z(), VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        ekfom_data.h(index) = -match.distance;
        ekfom_data.R(index) = 1000.0;
    }

    for (int i = 0; i < effective_feature_num_; ++i)
        total_residual_ += std::abs(ekfom_data.h(i));
    res_mean_last_ = total_residual_ / effective_feature_num_;
}

/**
 * @brief Builds EKF residuals from native C3P-VoxelMap matches.
 * @param s Current iterated filter state.
 * @param ekfom_data EKF measurement Jacobian, residual, and weight outputs.
 */
void Mapping::ObservationModelC3P(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    total_residual_ = 0.0;

    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    transformLidar2World(s, feats_undistort_down_, feats_world);

    const std::size_t point_count = std::min(feats_undistort_down_->size(), feats_world->size());
    pv_lio_plus::MapPointList map_points;
    map_points.reserve(point_count);
    for (std::size_t i = 0; i < point_count; ++i)
    {
        pv_lio_plus::MapPoint point;
        point.point_lidar << feats_undistort_down_->points[i].x, feats_undistort_down_->points[i].y,
            feats_undistort_down_->points[i].z;
        point.point_world << feats_world->points[i].x, feats_world->points[i].y, feats_world->points[i].z;
        if (i < var_down_lidar_.size())
        {
            point.cov_lidar = var_down_lidar_[i];
            point.cov_world = transformLidarCovToWorld(point.point_lidar, kf_, point.cov_lidar);
        }
        map_points.emplace_back(point);
    }

    const auto t0 = TimingClock::now();
    pv_lio_plus::PlaneMatchList matches;
    std::vector<V3D> non_match_list;
    map_manager_->search(map_points, matches, non_match_list);
    search_time_ += ElapsedMilliseconds(t0);

    effective_feature_num_ = static_cast<int>(matches.size());
    if (effective_feature_num_ < 1)
    {
        ekfom_data.valid = false;
        ROS_WARN("No Effective Points!");
        return;
    }

    ekfom_data.h_x = MatrixXd::Zero(effective_feature_num_, 12);
    ekfom_data.h.resize(effective_feature_num_);
    ekfom_data.R.resize(effective_feature_num_, 1);

#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
    for (int i = 0; i < effective_feature_num_; ++i)
    {
        const pv_lio_plus::PlaneMatch& match = matches[static_cast<std::size_t>(i)];
        const V3D point_this_be              = match.point;
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);

        const V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_this);

        const V3D& norm_vec = match.normal;
        const V3D C         = s.rot.conjugate() * norm_vec;
        const V3D A         = point_crossmat * C;
        if (config_.extrinsic_est_en_)
        {
            const V3D B = point_be_crossmat * s.offset_R_L_I.conjugate() * C;
            ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec.x(), norm_vec.y(), norm_vec.z(), VEC_FROM_ARRAY(A),
                VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec.x(), norm_vec.y(), norm_vec.z(), VEC_FROM_ARRAY(A), 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0;
        }

        const double signed_point_plane_residual = norm_vec.dot(match.point_world) + match.d;
        ekfom_data.h(i)                          = -signed_point_plane_residual;

        Eigen::Matrix<double, 1, 6> J_nq;
        J_nq.block<1, 3>(0, 0)   = match.point_world - match.center;
        J_nq.block<1, 3>(0, 3)   = -norm_vec;
        const double sigma_plane = (J_nq * match.plane_cov * J_nq.transpose())(0, 0);
        const double sigma_point = (norm_vec.transpose() * match.point_cov * norm_vec)(0, 0);
        ekfom_data.R(i)          = 1.0 / (sigma_plane + sigma_point);
    }

    for (int i = 0; i < effective_feature_num_; ++i)
        total_residual_ += std::abs(ekfom_data.h(i));
    res_mean_last_ = total_residual_ / effective_feature_num_;
}

/** Builds R-VoxelMap observations with its native measurement-noise model. */
void Mapping::ObservationModelRVoxelMap(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    total_residual_ = 0.0;
    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    transformLidar2World(s, feats_undistort_down_, feats_world);
    const MapPointList points = make_manager_points(feats_undistort_down_, feats_world, var_down_lidar_);

    const auto start = TimingClock::now();
    PlaneMatchList matches;
    std::vector<V3D> non_match;
    map_manager_->search(points, matches, non_match);
    search_time_ += ElapsedMilliseconds(start);

    std::vector<RVoxelMapMeasurement, Eigen::aligned_allocator<RVoxelMapMeasurement>> measurements;
    measurements.reserve(matches.size());
    for (const PlaneMatch &match : matches)
    {
        RVoxelMapMeasurement measurement;
        if (MakeRVoxelMapMeasurement(match.point, match.point_world, match.normal, match.center, match.d,
                                     match.plane_cov, match.lidar_cov, s.rot, s.offset_R_L_I, s.offset_T_L_I,
                                     config_.extrinsic_est_en_, measurement))
        {
            total_residual_ += std::abs(measurement.residual);
            measurements.push_back(measurement);
        }
    }
    effective_feature_num_ = static_cast<int>(measurements.size());
    if (effective_feature_num_ == 0)
    {
        ekfom_data.valid = false;
        ROS_WARN("No Effective Points!");
        return;
    }
    ekfom_data.h_x.resize(effective_feature_num_, 12);
    ekfom_data.h.resize(effective_feature_num_);
    ekfom_data.R.resize(effective_feature_num_, 1);
    for (int i = 0; i < effective_feature_num_; ++i)
    {
        const RVoxelMapMeasurement &measurement = measurements[static_cast<std::size_t>(i)];
        ekfom_data.h_x.row(i) = measurement.jacobian;
        ekfom_data.h(i) = measurement.residual;
        ekfom_data.R(i) = measurement.information;
    }
    res_mean_last_ = total_residual_ / effective_feature_num_;
}

/** hvox_pko_ikfom: fixed surfels within a group, current-state signed residuals. */
void Mapping::ObservationModelHVox(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    effective_feature_num_ = 0;
    total_residual_ = 0.0;
    if (!hvox_observations_)
    {
        ekfom_data.valid = false;
        return;
    }

    if (hvox_observations_->NeedsRefresh(ekfom_data.converge, map_manager_->revision()))
    {
        MapPointList points;
        points.reserve(feats_undistort_down_->size());
        for (const auto &source : feats_undistort_down_->points)
        {
            MapPoint point;
            point.point_lidar = V3D(source.x, source.y, source.z);
            point.point_world = s.rot * (s.offset_R_L_I * point.point_lidar + s.offset_T_L_I) + s.pos;
            points.push_back(point);
        }
        PlaneMatchList matches;
        std::vector<V3D> non_match;
        const auto start = TimingClock::now();
        try
        {
            map_manager_->search(points, matches, non_match);
        }
        catch (const std::exception &exception)
        {
            search_time_ += ElapsedMilliseconds(start);
            hvox_observations_->BeginFrame();
            ekfom_data.valid = false;
            ROS_WARN_THROTTLE(1.0, "hVox match rejected: %s", exception.what());
            return;
        }
        search_time_ += ElapsedMilliseconds(start);
        HVoxCorrespondences group;
        group.reserve(matches.size());
        for (const auto &match : matches)
        {
            HVoxCorrespondence correspondence;
            correspondence.point_lidar = match.point;
            correspondence.normal_world = match.normal;
            correspondence.center_world = match.center;
            group.push_back(correspondence);
        }
        if (!hvox_observations_->Refresh(group, s.rot, s.offset_R_L_I, s.offset_T_L_I, s.pos,
                                         map_manager_->revision()))
        {
            ekfom_data.valid = false;
            return;
        }
    }

    HVoxObservationRows rows;
    if (!hvox_observations_->Evaluate(s.rot, s.offset_R_L_I, s.offset_T_L_I, s.pos, config_.extrinsic_est_en_,
                                      config_.map_manager_config().hvox_lidar_noise_std, rows))
    {
        ekfom_data.valid = false;
        return;
    }
    effective_feature_num_ = static_cast<int>(rows.size());
    ekfom_data.h_x.resize(effective_feature_num_, 12);
    ekfom_data.h.resize(effective_feature_num_);
    ekfom_data.R.resize(effective_feature_num_, 1);
    for (int i = 0; i < effective_feature_num_; ++i)
    {
        const auto &row = rows[static_cast<std::size_t>(i)];
        ekfom_data.h_x.row(i) = row.jacobian;
        ekfom_data.h(i) = row.residual;
        ekfom_data.R(i) = row.information;
        total_residual_ += std::abs(row.residual);
    }
    res_mean_last_ = total_residual_ / effective_feature_num_;
}

/** @brief 每次线性化重新查询高度图；地图在整次滤波期间只读，不复用体素指针。 */
void Mapping::ObservationModelBievr(state_ikfom& s, esekfom::dyn_share_datastruct<double>& data)
{
    total_residual_        = 0.0;
    effective_feature_num_ = 0;
    std::vector<observation::ObservationRow, Eigen::aligned_allocator<observation::ObservationRow>> rows;
    rows.reserve(feats_undistort_down_->size());
    const auto start = TimingClock::now();
    for (const auto& point : feats_undistort_down_->points)
    {
        const V3D lidar(point.x, point.y, point.z);
        const V3D world = s.rot * (s.offset_R_L_I * lidar + s.offset_T_L_I) + s.pos;
        observation::HeightSample sample;
        try
        {
            if (!map_manager_->FindBievrHeight(world, sample)) continue;
        } catch (const std::invalid_argument&)
        {
            data.valid = false;
            return;
        }
        observation::ObservationRow row;
        if (!observation::EvaluateBievrObservation(
                lidar, s.rot.toRotationMatrix(), s.offset_R_L_I.toRotationMatrix(), V3D(s.offset_T_L_I), sample,
                config_.map_manager_config().bievrHeightSigmaM_, config_.map_manager_config().bievrHuberDeltaM_,
                config_.extrinsic_est_en_, row))
        {
            data.valid = false;
            return;
        }
        rows.push_back(row);
        total_residual_ += std::abs(row.innovation_);
    }
    search_time_ += ElapsedMilliseconds(start);
    effective_feature_num_ = static_cast<int>(rows.size());
    if (rows.empty())
    {
        data.valid = false;
        return;
    }
    data.h_x.resize(effective_feature_num_, 12);
    data.h.resize(effective_feature_num_);
    data.R.resize(effective_feature_num_, 1);
    for (int i = 0; i < effective_feature_num_; ++i)
    {
        const auto& row = rows[static_cast<std::size_t>(i)];
        data.h_x.row(i) = row.jacobian_;
        data.h(i)       = row.innovation_;
        data.R(i)       = row.information_;
    }
    res_mean_last_ = total_residual_ / effective_feature_num_;
}

/** @brief 当前迭代用只读地图重新关联和分类，再以同一位姿及固定对应构建观测。 */
void Mapping::ObservationModelGenz(state_ikfom& s, esekfom::dyn_share_datastruct<double>& data)
{
    effective_feature_num_         = 0;
    total_residual_                = 0.0;
    res_mean_last_                 = 0.0;
    Eigen::Isometry3d worldFromImu = Eigen::Isometry3d::Identity();
    worldFromImu.linear()          = s.rot.toRotationMatrix();
    worldFromImu.translation()     = s.pos;
    Eigen::Isometry3d imuFromLidar = Eigen::Isometry3d::Identity();
    imuFromLidar.linear()          = s.offset_R_L_I.toRotationMatrix();
    imuFromLidar.translation()     = s.offset_T_L_I;

    const auto start             = TimingClock::now();
    const double maxRange        = config_.map_manager_config().nearest_max_range;
    const double maxRangeSquared = maxRange * maxRange;
    observation::GenzMatches matches;
    matches.reserve(feats_undistort_down_->size());
    std::vector<V3D> neighbors;
    for (std::size_t i = 0; i < feats_undistort_down_->size(); ++i)
    {
        const auto& point = feats_undistort_down_->points[i];
        observation::GenzMatch match;
        match.sourceIndex_   = i;
        match.pointLidar_    = V3D(point.x, point.y, point.z);
        const V3D pointWorld = worldFromImu * (imuFromLidar * match.pointLidar_);
        if (!map_manager_->FindIkdNeighbors(pointWorld, neighbors) ||
            (!neighbors.empty() && !observation::ClassifyGenzMatch(neighbors, maxRangeSquared, match)))
        {
            data.valid = false;
            break;
        }
        if (!neighbors.empty()) matches.push_back(match);
    }
    search_time_ += ElapsedMilliseconds(start);

    observation::GenzObservationRows rows;
    if (!data.valid ||
        !observation::BuildGenzObservation(matches, worldFromImu, imuFromLidar, config_.extrinsic_est_en_,
                                           config_.genzScaleM_, config_.genzSigmaM_, rows))
    {
        data.valid = false;
        return;
    }
    data.h_x               = std::move(rows.jacobian_);
    data.h                 = std::move(rows.innovation_);
    data.R                 = std::move(rows.information_);
    effective_feature_num_ = static_cast<int>(matches.size());
    total_residual_        = rows.totalResidualM_;
    res_mean_last_         = total_residual_ / effective_feature_num_;
}

/** @brief 把三维白化对应组装为 IKFoM 对角信息行，失败交给公共帧级回滚。 */
void Mapping::ObservationModelIgGicp(const state_ikfom& s, esekfom::dyn_share_datastruct<double>& data)
{
    Eigen::Isometry3d worldFromImu = Eigen::Isometry3d::Identity();
    worldFromImu.linear() = s.rot.toRotationMatrix();
    worldFromImu.translation() = s.pos;
    Eigen::Isometry3d imuFromLidar = Eigen::Isometry3d::Identity();
    imuFromLidar.linear() = s.offset_R_L_I.toRotationMatrix();
    imuFromLidar.translation() = s.offset_T_L_I;

    const auto start = TimingClock::now();
    observation::IgGicpRows rows;
    data.valid = igGicpObservation_->Evaluate(
        worldFromImu, imuFromLidar, config_.extrinsic_est_en_,
        [this](const V3D& point, const ig_lio_native::GridCandidateVisitor& visitor) {
            return map_manager_->VisitIgLioCandidates(point, visitor);
        },
        state_ikfom::DOF, rows, shouldLogIgGicpPairs_);
    search_time_ += ElapsedMilliseconds(start);
    effective_feature_num_ = static_cast<int>(igGicpObservation_->Diagnostics().cntCorrespondences_);
    if (!data.valid) return;

    data.h_x = std::move(rows.jacobian_);
    data.h = std::move(rows.innovation_);
    data.R = std::move(rows.information_);
}

/** @brief 统一保护适用范围，供线性化校验、帧回滚和时序日志使用。 */
bool Mapping::UsesObservationGuard() const
{
    return isIgGicpActive_ || config_.isGenzHybrid_ || config_.map_manager_config().type == MapType::BIEVR ||
           config_.observationWeightModel_ == "geman_mcclure";
}

/** @brief 调度观测模型，拒绝的迭代使整帧回滚。 */
void Mapping::ObservationModel(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    const bool usesGuard = UsesObservationGuard();
    if (usesGuard && isObservationRejected_)
    {
        ekfom_data.valid = false;
        return;
    }
    if (isIgGicpActive_)
    {
        ObservationModelIgGicp(s, ekfom_data);
    }
    else if (config_.isGenzHybrid_)
    {
        ObservationModelGenz(s, ekfom_data);
    }
    else if (config_.map_manager_config().type == MapType::BIEVR)
    {
        ObservationModelBievr(s, ekfom_data);
    }
    else if (config_.map_manager_config().type == pv_lio_plus::MapType::VoxelMap)
    {
        ObservationModelVoxelMap(s, ekfom_data);
    }
    else if (config_.map_manager_config().type == pv_lio_plus::MapType::VoxelMapPlus)
    {
        ObservationModelVoxelMapPlus(s, ekfom_data);
    }
    else if (config_.map_manager_config().type == pv_lio_plus::MapType::C3PVoxelMap)
    {
        ObservationModelC3P(s, ekfom_data);
    }
    else if (config_.map_manager_config().type == pv_lio_plus::MapType::OctVox)
    {
        ObservationModelOctVox(s, ekfom_data);
    }
    else if (config_.map_manager_config().type == pv_lio_plus::MapType::RVoxelMap)
    {
        ObservationModelRVoxelMap(s, ekfom_data);
    }
    else if (config_.map_manager_config().type == pv_lio_plus::MapType::HVox)
    {
        ObservationModelHVox(s, ekfom_data);
    }
    else
    {
        ObservationModelPointBackend(s, ekfom_data);
    }
    if (config_.observationWeightModel_ == "geman_mcclure" && ekfom_data.valid)
    {
        // 只改变信息权重一次，原 h/H、查询域和匹配集合保持原值。
        for (Eigen::Index i = 0; i < ekfom_data.h.size(); ++i)
        {
            if (!std::isfinite(ekfom_data.h(i)) || !std::isfinite(ekfom_data.R(i)) || ekfom_data.R(i) <= 0.0)
            {
                ekfom_data.valid = false;
                break;
            }
            ekfom_data.R(i) *= observation::GemanMcClureWeight(ekfom_data.h(i), config_.gmScaleM_);
            if (!std::isfinite(ekfom_data.R(i)) || ekfom_data.R(i) <= 0.0) ekfom_data.valid = false;
        }
    }
    if (usesGuard && !observation::ValidScalarRows(ekfom_data, state_ikfom::DOF))
    {
        // 现有求解器的 m<DOF 分支未完成；新路径拒绝且由帧边界恢复预测 x/P。
        isObservationRejected_ = true;
        ekfom_data.valid       = false;
        ROS_WARN_THROTTLE(1.0, "Observation update rejected (invalid or fewer than %d rows); map update skipped",
                          state_ikfom::DOF);
    }
    if (isIgGicpActive_ && shouldLogIgGicpPairs_ && ekfom_data.valid) WriteIgGicpPairLog(ekfom_data);
}

/** @brief Builds the initial local map after EKF initialization. */
void Mapping::InitializeMap()
{
    const auto t1 = TimingClock::now();
    if (config_.map_manager_config().type == MapType::BIEVR)
    {
        try
        {
            map_manager_->initialize(MakeBievrPoints(state_point_, *feats_undistort_), MakeBievrContext(state_point_));
            map_initialized_ = true;
        } catch (const std::invalid_argument& error)
        {
            ROS_WARN_THROTTLE(1.0, "BIEVR initialization rejected: %s", error.what());
        }
        return;
    }

    // Transform the first scan and build the backend-independent point list.
    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    if (config_.map_manager_config().type == MapType::IOctree)
        feats_world = feats_undistort_;
    else
        transformLidar2World(state_point_, feats_undistort_, feats_world);
    std::vector<M3D> cov_lidar;
    cov_lidar.reserve(feats_undistort_->size());
    for (const auto& point : feats_undistort_->points)
    {
        cov_lidar.emplace_back(calc_lidar_cov_for_backend(V3D(point.x, point.y, point.z)));
    }
    MapUpdateContext context;
    context.imu_position_world = V3D(state_point_.pos);
    MapPointList map_points = make_manager_points(feats_undistort_, feats_world, cov_lidar);
    if (config_.map_manager_config().type == MapType::IOctree) RestoreIOctreeWorldPoints(state_point_, map_points);
    try
    {
        map_manager_->initialize(map_points, context);
    }
    catch (const std::exception& exception)
    {
        if (!CanRejectPointMapFailure(config_.map_manager_config().type, exception)) throw;
        ROS_WARN_THROTTLE(1.0, "%s initialization rejected: %s", MapTypeName(config_.map_manager_config().type),
                          exception.what());
        return;
    }
    if (hvox_observations_) hvox_observations_->BeginFrame();

    const double map_build_time_ms = ElapsedMilliseconds(t1);
    std::cout << std::fixed << "[Init Map] Build " << pv_lio_plus::MapTypeName(config_.map_manager_config().type)
              << ": " << map_build_time_ms << " ms\n";

    map_initialized_ = true;
    if (igGicpObservation_) igGicpMapInitScanCount_ = scan_total_count_;
}

/** @brief Inserts the current scan into the selected local-map backend. */
void Mapping::UpdateMap()
{
    if (config_.map_manager_config().type == MapType::BIEVR)
    {
        try
        {
            map_manager_->update(MakeBievrPoints(state_point_, *feats_undistort_),
                                 static_cast<std::uint32_t>(scan_total_count_), MakeBievrContext(state_point_));
        } catch (const std::invalid_argument& error)
        {
            ROS_WARN_THROTTLE(1.0, "BIEVR update rejected: %s", error.what());
        }
        return;
    }

    // Transform the filtered scan once and pass one common point type to MapManager.
    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    if (config_.map_manager_config().type == MapType::IOctree)
        feats_world = feats_undistort_down_;
    else
        transformLidar2World(state_point_, feats_undistort_down_, feats_world);

    MapPointList map_points = make_manager_points(feats_undistort_down_, feats_world, var_down_lidar_);
    if (config_.map_manager_config().type == MapType::IOctree)
    {
        RestoreIOctreeWorldPoints(state_point_, map_points);
    }
    if (IsValidatedPointMap(config_.map_manager_config().type))
    {
        const bool hasInvalidPoints = std::any_of(map_points.begin(), map_points.end(), [](const MapPoint& point) {
            return !point.point_lidar.allFinite() || !point.point_world.allFinite() || !point.cov_world.allFinite();
        });
        if (hasInvalidPoints ||
            (config_.map_manager_config().local_window_enabled &&
             (!V3D(state_point_.pos).allFinite() || !std::isfinite(config_.det_range_) || config_.det_range_ <= 0)))
        {
            ROS_WARN_THROTTLE(1.0, "%s update rejected nonfinite point, covariance, or window",
                              MapTypeName(config_.map_manager_config().type));
            return;
        }
    }
    if (config_.map_manager_config().type == MapType::RVoxelMap)
    {
        // The native backend rejects nonfinite inputs. Remove them before the
        // covariance sort too, because NaNs do not define a strict ordering.
        map_points.erase(std::remove_if(map_points.begin(), map_points.end(), [](const MapPoint& point) {
                             return !point.point_world.allFinite() || !point.cov_world.allFinite();
                         }),
                         map_points.end());
    }
    // iG 自行按体素批次分组；保持扫描内顺序，不再按协方差重新排列统计输入。
    if (config_.map_manager_config().type != MapType::HVox && config_.map_manager_config().type != MapType::IGLIOPlane)
        std::sort(map_points.begin(), map_points.end(),
                  [](const pv_lio_plus::MapPoint& lhs, const pv_lio_plus::MapPoint& rhs) {
                      return lhs.cov_world.diagonal().norm() < rhs.cov_world.diagonal().norm();
                  });
    MapUpdateContext context;
    context.imu_position_world = V3D(state_point_.pos);
    try
    {
        map_manager_->update(map_points, static_cast<std::uint32_t>(scan_total_count_), context);
        if (config_.map_manager_config().local_window_enabled)
            map_manager_->move_window(state_point_.pos, V3D(config_.det_range_, config_.det_range_, config_.det_range_));
    }
    catch (const std::exception& exception)
    {
        if (!CanRejectPointMapFailure(config_.map_manager_config().type, exception)) throw;
        ROS_WARN_THROTTLE(1.0, "%s update rejected: %s", MapTypeName(config_.map_manager_config().type),
                          exception.what());
    }
}

/** @brief Opens the optional per-frame timing CSV after configuration is known. */
void Mapping::OpenTimingLog()
{
    CloseTimingLog();
    if (!config_.timing_log_en_)
    {
        return;
    }

    if (config_.timing_log_path_.empty())
    {
        const std::string stem = result_file_stem(pv_lio_plus::MapTypeName(config_.map_manager_config().type));
        timing_output_path_ = (std::filesystem::path(config_.root_dir_) / (stem + "_timing.csv")).string();
    }
    else
    {
        timing_output_path_ = config_.timing_log_path_;
    }

    const std::filesystem::path output_path(timing_output_path_);
    std::error_code error;
    const std::filesystem::path parent = output_path.parent_path();
    if (!parent.empty())
    {
        std::filesystem::create_directories(parent, error);
    }
    if (error)
    {
        ROS_WARN("Cannot create timing-log directory for %s: %s", timing_output_path_.c_str(), error.message().c_str());
        timing_output_path_.clear();
        return;
    }

    timing_output_.open(timing_output_path_, std::ios::out | std::ios::trunc);
    if (!timing_output_.is_open())
    {
        ROS_WARN("Cannot open timing log: %s", timing_output_path_.c_str());
        timing_output_path_.clear();
        return;
    }

    timing_output_ << "frame,stamp_sec,elapsed_sec,converged,pos_x_m,pos_y_m,pos_z_m,quat_w,quat_x,quat_y,quat_z,"
                   << "search_ms,search_avg_ms,ikf_update_ms,ikf_update_avg_ms,map_update_ms,map_update_avg_ms,"
                   << "total_ms,total_avg_ms,effective_points,map_size_native,observation_rejected,map_revision";
    if (igGicpObservation_)
    {
        timing_output_ << ",gicp_active,observation_rows,gicp_callbacks,gicp_source_insufficient,gicp_source_invalid,"
                       << "gicp_target_insufficient,gicp_target_invalid,gicp_numeric_rejected,gicp_gate_rejected";
    }
    timing_output_ << '\n' << std::fixed << std::setprecision(6);
    ROS_INFO("Per-frame timing log: %s", timing_output_path_.c_str());
}

/** @brief 记录单帧位姿、耗时及观测拒绝/地图修订状态，不强制逐帧刷盘。 */
void Mapping::WriteTimingLog(double lidar_end_time, bool converged)
{
    if (!config_.timing_log_en_)
    {
        return;
    }

    std::printf("[%4.4f] Pos: %3.3f %3.3f %3.3f %d | ms cur(avg): search %.3f(%.3f), ikf %.3f(%.3f), "
                "update %.3f(%.3f), total %.3f(%.3f)\n",
                lidar_end_time - first_lidar_time_, state_point_.pos(0), state_point_.pos(1), state_point_.pos(2),
                static_cast<int>(converged), search_time_, avg_search_time_, eseikf_time_, avg_eseikf_time_,
                update_time_, avg_update_time_, total_time_, avg_total_time_);

    if (!timing_output_.is_open())
    {
        return;
    }

    timing_output_ << scan_total_count_ << ',' << lidar_end_time << ',' << lidar_end_time - first_lidar_time_ << ','
                   << static_cast<int>(converged) << ',' << state_point_.pos(0) << ',' << state_point_.pos(1) << ','
                   << state_point_.pos(2) << ',' << geo_quat_.w << ',' << geo_quat_.x << ',' << geo_quat_.y << ','
                   << geo_quat_.z << ',' << search_time_ << ',' << avg_search_time_ << ',' << eseikf_time_ << ','
                   << avg_eseikf_time_ << ',' << update_time_ << ',' << avg_update_time_ << ',' << total_time_ << ','
                   << avg_total_time_ << ',' << effective_feature_num_ << ',' << map_manager_->size() << ','
                   << static_cast<int>(isObservationRejected_) << ','
                   << map_manager_->revision();
    if (igGicpObservation_)
    {
        const auto& diagnostics = igGicpObservation_->Diagnostics();
        const auto cntRows = isIgGicpActive_ ? 3 * diagnostics.cntCorrespondences_ : effective_feature_num_;
        timing_output_ << ',' << static_cast<int>(isIgGicpActive_) << ',' << cntRows << ',' << diagnostics.cntCallbacks_
                       << ',' << diagnostics.cntSourceInsufficient_ << ',' << diagnostics.cntSourceInvalid_
                       << ',' << diagnostics.cntTargetInsufficient_ << ',' << diagnostics.cntTargetInvalid_
                       << ',' << diagnostics.cntNumericRejected_ << ',' << diagnostics.cntGateRejected_;
    }
    timing_output_ << '\n';
}

/** @brief Closes the optional timing log once the single-threaded mapping loop stops. */
void Mapping::CloseTimingLog()
{
    if (timing_output_.is_open())
    {
        timing_output_.close();
    }
    timing_output_path_.clear();
}

/** @brief 启用后在本次结果目录生成诊断表，保留 double 的往返精度。 */
void Mapping::OpenIgGicpPairLog()
{
    if (!config_.isIgGicpPairLogEnabled_) return;
    cntIgGicpPairsWritten_ = 0;
    const auto stem        = result_file_stem(MapTypeName(config_.map_manager_config().type));
    const auto path        = std::filesystem::path(config_.root_dir_) / (stem + "_gicp_pairs.csv");

    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    if (error)
    {
        ROS_WARN("Cannot create GICP pair log directory for %s: %s", path.c_str(), error.message().c_str());
        return;
    }
    auto& output = igGicpPairOutput_;
    output.imbue(std::locale::classic());
    output.open(path, std::ios::out | std::ios::trunc);
    if (!output.is_open())
    {
        ROS_WARN("Cannot open GICP pair log: %s", path.c_str());
        return;
    }

    output << std::setprecision(std::numeric_limits<double>::max_digits10)
           << "frame,stamp_sec,pass,iteration,callback_pairs,source_index,target_key_x,target_key_y,target_key_z,"
           << "source_lidar_x_m,source_lidar_y_m,source_lidar_z_m,target_world_x_m,target_world_y_m,target_world_z_m,"
           << "residual_world_x_m,residual_world_y_m,residual_world_z_m,h_0,h_1,h_2,squared_distance,information";
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 12; ++col) output << ",h_x_" << row << '_' << col;
    output << '\n';
    if (!output.flush())
    {
        ROS_WARN("Cannot write GICP pair log header: %s", path.c_str());
        CloseIgGicpPairLog();
        return;
    }
    ROS_INFO("GICP pair log: %s, LiDAR end time [%.17g, %.17g), up to %d pairs", path.c_str(),
             config_.igGicpPairStartSec_, config_.igGicpPairEndSec_, config_.maxIgGicpPairs_);
}

/** @brief 按回调整组输出已校验的观测行；配额不能截断单次线性化。 */
void Mapping::WriteIgGicpPairLog(const esekfom::dyn_share_datastruct<double>& data)
{
    const auto& pairs    = igGicpObservation_->Pairs();
    const auto iteration = igGicpObservation_->Diagnostics().cntCallbacks_;
    const auto frame     = scan_total_count_ + 1;
    const auto maxPairs  = static_cast<std::size_t>(config_.maxIgGicpPairs_);
    if (pairs.size() > maxPairs - cntIgGicpPairsWritten_)
    {
        ROS_WARN("GICP pair log limit: wrote %zu pairs, skipping frame %zu iteration %zu (%zu pairs)",
                 cntIgGicpPairsWritten_, frame, iteration, pairs.size());
        CloseIgGicpPairLog();
        return;
    }

    auto& output           = igGicpPairOutput_;
    const auto writeTriple = [&output](const auto& vector) {
        for (int axis = 0; axis < 3; ++axis) output << ',' << vector[axis];
    };
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        const auto& pair    = pairs[i];
        const auto firstRow = static_cast<Eigen::Index>(i) * 3;
        // 当前每帧只有一次 IKFoM 更新；迭代号是从 1 开始的真实 GICP 回调计数。
        output << frame << ',' << igGicpPairStampSec_ << ",1," << iteration << ',' << pairs.size() << ','
               << pair.sourceIndex_;
        writeTriple(pair.targetKey_);
        writeTriple(pair.pointLidar_);
        writeTriple(pair.centroidWorld_);
        writeTriple(pair.residualWorldM_);
        writeTriple(data.h.segment<3>(firstRow));
        output << ',' << pair.squaredDistance_ << ',' << data.R(firstRow);
        for (Eigen::Index row = 0; row < 3; ++row)
            for (Eigen::Index col = 0; col < data.h_x.cols(); ++col) output << ',' << data.h_x(firstRow + row, col);
        output << '\n';
    }
    if (!output.flush())
    {
        ROS_WARN("Cannot write GICP pair log at frame %zu iteration %zu", frame, iteration);
        CloseIgGicpPairLog();
        return;
    }

    cntIgGicpPairsWritten_ += pairs.size();
    if (cntIgGicpPairsWritten_ == maxPairs)
    {
        ROS_INFO("GICP pair log limit reached: wrote %zu pairs", cntIgGicpPairsWritten_);
        CloseIgGicpPairLog();
    }
}

/** @brief 停止采集并释放诊断文件，后续回调无需存储对应的额外字段。 */
void Mapping::CloseIgGicpPairLog()
{
    shouldLogIgGicpPairs_ = false;
    if (igGicpPairOutput_.is_open()) igGicpPairOutput_.close();
}

/** @brief 打开独立的 i-Octree 诊断表，按 double 往返精度保留帧尾和坐标。 */
void Mapping::OpenIOctreeQueryLog()
{
    if (!config_.isIOctreeQueryLogEnabled_) return;
    cntIOctreeQueriesWritten_ = 0;
    const auto stem           = result_file_stem(MapTypeName(config_.map_manager_config().type));
    const auto path           = std::filesystem::path(config_.root_dir_) / (stem + "_queries.csv");

    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    if (error)
    {
        ROS_WARN("Cannot create i-Octree query log directory for %s: %s", path.c_str(), error.message().c_str());
        return;
    }
    auto& output = iOctreeQueryOutput_;
    output.imbue(std::locale::classic());
    output.open(path, std::ios::out | std::ios::trunc);
    if (!output.is_open())
    {
        ROS_WARN("Cannot open i-Octree query log: %s", path.c_str());
        return;
    }

    output << std::setprecision(std::numeric_limits<double>::max_digits10)
           << "frame,stamp_sec,callback,callback_queries,query_index,query_x_m,query_y_m,query_z_m,"
           << "neighbor_count,status,signed_residual_m";
    for (int rank = 1; rank <= NUM_MATCH_POINTS; ++rank)
        output << ",neighbor_" << rank << "_x_m,neighbor_" << rank << "_y_m,neighbor_" << rank << "_z_m,neighbor_"
               << rank << "_d2_m2";
    output << '\n';
    if (!output.flush())
    {
        ROS_WARN("Cannot write i-Octree query log header: %s", path.c_str());
        CloseIOctreeQueryLog();
        return;
    }
    ROS_INFO("i-Octree query log: %s, LiDAR end time [%.17g, %.17g), up to %d queries", path.c_str(),
             config_.iOctreeQueryStartSec_, config_.iOctreeQueryEndSec_, config_.maxIOctreeQueries_);
}

/** @brief 校验整组配额并预分配诊断槽；诊断资源失败时仍正常搜索。 */
IOctreeQueryDiagnostics Mapping::PrepareIOctreeQueryLog(std::size_t cntQueries)
{
    ++cntIOctreeQueryCallbacks_;
    const auto frame      = scan_total_count_ + 1;
    const auto maxQueries = static_cast<std::size_t>(config_.maxIOctreeQueries_);
    if (cntQueries > maxQueries - cntIOctreeQueriesWritten_)
    {
        ROS_WARN("i-Octree query log limit: wrote %zu queries, skipping frame %zu callback %zu (%zu queries)",
                 cntIOctreeQueriesWritten_, frame, cntIOctreeQueryCallbacks_, cntQueries);
        CloseIOctreeQueryLog();
        return {};
    }
    try
    {
        return IOctreeQueryDiagnostics(cntQueries);
    } catch (const std::exception& error)
    {
        ROS_WARN("Cannot prepare i-Octree query log at frame %zu callback %zu: %s", frame, cntIOctreeQueryCallbacks_,
                 error.what());
        CloseIOctreeQueryLog();
        return {};
    }
}

/** @brief 按生产查询顺序写入一组完整回调，缺失的邻点和残差留空。 */
void Mapping::WriteIOctreeQueryLog(const MapPointList& points, const IOctreeQueryDiagnostics& diagnostics)
{
    auto& output     = iOctreeQueryOutput_;
    const auto frame = scan_total_count_ + 1;
    for (std::size_t index = 0; index < points.size(); ++index)
    {
        const auto& point  = points[index].point_world;
        const auto& record = diagnostics[index];
        output << frame << ',' << iOctreeQueryStampSec_ << ',' << cntIOctreeQueryCallbacks_ << ',' << points.size()
               << ',' << index << ',' << point.x() << ',' << point.y() << ',' << point.z() << ','
               << record.cntNeighbors_ << ',' << IOctreeQueryStatusName(record.status_) << ',';
        if (record.signedResidualM_) output << *record.signedResidualM_;
        for (std::size_t rank = 0; rank < record.neighbors_.size(); ++rank)
        {
            if (rank < record.cntNeighbors_)
            {
                const auto& neighbor = record.neighbors_[rank];
                for (float coordinate : neighbor.pointWorldM_) output << ',' << coordinate;
                output << ',' << neighbor.distanceSquaredM2_;
            }
            else
            {
                output << ",,,,";
            }
        }
        output << '\n';
    }
    if (!output.flush())
    {
        ROS_WARN("Cannot write i-Octree query log at frame %zu callback %zu", frame, cntIOctreeQueryCallbacks_);
        CloseIOctreeQueryLog();
        return;
    }

    cntIOctreeQueriesWritten_ += diagnostics.size();
    if (cntIOctreeQueriesWritten_ == static_cast<std::size_t>(config_.maxIOctreeQueries_))
    {
        ROS_INFO("i-Octree query log limit reached: wrote %zu queries", cntIOctreeQueriesWritten_);
        CloseIOctreeQueryLog();
    }
}

/** @brief 关闭诊断流并停用采集；已报告的写入错误无需在关闭时重复。 */
void Mapping::CloseIOctreeQueryLog()
{
    shouldLogIOctreeQueries_ = false;
    if (iOctreeQueryOutput_.is_open())
    {
        const bool isWriteSuccessful = iOctreeQueryOutput_.good();
        iOctreeQueryOutput_.close();
        if (isWriteSuccessful && !iOctreeQueryOutput_) ROS_WARN("Cannot close i-Octree query log cleanly");
    }
}

/** @brief 运行 ROS 建图循环，按观测更新结果提交地图并保存输出。 */
int Mapping::Run()
{
    ros::NodeHandle nh;

    // 1. Load ROS parameters into the Mapping-owned state.
    if (!config_.Load(nh))
    {
        return 1;
    }

    // 2. Apply backend configuration and initialize the estimator.
    try
    {
        map_manager_->configure(config_.map_manager_config());
    }
    catch (const std::exception& exception)
    {
        ROS_FATAL("Invalid map configuration: %s", exception.what());
        return 1;
    }
    if (!map_manager_->supports_selected_backend())
    {
        ROS_FATAL("Selected map backend is not supported: %s",
                  pv_lio_plus::MapTypeName(config_.map_manager_config().type));
        return 1;
    }
    if (config_.map_manager_config().type == MapType::HVox)
        hvox_observations_ = std::make_unique<HVoxObservationGroup>();
    else
        hvox_observations_.reset();
    if (config_.isIgGicpIrls_) igGicpObservation_ = std::make_unique<observation::IgGicpObservation>();
    OpenTimingLog();
    OpenIgGicpPairLog();
    OpenIOctreeQueryLog();

    down_size_filter_surf_.setLeafSize(config_.filter_size_surf_min_, config_.filter_size_surf_min_,
                                       config_.filter_size_surf_min_);

    lidar_t_wrt_imu_ << VEC_FROM_ARRAY(config_.extrin_t_);
    lidar_r_wrt_imu_ << MAT_FROM_ARRAY(config_.extrin_r_);
    imu_process_->set_extrinsic(lidar_t_wrt_imu_, lidar_r_wrt_imu_);
    imu_process_->set_gyr_cov(V3D(config_.gyr_cov_, config_.gyr_cov_, config_.gyr_cov_));
    imu_process_->set_acc_cov(V3D(config_.acc_cov_, config_.acc_cov_, config_.acc_cov_));
    imu_process_->set_gyr_bias_cov(V3D(config_.b_gyr_cov_, config_.b_gyr_cov_, config_.b_gyr_cov_));
    imu_process_->set_acc_bias_cov(V3D(config_.b_acc_cov_, config_.b_acc_cov_, config_.b_acc_cov_));

    double epsi[23] = {0.001};
    std::fill(epsi, epsi + 23, 0.001);
    kf_.init_dyn_share(get_f, df_dx, df_dw, ObservationModelTrampoline, config_.num_max_iterations_, epsi);

    // 3. Register sensor subscribers and output publishers.
    publish_subscribe_.Initialize(nh, config_, config_.preprocess());

    // 4. Process synchronized LiDAR/IMU groups until ROS shuts down.
    signal(SIGINT, SigHandle);
    ros::Rate rate(5000);
    while (ros::ok())
    {
        ros::spinOnce();

        const auto t0 = TimingClock::now();

        if (publish_subscribe_.SyncPackages())
        {
            const MeasureGroup& measures = publish_subscribe_.measures();
            const double lidar_end_time  = publish_subscribe_.lidar_end_time();
            if (first_scan_)
            {
                first_lidar_time_              = measures.lidar_beg_time;
                imu_process_->first_lidar_time = first_lidar_time_;
                first_scan_                    = false;
                continue;
            }

            // Undistort the scan using the IMU propagation step.
            imu_process_->Process(measures, kf_, feats_undistort_);
            state_point_ = kf_.get_x();

            if (feats_undistort_ == nullptr || feats_undistort_->empty())
            {
                ROS_WARN("No point, skip this scan!\n");
                continue;
            }

            ekf_initialized_ = (measures.lidar_beg_time - first_lidar_time_) < kInitTime ? false : true;

            if (ekf_initialized_ && !map_initialized_)
            {
                InitializeMap();
                continue;
            }

            // Downsample the scan and restore its time ordering.
            down_size_filter_surf_.setInputCloud(feats_undistort_);
            down_size_filter_surf_.filter(*feats_undistort_down_);
            std::sort(feats_undistort_down_->points.begin(), feats_undistort_down_->points.end(),
                      [](const PointType& lhs, const PointType& rhs) { return lhs.curvature < rhs.curvature; });
            feats_down_size_ = feats_undistort_down_->points.size();

            // Precompute LiDAR-frame covariance for the current filtered scan.
            var_down_lidar_.clear();
            var_down_lidar_.reserve(feats_undistort_down_->size());
            for (const auto& pt : feats_undistort_down_->points)
            {
                var_down_lidar_.push_back(calc_lidar_cov_for_backend(V3D(pt.x, pt.y, pt.z)));
            }

            if (igGicpObservation_ && !isIgGicpActive_ && map_initialized_ &&
                scan_total_count_ - igGicpMapInitScanCount_ >= static_cast<std::size_t>(config_.igGicpPreheatFrames_))
            {
                isIgGicpActive_ = true;
                ROS_INFO("iG-LIO GICP enabled at update frame %zu after %d point-plane frames", scan_total_count_ + 1,
                         config_.igGicpPreheatFrames_);
            }
            if (feats_down_size_ < 5 && !isIgGicpActive_)
            {
                ROS_WARN("No point, skip this scan!\n");
                continue;
            }

            // Run the iterated EKF observation update.
            if (hvox_observations_) hvox_observations_->BeginFrame();
            search_time_     = 0.;
            const auto t2 = TimingClock::now();
            if (iOctreeQueryOutput_.is_open())
            {
                shouldLogIOctreeQueries_ =
                    lidar_end_time >= config_.iOctreeQueryStartSec_ && lidar_end_time < config_.iOctreeQueryEndSec_;
                if (shouldLogIOctreeQueries_)
                {
                    iOctreeQueryStampSec_     = lidar_end_time;
                    cntIOctreeQueryCallbacks_ = 0;
                }
            }
            if (isIgGicpActive_)
            {
                shouldLogIgGicpPairs_ = igGicpPairOutput_.is_open() && lidar_end_time >= config_.igGicpPairStartSec_ &&
                                        lidar_end_time < config_.igGicpPairEndSec_;
                if (shouldLogIgGicpPairs_) igGicpPairStampSec_ = lidar_end_time;
                // 源形状只在帧首生成，并与排序后的注册点索引对齐。
                igGicpObservation_->BeginFrame(*feats_undistort_, *feats_undistort_down_,
                                               down_size_filter_surf_.getLeafSize()[0],
                                               config_.map_manager_config().igResolution_);
                search_time_ = ElapsedMilliseconds(t2);
            }
            const bool usesGuard = UsesObservationGuard();
            bool bConverged;
            if (usesGuard)
                bConverged = observation::RunGuardedUpdate(kf_, isObservationRejected_, [this]() {
                    bool hasPosterior = false;
                    const bool isConverged = kf_.update_iterated_dyn_share_diagonal(&hasPosterior);
                    if (!hasPosterior) isObservationRejected_ = true;
                    const auto& estimate   = kf_.get_x();
                    if (!kf_.get_P().allFinite() || !estimate.pos.allFinite() || !estimate.vel.allFinite() ||
                        !estimate.bg.allFinite() || !estimate.ba.allFinite() || !estimate.grav.get_vect().allFinite() ||
                        !estimate.offset_T_L_I.allFinite() || !estimate.rot.coeffs().allFinite() ||
                        !estimate.offset_R_L_I.coeffs().allFinite())
                    {
                        isObservationRejected_ = true;
                        ROS_WARN("Observation update produced nonfinite state or covariance; restoring prediction");
                    }
                    return isConverged;
                });
            else
            {
                bool hasPosterior = false;
                bConverged = kf_.update_iterated_dyn_share_diagonal(&hasPosterior);
                isObservationRejected_ = !hasPosterior;
            }
            eseikf_time_ = ElapsedMilliseconds(t2);
            // Extract the corrected state and update the local map.
            state_point_ = kf_.get_x();
            geo_quat_.x  = state_point_.rot.coeffs()[0];
            geo_quat_.y  = state_point_.rot.coeffs()[1];
            geo_quat_.z  = state_point_.rot.coeffs()[2];
            geo_quat_.w  = state_point_.rot.coeffs()[3];

            const auto t3 = TimingClock::now();
            observation::CommitAcceptedMapUpdate(isObservationRejected_, [this]() { UpdateMap(); });
            update_time_ = ElapsedMilliseconds(t3);

            // std::printf("BA: %.4f %.4f %.4f   \nBG: %.4f %.4f %.4f   \ng: %.4f %.4f %.4f\n",
            //             state_point_.ba.x(), state_point_.ba.y(), state_point_.ba.z(),
            //             state_point_.bg.x(), state_point_.bg.y(), state_point_.bg.z(),
            //             state_point_.grav.get_vect().x(), state_point_.grav.get_vect().y(),
            //             state_point_.grav.get_vect().z());
            // Publish the current state and optionally persist scan output.
            const auto map_cloud = config_.map_publish_en_ ? map_manager_->snapshot() : PointCloudXYZI::Ptr();
            publish_subscribe_.PublishFrame(feats_undistort_, feats_undistort_down_, state_point_, kf_, *imu_process_,
                                            geo_quat_, bConverged);
            if (config_.publish_voxel_map_)
                map_manager_->publish_planes(publish_subscribe_.voxel_map_publisher(),
                                             config_.publish_max_voxel_layer_);
            if (map_cloud) publish_subscribe_.PublishMapSnapshot(*map_cloud, lidar_end_time);

            total_time_ = ElapsedMilliseconds(t0);

            const double frame_count = static_cast<double>(scan_total_count_ + 1);
            avg_eseikf_time_ += (eseikf_time_ - avg_eseikf_time_) / frame_count;
            avg_search_time_ += (search_time_ - avg_search_time_) / frame_count;
            avg_update_time_ += (update_time_ - avg_update_time_) / frame_count;
            avg_total_time_ += (total_time_ - avg_total_time_) / frame_count;
            ++scan_total_count_;

            WriteTimingLog(lidar_end_time, bConverged);

            if (!config_.timing_log_en_)
            {
                std::printf("[%4.4f] Pos: %3.3f %3.3f %3.3f %d\n", lidar_end_time - first_lidar_time_,
                            state_point_.pos(0), state_point_.pos(1), state_point_.pos(2),
                            static_cast<int>(bConverged));
            }
        }

        rate.sleep();
    }

    // 5. Persist trajectory and point-cloud results after shutdown.
    CloseTimingLog();
    CloseIgGicpPairLog();
    CloseIOctreeQueryLog();
    publish_subscribe_.SaveResults(config_, config_.map_manager_config().type);
    return 0;
}
/** @brief Initializes ROS and runs one node-owned Mapping instance. */
int RunMappingNode(int argc, char** argv)
{
    ros::init(argc, argv, "pv_lio_plus_node");
    Mapping mapping;
    return mapping.Run();
}

}  // namespace pv_lio_plus
