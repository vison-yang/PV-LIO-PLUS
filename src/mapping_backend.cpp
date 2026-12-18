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
 * @file mapping_backend.cpp
 * @brief 局部地图的生命周期、原生后端观测及地图输出。
 */

#include "mapping.hpp"

#include <omp.h>
#include <unistd.h>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>

#include "map_manager/hvox_observation.h"
#include "map_manager/map_manager.h"
#include "map_manager/point_plane_jacobian.h"
#include "map_manager/r_voxelmap_observation.h"
#include "observation/genz.h"
#include "observation/ig_lio_gicp.h"
#include "observation/measurement.h"

// 原生地图头含非 inline 定义及内部状态，节点只在本编译单元包含其实现。
#include "map_manager/map_manager.cpp"

namespace pv_lio_plus
{
namespace
{
/** @brief 以双精度把完整去畸变扫描变换到世界系。 */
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

/** @brief 恢复 i-Octree 所需的双精度世界系坐标，量化由后端在插入边界完成。 */
void RestoreIOctreeWorldPoints(const state_ikfom& state, MapPointList& points)
{
    for (auto& point : points)
        point.point_world = state.rot * (state.offset_R_L_I * point.point_lidar + state.offset_T_L_I) + state.pos;
}
}  // namespace

/** @brief 创建节点持有的地图，并绑定 IKFoM 回调实例。 */
Mapping::Mapping() : map_manager_(new pv_lio_plus::MapManager)
{
    active_instance_ = this;
}

/** @brief 关闭时序输出，并解绑本节点的 IKFoM 回调实例。 */
Mapping::~Mapping()
{
    CloseTimingLog();
    if (active_instance_ == this)
    {
        active_instance_ = nullptr;
    }
}

/** @brief 应用地图配置并创建选中观测所需的专用缓存。 */
bool Mapping::ConfigureMap()
{
    try
    {
        map_manager_->configure(config_.map_manager_config());
    } catch (const std::exception& exception)
    {
        ROS_FATAL("Invalid map configuration: %s", exception.what());
        return false;
    }
    if (!map_manager_->supports_selected_backend())
    {
        ROS_FATAL("Selected map backend is not supported: %s",
                  pv_lio_plus::MapTypeName(config_.map_manager_config().type));
        return false;
    }
    if (config_.map_manager_config().type == MapType::HVox)
        hvox_observations_ = std::make_unique<HVoxObservationGroup>();
    else
        hvox_observations_.reset();
    if (config_.isIgGicpIrls_) igGicpObservation_ = std::make_unique<observation::IgGicpObservation>();
    return true;
}

/** @brief 按后端原生定义计算 LiDAR 系测量协方差。 */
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

/** @brief 为每个有效点面匹配预留一行观测，空匹配沿用滤波器的无效观测路径。 */
bool Mapping::PreparePointPlaneRows(std::size_t cntMatches, esekfom::dyn_share_datastruct<double>& data)
{
    effective_feature_num_ = static_cast<int>(cntMatches);
    if (effective_feature_num_ < 1)
    {
        data.valid = false;
        ROS_WARN("No Effective Points!");
        return false;
    }

    // 12 列依次对应位置、姿态及两组外参，R 的每一项存放该行的信息量。
    data.h_x.setZero(effective_feature_num_, 12);
    data.h.resize(effective_feature_num_);
    data.R.resize(effective_feature_num_, 1);
    return true;
}

/** @brief 用 VoxelMap 原生平面和世界系点协方差构建观测。 */
void Mapping::ObservationModelVoxelMap(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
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
    }

    const auto t0 = TimingClock::now();
    //* 3.查找最近点，计算残差
    std::vector<voxel_map_ns::ptpl> ptpl_list;
    std::vector<V3D> non_match_list;
    map_manager_->search(pv_list, ptpl_list, non_match_list);
    search_time_ += ElapsedMilliseconds(t0);

    if (!PreparePointPlaneRows(ptpl_list.size(), ekfom_data))
    {
        return;
    }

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

        // 平面参数与世界系点的不确定性共同决定该行的逆方差。
        M3D cov         = ptpl_i.cov_world;
        ekfom_data.R(i) = 1.0 / (sigma_l + norm_vec.transpose() * cov * norm_vec);
    }
}

/** @brief 按 VoxelMap++ 原生平面参数及残差量化方式构建观测。 */
void Mapping::ObservationModelVoxelMapPlus(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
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

    if (!PreparePointPlaneRows(ptpl_list.size(), ekfom_data))
    {
        return;
    }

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
}

/** @brief 以当前迭代状态查询点图，并由有效点面匹配构建滤波观测。 */
void Mapping::ObservationModelPointBackend(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    if (config_.map_manager_config().type == MapType::IOctree)
        feats_world = feats_undistort_down_;  // Temporary values; world coordinates are restored below.
    else
        transformLidar2World(s, feats_undistort_down_, feats_world);
    pv_lio_plus::MapPointList map_points = MakeMapPoints(feats_undistort_down_, feats_world, var_down_lidar_);
    if (config_.map_manager_config().type == MapType::IOctree) RestoreIOctreeWorldPoints(s, map_points);

    auto diagnostics = shouldLogIOctreeQueries_ ? PrepareIOctreeQueryLog(map_points.size()) : IOctreeQueryDiagnostics{};

    const auto t0 = TimingClock::now();
    pv_lio_plus::PlaneMatchList matches;
    std::vector<V3D> non_match_list;
    try
    {
        map_manager_->search(map_points, matches, non_match_list, diagnostics.empty() ? nullptr : &diagnostics);
    } catch (const std::exception& exception)
    {
        if (!CanRejectPointMapFailure(config_.map_manager_config().type, exception)) throw;
        search_time_ += ElapsedMilliseconds(t0);
        effective_feature_num_ = 0;
        ekfom_data.valid       = false;
        ROS_WARN_THROTTLE(1.0, "%s query rejected: %s", MapTypeName(config_.map_manager_config().type),
                          exception.what());
        if (!diagnostics.empty())
            ROS_WARN("i-Octree query log omitted frame %zu callback %zu after failed search", scan_total_count_ + 1,
                     cntIOctreeQueryCallbacks_);
        return;
    }
    search_time_ += ElapsedMilliseconds(t0);
    if (!diagnostics.empty()) WriteIOctreeQueryLog(map_points, diagnostics);

    if (!PreparePointPlaneRows(matches.size(), ekfom_data))
    {
        return;
    }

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
        ekfom_data.valid       = false;
        return;
    }
}

/** @brief 用 OctVox 原生点面匹配和固定信息量构建观测。 */
void Mapping::ObservationModelOctVox(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    transformLidar2World(s, feats_undistort_down_, feats_world);

    const MapPointList mapPoints = MakeMapPoints(feats_undistort_down_, feats_world);

    const auto t0 = TimingClock::now();
    pv_lio_plus::PlaneMatchList matches;
    std::vector<V3D> non_match_list;
    map_manager_->search(mapPoints, matches, non_match_list);
    search_time_ += ElapsedMilliseconds(t0);

    if (!PreparePointPlaneRows(matches.size(), ekfom_data))
    {
        return;
    }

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
            ekfom_data.h_x.block<1, 12>(index, 0) << norm_vec.x(), norm_vec.y(), norm_vec.z(), VEC_FROM_ARRAY(A), 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0;
        }

        ekfom_data.h(index) = -match.distance;
        ekfom_data.R(index) = 1000.0;
    }
}

/** @brief 用 C3P-VoxelMap 的原生点面结果构建观测。 */
void Mapping::ObservationModelC3P(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    transformLidar2World(s, feats_undistort_down_, feats_world);

    const MapPointList mapPoints = MakeMapPoints(feats_undistort_down_, feats_world, var_down_lidar_);

    const auto t0 = TimingClock::now();
    pv_lio_plus::PlaneMatchList matches;
    std::vector<V3D> non_match_list;
    map_manager_->search(mapPoints, matches, non_match_list);
    search_time_ += ElapsedMilliseconds(t0);

    if (!PreparePointPlaneRows(matches.size(), ekfom_data))
    {
        return;
    }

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
}

/** @brief 用 R-VoxelMap 原生测量噪声模型构建观测。 */
void Mapping::ObservationModelRVoxelMap(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    transformLidar2World(s, feats_undistort_down_, feats_world);
    const MapPointList points = MakeMapPoints(feats_undistort_down_, feats_world, var_down_lidar_);

    const auto start = TimingClock::now();
    PlaneMatchList matches;
    std::vector<V3D> non_match;
    map_manager_->search(points, matches, non_match);
    search_time_ += ElapsedMilliseconds(start);

    std::vector<RVoxelMapMeasurement, Eigen::aligned_allocator<RVoxelMapMeasurement>> measurements;
    measurements.reserve(matches.size());
    for (const PlaneMatch& match : matches)
    {
        RVoxelMapMeasurement measurement;
        if (MakeRVoxelMapMeasurement(match.point, match.point_world, match.normal, match.center, match.d,
                                     match.plane_cov, match.lidar_cov, s.rot, s.offset_R_L_I, s.offset_T_L_I,
                                     config_.extrinsic_est_en_, measurement))
        {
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
        const RVoxelMapMeasurement& measurement = measurements[static_cast<std::size_t>(i)];
        ekfom_data.h_x.row(i)                   = measurement.jacobian;
        ekfom_data.h(i)                         = measurement.residual;
        ekfom_data.R(i)                         = measurement.information;
    }
}

/** @brief 在 hVox 固定对应组内，用当前迭代状态构建带符号残差。 */
void Mapping::ObservationModelHVox(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfom_data)
{
    effective_feature_num_ = 0;
    if (!hvox_observations_)
    {
        ekfom_data.valid = false;
        return;
    }

    if (hvox_observations_->NeedsRefresh(ekfom_data.converge, map_manager_->revision()))
    {
        MapPointList points;
        points.reserve(feats_undistort_down_->size());
        for (const auto& source : feats_undistort_down_->points)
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
        } catch (const std::exception& exception)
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
        for (const auto& match : matches)
        {
            HVoxCorrespondence correspondence;
            correspondence.point_lidar  = match.point;
            correspondence.normal_world = match.normal;
            correspondence.center_world = match.center;
            group.push_back(correspondence);
        }
        if (!hvox_observations_->Refresh(group, s.rot, s.offset_R_L_I, s.offset_T_L_I, s.pos, map_manager_->revision()))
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
        const auto& row       = rows[static_cast<std::size_t>(i)];
        ekfom_data.h_x.row(i) = row.jacobian;
        ekfom_data.h(i)       = row.residual;
        ekfom_data.R(i)       = row.information;
    }
}

/** @brief 每次线性化重新查询高度图；地图在整次滤波期间只读，不复用体素指针。 */
void Mapping::ObservationModelBievr(state_ikfom& s, esekfom::dyn_share_datastruct<double>& data)
{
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
}

/** @brief 当前迭代用只读地图重新关联和分类，再以同一位姿及固定对应构建观测。 */
void Mapping::ObservationModelGenz(state_ikfom& s, esekfom::dyn_share_datastruct<double>& data)
{
    effective_feature_num_         = 0;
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
}

/** @brief 把三维白化对应组装为 IKFoM 对角信息行，失败交给公共帧级回滚。 */
void Mapping::ObservationModelIgGicp(const state_ikfom& s, esekfom::dyn_share_datastruct<double>& data)
{
    Eigen::Isometry3d worldFromImu = Eigen::Isometry3d::Identity();
    worldFromImu.linear()          = s.rot.toRotationMatrix();
    worldFromImu.translation()     = s.pos;
    Eigen::Isometry3d imuFromLidar = Eigen::Isometry3d::Identity();
    imuFromLidar.linear()          = s.offset_R_L_I.toRotationMatrix();
    imuFromLidar.translation()     = s.offset_T_L_I;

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
    data.h   = std::move(rows.innovation_);
    data.R   = std::move(rows.information_);
}

/** @brief 用滤波器初始化后的首个可用扫描构建局部地图。 */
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

    // 初始地图消费完整去畸变扫描及其逐点协方差。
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
    MapPointList map_points    = MakeMapPoints(feats_undistort_, feats_world, cov_lidar);
    if (config_.map_manager_config().type == MapType::IOctree) RestoreIOctreeWorldPoints(state_point_, map_points);
    try
    {
        map_manager_->initialize(map_points, context);
    } catch (const std::exception& exception)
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

/** @brief 用当前帧位姿插点，并按后端配置移动局部窗口。 */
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

    // 用更新后的位姿转换降采样点，保持点与协方差的索引对应。
    PointCloudXYZI::Ptr feats_world(new PointCloudXYZI);
    if (config_.map_manager_config().type == MapType::IOctree)
        feats_world = feats_undistort_down_;
    else
        transformLidar2World(state_point_, feats_undistort_down_, feats_world);

    MapPointList map_points = MakeMapPoints(feats_undistort_down_, feats_world, var_down_lidar_);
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
        // 先过滤非有限输入，确保后续协方差排序满足严格弱序。
        map_points.erase(std::remove_if(map_points.begin(), map_points.end(),
                                        [](const MapPoint& point) {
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
            map_manager_->move_window(state_point_.pos,
                                      V3D(config_.det_range_, config_.det_range_, config_.det_range_));
    } catch (const std::exception& exception)
    {
        if (!CanRejectPointMapFailure(config_.map_manager_config().type, exception)) throw;
        ROS_WARN_THROTTLE(1.0, "%s update rejected: %s", MapTypeName(config_.map_manager_config().type),
                          exception.what());
    }
}

/** @brief 采集当前局部地图快照，交给主循环持有至本帧结束。 */
PointCloudXYZI::Ptr Mapping::SnapshotMap() const
{
    return map_manager_->snapshot();
}

/** @brief 用 ROS 发布器输出当前后端的体素平面。 */
void Mapping::PublishVoxelPlanes()
{
    map_manager_->publish_planes(output_.VoxelMapPublisher(), config_.publish_max_voxel_layer_);
}

/** @brief 读取当前后端的原生条目数和地图修订号。 */
Mapping::MapStatistics Mapping::ReadMapStatistics() const
{
    return {map_manager_->size(), map_manager_->revision()};
}

}  // namespace pv_lio_plus
