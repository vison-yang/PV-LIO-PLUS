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
 * @brief ROS 建图节点的入口、帧处理循环和观测分派。
 */

#include "mapping.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <csignal>
#include <cstdio>

#include "map_manager/hvox_observation.h"
#include "map_manager/map_config.h"
#include "observation/ig_lio_gicp.h"
#include "observation/measurement.h"
#include "observation/update_guard.h"
#include "observation/weight_config.h"
#include "utils.hpp"

namespace pv_lio_plus
{
namespace
{
constexpr double kInitTime = 0.1;
}  // namespace

Mapping* Mapping::active_instance_ = nullptr;

/** @brief 将 IKFoM 回调转发给当前节点实例。 */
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

/** @brief 确定哪些观测启用逐轮行校验和整帧回滚。 */
bool Mapping::UsesObservationGuard() const
{
    return isIgGicpActive_ || config_.isGenzHybrid_ || config_.map_manager_config().type == MapType::BIEVR ||
           config_.observationWeightModel_ != observation::WeightModel::BackendDefault;
}

/** @brief 构造、加权并校验本轮观测行，受保护的观测一旦拒绝就结束本帧观测。 */
void Mapping::ObservationModel(state_ikfom& state, esekfom::dyn_share_datastruct<double>& data)
{
    const bool shouldGuard = UsesObservationGuard();
    if (shouldGuard && isObservationRejected_)
    {
        data.valid = false;
        return;
    }

    BuildObservationRows(state, data);
    ApplyObservationWeights(data);

    // 加权后再检查行数与数值，保留本轮实际执行的加权诊断。
    if (shouldGuard && !observation::ValidScalarRows(data, state_ikfom::DOF))
    {
        isObservationRejected_ = true;
        data.valid             = false;
        ROS_WARN_THROTTLE(1.0, "Observation update rejected (invalid or fewer than %d rows); map update skipped",
                          state_ikfom::DOF);
    }
    if (isIgGicpActive_ && shouldLogIgGicpPairs_ && data.valid) WriteIgGicpPairLog(data);
}

/** @brief 优先构造已激活的专用观测，其余情况由地图后端构造观测行。 */
void Mapping::BuildObservationRows(state_ikfom& state, esekfom::dyn_share_datastruct<double>& data)
{
    if (isIgGicpActive_)
    {
        ObservationModelIgGicp(state, data);
        return;
    }
    if (config_.isGenzHybrid_)
    {
        ObservationModelGenz(state, data);
        return;
    }

    switch (config_.map_manager_config().type)
    {
        case MapType::BIEVR:
            ObservationModelBievr(state, data);
            return;
        case MapType::VoxelMap:
            ObservationModelVoxelMap(state, data);
            return;
        case MapType::VoxelMapPlus:
            ObservationModelVoxelMapPlus(state, data);
            return;
        case MapType::C3PVoxelMap:
            ObservationModelC3P(state, data);
            return;
        case MapType::OctVox:
            ObservationModelOctVox(state, data);
            return;
        case MapType::RVoxelMap:
            ObservationModelRVoxelMap(state, data);
            return;
        case MapType::HVox:
            ObservationModelHVox(state, data);
            return;
        case MapType::IKDTree:
        case MapType::IVox:
        case MapType::IOctree:
        case MapType::IGLIOPlane:
            ObservationModelPointBackend(state, data);
            return;
    }
    data.valid = false;
}

/** @brief 按配置为本轮点面行的逆方差乘一次权重。 */
void Mapping::ApplyObservationWeights(esekfom::dyn_share_datastruct<double>& data)
{
    using observation::WeightModel;
    if (config_.observationWeightModel_ == WeightModel::Idw)
    {
        // 每轮重新关联后，按有效点面行的世界系法向重新统计方向密度。
        if (data.valid)
        {
            const auto start = TimingClock::now();
            data.valid = observation::ApplyIdwWeights(data.h_x, data.R, config_.idwBins_, config_.idwMaxElevationDeg_,
                                                      idwDiagnostics_.lastStats_);
            idwDiagnostics_.elapsedMs_ += ElapsedMilliseconds(start);
            ++idwDiagnostics_.cntCallbacks_;
        }
        if (!data.valid) idwDiagnostics_.lastStats_ = {};
        return;
    }
    if (config_.observationWeightModel_ != WeightModel::GemanMcClure || !data.valid) return;

    for (Eigen::Index i = 0; i < data.h.size(); ++i)
    {
        if (!std::isfinite(data.h(i)) || !std::isfinite(data.R(i)) || data.R(i) <= 0.0)
        {
            data.valid = false;
            break;
        }
        data.R(i) *= observation::GemanMcClureWeight(data.h(i), config_.gmScaleM_);
        if (!std::isfinite(data.R(i)) || data.R(i) <= 0.0) data.valid = false;
    }
}

/** @brief 执行本帧滤波并返回收敛状态，按后验有效性记录是否拒绝写图。 */
bool Mapping::UpdateFilter()
{
    const bool shouldGuard = UsesObservationGuard();
    const auto update      = [this, shouldGuard]() {
        bool hasPosterior      = false;
        const bool isConverged = kf_.update_iterated_dyn_share_diagonal(&hasPosterior);

        // 保护路径保留迭代回调的拒绝状态，并检查滤波输出的有限性。
        isObservationRejected_ = !hasPosterior || (shouldGuard && isObservationRejected_);
        if (shouldGuard)
        {
            const auto& estimate = kf_.get_x();
            if (!kf_.get_P().allFinite() || !estimate.pos.allFinite() || !estimate.vel.allFinite() ||
                !estimate.bg.allFinite() || !estimate.ba.allFinite() || !estimate.grav.get_vect().allFinite() ||
                !estimate.offset_T_L_I.allFinite() || !estimate.rot.coeffs().allFinite() ||
                !estimate.offset_R_L_I.coeffs().allFinite())
            {
                isObservationRejected_ = true;
                ROS_WARN("Observation update produced nonfinite state or covariance; restoring prediction");
            }
        }
        return isConverged;
    };

    return shouldGuard ? observation::RunGuardedUpdate(kf_, isObservationRejected_, update) : update();
}

/** @brief 配置地图、IMU 和滤波器，全部就绪后再注册 ROS 输入。 */
bool Mapping::Initialize(ros::NodeHandle& nh)
{
    if (!config_.Load(nh) || !ConfigureMap()) return false;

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

    // 每个状态自由度使用相同的收敛阈值，IKFoM 初始化时复制到内部。
    std::array<double, state_ikfom::DOF> limits;
    limits.fill(0.001);
    kf_.init_dyn_share(get_f, df_dx, df_dw, ObservationModelTrampoline, config_.num_max_iterations_, limits.data());

    // 配置和滤波器就绪后注册 ROS 输入与输出。
    publish_subscribe_.Initialize(nh, config_, config_.preprocess());
    return true;
}

/** @brief 传播 IMU 并准备本帧注册点。首帧、初始化地图帧和无可用点的帧不进入滤波更新。 */
bool Mapping::PrepareScan(const MeasureGroup& measures)
{
    // 首帧只确定时间原点，初始地图也不与自身配准。
    if (first_scan_)
    {
        first_lidar_time_              = measures.lidar_beg_time;
        imu_process_->first_lidar_time = first_lidar_time_;
        first_scan_                    = false;
        return false;
    }

    // IMU 传播到帧尾，并用帧内运动去畸变。
    imu_process_->Process(measures, kf_, feats_undistort_);
    state_point_ = kf_.get_x();

    if (feats_undistort_ == nullptr || feats_undistort_->empty())
    {
        ROS_WARN("No point, skip this scan!\n");
        return false;
    }

    const bool isInitializing = measures.lidar_beg_time - first_lidar_time_ < kInitTime;
    if (!isInitializing && !map_initialized_)
    {
        InitializeMap();
        return false;
    }

    // curvature 保存相对帧头的毫秒数，体素降采样后需恢复点的时间顺序。
    down_size_filter_surf_.setInputCloud(feats_undistort_);
    down_size_filter_surf_.filter(*feats_undistort_down_);
    std::sort(feats_undistort_down_->points.begin(), feats_undistort_down_->points.end(),
              [](const PointType& lhs, const PointType& rhs) { return lhs.curvature < rhs.curvature; });

    // 雷达系协方差与降采样点逐项对应，供本帧迭代复用。
    var_down_lidar_.clear();
    var_down_lidar_.reserve(feats_undistort_down_->size());
    for (const auto& pt : feats_undistort_down_->points)
    {
        var_down_lidar_.push_back(calc_lidar_cov_for_backend(V3D(pt.x, pt.y, pt.z)));
    }

    // 根据地图初始化后的处理帧数结束预热，切换帧使用 GICP 的观测检查。
    if (igGicpObservation_ && !isIgGicpActive_ && map_initialized_ &&
        scan_total_count_ - igGicpMapInitScanCount_ >= static_cast<std::size_t>(config_.igGicpPreheatFrames_))
    {
        isIgGicpActive_ = true;
        ROS_INFO("iG-LIO GICP enabled at update frame %zu after %d point-plane frames", scan_total_count_ + 1,
                 config_.igGicpPreheatFrames_);
    }
    if (feats_undistort_down_->size() < 5 && !isIgGicpActive_)
    {
        ROS_WARN("No point, skip this scan!\n");
        return false;
    }
    return true;
}

/** @brief 依次同步、配准、提交地图与发布结果，在退出时统一保存轨迹和点云。 */
int Mapping::Run()
{
    ros::NodeHandle nh;
    if (!Initialize(nh)) return 1;

    // 主线程依次接收回调和处理同步帧。
    signal(SIGINT, SigHandle);
    ros::Rate rate(5000);
    while (ros::ok())
    {
        ros::spinOnce();

        const auto t0 = TimingClock::now();

        if (!publish_subscribe_.SyncPackages())
        {
            rate.sleep();
            continue;
        }

        const MeasureGroup& measures = publish_subscribe_.measures();
        const double lidar_end_time  = publish_subscribe_.lidar_end_time();
        if (!PrepareScan(measures)) continue;

        // 清理上一帧观测缓存，再进入本帧迭代更新。
        if (hvox_observations_) hvox_observations_->BeginFrame();
        search_time_  = 0.;
        const auto t2 = TimingClock::now();
        PrepareFrameDiagnostics(lidar_end_time);
        if (isIgGicpActive_)
        {
            // 源形状只在帧首生成，并与排序后的注册点索引对齐。
            igGicpObservation_->BeginFrame(*feats_undistort_, *feats_undistort_down_,
                                           down_size_filter_surf_.getLeafSize()[0],
                                           config_.map_manager_config().igResolution_);
            search_time_ = ElapsedMilliseconds(t2);
        }
        const bool isConverged = UpdateFilter();
        eseikf_time_           = ElapsedMilliseconds(t2);

        // 后验决定是否写图，收敛标志只用于发布和统计。拒绝时发布恢复后的预测。
        state_point_ = kf_.get_x();
        geo_quat_.x  = state_point_.rot.coeffs()[0];
        geo_quat_.y  = state_point_.rot.coeffs()[1];
        geo_quat_.z  = state_point_.rot.coeffs()[2];
        geo_quat_.w  = state_point_.rot.coeffs()[3];

        const auto t3 = TimingClock::now();
        observation::CommitAcceptedMapUpdate(isObservationRejected_, [this]() { UpdateMap(); });
        update_time_ = ElapsedMilliseconds(t3);

        // 发布当前状态及配置启用的地图输出。
        const auto mapCloud = config_.map_publish_en_ ? SnapshotMap() : PointCloudXYZI::Ptr();
        publish_subscribe_.PublishFrame(feats_undistort_, feats_undistort_down_, state_point_, kf_, *imu_process_,
                                        geo_quat_, isConverged);
        if (config_.publish_voxel_map_) PublishVoxelPlanes();
        if (mapCloud) publish_subscribe_.PublishMapSnapshot(*mapCloud, lidar_end_time);

        total_time_ = ElapsedMilliseconds(t0);

        const double frame_count = static_cast<double>(scan_total_count_ + 1);
        avg_eseikf_time_ += (eseikf_time_ - avg_eseikf_time_) / frame_count;
        avg_search_time_ += (search_time_ - avg_search_time_) / frame_count;
        avg_update_time_ += (update_time_ - avg_update_time_) / frame_count;
        avg_total_time_ += (total_time_ - avg_total_time_) / frame_count;
        ++scan_total_count_;

        WriteTimingLog(lidar_end_time, isConverged);

        if (!config_.timing_log_en_)
        {
            std::printf("[%4.4f] Pos: %3.3f %3.3f %3.3f %d\n", lidar_end_time - first_lidar_time_, state_point_.pos(0),
                        state_point_.pos(1), state_point_.pos(2), static_cast<int>(isConverged));
        }

        rate.sleep();
    }

    // 停止循环后关闭诊断文件，再保存轨迹和点云。
    CloseTimingLog();
    CloseIgGicpPairLog();
    CloseIOctreeQueryLog();
    publish_subscribe_.SaveResults(config_, config_.map_manager_config().type);
    return 0;
}

/** @brief 初始化 ROS，并运行本进程的建图实例。 */
int RunMappingNode(int argc, char** argv)
{
    ros::init(argc, argv, "pv_lio_plus_node");
    Mapping mapping;
    return mapping.Run();
}

}  // namespace pv_lio_plus
