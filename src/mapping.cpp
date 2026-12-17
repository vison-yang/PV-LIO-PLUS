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
#include <cmath>
#include <csignal>
#include <cstdio>

#include "map_manager/hvox_observation.h"
#include "map_manager/map_config.h"
#include "observation/ig_lio_gicp.h"
#include "observation/measurement.h"
#include "observation/update_guard.h"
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

/** @brief 统一保护适用范围，供线性化校验、帧回滚和时序日志使用。 */
bool Mapping::UsesObservationGuard() const
{
    return isIgGicpActive_ || config_.isGenzHybrid_ || config_.map_manager_config().type == MapType::BIEVR ||
           config_.observationWeightModel_ != "backend_default";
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
    else if (config_.observationWeightModel_ == "idw")
    {
        // 每轮匹配集合可能变化，只用本轮最终行的世界系法向重算信息权重。
        if (ekfom_data.valid)
        {
            const auto start = TimingClock::now();
            ekfom_data.valid = observation::ApplyIdwWeights(ekfom_data.h_x, ekfom_data.R, config_.idwBins_,
                                                            config_.idwMaxElevationDeg_, idwStats_);
            idwTimeMs_ += ElapsedMilliseconds(start);
            ++cntIdwCallbacks_;
        }
        if (!ekfom_data.valid) idwStats_ = {};
    }
    if (usesGuard && !observation::ValidScalarRows(ekfom_data, state_ikfom::DOF))
    {
        // 受保护的观测行数至少为状态自由度，任一轮拒绝都在帧边界恢复预测 x/P。
        isObservationRejected_ = true;
        ekfom_data.valid       = false;
        ROS_WARN_THROTTLE(1.0, "Observation update rejected (invalid or fewer than %d rows); map update skipped",
                          state_ikfom::DOF);
    }
    if (isIgGicpActive_ && shouldLogIgGicpPairs_ && ekfom_data.valid) WriteIgGicpPairLog(ekfom_data);
}

/** @brief 运行 ROS 建图循环，按观测更新结果提交地图并保存输出。 */
int Mapping::Run()
{
    ros::NodeHandle nh;

    // 加载本节点持有的运行参数。
    if (!config_.Load(nh))
    {
        return 1;
    }

    // 地图和专用观测缓存就绪后再打开诊断输出。
    if (!ConfigureMap())
    {
        return 1;
    }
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

    // 配置和滤波器就绪后注册 ROS 输入与输出。
    publish_subscribe_.Initialize(nh, config_, config_.preprocess());

    // 主线程依次接收回调和处理同步帧。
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

            // IMU 传播到帧尾，并用帧内运动去畸变。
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

            // 体素降采样后恢复帧内时间顺序。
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
                continue;
            }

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
            const bool usesGuard = UsesObservationGuard();
            bool bConverged;
            if (usesGuard)
                bConverged = observation::RunGuardedUpdate(kf_, isObservationRejected_, [this]() {
                    bool hasPosterior      = false;
                    const bool isConverged = kf_.update_iterated_dyn_share_diagonal(&hasPosterior);
                    if (!hasPosterior) isObservationRejected_ = true;
                    const auto& estimate = kf_.get_x();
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
                bool hasPosterior      = false;
                bConverged             = kf_.update_iterated_dyn_share_diagonal(&hasPosterior);
                isObservationRejected_ = !hasPosterior;
            }
            eseikf_time_ = ElapsedMilliseconds(t2);
            // 读取更新结果或恢复后的预测；仅接受观测时提交地图。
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
                                            geo_quat_, bConverged);
            if (config_.publish_voxel_map_) PublishVoxelPlanes();
            if (mapCloud) publish_subscribe_.PublishMapSnapshot(*mapCloud, lidar_end_time);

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
