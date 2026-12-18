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
 * @file mapping_diagnostics.cpp
 * @brief 逐帧时序、IDW 权重、GICP 对应和 i-Octree 查询的 CSV 诊断。
 */

#include "mapping.hpp"

#include <cstdio>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <locale>
#include <system_error>

#include "map_manager/map_config.h"
#include "observation/ig_lio_gicp.h"
#include "observation/weight_config.h"

namespace pv_lio_plus
{
namespace
{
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

/** @brief 重置本帧加权诊断，并按 LiDAR 帧尾时间选择详细采集窗口。 */
void Mapping::PrepareFrameDiagnostics(double lidarEndTime)
{
    if (config_.observationWeightModel_ == observation::WeightModel::Idw) idwDiagnostics_ = {};

    if (iOctreeQueryOutput_.is_open())
    {
        shouldLogIOctreeQueries_ =
            lidarEndTime >= config_.iOctreeQueryStartSec_ && lidarEndTime < config_.iOctreeQueryEndSec_;
        if (shouldLogIOctreeQueries_)
        {
            iOctreeQueryStampSec_     = lidarEndTime;
            cntIOctreeQueryCallbacks_ = 0;
        }
    }
    if (isIgGicpActive_)
    {
        shouldLogIgGicpPairs_ = igGicpPairOutput_.is_open() && lidarEndTime >= config_.igGicpPairStartSec_ &&
                                lidarEndTime < config_.igGicpPairEndSec_;
        if (shouldLogIgGicpPairs_) igGicpPairStampSec_ = lidarEndTime;
    }
}

/** @brief 按配置打开逐帧时序 CSV，并写入表头。 */
void Mapping::OpenTimingLog()
{
    CloseTimingLog();
    if (!config_.timing_log_en_)
    {
        return;
    }

    if (config_.timing_log_path_.empty())
    {
        const std::string stem = ResultFileStem(config_.map_manager_config().type);
        timing_output_path_    = (std::filesystem::path(config_.root_dir_) / (stem + "_timing.csv")).string();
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
    if (config_.observationWeightModel_ == observation::WeightModel::Idw)
    {
        timing_output_ << ",idw_callbacks,idw_ms,idw_voters,idw_weight_min,idw_weight_max,idw_weight_sum,"
                       << "idw_xy_min_before,idw_xy_max_before,idw_xy_min_after,idw_xy_max_after";
    }
    if (igGicpObservation_)
    {
        timing_output_ << ",gicp_active,observation_rows,gicp_callbacks,gicp_source_insufficient,gicp_source_invalid,"
                       << "gicp_target_insufficient,gicp_target_invalid,gicp_numeric_rejected,gicp_gate_rejected";
    }
    timing_output_ << '\n' << std::fixed << std::setprecision(6);
    ROS_INFO("Per-frame timing log: %s", timing_output_path_.c_str());
}

/** @brief 只统计已发布帧。帧序号同时用于观测预热，关闭耗时日志也必须递增。 */
void Mapping::RecordFrameStatistics(double lidarEndTime, bool isConverged)
{
    const double frameCount = static_cast<double>(scan_total_count_ + 1);
    avg_eseikf_time_ += (eseikf_time_ - avg_eseikf_time_) / frameCount;
    avg_search_time_ += (search_time_ - avg_search_time_) / frameCount;
    avg_update_time_ += (update_time_ - avg_update_time_) / frameCount;
    avg_total_time_ += (total_time_ - avg_total_time_) / frameCount;
    ++scan_total_count_;

    if (config_.timing_log_en_)
    {
        WriteTimingLog(lidarEndTime, isConverged);
        return;
    }
    std::printf("[%4.4f] Pos: %3.3f %3.3f %3.3f %d\n", lidarEndTime - first_lidar_time_, state_point_.pos(0),
                state_point_.pos(1), state_point_.pos(2), static_cast<int>(isConverged));
}

/** @brief 记录单帧位姿、耗时及观测拒绝/地图修订状态，不强制逐帧刷盘。 */
void Mapping::WriteTimingLog(double lidar_end_time, bool converged)
{
    std::printf(
        "[%4.4f] Pos: %3.3f %3.3f %3.3f %d | ms cur(avg): search %.3f(%.3f), ikf %.3f(%.3f), "
        "update %.3f(%.3f), total %.3f(%.3f)\n",
        lidar_end_time - first_lidar_time_, state_point_.pos(0), state_point_.pos(1), state_point_.pos(2),
        static_cast<int>(converged), search_time_, avg_search_time_, eseikf_time_, avg_eseikf_time_, update_time_,
        avg_update_time_, total_time_, avg_total_time_);

    if (!timing_output_.is_open())
    {
        return;
    }

    // Eigen 系数按 xyzw 存放，CSV 和轨迹文件按 wxyz 输出。
    const auto& q = state_point_.rot.coeffs();
    timing_output_ << scan_total_count_ << ',' << lidar_end_time << ',' << lidar_end_time - first_lidar_time_ << ','
                   << static_cast<int>(converged) << ',' << state_point_.pos(0) << ',' << state_point_.pos(1) << ','
                   << state_point_.pos(2) << ',' << q[3] << ',' << q[0] << ',' << q[1] << ',' << q[2] << ','
                   << search_time_ << ',' << avg_search_time_ << ',' << eseikf_time_ << ',' << avg_eseikf_time_ << ','
                   << update_time_ << ',' << avg_update_time_ << ',' << total_time_ << ',' << avg_total_time_ << ','
                   << effective_feature_num_ << ',';
    const auto stats = ReadMapStatistics();
    timing_output_ << stats.size_ << ',' << static_cast<int>(isObservationRejected_) << ',' << stats.revision_;
    if (config_.observationWeightModel_ == observation::WeightModel::Idw)
    {
        // 加权前后用同一批匹配行计算世界系水平平移信息谱，单位 m⁻²。
        const auto& idwStats = idwDiagnostics_.lastStats_;
        timing_output_ << ',' << idwDiagnostics_.cntCallbacks_ << ',' << idwDiagnostics_.elapsedMs_ << ','
                       << idwStats.cntVoters_ << ',' << idwStats.minWeight_ << ',' << idwStats.maxWeight_ << ','
                       << idwStats.sumWeights_ << ',' << idwStats.minInfoBefore_ << ',' << idwStats.maxInfoBefore_
                       << ',' << idwStats.minInfoAfter_ << ',' << idwStats.maxInfoAfter_;
    }
    if (igGicpObservation_)
    {
        const auto& diagnostics = igGicpObservation_->Diagnostics();
        const auto cntRows      = isIgGicpActive_ ? 3 * diagnostics.cntCorrespondences_ : effective_feature_num_;
        timing_output_ << ',' << static_cast<int>(isIgGicpActive_) << ',' << cntRows << ',' << diagnostics.cntCallbacks_
                       << ',' << diagnostics.cntSourceInsufficient_ << ',' << diagnostics.cntSourceInvalid_ << ','
                       << diagnostics.cntTargetInsufficient_ << ',' << diagnostics.cntTargetInvalid_ << ','
                       << diagnostics.cntNumericRejected_ << ',' << diagnostics.cntGateRejected_;
    }
    timing_output_ << '\n';
}

/** @brief 关闭时序 CSV 并清空已解析的输出路径。 */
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
    const auto stem        = ResultFileStem(config_.map_manager_config().type);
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
    const auto stem           = ResultFileStem(config_.map_manager_config().type);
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

}  // namespace pv_lio_plus
