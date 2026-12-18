/*
 * Copyright (C) 2026 PV-LIO-PLUS contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/**
 * @file r_voxelmap_backend.hpp
 * @brief R-VoxelMap 的参数、LRU 写入和递归平面匹配。
 *
 * 原生头持有文件内的 plane_id。本文件只由 map_manager.cpp 包含，让建图和查询共享该状态。
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "map_manager/map_config.h"
#include "map_manager/native/r_voxelmap/r_voxelmap.hpp"

namespace pv_lio_plus::backend_r_voxelmap
{
namespace
{
/** @brief 校验原生层级、采样和重建参数，缺失的层级阈值沿用末层取值。 */
r_voxelmap_ns::voxel_map_config MakeConfig(const MapManagerConfig& config)
{
    r_voxelmap_ns::voxel_map_config native{};
    native.voxel_size                       = static_cast<float>(config.voxel_size);
    native.max_layer                        = config.max_layer;
    native.planer_threshold                 = static_cast<float>(config.plane_threshold);
    native.max_points_size                  = config.max_points_size;
    native.max_cov_points_size              = config.max_cov_points_size;
    native.max_root_points_size             = config.r_max_root_points_size;
    native.update_size_threshold            = config.r_update_size_threshold;
    native.update_inlier_distance_threshold = config.r_update_inlier_distance_threshold;
    native.reinit_size_vec                  = config.r_reinit_size_vec;
    native.lru_capacity                     = config.r_lru_capacity;
    native.ransac_max_iter                  = config.r_ransac_max_iter;
    native.ransac_sample_num                = config.r_ransac_sample_num;
    native.ransac_inlier_distance_threshold = config.r_ransac_inlier_distance_threshold;
    native.ransac_isplane_p_threshold       = config.r_ransac_isplane_p_threshold;
    native.sample_seed                      = config.r_sample_seed;
    native.valid_check_max_layer            = config.r_valid_check_max_layer;
    native.valid_check_min_points_size      = config.r_valid_check_min_points_size;
    native.valid_check_resolution           = config.r_valid_check_resolution;

    const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    if (!positive(config.voxel_size) || !positive(native.voxel_size) || native.max_layer < 0 || native.max_layer > 32 ||
        !positive(std::ldexp(native.voxel_size, -native.max_layer - 2)) || !positive(native.planer_threshold) ||
        native.max_points_size <= 0 || native.max_cov_points_size <= 0 || native.max_root_points_size <= 0 ||
        native.update_size_threshold <= 0 || !positive(native.update_inlier_distance_threshold) ||
        native.lru_capacity <= 0 || native.ransac_max_iter <= 0 || native.ransac_sample_num < 3 ||
        !positive(native.ransac_inlier_distance_threshold) || !std::isfinite(native.ransac_isplane_p_threshold) ||
        native.ransac_isplane_p_threshold <= 0.0 || native.ransac_isplane_p_threshold >= 1.0 ||
        native.valid_check_max_layer < -1 || native.valid_check_min_points_size < 3 ||
        native.valid_check_resolution <= 0 || native.valid_check_resolution > 1000000 || native.reinit_size_vec.empty())
    {
        throw std::invalid_argument("invalid mapping/r_voxelmap parameters or common voxel size/layer parameters");
    }
    int previous = 0;
    for (const int value : native.reinit_size_vec)
    {
        if (value <= previous)
        {
            throw std::invalid_argument("mapping/r_voxelmap_reinit_size_vec must contain increasing positive values");
        }
        previous = value;
    }
    native.layer_point_size  = config.layer_point_size;
    const std::size_t layers = static_cast<std::size_t>(native.max_layer) + 1;
    if (native.layer_point_size.empty())
        native.layer_point_size.assign(layers, 5);
    else if (native.layer_point_size.size() < layers)
        native.layer_point_size.resize(layers, native.layer_point_size.back());
    if (std::any_of(native.layer_point_size.begin(), native.layer_point_size.end(), [](int n) { return n < 2; }))
    {
        throw std::invalid_argument("mapping/layer_point_size entries for R-VoxelMap must be at least 2");
    }
    return native;
}

/** @brief 原生建图和查询都使用世界坐标及世界系协方差。 */
std::vector<r_voxelmap_ns::pointWithCov> ToNativePoints(const MapPointList& points)
{
    std::vector<r_voxelmap_ns::pointWithCov> native;
    native.reserve(points.size());
    for (const MapPoint& point : points) native.push_back({point.point_world, point.cov_world});
    return native;
}

/** @brief 初始建图和增量插入各用原生入口，均在整批结束后刷新 LRU。 */
void Insert(r_voxelmap_ns::VoxelMap& map, const MapPointList& points, bool isInitial)
{
    if (isInitial)
        map.build(ToNativePoints(points));
    else
        map.update(ToNativePoints(points));
    map.lru_cache_update();
}

/** @brief 用原生返回的索引取回原查询点和两套协方差，供观测层按坐标系选用。 */
void Search(r_voxelmap_ns::VoxelMap* map, const MapManagerConfig& config, const MapPointList& points,
            PlaneMatchList& matches, std::vector<V3D>& nonMatch)
{
    if (!map)
    {
        for (const auto& point : points) nonMatch.push_back(point.point_world);
        return;
    }
    std::vector<r_voxelmap_ns::ptpl> nativeMatches;
    std::vector<int> usefulIndices;
    map->build_residual_omp(ToNativePoints(points), config.max_layer, nativeMatches, usefulIndices, nonMatch);
    matches.reserve(nativeMatches.size());
    for (std::size_t i = 0; i < nativeMatches.size(); ++i)
    {
        const auto& native    = nativeMatches[i];
        const MapPoint& point = points.at(static_cast<std::size_t>(usefulIndices.at(i)));
        PlaneMatch match;
        match.map_type    = MapType::RVoxelMap;
        match.point       = point.point_lidar;
        match.point_world = point.point_world;
        match.point_cov   = point.cov_world;
        match.lidar_cov   = point.cov_lidar;
        match.normal      = native.normal;
        match.center      = native.center;
        match.plane_cov   = native.plane_cov;
        match.d           = native.d;
        match.distance    = native.normal.dot(point.point_world) + native.d;
        match.layer       = native.layer;
        matches.emplace_back(match);
    }
}
}  // namespace
}  // namespace pv_lio_plus::backend_r_voxelmap
