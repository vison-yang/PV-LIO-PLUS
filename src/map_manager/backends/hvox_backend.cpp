/*
 * Copyright (C) 2026 PV-LIO-PLUS contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/** @file hvox_backend.cpp @brief hVox 的参数检查、原生点云转换和面元匹配。 */
#include "hvox_backend.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace pv_lio_plus::backend_hvox
{
namespace
{
/** @brief 原生层用 float 分箱并对 Morton 键加偏移，转换前为父层索引和偏移预留空间。 */
void ValidateCoordinate(const V3D& position, const MapManagerConfig& config)
{
    if (!position.allFinite()) throw std::invalid_argument("hVox point must be finite");
    const float resolution = static_cast<float>(config.hvox_voxel_size);
    const double minKey    = static_cast<double>(std::numeric_limits<int>::min()) + config.hvox_hierarchy_factor - 1;
    const double maxKey    = static_cast<double>(std::numeric_limits<int>::max()) - (1 << 20);
    for (int axis = 0; axis < 3; ++axis)
    {
        const float value    = static_cast<float>(position[axis]);
        const float quotient = value / resolution;
        const double key     = std::floor(static_cast<double>(quotient));
        if (!std::isfinite(value) || !std::isfinite(quotient) || key < minKey || key > maxKey)
            throw std::invalid_argument("hVox point is outside the native float voxel-key domain");
    }
}
}  // namespace

/** @brief 同时检查输入和原生 float 精度下的有效性，移动盒只由 hVox 自行维护。 */
void ValidateConfig(const MapManagerConfig& config)
{
    const float resolution = static_cast<float>(config.hvox_voxel_size);
    const float distance   = static_cast<float>(config.hvox_max_distance);
    const float multiplier = static_cast<float>(config.hvox_box_multiplier);
    const float planarity  = static_cast<float>(config.hvox_planarity_threshold);
    const auto positive    = [](double value) { return std::isfinite(value) && value > 0.0; };
    if (!positive(config.hvox_voxel_size) || !positive(resolution) || config.hvox_hierarchy_factor <= 0 ||
        config.hvox_hierarchy_factor > (1 << 20) || config.hvox_hierarchy_factor % 2 == 0 ||
        !positive(resolution * static_cast<float>(config.hvox_hierarchy_factor)) ||
        !std::isfinite(config.hvox_planarity_threshold) || config.hvox_planarity_threshold < 0.0 ||
        !std::isfinite(planarity) || !positive(config.hvox_max_distance) || !positive(distance) ||
        !positive(config.hvox_box_multiplier) || !positive(multiplier) || !positive(distance * multiplier) ||
        !positive(distance / multiplier) || !std::isfinite(config.hvox_lidar_noise_std) ||
        config.hvox_lidar_noise_std < 0.0 || !std::isfinite(config.hvox_lidar_noise_std * config.hvox_lidar_noise_std))
    {
        throw std::invalid_argument("invalid mapping/hvox parameters");
    }
    if (config.local_window_enabled)
    {
        throw std::invalid_argument("mapping/local_window_en is not supported by hVox; it uses its native moving box");
    }
}

/** @brief 创建空的原生地图，所有权交回 MapManager。 */
std::unique_ptr<lio::VoxelMap> Create(const MapManagerConfig& config)
{
    auto map = std::make_unique<lio::VoxelMap>(static_cast<float>(config.hvox_voxel_size));
    map->SetHierarchyFactor(config.hvox_hierarchy_factor);
    map->SetPlanarityThreshold(static_cast<float>(config.hvox_planarity_threshold));
    map->SetMapBoxMultiplier(static_cast<float>(config.hvox_box_multiplier));
    return map;
}

/** @brief 在清图或写图前校验整批世界点和移动盒中心，再转换成原生点云。 */
lio::PointCloudPtr PrepareCloud(const MapPointList& points, const MapUpdateContext& context,
                                const MapManagerConfig& config)
{
    if (!context.imu_position_world || !context.imu_position_world->allFinite() ||
        !context.imu_position_world->cast<float>().allFinite())
        throw std::invalid_argument("hVox requires a finite world-frame IMU position");
    for (const auto& point : points) ValidateCoordinate(point.point_world, config);

    auto cloud = std::make_shared<lio::PointCloud>();
    cloud->reserve(points.size());
    for (const auto& point : points) cloud->push_back(lio::Point3D::from_eigen(point.point_world));
    return cloud;
}

/** @brief 只查包含查询点的 L1 面元，保留原生法向的符号供非对称 PKO 权重使用。 */
void Search(const lio::VoxelMap* map, const MapManagerConfig& config, const MapPointList& points,
            PlaneMatchList& matches, std::vector<V3D>& nonMatch)
{
    // 先检查全部查询点，非法输入不得留下部分配对。
    for (const auto& point : points)
    {
        if (!point.point_lidar.allFinite()) throw std::invalid_argument("hVox LiDAR point must be finite");
        ValidateCoordinate(point.point_world, config);
    }
    if (!map)
    {
        for (const auto& point : points) nonMatch.push_back(point.point_world);
        return;
    }
    for (const auto& point : points)
    {
        Eigen::Vector3f normal, center;
        float planarity = 0.0f;
        if (!map->GetSurfelAtPoint(lio::Point3D::from_eigen(point.point_world), normal, center, planarity))
        {
            nonMatch.push_back(point.point_world);
            continue;
        }
        if (!normal.allFinite() || !center.allFinite() || !std::isfinite(planarity) || normal.squaredNorm() < 1e-12f)
            throw std::runtime_error("hVox produced a nonfinite or degenerate surfel");
        PlaneMatch match;
        match.map_type    = MapType::HVox;
        match.point       = point.point_lidar;
        match.point_world = point.point_world;
        match.normal      = normal.cast<double>();
        match.center      = center.cast<double>();
        match.distance    = match.normal.dot(match.point_world - match.center);
        if (!std::isfinite(match.distance)) throw std::runtime_error("hVox residual is nonfinite");
        matches.push_back(match);
    }
}
}  // namespace pv_lio_plus::backend_hvox
