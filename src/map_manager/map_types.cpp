/*
 * Copyright (C) 2026 PV-LIO-PLUS contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/**
 * @file map_types.cpp
 * @brief 地图类型、配置别名和结果文件名的对应关系。
 */
#include "map_manager/map_types.h"

#include <stdexcept>
#include <string_view>

namespace pv_lio_plus
{
namespace
{
/** @brief 别名只在读取配置时使用，日志和文件始终使用规范名称。 */
struct BackendName
{
    MapType type_;
    const char* name_;
    std::string_view alias1_{};
    std::string_view alias2_{};
};

constexpr BackendName g_backendNames[] = {
    {MapType::VoxelMap, "voxelmap", "voxel_map", "voxel"},
    {MapType::VoxelMapPlus, "voxelmap_plus", "voxel_map_plus", "plus"},
    {MapType::IKDTree, "ikdtree", "ikd_tree", "ikd-tree"},
    {MapType::IVox, "ivox", "ivox3d"},
    {MapType::C3PVoxelMap, "c3p_voxelmap", "c3p-voxelmap", "c3p"},
    {MapType::OctVox, "octvox", "oct_vox", "oct-vox"},
    {MapType::RVoxelMap, "r_voxelmap", "r_voxel_map", "r-voxelmap"},
    {MapType::HVox, "hvox", "h_vox", "h-vox"},
    {MapType::IOctree, "i_octree", "ioctree", "i-octree"},
    {MapType::IGLIOPlane, "ig_lio_plane", "ig-lio-plane"},
    {MapType::BIEVR, "bievr"},
};

/** @brief 按枚举取静态名称，不依赖枚举值和表的排列顺序。 */
const char* FindName(MapType type)
{
    for (const auto& backend : g_backendNames)
    {
        if (type == backend.type_) return backend.name_;
    }
    return nullptr;
}
}  // namespace

/** @brief 未指定类型时沿用 VoxelMap，显式配置的未知名称在启动时拒绝。 */
MapType ParseMapType(const std::string& name)
{
    if (name.empty()) return MapType::VoxelMap;
    for (const auto& backend : g_backendNames)
    {
        if (name == backend.name_ || name == backend.alias1_ || name == backend.alias2_) return backend.type_;
    }
    throw std::invalid_argument("unknown mapping/map_type: " + name);
}

/** @brief 返回配置和日志共用的规范名称。 */
const char* MapTypeName(MapType type)
{
    const auto* name = FindName(type);
    return name ? name : "unknown";
}

/** @brief 已注册的地图类型均可由 MapManager 创建。 */
bool IsSupportedMapType(MapType type)
{
    return FindName(type) != nullptr;
}

/** @brief 轨迹、PCD 和诊断文件共用前缀，两个原生 PV 后端保留历史文件名。 */
std::string ResultFileStem(MapType type)
{
    if (type == MapType::VoxelMapPlus) return "pv_lio_plus";
    const auto* name = FindName(type);
    if (!name || type == MapType::VoxelMap) return "pv_lio";
    return std::string("pv_lio_") + name;
}
}  // namespace pv_lio_plus
