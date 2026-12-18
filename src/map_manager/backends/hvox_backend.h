/*
 * Copyright (C) 2026 PV-LIO-PLUS contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/** @file hvox_backend.h @brief hVox 原生移动盒和面元查询的适配接口。 */
#pragma once

#include <memory>

#include "map_manager/map_config.h"
#include "map_manager/native/hvox/VoxelMap.h"

namespace pv_lio_plus::backend_hvox
{
void ValidateConfig(const MapManagerConfig& config);
std::unique_ptr<lio::VoxelMap> Create(const MapManagerConfig& config);
lio::PointCloudPtr PrepareCloud(const MapPointList& points, const MapUpdateContext& context,
                                const MapManagerConfig& config);
void Search(const lio::VoxelMap* map, const MapManagerConfig& config, const MapPointList& points,
            PlaneMatchList& matches, std::vector<V3D>& nonMatch);
}  // namespace pv_lio_plus::backend_hvox
