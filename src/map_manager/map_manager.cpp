/*
 * Copyright (C) 2026 PV-LIO-PLUS contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * PV-LIO-PLUS local-map management implementation.
 * Created: 2026-08-09; license notice updated: 2026-08-16.
 */

/**
 * @file map_manager.cpp
 * @brief 选择地图后端，管理公共生命周期、窗口和快照。
 */

#include "map_manager/map_manager.h"

#include "backends/bievr_backend.h"
#include "backends/hvox_backend.h"
#include "backends/i_octree_backend.h"
#include "backends/ig_lio_backend.h"
#include "backends/r_voxelmap_backend.hpp"
#include "point_plane.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>

// ikd-tree 模板实现与原生 PV 地图头在同一编译单元内实例化。
#include "map_manager/native/ikdtree/ikd_tree.cpp"

namespace pv_lio_plus
{
namespace
{
/** @brief 在替换旧图前完成后端参数检查，保留各后端的窗口限制。 */
void ValidateBackendConfig(const MapManagerConfig &config)
{
    switch (config.type)
    {
        case MapType::IKDTree:
        case MapType::IVox:
            if (!ValidNearestMaxRange(config.nearest_max_range))
            {
                throw std::invalid_argument(
                    "mapping/nearest_max_range must be positive and finite in metres, with a finite nonzero square");
            }
            break;
        case MapType::OctVox:
            if (config.local_window_enabled)
            {
                throw std::invalid_argument(
                    "mapping/local_window_en is not supported by Super-LIO OctVox; it only owns capacity/LRU eviction");
            }
            break;
        case MapType::RVoxelMap:
            static_cast<void>(backend_r_voxelmap::MakeConfig(config));
            if (config.local_window_enabled)
                throw std::invalid_argument(
                    "mapping/local_window_en is not supported by R-VoxelMap; it uses native LRU eviction");
            break;
        case MapType::HVox:
            backend_hvox::ValidateConfig(config);
            break;
        case MapType::IOctree:
            backend_i_octree::ValidateConfig(config);
            break;
        case MapType::IGLIOPlane:
            backend_ig_lio::ValidateConfig(config);
            break;
        case MapType::BIEVR: {
            // 原生构造函数检查高度图参数，验证通过后才允许释放旧图。
            bievr_native::Map validated(backend_bievr::MakeConfig(config));
            break;
        }
        case MapType::VoxelMap:
        case MapType::VoxelMapPlus:
        case MapType::C3PVoxelMap:
            break;
    }
}

/** @brief 两种 PV 点类型的协方差字段顺序不同，按名称分别复制雷达系和世界系的值。 */
template <typename NativePoint>
std::vector<NativePoint> ToVoxelPoints(const MapPointList &points)
{
    std::vector<NativePoint> result;
    result.reserve(points.size());
    for (const auto &point : points)
    {
        auto &native       = result.emplace_back();
        native.point_lidar = point.point_lidar;
        native.point_world = point.point_world;
        native.cov_lidar   = point.cov_lidar;
        native.cov_world   = point.cov_world;
    }
    return result;
}
}  // namespace

MapManager::MapManager() = default;

/** @brief 使用指定的后端配置构造空地图。 */
MapManager::MapManager(const MapManagerConfig &config)
{
    configure(config);
}

/** @brief 释放由管理器持有的所有原生节点。 */
MapManager::~MapManager()
{
    clear();
}

/** @brief 检查新配置，重置旧图后再写入原生参数并创建后端。 */
void MapManager::configure(const MapManagerConfig &config)
{
    ValidateBackendConfig(config);
    if (initialized_) clear();

    config_                                  = config;
    voxel_map_plus_ns::update_size_threshold = config_.plus_update_size_threshold;
    voxel_map_plus_ns::max_points_size       = config_.max_points_size;
    voxel_map_plus_ns::voxel_size            = config_.voxel_size;
    voxel_map_plus_ns::planer_threshold      = config_.plane_threshold;
    voxel_map_plus_ns::sigma_num             = static_cast<int>(config_.sigma_num);
    voxel_map_plus_ns::quater_length         = config_.voxel_size / 4.0;
    ResetBackendStorage();
    ++revision_;
}

const MapManagerConfig &MapManager::config() const
{
    return config_;
}

MapType MapManager::type() const
{
    return config_.type;
}

bool MapManager::initialized() const
{
    return initialized_;
}

bool MapManager::supports_selected_backend() const
{
    return IsSupportedMapType(config_.type);
}

/** @brief 在任何输出或地图状态变化前拒绝未实现的后端。 */
void MapManager::require_supported_backend() const
{
    if (!supports_selected_backend())
    {
        throw std::runtime_error(std::string("map backend '") + MapTypeName(config_.type) + "' is not enabled");
    }
}

/** @brief 清空原生存储、快照与窗口，使依赖旧修订号的观测缓存失效。 */
void MapManager::clear()
{
    for (auto &entry : voxel_map_)
    {
        delete entry.second;
    }
    voxel_map_.clear();

    for (auto &entry : voxel_map_plus_)
    {
        delete entry.second;
    }
    voxel_map_plus_.clear();

    for (auto &entry : c3p_voxel_map_)
    {
        delete entry.second;
    }
    c3p_voxel_map_.clear();
    c3p_plane_map_.clear();
    c3p_merged_table_.clear();

    ivox_.reset();
    ikd_tree_.reset();
    octvox_.reset();
    r_voxelmap_.reset();
    hvox_.reset();
    i_octree_.reset();
    igLio_.reset();
    bievr_.reset();

    map_points_.clear();
    initialized_ = false;
    window_      = MapWindow();
    ++revision_;
}

/** @brief 用整批点重建地图。支持先构建再替换的后端只有在新图就绪后才清旧图。 */
void MapManager::initialize(const MapPointList &points, const MapUpdateContext &context)
{
    require_supported_backend();

    // clear 会重置成员指针，参数引用的是指针本身，替换图由局部变量独占。
    const auto replace = [this](auto &slot, auto replacement) {
        clear();
        slot         = std::move(replacement);
        initialized_ = true;
        ++revision_;
    };

    switch (config_.type)
    {
        case MapType::VoxelMap:
            return initialize_voxel_map(points);
        case MapType::VoxelMapPlus:
            return initialize_voxel_map_plus(points);
        case MapType::IKDTree:
        case MapType::IVox:
            return initialize_point_backend(points);
        case MapType::C3PVoxelMap:
            return initialize_c3p(points);
        case MapType::OctVox:
            clear();
            ResetBackendStorage();
            update_octvox(points);
            initialized_ = true;
            return;
        case MapType::RVoxelMap:
            clear();
            ResetBackendStorage();
            backend_r_voxelmap::Insert(*r_voxelmap_, points, true);
            initialized_ = true;
            return;
        case MapType::HVox:
            return WriteHVox(points, context, true);
        case MapType::IOctree:
            return replace(i_octree_, backend_i_octree::Build(config_, points));
        case MapType::IGLIOPlane:
            return replace(igLio_, backend_ig_lio::Build(config_, points));
        case MapType::BIEVR:
            return replace(bievr_, backend_bievr::Build(config_, points, context));
    }
}

/** @brief iG-LIO 与 BIEVR 先检查整批参数，写入中途的异常可能只完成部分更新。 */
template <typename Update>
void MapManager::UpdateWithRevision(Update &&apply)
{
    try
    {
        apply();
    } catch (const std::invalid_argument &)
    {
        throw;  // 参数预检失败，旧图和修订号均有效。
    } catch (...)
    {
        ++revision_;  // 即使只写了部分点，也要让依赖旧修订号的缓存失效。
        throw;
    }
    ++revision_;
}

/** @brief 增量写图。首次调用和 clear 后的第一批点统一走初始化路径。 */
void MapManager::update(const MapPointList &points, std::uint32_t frame_number, const MapUpdateContext &context)
{
    if (!initialized_) return initialize(points, context);
    require_supported_backend();

    switch (config_.type)
    {
        case MapType::VoxelMap:
            return update_voxel_map(points);
        case MapType::VoxelMapPlus:
            return update_voxel_map_plus(points);
        case MapType::IKDTree:
        case MapType::IVox:
            return UpdatePointBackend(points);
        case MapType::C3PVoxelMap:
            return update_c3p(points, frame_number);
        case MapType::OctVox:
            return update_octvox(points);
        case MapType::RVoxelMap:
            return backend_r_voxelmap::Insert(*r_voxelmap_, points, false);
        case MapType::HVox:
            return WriteHVox(points, context, false);
        case MapType::IOctree:
            if (!i_octree_) return initialize(points, context);
            backend_i_octree::Update(*i_octree_, config_, points);
            ++revision_;
            return;
        case MapType::IGLIOPlane:
            if (!igLio_) return initialize(points, context);
            return UpdateWithRevision([&] { backend_ig_lio::Update(*igLio_, points); });
        case MapType::BIEVR:
            if (!bievr_) return initialize(points, context);
            return UpdateWithRevision([&] { backend_bievr::Update(*bievr_, points, context); });
    }
}

/** @brief 在决定是否清除旧图前，检查整批点和原生移动盒所需的 IMU 位置。 */
void MapManager::WriteHVox(const MapPointList &points, const MapUpdateContext &context, bool isInitial)
{
    auto cloud = backend_hvox::PrepareCloud(points, context, config_);
    if (isInitial)
    {
        clear();
        ResetBackendStorage();
    }
    hvox_->UpdateVoxelMap(cloud, *context.imu_position_world, config_.hvox_max_distance, true);
    initialized_ = true;
    ++revision_;
}

/** @brief 查询选中的后端并填写公共匹配及未匹配世界点。 */
void MapManager::search(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match)
{
    search(points, matches, non_match, nullptr);
}

/** @brief 分发公共点面查询，仅 i-Octree 消费逐点诊断槽。 */
void MapManager::search(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match,
                        IOctreeQueryDiagnostics *iOctreeDiagnostics)
{
    // 高度观测有专用接口，误用时不能清空调用者已有的输出。
    if (config_.type == MapType::BIEVR)
        throw std::logic_error("BIEVR requires typed height observations, not PlaneMatch");
    require_supported_backend();
    matches.clear();
    non_match.clear();
    matches.reserve(points.size());

    switch (config_.type)
    {
        case MapType::VoxelMap: {
            std::vector<voxel_map_ns::ptpl> nativeMatches;
            std::vector<V3D> nativeNonMatch;
            search(ToVoxelPoints<voxel_map_ns::pointWithCov>(points), nativeMatches, nativeNonMatch);
            for (const auto &match : nativeMatches) matches.emplace_back(FromVoxelMatch(match));
            non_match = std::move(nativeNonMatch);
            return;
        }
        case MapType::VoxelMapPlus: {
            std::vector<voxel_map_plus_ns::ptpl> nativeMatches;
            std::vector<V3D> nativeNonMatch;
            search(ToVoxelPoints<voxel_map_plus_ns::pointWithCov>(points), nativeMatches, nativeNonMatch);
            for (const auto &match : nativeMatches) matches.emplace_back(FromVoxelPlusMatch(match));
            non_match = std::move(nativeNonMatch);
            return;
        }
        case MapType::IKDTree:
            return search_ikd_tree(points, matches, non_match);
        case MapType::IVox:
            return search_ivox(points, matches, non_match);
        case MapType::C3PVoxelMap:
            return search_c3p(points, matches, non_match);
        case MapType::OctVox:
            return search_octvox(points, matches, non_match);
        case MapType::RVoxelMap:
            return backend_r_voxelmap::Search(r_voxelmap_.get(), config_, points, matches, non_match);
        case MapType::HVox:
            return backend_hvox::Search(hvox_.get(), config_, points, matches, non_match);
        case MapType::IOctree:
            return backend_i_octree::Search(i_octree_.get(), config_, points, matches, non_match, iOctreeDiagnostics);
        case MapType::IGLIOPlane:
            return backend_ig_lio::Search(igLio_.get(), config_, points, matches, non_match);
        case MapType::BIEVR:
            return;  // 入口已拒绝，BIEVR 只接受 FindBievrHeight。
    }
}

/** @brief VoxelMap 原生查询保留平面协方差，供对应观测直接使用。 */
void MapManager::search(const std::vector<voxel_map_ns::pointWithCov> &points, std::vector<voxel_map_ns::ptpl> &matches,
                        std::vector<V3D> &non_match)
{
    require_supported_backend();
    if (config_.type != MapType::VoxelMap)
    {
        throw std::logic_error("VoxelMap points passed to a non-VoxelMap backend");
    }
    voxel_map_ns::BuildResidualListOMP(voxel_map_, config_.voxel_size, config_.sigma_num, config_.max_layer, points,
                                       matches, non_match);
}

/** @brief VoxelMap++ 原生查询保留未归一化的方向和原生残差。 */
void MapManager::search(const std::vector<voxel_map_plus_ns::pointWithCov> &points,
                        std::vector<voxel_map_plus_ns::ptpl> &matches, std::vector<V3D> &non_match)
{
    require_supported_backend();
    if (config_.type != MapType::VoxelMapPlus)
    {
        throw std::logic_error("VoxelMap++ points passed to a non-VoxelMap++ backend");
    }
    voxel_map_plus_ns::BuildResidualListOMP(voxel_map_plus_, points, matches, non_match);
}

/** @brief 按当前地图查询高度与世界梯度；结果按值返回，不跨更新保存体素指针。 */
bool MapManager::FindBievrHeight(const V3D &pointWorld, observation::HeightSample &sample) const
{
    if (config_.type != MapType::BIEVR) throw std::logic_error("height query requires BIEVR backend");
    return bievr_ && backend_bievr::Sample(*bievr_, config_, pointWorld, sample);
}

/** @brief 通过既有 iG 地图查询统计副本，观测期间的查询不会写图。 */
bool MapManager::VisitIgLioCandidates(const V3D &pointWorld, const ig_lio_native::GridCandidateVisitor &visitor) const
{
    if (config_.type != MapType::IGLIOPlane) throw std::logic_error("grid statistics query requires ig_lio_plane");
    return igLio_ && igLio_->VisitGridCandidates(pointWorld, visitor);
}

/** @brief 原生 KNN 候选按严格米制半径筛选，首个结果为最近点；false 表示查询数值无效。 */
bool MapManager::FindIkdNeighbors(const V3D &pointWorld, std::vector<V3D> &neighbors) const
{
    if (config_.type != MapType::IKDTree) throw std::logic_error("raw KNN requires ikdtree");
    neighbors.clear();
    const int cntNeighbors = std::max(config_.nearest_point_count, 5);
    // 原生查询使用 float 坐标及容量为 2*K 的有符号堆。
    if (!pointWorld.allFinite() || pointWorld.cwiseAbs().maxCoeff() > std::numeric_limits<float>::max() ||
        cntNeighbors > std::numeric_limits<int>::max() / 2)
        return false;
    if (!ikd_tree_) return true;

    PointVector candidates;
    std::vector<float> nativeDistances;
    ikd_tree_->Nearest_Search(ToPointType(pointWorld), cntNeighbors, candidates, nativeDistances);

    const double maxRangeSquared = config_.nearest_max_range * config_.nearest_max_range;
    double closestDistSquared    = maxRangeSquared;
    std::size_t closestIndex     = 0;
    neighbors.reserve(candidates.size());
    // 用未舍入为 float 的世界系查询点复核半径和最近点。
    for (std::size_t i = 0; i < candidates.size(); ++i)
    {
        const auto &candidate = candidates[i];
        const V3D neighbor(candidate.x, candidate.y, candidate.z);
        if (!neighbor.allFinite() || !std::isfinite(nativeDistances[i]))
        {
            neighbors.clear();
            return false;
        }
        const double distSquared = (pointWorld - neighbor).squaredNorm();
        if (distSquared >= maxRangeSquared) continue;
        if (distSquared < closestDistSquared)
        {
            closestDistSquared = distSquared;
            closestIndex       = neighbors.size();
        }
        neighbors.push_back(neighbor);
    }
    if (!neighbors.empty()) std::swap(neighbors.front(), neighbors[closestIndex]);
    return true;
}

/** @brief 重置由智能指针管理的后端，只创建当前配置所选的实例。 */
void MapManager::ResetBackendStorage()
{
    ikd_tree_.reset();
    ivox_.reset();
    octvox_.reset();
    r_voxelmap_.reset();
    hvox_.reset();
    i_octree_.reset();
    igLio_.reset();
    bievr_.reset();

    if (config_.type == MapType::IKDTree)
    {
        ikd_tree_ = std::make_unique<KD_TREE<PointType>>(static_cast<float>(config_.ikd_delete_param),
                                                         static_cast<float>(config_.ikd_balance_param),
                                                         static_cast<float>(config_.ikd_box_length));
        ikd_tree_->set_downsample_param(static_cast<float>(config_.point_map_downsample_size));
    }
    else if (config_.type == MapType::IVox)
    {
        IVoxBackend::Options options;
        options.resolution_    = static_cast<float>(config_.ivox_resolution);
        options.capacity_      = std::max<std::size_t>(config_.ivox_capacity, 1);
        options.use_optimized_ = config_.ivox_optimized;
        switch (config_.ivox_nearby_type)
        {
            case 0:
                options.nearby_type_ = IVoxBackend::NearbyType::CENTER;
                break;
            case 6:
                options.nearby_type_ = IVoxBackend::NearbyType::NEARBY6;
                break;
            case 26:
                options.nearby_type_ = IVoxBackend::NearbyType::NEARBY26;
                break;
            case 18:
            default:
                options.nearby_type_ = IVoxBackend::NearbyType::NEARBY18;
                break;
        }
        ivox_ = std::make_unique<IVoxBackend>(options);
    }
    else if (config_.type == MapType::OctVox)
    {
        OctVoxBackend::Options options;
        options.resolution = static_cast<float>(config_.octvox_resolution);
        options.capacity   = std::max<std::size_t>(config_.octvox_capacity, 1);
        octvox_            = std::make_unique<OctVoxBackend>(options);
    }
    else if (config_.type == MapType::RVoxelMap)
    {
        r_voxelmap_ = std::make_unique<r_voxelmap_ns::VoxelMap>();
        r_voxelmap_->init(backend_r_voxelmap::MakeConfig(config_));
    }
    else if (config_.type == MapType::HVox)
    {
        hvox_ = backend_hvox::Create(config_);
    }
    else if (config_.type == MapType::IOctree)
    {
        i_octree_ = backend_i_octree::Create(config_);
    }
    else if (config_.type == MapType::IGLIOPlane)
    {
        igLio_ = backend_ig_lio::Create(config_);
    }
    else if (config_.type == MapType::BIEVR)
    {
        bievr_ = std::make_unique<bievr_native::Map>(backend_bievr::MakeConfig(config_));
    }
}

// -------------------------- ikd-tree 与 iVox --------------------------
namespace
{
/** @brief 先按三轴位置分流，再判断同一体素内是否已有更合适的代表点。 */
enum class PointInsertion
{
    Skip,
    Downsample,
    Direct
};

/** @brief 按世界系坐标到体素中心的距离选择插入方式，距离平方单位为 m²。 */
PointInsertion SelectInsertion(const PointType &point, const PointVector &neighbors, double leafSize, MapType type)
{
    if (neighbors.empty()) return PointInsertion::Downsample;

    const auto centerOf = [leafSize](float value) {
        return static_cast<float>(std::floor(value / leafSize) * leafSize + 0.5 * leafSize);
    };
    PointType center;
    center.x = centerOf(point.x);
    center.y = centerOf(point.y);
    center.z = centerOf(point.z);

    // 原规则要求最近邻在三个轴上都超过半个体素，不能改成任一轴越界。
    const auto &nearest = neighbors.front();
    if (std::abs(nearest.x - center.x) > 0.5 * leafSize && std::abs(nearest.y - center.y) > 0.5 * leafSize &&
        std::abs(nearest.z - center.z) > 0.5 * leafSize)
    {
        return PointInsertion::Direct;
    }

    const auto distanceSquared = [&center](const PointType &p) {
        const double dx = static_cast<double>(p.x) - center.x;
        const double dy = static_cast<double>(p.y) - center.y;
        const double dz = static_cast<double>(p.z) - center.z;
        return dx * dx + dy * dy + dz * dz;
    };

    // 只比较前五个近邻。等距时 ikd-tree 接纳候选，iVox 沿用 1e-6 m² 容差。
    const double threshold = distanceSquared(point) + (type == MapType::IVox ? 1e-6 : 0.0);
    const auto count       = std::min<std::size_t>(NUM_MATCH_POINTS, neighbors.size());
    for (std::size_t i = 0; i < count; ++i)
    {
        if (distanceSquared(neighbors[i]) < threshold) return PointInsertion::Skip;
    }
    return PointInsertion::Downsample;
}
}  // namespace

/** @brief 把世界点转换到原生点图使用的单精度坐标。 */
PointType MapManager::ToPointType(const V3D &point, const float intensity)
{
    PointType result;
    result.x         = static_cast<float>(point.x());
    result.y         = static_cast<float>(point.y());
    result.z         = static_cast<float>(point.z());
    result.intensity = intensity;
    return result;
}

/** @brief 从原生点图回填世界坐标，供快照和窗口重建使用。 */
MapPoint MapManager::FromPointType(const PointType &point)
{
    MapPoint result;
    result.point_world = V3D(point.x, point.y, point.z);
    return result;
}

/** @brief 从同一批世界点构建 ikd-tree 或 iVox。 */
void MapManager::initialize_point_backend(const MapPointList &points)
{
    if (config_.type != MapType::IKDTree && config_.type != MapType::IVox)
    {
        throw std::logic_error("point backend initialization requested for a non-point backend");
    }

    clear();
    ResetBackendStorage();

    PointVector native_points;
    native_points.reserve(points.size());
    for (const auto &point : points)
    {
        native_points.emplace_back(ToPointType(point.point_world));
    }

    if (config_.type == MapType::IKDTree)
    {
        if (ikd_tree_ && !native_points.empty())
        {
            ikd_tree_->Build(native_points);
        }
    }
    else if (ivox_ && !native_points.empty())
    {
        ivox_->AddPoints(native_points);
    }

    map_points_  = points;
    initialized_ = true;
}

/** @brief 整批先查旧图再插入，按降采样候选、直接插入候选的顺序更新快照。 */
void MapManager::UpdatePointBackend(const MapPointList &points)
{
    const bool isIkd = config_.type == MapType::IKDTree;
    if (isIkd ? !ikd_tree_ : !ivox_) ResetBackendStorage();

    PointVector downsample;
    PointVector direct;
    downsample.reserve(points.size());
    direct.reserve(points.size());
    const double leafSize  = std::max(config_.point_map_downsample_size, 1e-6);
    const int cntNeighbors = std::max(config_.nearest_point_count, NUM_MATCH_POINTS);
    for (const auto &point : points)
    {
        const PointType world = ToPointType(point.point_world);
        PointVector neighbors;
        if (isIkd)
        {
            // 整树重建时 validnum() 可能暂不可用，直接查询原生近邻。
            std::vector<float> distances;
            ikd_tree_->Nearest_Search(world, cntNeighbors, neighbors, distances);
        }
        else if (!ivox_->GetClosestPoint(world, neighbors, cntNeighbors, config_.nearest_max_range))
        {
            neighbors.clear();
        }

        switch (SelectInsertion(world, neighbors, leafSize, config_.type))
        {
            case PointInsertion::Downsample:
                downsample.emplace_back(world);
                break;
            case PointInsertion::Direct:
                direct.emplace_back(world);
                break;
            case PointInsertion::Skip:
                break;
        }
    }

    // ikd-tree 的第二批关闭原生降采样，iVox 只区分插入顺序。
    if (isIkd)
    {
        ikd_tree_->Add_Points(downsample, true);
        ikd_tree_->Add_Points(direct, false);
    }
    else
    {
        ivox_->AddPoints(downsample);
        ivox_->AddPoints(direct);
    }
    for (const auto &point : downsample) map_points_.emplace_back(FromPointType(point));
    for (const auto &point : direct) map_points_.emplace_back(FromPointType(point));
}

/** @brief ikd-tree 用第五邻点的平方距离检查半径，保留等于边界的点。 */
void MapManager::search_ikd_tree(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match)
{
    non_match.reserve(points.size());

    const int nearest_count        = std::max(config_.nearest_point_count, NUM_MATCH_POINTS);
    const double max_range_squared = config_.nearest_max_range * config_.nearest_max_range;
    for (const auto &point : points)
    {
        PointVector neighbors;
        std::vector<float> point_search_sq_dist;
        // 原生查询可处理空树，并在整树重建的临界区等待。
        if (ikd_tree_)
        {
            ikd_tree_->Nearest_Search(ToPointType(point.point_world), nearest_count, neighbors, point_search_sq_dist);
        }

        if (neighbors.size() < NUM_MATCH_POINTS || (point_search_sq_dist.size() >= NUM_MATCH_POINTS &&
                                                    point_search_sq_dist[NUM_MATCH_POINTS - 1] > max_range_squared))
        {
            non_match.emplace_back(point.point_world);
            continue;
        }

        PlaneMatch match;
        if (backend_point_plane::FitPointPlane(point, neighbors, config_, MapType::IKDTree, match))
        {
            matches.emplace_back(match);
        }
        else
        {
            non_match.emplace_back(point.point_world);
        }
    }
}

/** @brief iVox 在配置的格域内按严格半径查询，再拟合公共点面。 */
void MapManager::search_ivox(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match)
{
    non_match.reserve(points.size());

    const int nearest_count = std::max(config_.nearest_point_count, NUM_MATCH_POINTS);
    for (const auto &point : points)
    {
        PointVector neighbors;
        const bool found = ivox_ && ivox_->GetClosestPoint(ToPointType(point.point_world), neighbors, nearest_count,
                                                           config_.nearest_max_range);
        PlaneMatch match;
        if (found && backend_point_plane::FitPointPlane(point, neighbors, config_, MapType::IVox, match))
        {
            matches.emplace_back(match);
        }
        else
        {
            non_match.emplace_back(point.point_world);
        }
    }
}

// -------------------------- VoxelMap 与 VoxelMap++ --------------------------

/** @brief 两种 PV 地图均保留原始双精度点用于快照，原生建图只读转换后的副本。 */
void MapManager::initialize_voxel_map(const MapPointList &points)
{
    const auto native = ToVoxelPoints<voxel_map_ns::pointWithCov>(points);
    clear();
    voxel_map_ns::buildVoxelMap(native, config_.voxel_size, config_.max_layer, config_.layer_point_size,
                                config_.max_points_size, config_.max_cov_points_size, config_.plane_threshold,
                                voxel_map_);
    map_points_  = points;
    initialized_ = true;
}

/** @brief VoxelMap++ 由原生构建函数读取配置阶段写入的参数。 */
void MapManager::initialize_voxel_map_plus(const MapPointList &points)
{
    const auto native = ToVoxelPoints<voxel_map_plus_ns::pointWithCov>(points);
    clear();
    voxel_map_plus_ns::BuildVoxelMap(native, voxel_map_plus_);
    map_points_  = points;
    initialized_ = true;
}

/** @brief 原生 VoxelMap 写入完成后按输入顺序追加快照。 */
void MapManager::update_voxel_map(const MapPointList &points)
{
    const auto native = ToVoxelPoints<voxel_map_ns::pointWithCov>(points);
    voxel_map_ns::updateVoxelMapOMP(native, config_.voxel_size, config_.max_layer, config_.layer_point_size,
                                    config_.max_points_size, config_.max_cov_points_size, config_.plane_threshold,
                                    voxel_map_);
    for (const auto &point : points) map_points_.emplace_back(point);
}

/** @brief 原生 VoxelMap++ 写入完成后按输入顺序追加快照。 */
void MapManager::update_voxel_map_plus(const MapPointList &points)
{
    const auto native = ToVoxelPoints<voxel_map_plus_ns::pointWithCov>(points);
    voxel_map_plus_ns::UpdateVoxelMap(native, voxel_map_plus_);
    for (const auto &point : points) map_points_.emplace_back(point);
}

/** @brief 将 VoxelMap 匹配转为公共点面，点协方差取世界系。 */
PlaneMatch MapManager::FromVoxelMatch(const voxel_map_ns::ptpl &match)
{
    PlaneMatch result;
    result.map_type    = MapType::VoxelMap;
    result.point       = match.point;
    result.point_world = match.point_world;
    result.normal      = match.normal;
    result.center      = match.center;
    result.plane_cov   = match.plane_cov;
    result.point_cov   = match.cov_world;
    result.d           = match.d;
    result.layer       = match.layer;
    result.omega       = match.normal;
    result.omega_norm  = match.normal.norm();
    result.distance    = match.normal.dot(match.point_world) + match.d;
    return result;
}

/** @brief VoxelMap++ 的原生方向和残差单独保留，仅在方向有效时生成单位法向。 */
PlaneMatch MapManager::FromVoxelPlusMatch(const voxel_map_plus_ns::ptpl &match)
{
    PlaneMatch result;
    result.map_type    = MapType::VoxelMapPlus;
    result.point       = match.point;
    result.point_world = match.point_world;
    result.omega       = match.omega;
    result.omega_norm  = match.omega_norm;
    result.distance    = match.dist;
    result.plane_cov.setZero();
    result.plane_cov.block<3, 3>(0, 0) = match.plane_cov;
    result.point_cov                   = match.point_cov;
    result.main_direction              = match.main_direction;
    if (result.omega_norm > std::numeric_limits<double>::epsilon())
    {
        result.normal = result.omega / result.omega_norm;
    }
    return result;
}

// -------------------------- C3P-VoxelMap --------------------------
namespace
{
/** @brief C3P 写图时两个点字段均填世界坐标，查询时需改用雷达系坐标计算雅可比。 */
std::vector<c3p_map_ns::pointWithCov> C3PMapPoints(const MapPointList &points)
{
    std::vector<c3p_map_ns::pointWithCov> nativePoints;
    nativePoints.reserve(points.size());
    for (const auto &point : points)
    {
        c3p_map_ns::pointWithCov nativePoint;
        nativePoint.point       = point.point_world;
        nativePoint.point_world = point.point_world;
        nativePoint.cov         = point.cov_world;
        nativePoints.emplace_back(nativePoint);
    }
    return nativePoints;
}

/** @brief 从第零层到最深层逐层提供阈值，未配置时每层取五个点。 */
std::vector<int> C3PLayerSizes(const MapManagerConfig &config)
{
    auto sizes        = config.layer_point_size;
    const auto layers = static_cast<std::size_t>(std::max(0, config.max_layer) + 1);
    if (sizes.size() < layers) sizes.resize(layers, sizes.empty() ? 5 : sizes.back());
    return sizes;
}
}  // namespace

/** @brief 清理原有的合并记录，再用整批点重建 C3P 平面。 */
void MapManager::initialize_c3p(const MapPointList &points)
{
    clear();
    auto nativePoints = C3PMapPoints(points);
    auto layerSizes   = C3PLayerSizes(config_);
    c3p_map_ns::buildVoxelMap(config_.c3p_enable_voxel_merging, nativePoints, static_cast<float>(config_.voxel_size),
                              config_.max_layer, layerSizes, static_cast<float>(config_.plane_threshold),
                              c3p_voxel_map_, c3p_plane_map_, c3p_merged_table_, config_.c3p_merge_theta_thresh,
                              config_.c3p_merge_dist_thresh, config_.c3p_merge_cov_min_eigen_val_thresh,
                              config_.c3p_merge_x_coord_diff_thresh, config_.c3p_merge_y_coord_diff_thresh);

    map_points_  = points;
    initialized_ = true;
}

/** @brief C3P 增量更新需要当前帧号，以维护平面合并记录。 */
void MapManager::update_c3p(const MapPointList &points, const std::uint32_t frame_number)
{
    auto nativePoints = C3PMapPoints(points);
    auto layerSizes   = C3PLayerSizes(config_);
    c3p_map_ns::updateVoxelMap(config_.c3p_enable_voxel_merging, nativePoints, static_cast<float>(config_.voxel_size),
                               config_.max_layer, layerSizes, static_cast<float>(config_.plane_threshold),
                               c3p_voxel_map_, c3p_plane_map_, c3p_merged_table_, frame_number,
                               config_.c3p_merge_theta_thresh, config_.c3p_merge_dist_thresh,
                               config_.c3p_merge_cov_min_eigen_val_thresh, config_.c3p_merge_x_coord_diff_thresh,
                               config_.c3p_merge_y_coord_diff_thresh);

    map_points_.insert(map_points_.end(), points.begin(), points.end());
}

/** @brief 公共匹配保留 C3P 的平面和点协方差。 */
PlaneMatch MapManager::FromC3PMatch(const c3p_map_ns::ptpl &match)
{
    PlaneMatch result;
    result.map_type    = MapType::C3PVoxelMap;
    result.point       = match.point;
    result.point_world = match.point_world;
    result.normal      = match.normal;
    result.center      = match.center;
    result.plane_cov   = match.plane_cov;
    result.point_cov   = match.point_cov;
    result.omega       = match.normal;
    result.omega_norm  = match.normal.norm();
    result.d           = match.d;
    result.distance    = match.normal.dot(match.point_world) + match.d;
    result.layer       = match.layer;
    return result;
}

/** @brief C3P 按世界点查体素，将雷达系点传给后续状态雅可比。 */
void MapManager::search_c3p(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match)
{
    std::vector<c3p_map_ns::pointWithCov> native_points;
    std::vector<c3p_map_ns::ptpl> native_matches;
    native_points.reserve(points.size());
    for (const auto &point : points)
    {
        c3p_map_ns::pointWithCov native_point;
        native_point.point       = point.point_lidar;
        native_point.point_world = point.point_world;
        native_point.cov         = point.cov_world;
        native_points.emplace_back(native_point);
    }

    c3p_map_ns::BuildResidualListOMP(c3p_voxel_map_, config_.voxel_size, config_.sigma_num, config_.max_layer,
                                     native_points, native_matches, non_match);
    matches.reserve(native_matches.size());
    for (const auto &match : native_matches)
    {
        matches.emplace_back(FromC3PMatch(match));
    }
}

// -------------------------- OctVox --------------------------

/** @brief 快照只保留原生 LRU 淘汰后仍存活的子体素代表点。 */
void MapManager::refresh_octvox_snapshot()
{
    map_points_.clear();
    if (!octvox_)
    {
        return;
    }

    const OctVoxBackend::Points native_points = octvox_->points();
    map_points_.reserve(native_points.size());
    for (const OctVoxPoint &point : native_points)
    {
        MapPoint map_point;
        map_point.point_world = V3D(point.x(), point.y(), point.z());
        map_points_.emplace_back(map_point);
    }
}

/** @brief 新图和增量更新都通过同一原生插入入口生成代表点。 */
void MapManager::update_octvox(const MapPointList &points)
{
    if (!octvox_)
    {
        ResetBackendStorage();
    }

    OctVoxBackend::Points native_points;
    native_points.reserve(points.size());
    for (const MapPoint &point : points)
    {
        native_points.emplace_back(point.point_world.cast<float>());
    }
    if (octvox_ && !native_points.empty())
    {
        octvox_->insert(native_points);
    }
    refresh_octvox_snapshot();
}

/** @brief 最多取五个近邻，允许四点拟合，使用原生 0.1 m 门限和量程筛选。 */
void MapManager::search_octvox(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match)
{
    non_match.reserve(points.size());

    const auto build_plane = [](const int count, const std::array<OctVoxPoint, 5> &neighbors, V3D &normal,
                                double &offset) {
        Eigen::Vector3d normal_unnormalized;
        if (count == 5)
        {
            Eigen::Matrix<double, 5, 3> system;
            Eigen::Matrix<double, 5, 1> rhs;
            for (int index = 0; index < 5; ++index)
            {
                system.row(index) = neighbors[static_cast<std::size_t>(index)].cast<double>();
                rhs(index)        = -1.0;
            }
            normal_unnormalized = system.colPivHouseholderQr().solve(rhs);
        }
        else
        {
            Eigen::Matrix<double, 4, 3> system;
            Eigen::Matrix<double, 4, 1> rhs;
            for (int index = 0; index < 4; ++index)
            {
                system.row(index) = neighbors[static_cast<std::size_t>(index)].cast<double>();
                rhs(index)        = -1.0;
            }
            normal_unnormalized = system.colPivHouseholderQr().solve(rhs);
        }

        const double norm = normal_unnormalized.norm();
        if (norm < 1e-6)
        {
            return false;
        }
        offset = 1.0 / norm;
        normal = normal_unnormalized * offset;
        for (int index = 0; index < count; ++index)
        {
            const double distance = normal.dot(neighbors[static_cast<std::size_t>(index)].cast<double>()) + offset;
            if (std::abs(distance) > 0.1)
            {
                return false;
            }
        }
        return true;
    };

    for (const MapPoint &point : points)
    {
        if (!octvox_)
        {
            non_match.emplace_back(point.point_world);
            continue;
        }

        OctVoxBackend::KNNHeapType top_k;
        top_k.reset();
        octvox_->getTopK(point.point_world.cast<float>(), top_k);
        if (top_k.count < 4)
        {
            non_match.emplace_back(point.point_world);
            continue;
        }

        V3D normal;
        double offset = 0.0;
        if (!build_plane(top_k.count, top_k.points_, normal, offset))
        {
            non_match.emplace_back(point.point_world);
            continue;
        }

        const double residual = normal.dot(point.point_world) + offset;
        const double range    = point.point_lidar.norm();
        if (!(range > 81.0 * residual * residual))
        {
            non_match.emplace_back(point.point_world);
            continue;
        }

        PlaneMatch match;
        match.map_type    = MapType::OctVox;
        match.point       = point.point_lidar;
        match.point_world = point.point_world;
        match.normal      = normal;
        match.omega       = normal;
        match.omega_norm  = 1.0;
        match.d           = offset;
        match.distance    = residual;
        match.center.setZero();
        for (int index = 0; index < top_k.count; ++index)
        {
            match.center += top_k.points_[static_cast<std::size_t>(index)].cast<double>();
        }
        match.center /= static_cast<double>(top_k.count);
        matches.emplace_back(match);
    }
}

// -------------------------- 局部窗口、快照与统计 --------------------------

/** @brief 窗口使用世界系闭区间，位于边界的点保留。 */
bool MapManager::Inside(const V3D &point, const MapWindow &window)
{
    return window.initialized && (point.array() >= window.min_bound.array()).all() &&
           (point.array() <= window.max_bound.array()).all();
}

/** @brief 后端成功裁剪后才记录新的窗口中心与边界。 */
void MapManager::move_window(const V3D &center, const V3D &half_extent)
{
    if (!config_.local_window_enabled)
    {
        return;
    }

    MapWindow next_window;
    next_window.initialized = true;
    next_window.min_bound   = center - half_extent;
    next_window.max_bound   = center + half_extent;
    erase_outside_window(next_window);
    window_ = next_window;
}

/** @brief 按各后端能力裁剪，使用原生移动盒或 LRU 的地图拒绝公共几何窗口。 */
void MapManager::erase_outside_window(const MapWindow &window)
{
    require_supported_backend();
    if (config_.type == MapType::RVoxelMap)
    {
        throw std::logic_error("R-VoxelMap does not support geometric local-window deletion");
    }
    if (config_.type == MapType::HVox)
    {
        throw std::logic_error("hVox does not support public geometric local-window deletion");
    }
    if (config_.type == MapType::IGLIOPlane)
    {
        throw std::logic_error("ig_lio_plane does not support geometric local-window deletion; it uses native LRU");
    }
    if (config_.type == MapType::BIEVR) throw std::invalid_argument("BIEVR does not support a common geometric window");
    if (!window.initialized)
    {
        return;
    }

    if (config_.type == MapType::VoxelMap)
    {
        erase_outside_voxel_window(window);
    }
    else if (config_.type == MapType::VoxelMapPlus)
    {
        erase_outside_voxel_plus_window(window);
    }
    else if (config_.type == MapType::IKDTree)
    {
        erase_outside_ikd_window(window);
    }
    else if (config_.type == MapType::IVox || config_.type == MapType::C3PVoxelMap)
    {
        // 重建时已过滤保留点。initialize 会重置 window_，不能再通过其别名二次裁剪。
        return RebuildInsideWindow(window);
    }
    else if (config_.type == MapType::IOctree)
    {
        if (i_octree_)
        {
            static_cast<void>(backend_i_octree::Retain(*i_octree_, window));
            ++revision_;
        }
    }
    else if (config_.type == MapType::OctVox)
    {
        throw std::logic_error("OctVox does not support geometric local-window deletion");
    }
    filter_snapshot_to_window(window);
}

/** @brief VoxelMap 按根体素中心筛选，删除前先释放原生树。 */
void MapManager::erase_outside_voxel_window(const MapWindow &window)
{
    for (auto iter = voxel_map_.begin(); iter != voxel_map_.end();)
    {
        const auto *tree = iter->second;
        const V3D center(tree->voxel_center_[0], tree->voxel_center_[1], tree->voxel_center_[2]);
        if (!Inside(center, window))
        {
            delete tree;
            iter = voxel_map_.erase(iter);
        }
        else
        {
            ++iter;
        }
    }
}

/** @brief VoxelMap++ 按根体素中心筛选并释放对应节点。 */
void MapManager::erase_outside_voxel_plus_window(const MapWindow &window)
{
    for (auto iter = voxel_map_plus_.begin(); iter != voxel_map_plus_.end();)
    {
        const auto *node = iter->second;
        const V3D center(node->voxel_center_[0], node->voxel_center_[1], node->voxel_center_[2]);
        if (!Inside(center, window))
        {
            delete node;
            iter = voxel_map_plus_.erase(iter);
        }
        else
        {
            ++iter;
        }
    }
}

/** @brief 通过树的原生删除接口裁剪，再从存活点更新快照。 */
void MapManager::erase_outside_ikd_window(const MapWindow &window)
{
    if (!ikd_tree_ || ikd_tree_->validnum() <= 0)
    {
        return;
    }

    PointVector stored_points;
    ikd_tree_->flatten(ikd_tree_->Root_Node, stored_points, NOT_RECORD);
    PointVector points_to_delete;
    points_to_delete.reserve(stored_points.size());
    for (const auto &point : stored_points)
    {
        if (!Inside(V3D(point.x, point.y, point.z), window))
        {
            points_to_delete.emplace_back(point);
        }
    }
    if (!points_to_delete.empty())
    {
        ikd_tree_->Delete_Points(points_to_delete);
    }

    map_points_.clear();
    stored_points.clear();
    if (ikd_tree_->Root_Node)
    {
        ikd_tree_->flatten(ikd_tree_->Root_Node, stored_points, NOT_RECORD);
    }
    map_points_.reserve(stored_points.size());
    for (const auto &point : stored_points)
    {
        map_points_.emplace_back(FromPointType(point));
    }
}

/** @brief iVox 和 C3P 从保留点重建，先复制点集以免 initialize 清空数据源。 */
void MapManager::RebuildInsideWindow(const MapWindow &window)
{
    MapPointList retained;
    retained.reserve(map_points_.size());
    for (const auto &point : map_points_)
    {
        if (Inside(point.point_world, window))
        {
            retained.emplace_back(point);
        }
    }
    initialize(retained);
}

/** @brief 按相同闭区间过滤点快照，保持输入顺序。 */
void MapManager::filter_snapshot_to_window(const MapWindow &window)
{
    MapPointList filtered;
    filtered.reserve(map_points_.size());
    for (const auto &point : map_points_)
    {
        if (Inside(point.point_world, window))
        {
            filtered.emplace_back(point);
        }
    }
    map_points_.swap(filtered);
}

const MapWindow &MapManager::window() const
{
    return window_;
}

/** @brief 后端用于判定查询缓存是否失效的修订号，并非累计写入帧数。 */
std::uint64_t MapManager::revision() const
{
    return revision_;
}

/** @brief 返回原生存储规模。计数单位可能是点、体素或网格，不能直接跨后端比较。 */
size_t MapManager::size() const
{
    switch (config_.type)
    {
        case MapType::VoxelMap:
            return voxel_map_.size();
        case MapType::VoxelMapPlus:
            return voxel_map_plus_.size();
        case MapType::IKDTree:
            // 整树重建期间 validnum 可能返回 -1，沿用诊断计数下限 0。
            return ikd_tree_ ? static_cast<size_t>(std::max(0, ikd_tree_->validnum())) : 0;
        case MapType::IVox:
            return ivox_ ? ivox_->NumValidGrids() : 0;
        case MapType::C3PVoxelMap:
            return c3p_voxel_map_.size();
        case MapType::OctVox:
            return octvox_ ? octvox_->size() : 0;
        case MapType::RVoxelMap:
            return r_voxelmap_ ? r_voxelmap_->feat_map.size() : 0;
        case MapType::HVox:
            return hvox_ ? hvox_->GetVoxelCount() : 0;
        case MapType::IOctree:
            return backend_i_octree::Size(i_octree_.get());
        case MapType::IGLIOPlane:
            return backend_ig_lio::Size(igLio_.get());
        case MapType::BIEVR:
            return bievr_ ? bievr_->Size() : 0;
    }
    return 0;
}

/** @brief 优先取原生保留点数，其余后端取公共点缓存长度，可能与快照点数不同。 */
size_t MapManager::point_count() const
{
    if (config_.type == MapType::BIEVR) return bievr_ ? bievr_->PointCount() : 0;
    if (config_.type == MapType::IGLIOPlane) return backend_ig_lio::PointCount(igLio_.get());
    if (config_.type == MapType::IOctree) return backend_i_octree::Size(i_octree_.get());
    if (config_.type == MapType::HVox) return hvox_ ? hvox_->GetPointCount() : 0;
    if (config_.type == MapType::RVoxelMap)
    {
        std::size_t count = 0;
        if (r_voxelmap_)
            for (const auto &entry : r_voxelmap_->feat_map) count += entry.second->point_count();
        return count;
    }
    return map_points_.size();
}

/** @brief 生成独立的世界系快照。原生地图可自行淘汰点时，直接读取其当前存储。 */
PointCloudXYZI::Ptr MapManager::snapshot() const
{
    PointCloudXYZI::Ptr result(new PointCloudXYZI());
    if (config_.type == MapType::BIEVR)
    {
        if (bievr_)
            for (const auto &point : bievr_->Snapshot()) result->push_back(ToPointType(point));
        return result;
    }
    if (config_.type == MapType::IGLIOPlane)
    {
        const auto points = backend_ig_lio::Snapshot(igLio_.get());
        result->reserve(points.size());
        for (const auto &point : points)
        {
            result->push_back(ToPointType(point));
        }
        return result;
    }
    if (config_.type == MapType::IOctree)
    {
        if (i_octree_)
        {
            const auto points = backend_i_octree::Snapshot(i_octree_.get());
            result->reserve(points.size());
            for (const auto &point : points)
            {
                const V3D p(point.x, point.y, point.z);
                result->push_back(ToPointType(p));  // 原生叶块只保存 XYZ。
            }
        }
        return result;
    }
    if (config_.type == MapType::HVox)
    {
        if (hvox_)
        {
            const auto centers = hvox_->GetL0Centroids();
            result->reserve(centers.size());
            for (const auto &center : centers) result->push_back(ToPointType(center.cast<double>()));
        }
        return result;
    }
    if (config_.type == MapType::RVoxelMap)
    {
        if (r_voxelmap_)
        {
            std::vector<r_voxelmap_ns::pointWithCov> stored_points;
            for (const auto &entry : r_voxelmap_->feat_map) entry.second->append_points(stored_points);
            result->reserve(stored_points.size());
            for (const auto &point : stored_points)
                result->push_back(ToPointType(point.point, static_cast<float>(point.point.norm())));
        }
        return result;
    }
    if (config_.type == MapType::IKDTree && ikd_tree_ && ikd_tree_->Root_Node)
    {
        PointVector stored_points;
        ikd_tree_->flatten(ikd_tree_->Root_Node, stored_points, NOT_RECORD);
        result->reserve(stored_points.size());
        for (const auto &point : stored_points)
        {
            PointType output = point;
            output.intensity = static_cast<float>(V3D(point.x, point.y, point.z).norm());
            result->push_back(output);
        }
        return result;
    }

    result->reserve(map_points_.size());
    for (const auto &point : map_points_)
    {
        PointType output = ToPointType(point.point_world);
        output.intensity = static_cast<float>(point.point_world.norm());
        result->push_back(output);
    }
    return result;
}

/** @brief 仅三个具有原生平面标记的后端消费发布器。 */
void MapManager::publish_planes(const ros::Publisher &publisher, const int max_voxel_layer) const
{
    if (config_.type == MapType::VoxelMap)
    {
        voxel_map_ns::pubVoxelMap(voxel_map_, max_voxel_layer, publisher);
    }
    else if (config_.type == MapType::VoxelMapPlus)
    {
        voxel_map_plus_ns::pubVoxelMap(voxel_map_plus_, publisher);
    }
    else if (config_.type == MapType::C3PVoxelMap)
    {
        c3p_map_ns::pubVoxelMap(c3p_voxel_map_, max_voxel_layer, publisher);
    }
}

}  // namespace pv_lio_plus
