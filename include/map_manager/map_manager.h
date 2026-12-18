/*
 * Copyright (C) 2026 PV-LIO-PLUS contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * PV-LIO-PLUS local-map management facade.
 * Created: 2026-08-09; license notice updated: 2026-08-16.
 */

#ifndef PV_LIO_PLUS_MAP_MANAGER_H
#define PV_LIO_PLUS_MAP_MANAGER_H

/**
 * @file map_manager.h
 * @brief 局部地图统一生命周期接口。
 */

#include <geometry_msgs/Quaternion.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>

#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

class ImuProcess;
namespace r_voxelmap_ns { class VoxelMap; }
namespace lio { class VoxelMap; }
namespace pv_lio_plus::i_octree_native { class Octree; }
namespace pv_lio_plus::ig_lio_native
{
struct GridCandidate;
class VoxelMap;
}
namespace pv_lio_plus::bievr_native
{
class Map;
}
namespace pv_lio_plus::observation
{
struct HeightSample;
}

#include "common_lib.h"
#include "map_manager/map_types.h"
#include "map_manager/map_config.h"
#include "native/c3p_voxelmap/c3p_voxel_map_util.hpp"
#include "native/ikdtree/ikd_tree.h"
#include "native/ivox/ivox3d.h"
#include "native/octvox/octvox_map.hpp"
#include "native/voxelmap/voxel_map_util.hpp"
#include "native/voxelmap_plus/voxelmapplus_util.hpp"

namespace pv_lio_plus
{
/**
 * @brief 持有当前原生地图，通过统一入口管理配置、初始化、查询、更新与局部窗口。
 *
 * 两种 PV 地图可直接返回原生匹配。高度、近邻和高斯统计各有专用查询，
 * 观测层只使用查询结果，不持有底层地图节点。
 */
class MapManager
{
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    MapManager();
    explicit MapManager(const MapManagerConfig &config);

    ~MapManager();

    MapManager(const MapManager &) = delete;
    MapManager &operator=(const MapManager &) = delete;

    // 后端生命周期。update 在未初始化时会建立初始地图。
    void configure(const MapManagerConfig &config);

    const MapManagerConfig &config() const;
    MapType type() const;
    bool initialized() const;
    bool supports_selected_backend() const;
    void clear();

    void initialize(const MapPointList &points, const MapUpdateContext &context = MapUpdateContext{});

    void update(const MapPointList &points, std::uint32_t frame_number = 0,
                const MapUpdateContext &context = MapUpdateContext{});

    // 公共点面查询和两个保留原生残差的重载。
    void search(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match);

    void search(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match,
                IOctreeQueryDiagnostics *iOctreeDiagnostics);

    void search(const std::vector<voxel_map_ns::pointWithCov> &points, std::vector<voxel_map_ns::ptpl> &matches,
                std::vector<V3D> &non_match);

    void search(const std::vector<voxel_map_plus_ns::pointWithCov> &points,
                std::vector<voxel_map_plus_ns::ptpl> &matches, std::vector<V3D> &non_match);

    // 专用观测查询不经过公共点面接口。
    bool FindBievrHeight(const V3D &pointWorld, observation::HeightSample &sample) const;

    bool FindIkdNeighbors(const V3D &pointWorld, std::vector<V3D> &neighbors) const;

    bool VisitIgLioCandidates(const V3D &pointWorld,
                              const std::function<bool(ig_lio_native::GridCandidate)> &visitor) const;

    // 窗口、诊断统计与可视化。
    void move_window(const V3D &center, const V3D &half_extent);

    void erase_outside_window(const MapWindow &window);

    const MapWindow &window() const;
    std::uint64_t revision() const;
    size_t size() const;

    size_t point_count() const;
    PointCloudXYZI::Ptr snapshot() const;

    void publish_planes(const ros::Publisher &publisher, int max_voxel_layer) const;

   private:
    void require_supported_backend() const;
    void ResetBackendStorage();
    void WriteHVox(const MapPointList &points, const MapUpdateContext &context, bool isInitial);

    template <typename Update>
    void UpdateWithRevision(Update &&apply);

    // ikd-tree 与 iVox 共用插入候选筛选，各自执行原生近邻查询。
    static PointType ToPointType(const V3D &point, float intensity = 0.0f);
    static MapPoint FromPointType(const PointType &point);
    void initialize_point_backend(const MapPointList &points);
    void UpdatePointBackend(const MapPointList &points);
    void search_ikd_tree(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match);
    void search_ivox(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match);

    // 原生 PV 地图共享点转换，匹配结果按各自的残差定义转换。
    void initialize_voxel_map(const MapPointList &points);
    void initialize_voxel_map_plus(const MapPointList &points);
    void update_voxel_map(const MapPointList &points);
    void update_voxel_map_plus(const MapPointList &points);
    static PlaneMatch FromVoxelMatch(const voxel_map_ns::ptpl &match);
    static PlaneMatch FromVoxelPlusMatch(const voxel_map_plus_ns::ptpl &match);

    void initialize_c3p(const MapPointList &points);
    void update_c3p(const MapPointList &points, std::uint32_t frame_number);
    void search_c3p(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match);
    static PlaneMatch FromC3PMatch(const c3p_map_ns::ptpl &match);

    void update_octvox(const MapPointList &points);
    void refresh_octvox_snapshot();
    void search_octvox(const MapPointList &points, PlaneMatchList &matches, std::vector<V3D> &non_match);

    // 公共窗口按后端能力选择原地删除或保留点重建。
    static bool Inside(const V3D &point, const MapWindow &window);
    void erase_outside_voxel_window(const MapWindow &window);
    void erase_outside_voxel_plus_window(const MapWindow &window);
    void erase_outside_ikd_window(const MapWindow &window);
    void RebuildInsideWindow(const MapWindow &window);
    void filter_snapshot_to_window(const MapWindow &window);

    MapManagerConfig config_;
    bool initialized_       = false;  ///< 空点批也可完成初始化。
    std::uint64_t revision_ = 0;      ///< 需要刷新观测缓存时递增。
    MapWindow window_;
    MapPointList map_points_;  ///< 部分后端使用的快照和窗口重建点集。

    /// Native PV VoxelMap storage.
    std::unordered_map<voxel_map_ns::VOXEL_LOC, voxel_map_ns::OctoTree *> voxel_map_;
    /// Native VoxelMap++ storage.
    std::unordered_map<voxel_map_plus_ns::VOXEL_LOC, voxel_map_plus_ns::UnionFindNode *> voxel_map_plus_;

    /// Native Faster-LIO iVox type used by this manager.
    using IVoxBackend = faster_lio::IVox<3, faster_lio::IVoxNodeType::DEFAULT, PointType>;
    /// Native Super-LIO OctVox point type used by this manager.
    using OctVoxPoint = Eigen::Vector3f;
    /// Native Super-LIO OctVox map used by this manager.
    using OctVoxBackend = octvox_ns::OctVoxMap<OctVoxPoint>;
    /// Native FAST-LIO2 ikd-tree instance.
    std::unique_ptr<KD_TREE<PointType>> ikd_tree_;
    /// Native Faster-LIO iVox instance.
    std::unique_ptr<IVoxBackend> ivox_;
    /// Native Super-LIO OctVox instance.
    std::unique_ptr<OctVoxBackend> octvox_;
    /// Native R-VoxelMap hierarchy and its LRU-managed root voxels.
    std::unique_ptr<r_voxelmap_ns::VoxelMap> r_voxelmap_;
    std::unique_ptr<lio::VoxelMap> hvox_;
    std::unique_ptr<i_octree_native::Octree> i_octree_;
    std::unique_ptr<bievr_native::Map> bievr_;  ///< 与公共点面匹配分离的定向高度图。
    /// Native C3P-VoxelMap storage.
    std::unordered_map<c3p_map_ns::VOXEL_LOC, c3p_map_ns::OctoTree *> c3p_voxel_map_;
    /// C3P plane descriptors and merged planes.
    std::unordered_map<c3p_map_ns::PlaneDesc, c3p_map_ns::UnionPlane> c3p_plane_map_;
    /// C3P merged-node lookup table.
    std::unordered_map<int, std::unordered_set<c3p_map_ns::NodeLoc>> c3p_merged_table_;
    /// iG-LIO 增量统计地图；点面观测变体不使用其散点协方差作为平面不确定性。
    std::unique_ptr<ig_lio_native::VoxelMap> igLio_;
};

}  // namespace pv_lio_plus

#endif  // PV_LIO_PLUS_MAP_MANAGER_H
