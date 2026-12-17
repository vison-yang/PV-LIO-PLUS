/**
 * @file mapping.hpp
 * @brief 建图节点的运行状态、地图生命周期和观测接口。
 */

#pragma once

#include <geometry_msgs/Quaternion.h>
#include <pcl/filters/voxel_grid.h>
#include <ros/ros.h>

#include <Eigen/StdVector>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "config.hpp"
#include "imu_processing.hpp"
#include "observation/idw.h"
#include "publish_subscribe.hpp"

namespace pv_lio_plus
{
class MapManager;
class HVoxObservationGroup;
struct MapManagerConfig;
struct MapPoint;
struct IOctreeQueryDiagnostic;
namespace observation
{
class IgGicpObservation;
}

/**
 * @brief 持有单个建图节点的滤波器、地图、扫描缓存及 ROS 接口。
 *
 * 主循环串行执行观测回调和地图更新，PublishSubscribe 持有传感器队列与发布器。
 */
class Mapping
{
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Mapping();
    ~Mapping();

    Mapping(const Mapping&) = delete;
    Mapping& operator=(const Mapping&) = delete;
    Mapping(Mapping&&)                 = delete;
    Mapping& operator=(Mapping&&) = delete;

    int Run();

   private:
    // ------------------------------ Configuration -----------------------------
    Config config_;
    bool Initialize(ros::NodeHandle& nh);
    bool PrepareScan(const MeasureGroup& measures);

    // ----------------------------- Observation -------------------------------
    bool UsesObservationGuard() const;
    static void ObservationModelTrampoline(state_ikfom& state, esekfom::dyn_share_datastruct<double>& ekfom_data);
    void ObservationModel(state_ikfom& state, esekfom::dyn_share_datastruct<double>& data);
    void BuildObservationRows(state_ikfom& state, esekfom::dyn_share_datastruct<double>& data);
    void ApplyObservationWeights(esekfom::dyn_share_datastruct<double>& data);
    bool UpdateFilter();
    bool PreparePointPlaneRows(std::size_t cntMatches, esekfom::dyn_share_datastruct<double>& data);
    void ObservationModelVoxelMap(state_ikfom& state, esekfom::dyn_share_datastruct<double>& ekfom_data);
    void ObservationModelVoxelMapPlus(state_ikfom& state, esekfom::dyn_share_datastruct<double>& ekfom_data);
    void ObservationModelPointBackend(state_ikfom& state, esekfom::dyn_share_datastruct<double>& ekfom_data);
    void ObservationModelC3P(state_ikfom& state, esekfom::dyn_share_datastruct<double>& ekfom_data);
    void ObservationModelOctVox(state_ikfom& state, esekfom::dyn_share_datastruct<double>& ekfom_data);
    void ObservationModelRVoxelMap(state_ikfom& state, esekfom::dyn_share_datastruct<double>& ekfom_data);
    void ObservationModelHVox(state_ikfom& state, esekfom::dyn_share_datastruct<double>& ekfom_data);
    void ObservationModelBievr(state_ikfom& state, esekfom::dyn_share_datastruct<double>& ekfom_data);
    void ObservationModelGenz(state_ikfom& state, esekfom::dyn_share_datastruct<double>& data);
    void ObservationModelIgGicp(const state_ikfom& state, esekfom::dyn_share_datastruct<double>& data);

    // ---------------------- Geometry and conversion --------------------------
    void transformLidar2World(const state_ikfom& state, const PointCloudXYZI::Ptr& input_cloud,
                              PointCloudXYZI::Ptr& trans_cloud) const;
    M3D transformLidarCovToWorld(const Eigen::Vector3d& point_lidar,
                                 const esekfom::esekf<state_ikfom, 12, input_ikfom>& kf,
                                 const Eigen::Matrix3d& cov_lidar) const;
    std::vector<MapPoint, Eigen::aligned_allocator<MapPoint>> MakeMapPoints(
        const PointCloudXYZI::Ptr& lidarCloud, const PointCloudXYZI::Ptr& worldCloud,
        const std::vector<M3D>& covLidar = {}) const;
    M3D calc_lidar_cov_for_backend(const V3D& point) const;

    // ------------------------------ Map lifecycle ----------------------------
    bool ConfigureMap();
    void InitializeMap();
    void UpdateMap();
    PointCloudXYZI::Ptr SnapshotMap() const;
    void PublishVoxelPlanes();

    // ----------------------------- Timing output ----------------------------
    using TimingClock = std::chrono::steady_clock;

    /** @brief 使用单调时钟计算当前阶段的耗时，单位毫秒。 */
    static double ElapsedMilliseconds(const TimingClock::time_point start)
    {
        static_assert(TimingClock::is_steady, "Elapsed-time measurements require a monotonic clock");
        return std::chrono::duration<double, std::milli>(TimingClock::now() - start).count();
    }

    /** @brief 时序日志读取的地图规模和修订号。 */
    struct MapStatistics
    {
        std::size_t size_;        ///< 后端定义的原生条目数。
        std::uint64_t revision_;  ///< 读取时的地图修订号。
    };

    /** @brief 本帧迭代中的 IDW 加权诊断。 */
    struct IdwFrameDiagnostics
    {
        observation::IdwStats lastStats_;  ///< 末轮权重和水平信息谱，行生成或加权失败时清零。
        std::size_t cntCallbacks_ = 0;     ///< 实际尝试加权的次数，包含失败调用。
        double elapsedMs_         = 0.0;   ///< 累计加权毫秒数，已计入滤波耗时。
    };

    MapStatistics ReadMapStatistics() const;
    void PrepareFrameDiagnostics(double lidarEndTime);
    void OpenTimingLog();
    void WriteTimingLog(double lidar_end_time, bool converged);
    void CloseTimingLog();
    void OpenIgGicpPairLog();
    void WriteIgGicpPairLog(const esekfom::dyn_share_datastruct<double>& data);
    void CloseIgGicpPairLog();
    void OpenIOctreeQueryLog();
    std::vector<IOctreeQueryDiagnostic> PrepareIOctreeQueryLog(std::size_t cntQueries);
    void WriteIOctreeQueryLog(const std::vector<MapPoint, Eigen::aligned_allocator<MapPoint>>& points,
                              const std::vector<IOctreeQueryDiagnostic>& diagnostics);
    void CloseIOctreeQueryLog();

    // ---------------------------- Sensor lifecycle ----------------------------
    bool first_scan_         = true;
    double first_lidar_time_ = 0.0;

    // ---------------------------- Current-frame data --------------------------
    PointCloudXYZI::Ptr feats_undistort_{new PointCloudXYZI()};
    PointCloudXYZI::Ptr feats_undistort_down_{new PointCloudXYZI()};
    std::vector<M3D> var_down_lidar_;
    pcl::VoxelGrid<PointType> down_size_filter_surf_;

    // ------------------------------ Estimator ---------------------------------
    esekfom::esekf<state_ikfom, 12, input_ikfom> kf_;
    state_ikfom state_point_;
    std::shared_ptr<ImuProcess> imu_process_{new ImuProcess()};
    geometry_msgs::Quaternion geo_quat_;
    M3D lidar_r_wrt_imu_{Eye3d};
    V3D lidar_t_wrt_imu_{Zero3d};

    // --------------------------------- Map ------------------------------------
    std::unique_ptr<pv_lio_plus::MapManager> map_manager_;
    std::unique_ptr<HVoxObservationGroup> hvox_observations_;
    std::unique_ptr<observation::IgGicpObservation> igGicpObservation_;
    std::size_t igGicpMapInitScanCount_ = 0;      ///< 预热起点，排除建图前扫描和初始地图帧。
    bool isIgGicpActive_                = false;  ///< 在预热结束后的第一帧固定切换。
    bool map_initialized_               = false;
    bool isObservationRejected_ = false;  ///< 未获有效后验或保护拒绝时，本帧只发布预测，跳过写图。

    // -------------------------- ROS transport state ---------------------------
    PublishSubscribe publish_subscribe_;

    // -------------------------- Diagnostics/timing ----------------------------
    int effective_feature_num_    = 0;
    std::size_t scan_total_count_ = 0;
    double search_time_           = 0.0;
    double eseikf_time_           = 0.0;
    double update_time_           = 0.0;
    double total_time_            = 0.0;
    double avg_search_time_       = 0.0;
    double avg_eseikf_time_       = 0.0;
    double avg_update_time_       = 0.0;
    double avg_total_time_        = 0.0;
    std::ofstream timing_output_;
    std::string timing_output_path_;
    IdwFrameDiagnostics idwDiagnostics_;
    std::ofstream igGicpPairOutput_;
    std::size_t cntIgGicpPairsWritten_ = 0;
    double igGicpPairStampSec_         = 0.0;
    bool shouldLogIgGicpPairs_         = false;
    std::ofstream iOctreeQueryOutput_;
    std::size_t cntIOctreeQueriesWritten_ = 0;
    std::size_t cntIOctreeQueryCallbacks_ = 0;
    double iOctreeQueryStampSec_          = 0.0;
    bool shouldLogIOctreeQueries_         = false;

    static Mapping* active_instance_;
};

int RunMappingNode(int argc, char** argv);

}  // namespace pv_lio_plus
