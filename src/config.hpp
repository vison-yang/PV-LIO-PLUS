/**
 * @file config.hpp
 * @brief 建图节点的传感器、地图、观测和输出配置。
 */

#pragma once

#include <ros/ros.h>

#include <memory>
#include <string>
#include <vector>

#include "imu_processing.hpp"
#include "observation/weight_config.h"

class Preprocess;

namespace pv_lio_plus
{
struct MapManagerConfig;

/** @brief 持有节点启动配置，地图和滤波的运行状态由 Mapping 管理。 */
class Config
{
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Config();
    ~Config();

    bool Load(ros::NodeHandle& nh);
    MapManagerConfig& map_manager_config();
    const MapManagerConfig& map_manager_config() const;
    Preprocess& preprocess();
    const Preprocess& preprocess() const;

    // ------------------------------ Sensor and output -------------------------
    float det_range_        = 300.0f;
    bool time_sync_en_      = false;
    bool extrinsic_est_en_  = true;
    bool path_pub_en_       = true;
    bool pcd_save_en_       = false;
    bool scan_pub_en_       = false;
    bool scan_dense_pub_en_ = false;
    bool scan_body_pub_en_  = false;
    bool scan_lidar_pub_en_ = false;
    bool publish_voxel_map_ = false;
    bool map_publish_en_    = true;
    bool timing_log_en_     = false;

    std::string root_dir_ = ".";
    std::string timing_log_path_;
    bool isIgGicpPairLogEnabled_ = false;
    double igGicpPairStartSec_   = 0.0;    ///< LiDAR 帧尾时间窗起点，包含，单位秒。
    double igGicpPairEndSec_     = 0.0;    ///< LiDAR 帧尾时间窗终点，排除，单位秒。
    int maxIgGicpPairs_          = 20000;  ///< 本次运行的对应行数上限。
    bool isIOctreeQueryLogEnabled_ = false;
    double iOctreeQueryStartSec_   = 0.0;    ///< LiDAR 帧尾时间窗起点，包含，单位秒。
    double iOctreeQueryEndSec_     = 0.0;    ///< LiDAR 帧尾时间窗终点，排除，单位秒。
    int maxIOctreeQueries_         = 20000;  ///< 本次运行的查询行数上限。
    std::string lidar_topic_;
    std::string imu_topic_;
    double lidar_time_offset_ = 0.0;

    // --------------------------------- Mapping --------------------------------
    double filter_size_surf_min_ = 0.0;
    double plannar_threshold_    = 0.003;
    double sigma_num_            = 2.0;
    double voxel_size_           = 1.0;
    int max_layer_               = 0;
    int max_points_size_         = 50;
    int max_cov_points_size_     = 50;
    int num_max_iterations_      = 0;
    int publish_max_voxel_layer_ = 0;
    int pcd_save_interval_       = -1;
    std::vector<double> extrin_t_{3, 0.0};
    std::vector<double> extrin_r_{9, 0.0};
    std::vector<double> layer_point_size_;
    std::vector<int> layer_size_;

    // ------------------------- 观测模型与可选点面权重 -------------------------
    observation::WeightModel observationWeightModel_ = observation::WeightModel::BackendDefault;

    double gmScaleM_           = 0.1;                                       ///< 鲁棒尺度，单位米。
    int idwBins_               = observation::g_defaultIdwBins;             ///< 整周方位箱数。
    double idwMaxElevationDeg_ = observation::g_defaultIdwMaxElevationDeg;  ///< 投票仰角上限，单位度。

    bool isGenzHybrid_       = false;  ///< GenZ 混合观测自行计算信息。
    double genzScaleM_       = 0.1;    ///< 固定鲁棒尺度，单位米。
    double genzSigmaM_       = 0.1;    ///< 测量标准差，单位米。
    bool isIgGicpIrls_       = false;  ///< 配置启用后仍须等待地图预热。
    int igGicpPreheatFrames_ = 20;     ///< 建图后参与预热的点面帧数。

    // --------------------------------- Noise ----------------------------------
    double ranging_cov_ = 0.0;
    double angle_cov_   = 0.0;
    double gyr_cov_     = 0.1;
    double acc_cov_     = 0.1;
    double b_gyr_cov_   = 0.0001;
    double b_acc_cov_   = 0.0001;

   private:
    bool LoadMapConfig(ros::NodeHandle& nh);
    bool LoadObservationConfig(ros::NodeHandle& nh);
    bool LoadDiagnosticConfig(ros::NodeHandle& nh);
    bool LoadPreprocessConfig(ros::NodeHandle& nh);

    std::unique_ptr<MapManagerConfig> map_manager_config_;
    std::shared_ptr<Preprocess> preprocess_;
};

}  // namespace pv_lio_plus
