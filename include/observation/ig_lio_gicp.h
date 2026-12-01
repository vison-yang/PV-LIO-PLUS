/** @file ig_lio_gicp.h @brief iG-LIO 三维 GICP 对应和公共 IKFoM 观测。 */
#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/StdVector>
#include <cstddef>
#include <functional>
#include <optional>
#include <unordered_map>
#include <vector>

#include "map_manager/native/ig_lio/voxel_map.h"

namespace pv_lio_plus::observation
{
using IgGicpCloud     = pcl::PointCloud<pcl::PointXYZINormal>;
using IgGicpGridQuery = std::function<bool(const Eigen::Vector3d &, const ig_lio_native::GridCandidateVisitor &)>;

/** @brief 单次线性化固定的对应；源索引与公共降采样后的扫描顺序一致。 */
struct IgGicpMatch
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    std::size_t sourceIndex_    = 0;
    Eigen::Vector3d pointLidar_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d shapeLidar_ = Eigen::Matrix3d::Zero();
    ig_lio_native::CellKey targetKey_{};
    Eigen::Vector3d centroidWorld_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d shapeWorld_    = Eigen::Matrix3d::Zero();
};

/** @brief 一个对应的三行白化观测共用一个无量纲 Huber 信息权重。 */
struct IgGicpBlock
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Matrix<double, 3, 12> jacobian_;
    Eigen::Vector3d innovation_;
    double information_;
    double squaredDistance_;
};

/** @brief 可直接交给 IKFoM 的堆叠观测行。 */
struct IgGicpRows
{
    Eigen::MatrixXd jacobian_;
    Eigen::VectorXd innovation_;
    Eigen::VectorXd information_;
};

/** @brief 可选诊断的对应几何，与送入 IKFoM 的每三行一一对应。 */
struct IgGicpPair
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    std::size_t sourceIndex_;
    ig_lio_native::CellKey targetKey_;
    Eigen::Vector3d pointLidar_;
    Eigen::Vector3d centroidWorld_;
    Eigen::Vector3d residualWorldM_;
    double squaredDistance_;
};

using IgGicpPairs = std::vector<IgGicpPair, Eigen::aligned_allocator<IgGicpPair>>;

/** @brief 源侧为单帧统计，目标侧及对应数为最后一次实际线性化统计。 */
struct IgGicpDiagnostics
{
    std::size_t cntSourceInsufficient_ = 0;
    std::size_t cntSourceInvalid_      = 0;
    std::size_t cntTargetInsufficient_ = 0;
    std::size_t cntTargetInvalid_      = 0;
    std::size_t cntNumericRejected_    = 0;
    std::size_t cntGateRejected_       = 0;
    std::size_t cntCorrespondences_    = 0;
    std::size_t cntCallbacks_          = 0;
};

bool BuildIgGicpTargetShape(const ig_lio_native::GridCandidate &candidate, double gridSizeM, Eigen::Matrix3d &shape);

bool LinearizeIgGicp(const IgGicpMatch &match, const Eigen::Isometry3d &worldFromImu,
                     const Eigen::Isometry3d &imuFromLidar, bool estimateExtrinsics, IgGicpBlock &block);

/** @brief 单帧保存源形状和按键的目标形状；每次回调在同一地图版本上重找对应。 */
class IgGicpObservation
{
   public:
    void BeginFrame(const IgGicpCloud &undistorted, const IgGicpCloud &registration, float leafSizeM,
                    double targetGridSizeM);

    bool Evaluate(const Eigen::Isometry3d &worldFromImu, const Eigen::Isometry3d &imuFromLidar, bool estimateExtrinsics,
                  const IgGicpGridQuery &query, int minRows, IgGicpRows &rows, bool collectPairs = false);

    const IgGicpDiagnostics &Diagnostics() const;
    const IgGicpPairs &Pairs() const;

   private:
    /** @brief 注册点及其 LiDAR 系形状；空形状无法进入对应搜索。 */
    struct Source
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        Eigen::Vector3d point_;
        std::optional<Eigen::Matrix3d> shape_;
    };

    std::vector<Source, Eigen::aligned_allocator<Source>> sources_;
    std::unordered_map<ig_lio_native::CellKey, std::optional<Eigen::Matrix3d>, ig_lio_native::CellKeyHash> targets_;
    double targetGridSizeM_ = 0.0;
    IgGicpDiagnostics diagnostics_;
    IgGicpPairs pairs_;  ///< 仅在诊断时间窗内收集，下一次线性化前清空。
};
}  // namespace pv_lio_plus::observation
