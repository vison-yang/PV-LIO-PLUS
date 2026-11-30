/** @file genz.h @brief GenZ 混合观测的对应关系与 IKFoM 观测行。 */
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/StdVector>
#include <cstddef>
#include <vector>

namespace pv_lio_plus::observation
{
/** @brief 局部邻域 PCA 确定的残差类型。 */
enum class GenzMatchKind
{
    Plane,
    Point
};

/** @brief 一次线性化内固定的扫描点、最近地图点及平面法向。 */
struct GenzMatch
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    std::size_t sourceIndex_     = 0;  ///< 降采样扫描中的下标。
    Eigen::Vector3d pointLidar_  = Eigen::Vector3d::Zero();
    Eigen::Vector3d targetWorld_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d normalWorld_ = Eigen::Vector3d::Zero();  ///< 仅点面匹配使用。
    GenzMatchKind kind_          = GenzMatchKind::Point;
};

using GenzMatches = std::vector<GenzMatch, Eigen::aligned_allocator<GenzMatch>>;

/** @brief 可直接传入公共对角信息更新的堆叠观测。 */
struct GenzObservationRows
{
    Eigen::MatrixXd jacobian_;
    Eigen::VectorXd innovation_;   ///< 负残差，单位米。
    Eigen::MatrixXd information_;  ///< 单列对角信息，单位 m⁻²。
    double totalResidualM_ = 0.0;  ///< 每个匹配的标量绝对值或向量范数之和。
};

bool ClassifyGenzMatch(const std::vector<Eigen::Vector3d>& neighbors, double maxRangeSquared, GenzMatch& match);

bool BuildGenzObservation(const GenzMatches& matches, const Eigen::Isometry3d& worldFromImu,
                          const Eigen::Isometry3d& imuFromLidar, bool isEstimatingExtrinsics, double scaleM,
                          double sigmaM, GenzObservationRows& rows);
}  // namespace pv_lio_plus::observation
