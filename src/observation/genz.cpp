/** @file genz.cpp @brief GenZ 局部几何分类及公共滤波观测数学。 */
#include "observation/genz.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "genz_pca.h"
#include "observation/measurement.h"
#include "so3_math.h"

namespace pv_lio_plus::observation
{
/** @brief 先校验分解状态和数值，再用最小特征值及间隔判定平面。 */
bool detail::ClassifyGenzSpectrum(Eigen::ComputationInfo info, const Eigen::Vector3d& eigenvalues,
                                  const Eigen::Matrix3d& eigenvectors, double trace, double epsilon, GenzMatch& match)
{
    if (info != Eigen::Success || !eigenvalues.allFinite() || !eigenvectors.allFinite()) return false;
    if (eigenvalues(1) - eigenvalues(0) > epsilon && eigenvalues(0) / trace < 0.1)
    {
        match.kind_        = GenzMatchKind::Plane;
        match.normalWorld_ = eigenvectors.col(0);
    }
    return true;
}

/** @brief 对严格半径内的近邻做总体 PCA，首个邻点为对应目标，少邻点或退化时使用点点。 */
bool ClassifyGenzMatch(const std::vector<Eigen::Vector3d>& neighbors, double maxRangeSquared, GenzMatch& match)
{
    if (neighbors.empty() || !std::isfinite(maxRangeSquared) || maxRangeSquared <= 0.0) return false;

    match.targetWorld_ = neighbors.front();
    match.normalWorld_.setZero();
    match.kind_                = GenzMatchKind::Point;
    Eigen::Vector3d meanOffset = Eigen::Vector3d::Zero();
    // 先以最近点为原点，减小远离世界原点时均值舍入误差。
    for (const auto& neighbor : neighbors)
    {
        if (!neighbor.allFinite()) return false;
        meanOffset += neighbor - match.targetWorld_;
    }
    if (neighbors.size() < 5) return true;
    meanOffset /= static_cast<double>(neighbors.size());

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto& neighbor : neighbors)
    {
        const Eigen::Vector3d displacement = (neighbor - match.targetWorld_) - meanOffset;
        covariance.noalias() += displacement * displacement.transpose();
    }
    covariance /= static_cast<double>(neighbors.size());
    const double trace = covariance.trace();
    if (!covariance.allFinite() || !std::isfinite(trace)) return false;

    const double epsilon = 64.0 * std::numeric_limits<double>::epsilon() * std::max(trace, maxRangeSquared);
    if (trace <= epsilon) return true;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> pca(covariance);
    return detail::ClassifyGenzSpectrum(pca.info(), pca.eigenvalues(), pca.eigenvectors(), trace, epsilon, match);
}

/** @brief 按匹配点数混合信息，堆叠 12 列右扰动观测；任一无效匹配或信息拒绝整批。 */
bool BuildGenzObservation(const GenzMatches& matches, const Eigen::Isometry3d& worldFromImu,
                          const Eigen::Isometry3d& imuFromLidar, bool isEstimatingExtrinsics, double scaleM,
                          double sigmaM, GenzObservationRows& rows)
{
    const double variance = sigmaM * sigmaM;
    if (matches.empty() || !std::isfinite(scaleM) || scaleM <= 0.0 || sigmaM <= 0.0 || !std::isfinite(variance) ||
        variance <= 0.0)
        return false;

    const Eigen::Index cntPlane = std::count_if(
        matches.begin(), matches.end(), [](const GenzMatch& match) { return match.kind_ == GenzMatchKind::Plane; });
    const Eigen::Index cntPoint = static_cast<Eigen::Index>(matches.size()) - cntPlane;
    const Eigen::Index cntRows  = cntPlane + 3 * cntPoint;
    const double alpha          = static_cast<double>(cntPlane) / static_cast<double>(matches.size());
    rows.jacobian_.resize(cntRows, 12);
    rows.innovation_.resize(cntRows);
    rows.information_.resize(cntRows, 1);
    rows.totalResidualM_ = 0.0;

    const Eigen::Matrix3d rotWorldImu   = worldFromImu.linear();
    const Eigen::Matrix3d rotWorldLidar = rotWorldImu * imuFromLidar.linear();
    Eigen::Index row                    = 0;
    for (const auto& match : matches)
    {
        const Eigen::Vector3d pointImu = imuFromLidar * match.pointLidar_;
        const Eigen::Vector3d error    = worldFromImu * pointImu - match.targetWorld_;
        Eigen::Matrix<double, 3, 12> basis;
        basis.block<3, 3>(0, 0).setIdentity();
        basis.block<3, 3>(0, 3) = -rotWorldImu * skew_sym_mat(pointImu);
        if (isEstimatingExtrinsics)
        {
            basis.block<3, 3>(0, 6) = -rotWorldLidar * skew_sym_mat(match.pointLidar_);
            basis.block<3, 3>(0, 9) = rotWorldImu;
        }
        else
        {
            basis.rightCols<6>().setZero();
        }

        // 点点的三个分量共享向量范数权重，观测行保留原残差和 Jacobian。
        const bool isPlane    = match.kind_ == GenzMatchKind::Plane;
        const double residual = isPlane ? match.normalWorld_.dot(error) : error.stableNorm();
        const double mix      = isPlane ? alpha : 1.0 - alpha;
        if (!std::isfinite(residual)) return false;
        const double information = mix * GemanMcClureWeight(residual, scaleM) / variance;
        if (!std::isfinite(information) || information <= 0.0) return false;
        if (isPlane)
        {
            rows.jacobian_.row(row) = match.normalWorld_.transpose() * basis;
            rows.innovation_(row)   = -residual;
            rows.information_(row)  = information;
            ++row;
        }
        else
        {
            rows.jacobian_.middleRows<3>(row) = basis;
            rows.innovation_.segment<3>(row)  = -error;
            rows.information_.middleRows<3>(row).setConstant(information);
            row += 3;
        }
        rows.totalResidualM_ += std::abs(residual);
    }
    return rows.jacobian_.allFinite() && rows.innovation_.allFinite() && std::isfinite(rows.totalResidualM_);
}
}  // namespace pv_lio_plus::observation
