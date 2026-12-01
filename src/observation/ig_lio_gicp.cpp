/** @file ig_lio_gicp.cpp @brief 源侧 VSCE、目标格筛选及三维残差白化。 */
#include "observation/ig_lio_gicp.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "so3_math.h"

namespace pv_lio_plus::observation
{
namespace
{
using Eigen::Matrix3d;
using Eigen::Vector3d;
using ig_lio_native::CellKey;
using ig_lio_native::CellKeyHash;

constexpr std::size_t g_minSupport       = 6;
constexpr double g_shapeRatio            = 1e-3;
constexpr double g_jointRegularizationM2 = 1e-3;
constexpr double g_gain                  = 100.0;
constexpr double g_huberDelta            = 10.0;
constexpr double g_gateSquared           = 7.815;

/** @brief 公共 PCL 降采样按 float 倒数分格；转换完整键前保留一格余量。 */
bool TrySourceKey(const Eigen::Vector3f &point, float inverseLeafSize, CellKey &key)
{
    constexpr double minKey = static_cast<double>(std::numeric_limits<std::int32_t>::min()) + 1.0;
    constexpr double maxKey = static_cast<double>(std::numeric_limits<std::int32_t>::max()) - 1.0;
    for (int axis = 0; axis < 3; ++axis)
    {
        const float scaled      = point[axis] * inverseLeafSize;
        const double coordinate = std::floor(static_cast<double>(scaled));
        if (!std::isfinite(coordinate) || coordinate < minKey || coordinate > maxKey) return false;
        key[axis] = static_cast<std::int32_t>(coordinate);
    }
    return true;
}

/** @brief 将累积和矩差的最坏舍入误差缩放到散布量纲。 */
double ScatterTolerance(std::size_t cntSamples, double scaleM2)
{
    constexpr double unitRoundoff = std::numeric_limits<double>::epsilon() * 0.5;
    const double accumulated      = (static_cast<double>(cntSamples) + 8.0) * unitRoundoff;
    if (accumulated >= 1.0) return std::numeric_limits<double>::infinity();
    return (8.0 * accumulated / (1.0 - accumulated)) * scaleM2;
}

/** @brief 要求唯一最小特征方向；用单位法向构造米平方量纲的对称正定形状。 */
bool BuildPlaneShape(const Matrix3d &scatter, double tolerance, Matrix3d &shape)
{
    if (!scatter.allFinite() || !std::isfinite(tolerance) || (scatter - scatter.transpose()).norm() > 2.0 * tolerance)
        return false;
    const Matrix3d symmetric = 0.5 * scatter + 0.5 * scatter.transpose();
    const Eigen::SelfAdjointEigenSolver<Matrix3d> eig(symmetric);
    if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite()) return false;
    const auto &spectrum = eig.eigenvalues();  // 从小到大排序，两个较大特征值可以相等。
    if (spectrum(0) < -tolerance || spectrum(1) <= tolerance || spectrum(1) - spectrum(0) <= 2.0 * tolerance)
        return false;
    const Vector3d normal = eig.eigenvectors().col(0);
    shape                 = Matrix3d::Identity() - (1.0 - g_shapeRatio) * normal * normal.transpose();
    return shape.allFinite();
}

/** @brief 同一源格的 XYZ 和与点数；邻域统计中每格质心只使用一次。 */
struct ScanCell
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Vector3d center_       = Vector3d::Zero();
    std::size_t cntPoints_ = 0;
};
}  // namespace

/** @brief 根据原生统计而非存点列表估计目标法向；原点远时提高矩相消容差。 */
bool BuildIgGicpTargetShape(const ig_lio_native::GridCandidate &candidate, double gridSizeM, Matrix3d &shape)
{
    if (candidate.count_ < g_minSupport || !candidate.centroid_.allFinite() ||
        !std::isfinite(candidate.squaredNormSum_) || candidate.squaredNormSum_ < 0.0)
        return false;
    // tr(Q) 上界二阶矩范数与 N‖μ‖²，避免直接用相消后的 C 低估误差。
    const double scale = std::max({candidate.squaredNormSum_ / static_cast<double>(candidate.count_ - 1),
                                   gridSizeM * gridSizeM, candidate.sampleCovariance_.norm()});
    return BuildPlaneShape(candidate.sampleCovariance_, ScatterTolerance(candidate.count_, scale), shape);
}

/** @brief 固定对应与联合形状，用三角求解白化残差和 12 列右扰动 Jacobian。 */
bool LinearizeIgGicp(const IgGicpMatch &match, const Eigen::Isometry3d &worldFromImu,
                     const Eigen::Isometry3d &imuFromLidar, bool estimateExtrinsics, IgGicpBlock &block)
{
    const Matrix3d rotWorldLidar = worldFromImu.linear() * imuFromLidar.linear();
    const Vector3d pointImu      = imuFromLidar * match.pointLidar_;
    const Vector3d residual      = worldFromImu * pointImu - match.centroidWorld_;
    Matrix3d joint               = match.shapeWorld_ + rotWorldLidar * match.shapeLidar_ * rotWorldLidar.transpose();
    joint.diagonal().array() += g_jointRegularizationM2;
    if (!joint.allFinite() || !residual.allFinite()) return false;

    // LLT 只读取下三角；先排除实质不对称和数值近奇异输入。
    const double tolerance = (64.0 * std::numeric_limits<double>::epsilon()) * joint.cwiseAbs().maxCoeff();
    if ((joint - joint.transpose()).cwiseAbs().maxCoeff() > tolerance) return false;
    const Matrix3d symmetric = 0.5 * joint + 0.5 * joint.transpose();
    const Eigen::LLT<Matrix3d> factor(symmetric);
    if (factor.info() != Eigen::Success || factor.matrixLLT().diagonal().minCoeff() <= std::sqrt(tolerance))
        return false;

    Eigen::Matrix<double, 3, 12> jacobian = Eigen::Matrix<double, 3, 12>::Zero();
    jacobian.leftCols<3>().setIdentity();
    jacobian.middleCols<3>(3) = -worldFromImu.linear() * skew_sym_mat(pointImu);
    if (estimateExtrinsics)
    {
        jacobian.middleCols<3>(6) = -rotWorldLidar * skew_sym_mat(match.pointLidar_);
        jacobian.rightCols<3>()   = worldFromImu.linear();
    }

    block.innovation_      = factor.matrixL().solve(-residual);
    block.jacobian_        = factor.matrixL().solve(jacobian);
    block.squaredDistance_ = block.innovation_.squaredNorm();
    if (!block.innovation_.allFinite() || !block.jacobian_.allFinite() || !std::isfinite(block.squaredDistance_))
        return false;

    // 三维 Huber 的 IRLS 信息一次乘到三行；白化已经包含米制联合形状信息。
    block.information_ = block.squaredDistance_ <= g_huberDelta * g_huberDelta
                             ? g_gain
                             : g_gain * (g_huberDelta / std::sqrt(block.squaredDistance_));
    return true;
}

/** @brief 统计去畸变原始扫描的格质心，再按注册点顺序计算 3×3×3 邻域形状。 */
void IgGicpObservation::BeginFrame(const IgGicpCloud &undistorted, const IgGicpCloud &registration, float leafSizeM,
                                   double targetGridSizeM)
{
    sources_.clear();
    targets_.clear();
    pairs_.clear();
    diagnostics_     = {};
    targetGridSizeM_ = targetGridSizeM;
    sources_.reserve(registration.size());
    const float inverseLeafSize = 1.0f / leafSizeM;
    std::unordered_map<CellKey, ScanCell, CellKeyHash> cells;
    cells.reserve(registration.size());
    for (const auto &point : undistorted)
    {
        CellKey key{};
        if (!TrySourceKey(point.getVector3fMap(), inverseLeafSize, key)) continue;
        auto &cell = cells[key];
        cell.center_ += point.getVector3fMap().cast<double>();
        ++cell.cntPoints_;
    }
    for (auto &entry : cells) entry.second.center_ /= static_cast<double>(entry.second.cntPoints_);

    const double leafSizeSquared = static_cast<double>(leafSizeM) * leafSizeM;
    for (const auto &point : registration)
    {
        Source &source = sources_.emplace_back(Source{point.getVector3fMap().cast<double>(), std::nullopt});
        CellKey key{};
        if (!TrySourceKey(point.getVector3fMap(), inverseLeafSize, key))
        {
            ++diagnostics_.cntSourceInvalid_;
            continue;
        }

        std::array<Vector3d, 27> centroids;
        std::size_t cntCentroids = 0;
        for (std::int32_t x = -1; x <= 1; ++x)
        {
            for (std::int32_t y = -1; y <= 1; ++y)
            {
                for (std::int32_t z = -1; z <= 1; ++z)
                {
                    const auto found = cells.find({key[0] + x, key[1] + y, key[2] + z});
                    if (found != cells.end()) centroids[cntCentroids++] = found->second.center_;
                }
            }
        }
        if (cntCentroids < g_minSupport)
        {
            ++diagnostics_.cntSourceInsufficient_;
            continue;
        }

        // 先减邻格局部原点再求均值，两遍中心化避免用大坐标平方之差统计源形状。
        const Vector3d &origin = centroids.front();
        Vector3d mean          = Vector3d::Zero();
        for (std::size_t i = 0; i < cntCentroids; ++i) mean += centroids[i] - origin;
        mean /= static_cast<double>(cntCentroids);
        Matrix3d scatter = Matrix3d::Zero();
        for (std::size_t i = 0; i < cntCentroids; ++i)
        {
            const Vector3d offset = (centroids[i] - origin) - mean;
            scatter.noalias() += offset * offset.transpose();
        }
        scatter /= static_cast<double>(cntCentroids - 1);
        const double tolerance = ScatterTolerance(cntCentroids, std::max(leafSizeSquared, scatter.norm()));
        Matrix3d shape;
        if (BuildPlaneShape(scatter, tolerance, shape))
            source.shape_ = shape;
        else
            ++diagnostics_.cntSourceInvalid_;
    }
}

/** @brief 每次迭代重查首个有效格，第四次起应用几何门限；任一有效对应恰好产生三行。 */
bool IgGicpObservation::Evaluate(const Eigen::Isometry3d &worldFromImu, const Eigen::Isometry3d &imuFromLidar,
                                 bool estimateExtrinsics, const IgGicpGridQuery &query, int minRows, IgGicpRows &rows,
                                 bool collectPairs)
{
    rows = {};
    pairs_.clear();
    ++diagnostics_.cntCallbacks_;
    diagnostics_.cntTargetInsufficient_ = 0;
    diagnostics_.cntTargetInvalid_      = 0;
    diagnostics_.cntNumericRejected_    = 0;
    diagnostics_.cntGateRejected_       = 0;
    diagnostics_.cntCorrespondences_    = 0;
    if (!worldFromImu.matrix().allFinite() || !imuFromLidar.matrix().allFinite() || minRows <= 0) return false;

    IgGicpMatch match;
    Vector3d pointWorld;  // 访问器在本次查询内同步读取同一个点。
    std::vector<IgGicpBlock, Eigen::aligned_allocator<IgGicpBlock>> blocks;
    blocks.reserve(sources_.size());
    if (collectPairs) pairs_.reserve(sources_.size());
    const ig_lio_native::GridCandidateVisitor visit = [&](const ig_lio_native::GridCandidate &candidate) {
        if (candidate.count_ < g_minSupport)
        {
            ++diagnostics_.cntTargetInsufficient_;
            return false;
        }
        // 地图在本帧迭代内只读；缓存形状，绝不缓存对应或姿态相关的联合信息。
        const auto cached = targets_.try_emplace(candidate.cellKey_);
        if (cached.second)
        {
            Matrix3d shape;
            if (BuildIgGicpTargetShape(candidate, targetGridSizeM_, shape)) cached.first->second = shape;
        }
        if (!cached.first->second)
        {
            ++diagnostics_.cntTargetInvalid_;
            return false;
        }

        match.targetKey_     = candidate.cellKey_;
        match.centroidWorld_ = candidate.centroid_;
        match.shapeWorld_    = *cached.first->second;
        IgGicpBlock block;
        if (!LinearizeIgGicp(match, worldFromImu, imuFromLidar, estimateExtrinsics, block))
        {
            ++diagnostics_.cntNumericRejected_;
            return false;
        }
        if (diagnostics_.cntCallbacks_ >= 4 && block.squaredDistance_ > g_gateSquared)
        {
            ++diagnostics_.cntGateRejected_;
            return false;
        }
        blocks.push_back(block);
        // 使用本次查询点和实际命中格，索引顺序与观测块相同。
        if (collectPairs)
            pairs_.push_back({match.sourceIndex_, match.targetKey_, match.pointLidar_, match.centroidWorld_,
                              pointWorld - match.centroidWorld_, block.squaredDistance_});
        return true;
    };

    for (std::size_t i = 0; i < sources_.size(); ++i)
    {
        const auto &source = sources_[i];
        if (!source.shape_) continue;
        match.sourceIndex_ = i;
        match.pointLidar_  = source.point_;
        match.shapeLidar_  = *source.shape_;
        pointWorld         = worldFromImu * (imuFromLidar * source.point_);
        if (!query(pointWorld, visit)) ++diagnostics_.cntNumericRejected_;
    }

    diagnostics_.cntCorrespondences_ = blocks.size();
    const auto cntRows               = static_cast<Eigen::Index>(blocks.size()) * 3;
    if (cntRows < minRows)
    {
        pairs_.clear();
        return false;
    }
    rows.jacobian_.resize(cntRows, 12);
    rows.innovation_.resize(cntRows);
    rows.information_.resize(cntRows);
    for (std::size_t i = 0; i < blocks.size(); ++i)
    {
        const auto firstRow                    = static_cast<Eigen::Index>(i) * 3;
        const auto &block                      = blocks[i];
        rows.jacobian_.middleRows<3>(firstRow) = block.jacobian_;
        rows.innovation_.segment<3>(firstRow)  = block.innovation_;
        rows.information_.segment<3>(firstRow).setConstant(block.information_);
    }
    return true;
}

/** @brief 获取当前帧最近一次可用的诊断计数。 */
const IgGicpDiagnostics &IgGicpObservation::Diagnostics() const
{
    return diagnostics_;
}

/** @brief 返回最近一次有效且开启采集的回调对应，可按顺序与观测行配对。 */
const IgGicpPairs &IgGicpObservation::Pairs() const
{
    return pairs_;
}
}  // namespace pv_lio_plus::observation
