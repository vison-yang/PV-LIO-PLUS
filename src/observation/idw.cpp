/** @file idw.cpp @brief 按同次线性化的法向方位密度更新点面信息。 */
#include "observation/idw.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "observation/weight_config.h"

namespace pv_lio_plus::observation
{
namespace
{
constexpr double g_pi         = 3.14159265358979323846;
constexpr double g_minDensity = 1e-6;

/** @brief 点面行在折半直方图中的两个相邻边界及插值位置。 */
struct BoundaryVote
{
    int leftBin_          = -1;  ///< 仰角达到上限的行不投票。
    double rightFraction_ = 0.0;
    double rawWeight_     = 0.0;
};

/** @brief 返回水平信息块的升序特征值，诊断溢出时记为 NaN。 */
Eigen::Vector2d HorizontalInformationSpectrum(const Eigen::Matrix2d& block)
{
    if (block.allFinite())
    {
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(block, Eigen::EigenvaluesOnly);
        if (solver.info() == Eigen::Success && solver.eigenvalues().allFinite())
            return solver.eigenvalues().cwiseMax(0.0);  // 半正定矩阵的小负特征值来自舍入。
    }
    return Eigen::Vector2d::Constant(std::numeric_limits<double>::quiet_NaN());
}
}  // namespace

/** @brief 用 m×12 点面行的世界系法向统计方位，仅在 m×1 逆方差结果全有效时提交。 */
bool ApplyIdwWeights(const Eigen::MatrixXd& jacobian, Eigen::MatrixXd& information, int bins, double maxElevationDeg,
                     IdwStats& stats)
{
    const Eigen::Index cntRows = jacobian.rows();
    if (!IsValidIdwConfig(bins, maxElevationDeg) || cntRows == 0 || jacobian.cols() != 12 ||
        information.rows() != cntRows || information.cols() != 1 || !jacobian.allFinite() || !information.allFinite() ||
        (information.array() <= 0.0).any())
        return false;

    const int halfBins        = bins / 2;
    const double binsPerRad   = halfBins / g_pi;
    const double maxElevation = maxElevationDeg * (g_pi / 180.0);
    const double sinElevation = std::sin(maxElevation);
    const double cosElevation = std::cos(maxElevation);
    std::vector<double> boundaryWeights(halfBins, 0.0);
    std::vector<BoundaryVote> votes(static_cast<std::size_t>(cntRows));
    IdwStats nextStats;

    // 世界系 XY 由 IMU 初始化确定，正反方向分别向对称箱投票，折半后每侧票量相同。
    for (Eigen::Index i = 0; i < cntRows; ++i)
    {
        double x       = jacobian(i, 0);
        double y       = jacobian(i, 1);
        const double z = std::abs(jacobian(i, 2));
        if (x == 0.0 && y == 0.0 && z == 0.0) return false;

        // 比较 |z|cos(上限) 与水平模长乘 sin(上限)，上限处的行不投票。
        if (z != 0.0 && z * cosElevation >= std::hypot(x * sinElevation, y * sinElevation)) continue;
        if (y < 0.0 || (y == 0.0 && x < 0.0))
        {
            x = -x;
            y = -y;
        }

        const double position = std::atan2(y, x) * binsPerRad;
        const int left        = static_cast<int>(position);
        auto& vote            = votes[static_cast<std::size_t>(i)];
        vote.leftBin_         = left % halfBins;
        vote.rightFraction_   = position - left;
        boundaryWeights[vote.leftBin_] += 1.0 - vote.rightFraction_;
        boundaryWeights[(vote.leftBin_ + 1) % halfBins] += vote.rightFraction_;
        ++nextStats.cntVoters_;
    }

    // 边界票量取倒数后按原分数插值，投票行的均值用于全体权重归一化。
    for (double& weight : boundaryWeights) weight = weight > g_minDensity ? 1.0 / weight : 0.0;
    double sumVoterWeights = 0.0;
    for (auto& vote : votes)
    {
        if (vote.leftBin_ < 0) continue;
        vote.rawWeight_ = (1.0 - vote.rightFraction_) * boundaryWeights[vote.leftBin_] +
                          vote.rightFraction_ * boundaryWeights[(vote.leftBin_ + 1) % halfBins];
        sumVoterWeights += vote.rawWeight_;
    }
    const double meanWeight = nextStats.cntVoters_ == 0 ? 1.0 : sumVoterWeights / nextStats.cntVoters_;
    if (!std::isfinite(meanWeight) || meanWeight <= 0.0) return false;

    // 高仰角行用归一化后的单位权重，水平信息谱使用同一批原始 XY 列。
    Eigen::VectorXd nextInformation(cntRows);
    Eigen::Matrix2d blockBefore = Eigen::Matrix2d::Zero();
    Eigen::Matrix2d blockAfter  = Eigen::Matrix2d::Zero();
    nextStats.minWeight_        = std::numeric_limits<double>::infinity();
    for (Eigen::Index i = 0; i < cntRows; ++i)
    {
        const auto& vote    = votes[static_cast<std::size_t>(i)];
        const double weight = vote.leftBin_ < 0 ? 1.0 : vote.rawWeight_ / meanWeight;
        nextInformation(i)  = information(i, 0) * weight;
        if (!std::isfinite(nextInformation(i)) || nextInformation(i) <= 0.0) return false;

        nextStats.minWeight_ = std::min(nextStats.minWeight_, weight);
        nextStats.maxWeight_ = std::max(nextStats.maxWeight_, weight);
        nextStats.sumWeights_ += weight;

        const Eigen::Vector2d horizontal = jacobian.block<1, 2>(i, 0).transpose();
        const Eigen::Vector2d before     = std::sqrt(information(i, 0)) * horizontal;
        const Eigen::Vector2d after      = std::sqrt(nextInformation(i)) * horizontal;
        blockBefore.noalias() += before * before.transpose();
        blockAfter.noalias() += after * after.transpose();
    }

    const Eigen::Vector2d spectrumBefore = HorizontalInformationSpectrum(blockBefore);
    const Eigen::Vector2d spectrumAfter  = HorizontalInformationSpectrum(blockAfter);
    nextStats.minInfoBefore_             = spectrumBefore.x();
    nextStats.maxInfoBefore_             = spectrumBefore.y();
    nextStats.minInfoAfter_              = spectrumAfter.x();
    nextStats.maxInfoAfter_              = spectrumAfter.y();
    information.col(0)                   = nextInformation;
    stats                                = nextStats;
    return true;
}
}  // namespace pv_lio_plus::observation
