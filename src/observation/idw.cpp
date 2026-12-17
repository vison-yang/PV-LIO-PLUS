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

/** @brief 一行法向的投票位置。高仰角行不计票，仍占据原来的观测行。 */
struct BoundaryVote
{
    int leftBin_          = -1;
    int rightBin_         = -1;
    double rightFraction_ = 0.0;
    double rawWeight_     = 0.0;
};

/** @brief 把世界系法向折叠到半周，对相邻边界线性投票。零法向使整组失效。 */
bool AccumulateVotes(const Eigen::MatrixXd& jacobian, double maxElevationDeg, std::vector<double>& density,
                     std::vector<BoundaryVote>& votes)
{
    const int halfBins        = static_cast<int>(density.size());
    const double binsPerRad   = halfBins / g_pi;
    const double maxElevation = maxElevationDeg * (g_pi / 180.0);
    const double sinElevation = std::sin(maxElevation);
    const double cosElevation = std::cos(maxElevation);
    for (Eigen::Index i = 0; i < jacobian.rows(); ++i)
    {
        double x       = jacobian(i, 0);
        double y       = jacobian(i, 1);
        const double z = std::abs(jacobian(i, 2));
        if (x == 0.0 && y == 0.0 && z == 0.0) return false;

        // IMU 初始化时将重力对齐到世界系 −Z。比较法向投影，仰角等于上限时不投票。
        if (z != 0.0 && z * cosElevation >= std::hypot(x * sinElevation, y * sinElevation)) continue;

        // 平面的正反法向等价。折到同一半周，末箱的右边界与首箱相接。
        if (y < 0.0 || (y == 0.0 && x < 0.0))
        {
            x = -x;
            y = -y;
        }
        const double position = std::atan2(y, x) * binsPerRad;
        const int left        = static_cast<int>(position);
        auto& vote            = votes[static_cast<std::size_t>(i)];
        vote.leftBin_         = left % halfBins;
        vote.rightBin_        = (vote.leftBin_ + 1) % halfBins;
        vote.rightFraction_   = position - left;
        density[vote.leftBin_] += 1.0 - vote.rightFraction_;
        density[vote.rightBin_] += vote.rightFraction_;
    }
    return true;
}

/** @brief 先取边界密度的倒数，再按原投票位置插值，返回参与投票行的平均权重。 */
double InterpolateWeights(std::vector<double>& density, std::vector<BoundaryVote>& votes, std::size_t& cntVoters)
{
    for (double& value : density) value = value > g_minDensity ? 1.0 / value : 0.0;

    cntVoters  = 0;
    double sum = 0.0;
    for (auto& vote : votes)
    {
        if (vote.leftBin_ < 0) continue;
        vote.rawWeight_ =
            (1.0 - vote.rightFraction_) * density[vote.leftBin_] + vote.rightFraction_ * density[vote.rightBin_];
        sum += vote.rawWeight_;
        ++cntVoters;
    }
    return cntVoters == 0 ? 1.0 : sum / cntVoters;
}

/** @brief 同组点面行的 XY 平移信息谱，单位 m⁻²。仅诊断溢出时返回 NaN。 */
Eigen::Vector2d HorizontalInformationSpectrum(const Eigen::MatrixXd& jacobian,
                                              const Eigen::Ref<const Eigen::VectorXd>& information)
{
    // H 的前两列是世界系法向的水平分量。这里只计算观测信息，不含 IMU 先验。
    Eigen::Matrix2d block = Eigen::Matrix2d::Zero();
    for (Eigen::Index i = 0; i < jacobian.rows(); ++i)
    {
        const Eigen::Vector2d row = std::sqrt(information(i)) * jacobian.block<1, 2>(i, 0).transpose();
        block.noalias() += row * row.transpose();
    }
    if (block.allFinite())
    {
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(block, Eigen::EigenvaluesOnly);
        if (solver.info() == Eigen::Success && solver.eigenvalues().allFinite())
            return solver.eigenvalues().cwiseMax(0.0);  // 消除半正定矩阵舍入产生的微小负值。
    }
    return Eigen::Vector2d::Constant(std::numeric_limits<double>::quiet_NaN());
}
}  // namespace

/**
 * @brief 按本轮 m×12 点面行对 m×1 逆方差加权，失败时保留调用者的原信息和统计。
 * @note 每轮关联可能改变行数和顺序。权重仅乘入信息一次，残差及雅可比保持原值。
 */
bool ApplyIdwWeights(const Eigen::MatrixXd& jacobian, Eigen::MatrixXd& information, int bins, double maxElevationDeg,
                     IdwStats& stats)
{
    const Eigen::Index cntRows = jacobian.rows();
    if (!IsValidIdwConfig(bins, maxElevationDeg) || cntRows == 0 || jacobian.cols() != 12 ||
        information.rows() != cntRows || information.cols() != 1 || !jacobian.allFinite() || !information.allFinite() ||
        (information.array() <= 0.0).any())
        return false;

    // 每个边界与其对称边界的票量相同，偶数分箱只需保存半周。
    std::vector<double> density(bins / 2, 0.0);
    std::vector<BoundaryVote> votes(static_cast<std::size_t>(cntRows));
    if (!AccumulateVotes(jacobian, maxElevationDeg, density, votes)) return false;

    IdwStats nextStats;
    const double meanWeight = InterpolateWeights(density, votes, nextStats.cntVoters_);
    if (!std::isfinite(meanWeight) || meanWeight <= 0.0) return false;

    // 高仰角行补均值后再归一化，系数恰为 1。全为高仰角时也保留原信息。
    Eigen::VectorXd nextInformation(cntRows);
    nextStats.minWeight_ = std::numeric_limits<double>::infinity();
    for (Eigen::Index i = 0; i < cntRows; ++i)
    {
        const auto& vote    = votes[static_cast<std::size_t>(i)];
        const double weight = vote.leftBin_ < 0 ? 1.0 : vote.rawWeight_ / meanWeight;
        nextInformation(i)  = information(i, 0) * weight;
        if (!std::isfinite(nextInformation(i)) || nextInformation(i) <= 0.0) return false;

        nextStats.minWeight_ = std::min(nextStats.minWeight_, weight);
        nextStats.maxWeight_ = std::max(nextStats.maxWeight_, weight);
        nextStats.sumWeights_ += weight;
    }

    // 全部行通过后再提交，避免部分更新。诊断谱不参与观测拒绝判定。
    const auto before        = HorizontalInformationSpectrum(jacobian, information.col(0));
    const auto after         = HorizontalInformationSpectrum(jacobian, nextInformation);
    nextStats.minInfoBefore_ = before.x();
    nextStats.maxInfoBefore_ = before.y();
    nextStats.minInfoAfter_  = after.x();
    nextStats.maxInfoAfter_  = after.y();
    information.col(0)       = nextInformation;
    stats                    = nextStats;
    return true;
}
}  // namespace pv_lio_plus::observation
