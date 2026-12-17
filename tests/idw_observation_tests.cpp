/** @file idw_observation_tests.cpp @brief IDW 点面信息权重与水平信息谱的合成判据。 */
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <initializer_list>
#include <limits>

#include "observation/idw.h"

namespace
{
using Eigen::MatrixXd;
using Eigen::Vector3d;
using pv_lio_plus::observation::ApplyIdwWeights;
using pv_lio_plus::observation::IdwStats;

constexpr double g_pi        = 3.14159265358979323846;
constexpr double g_tolerance = 1e-12;

/** @brief 组装标量点面行，后三组三列保持有限并具有非零值。 */
MatrixXd PointPlaneRows(std::initializer_list<Vector3d> normals)
{
    MatrixXd jacobian = MatrixXd::Constant(static_cast<Eigen::Index>(normals.size()), 12, 0.25);
    Eigen::Index i    = 0;
    for (const auto& normal : normals) jacobian.block<1, 3>(i++, 0) = normal.transpose();
    return jacobian;
}

/** @brief 非法输入和加权溢出均须保持调用者的逆方差及诊断原值。 */
void ExpectRejected(const MatrixXd& jacobian, MatrixXd information, int bins = 120, double maxElevationDeg = 30.0)
{
    const MatrixXd originalInformation = information;
    const IdwStats originalStats{3, 0.5, 1.5, 3.0, 10.0, 20.0, 12.0, 18.0};
    IdwStats stats = originalStats;
    EXPECT_FALSE(ApplyIdwWeights(jacobian, information, bins, maxElevationDeg, stats));
    ASSERT_EQ(information.rows(), originalInformation.rows());
    ASSERT_EQ(information.cols(), originalInformation.cols());
    if (information.size() > 0)
    {
        const auto bytes = static_cast<std::size_t>(information.size()) * sizeof(double);
        EXPECT_EQ(std::memcmp(information.data(), originalInformation.data(), bytes), 0);
    }
    EXPECT_EQ(stats.cntVoters_, originalStats.cntVoters_);
    EXPECT_EQ(stats.minWeight_, originalStats.minWeight_);
    EXPECT_EQ(stats.maxWeight_, originalStats.maxWeight_);
    EXPECT_EQ(stats.sumWeights_, originalStats.sumWeights_);
    EXPECT_EQ(stats.minInfoBefore_, originalStats.minInfoBefore_);
    EXPECT_EQ(stats.maxInfoBefore_, originalStats.maxInfoBefore_);
    EXPECT_EQ(stats.minInfoAfter_, originalStats.minInfoAfter_);
    EXPECT_EQ(stats.maxInfoAfter_, originalStats.maxInfoAfter_);
}

/** @brief 四对二的方向计数给出 3/4、3/2，非均匀基础信息逐行相乘。 */
TEST(IdwObservation, RebalancesWithoutReplacingBaseInformation)
{
    const auto x            = Vector3d::UnitX();
    const auto y            = Vector3d::UnitY();
    const MatrixXd jacobian = PointPlaneRows({x, x, -x, -x, y, -y});
    MatrixXd information(6, 1);
    information << 1.0, 3.0, 7.0, 9.0, 2.0, 4.0;
    IdwStats stats;
    ASSERT_TRUE(ApplyIdwWeights(jacobian, information, 120, 30.0, stats));

    Eigen::Matrix<double, 6, 1> expected;
    expected << 0.75, 2.25, 5.25, 6.75, 3.0, 6.0;
    EXPECT_TRUE(information.isApprox(expected, g_tolerance));
    EXPECT_EQ(stats.cntVoters_, 6u);
    EXPECT_NEAR(stats.minWeight_, 0.75, g_tolerance);
    EXPECT_NEAR(stats.maxWeight_, 1.5, g_tolerance);
    EXPECT_NEAR(stats.sumWeights_, 6.0, g_tolerance);
    EXPECT_NEAR(stats.minInfoBefore_, 6.0, g_tolerance);
    EXPECT_NEAR(stats.maxInfoBefore_, 20.0, g_tolerance);
    EXPECT_NEAR(stats.minInfoAfter_, 9.0, g_tolerance);
    EXPECT_NEAR(stats.maxInfoAfter_, 15.0, g_tolerance);
}

/** @brief 正交方向等量时，第二方向落在箱边界或双箱中点可产生不同权重。 */
TEST(IdwObservation, RespectsWholeCircleBinSpacing)
{
    const MatrixXd jacobian = PointPlaneRows({Vector3d::UnitX(), Vector3d::UnitY()});
    MatrixXd information    = MatrixXd::Ones(2, 1);
    IdwStats stats;
    for (const int bins : {4, 120, 360})
    {
        ASSERT_TRUE(ApplyIdwWeights(jacobian, information, bins, 30.0, stats));
        EXPECT_NEAR(information(0, 0), 1.0, g_tolerance);
        EXPECT_NEAR(information(1, 0), 1.0, g_tolerance);
    }

    information.setOnes();
    ASSERT_TRUE(ApplyIdwWeights(jacobian, information, 30, 30.0, stats));
    EXPECT_NEAR(information(0, 0), 2.0 / 3.0, g_tolerance);
    EXPECT_NEAR(information(1, 0), 4.0 / 3.0, g_tolerance);
    EXPECT_NEAR(stats.sumWeights_, 2.0, g_tolerance);
}

/** @brief 0°、180°、负四分之一箱宽及竖直法向的逐行闭式解。 */
TEST(IdwObservation, InterpolatesAcrossSeamAndPreservesSignSymmetry)
{
    const double angle = -g_pi / 240.0;
    const Vector3d nearSeam(std::cos(angle), std::sin(angle), 0.0);
    const MatrixXd jacobian = PointPlaneRows({Vector3d::UnitX(), -Vector3d::UnitX(), nearSeam, Vector3d::UnitZ()});
    MatrixXd information    = MatrixXd::Ones(4, 1);
    IdwStats stats;
    ASSERT_TRUE(ApplyIdwWeights(jacobian, information, 120, 30.0, stats));
    EXPECT_NEAR(information(0, 0), 6.0 / 11.0, g_tolerance);
    EXPECT_NEAR(information(1, 0), 6.0 / 11.0, g_tolerance);
    EXPECT_NEAR(information(2, 0), 21.0 / 11.0, g_tolerance);
    EXPECT_DOUBLE_EQ(information(3, 0), 1.0);
    EXPECT_EQ(stats.cntVoters_, 3u);
    EXPECT_NEAR(stats.sumWeights_, 4.0, g_tolerance);

    MatrixXd flippedJacobian = jacobian;
    flippedJacobian.row(0) *= -1.0;
    flippedJacobian.row(2) *= -1.0;
    MatrixXd flippedInformation = MatrixXd::Ones(4, 1);
    IdwStats flippedStats;
    ASSERT_TRUE(ApplyIdwWeights(flippedJacobian, flippedInformation, 120, 30.0, flippedStats));
    EXPECT_TRUE(flippedInformation.isApprox(information, g_tolerance));
    EXPECT_NEAR(flippedStats.minInfoBefore_, stats.minInfoBefore_, g_tolerance);
    EXPECT_NEAR(flippedStats.maxInfoBefore_, stats.maxInfoBefore_, g_tolerance);
    EXPECT_NEAR(flippedStats.minInfoAfter_, stats.minInfoAfter_, g_tolerance);
    EXPECT_NEAR(flippedStats.maxInfoAfter_, stats.maxInfoAfter_, g_tolerance);
}

/** @brief 共线的水平法向只有一个受支撑方向，倾斜高仰角行也计入信息谱。 */
TEST(IdwObservation, PreservesRankOneHorizontalSupport)
{
    const Vector3d direction(0.6, 0.8, 0.0);
    const Vector3d tilted(0.3, 0.4, std::sqrt(0.75));
    const MatrixXd jacobian = PointPlaneRows({direction, -direction, tilted, Vector3d::UnitZ()});
    MatrixXd information(4, 1);
    information << 3.0, 7.0, 8.0, 9.0;
    IdwStats stats;
    ASSERT_TRUE(ApplyIdwWeights(jacobian, information, 120, 30.0, stats));

    EXPECT_EQ(stats.cntVoters_, 2u);
    EXPECT_NEAR(stats.minInfoBefore_, 0.0, g_tolerance);
    EXPECT_NEAR(stats.minInfoAfter_, 0.0, g_tolerance);
    EXPECT_NEAR(stats.maxInfoBefore_, 12.0, g_tolerance);
    EXPECT_NEAR(stats.maxInfoAfter_, 12.0, g_tolerance);
}

/** @brief 重关联减少行数并交换优势方向时，重新按新的行顺序计算权重。 */
TEST(IdwObservation, RecomputesAfterCorrespondencesChange)
{
    const auto x         = Vector3d::UnitX();
    const auto y         = Vector3d::UnitY();
    MatrixXd jacobian    = PointPlaneRows({x, x, x, y});
    MatrixXd information = MatrixXd::Ones(4, 1);
    IdwStats stats;
    ASSERT_TRUE(ApplyIdwWeights(jacobian, information, 120, 30.0, stats));
    EXPECT_NEAR(information(0, 0), 2.0 / 3.0, g_tolerance);
    EXPECT_NEAR(information(3, 0), 2.0, g_tolerance);

    jacobian = PointPlaneRows({y, y, x});
    information.resize(3, 1);
    information << 20.0, 10.0, 10.0;
    ASSERT_TRUE(ApplyIdwWeights(jacobian, information, 120, 30.0, stats));
    EXPECT_NEAR(information(0, 0), 15.0, g_tolerance);
    EXPECT_NEAR(information(1, 0), 7.5, g_tolerance);
    EXPECT_NEAR(information(2, 0), 15.0, g_tolerance);
    EXPECT_EQ(stats.cntVoters_, 3u);
    EXPECT_NEAR(stats.sumWeights_, 3.0, g_tolerance);
}

/** @brief 严格仰角门限覆盖下侧、边界、上侧及符号翻转。 */
TEST(IdwObservation, ExcludesElevationAtOrAboveLimit)
{
    constexpr double zBelow = 0.4999;
    constexpr double zAbove = 0.5001;
    const Vector3d below(std::sqrt(1.0 - zBelow * zBelow), 0.0, zBelow);
    const Vector3d atLimit(std::sqrt(0.75), 0.0, 0.5);
    const Vector3d above(std::sqrt(1.0 - zAbove * zAbove), 0.0, zAbove);
    const MatrixXd jacobian = PointPlaneRows({Vector3d::UnitX(), -below, Vector3d::UnitY(), atLimit, -atLimit, above});
    MatrixXd information    = MatrixXd::Ones(6, 1);
    IdwStats stats;
    ASSERT_TRUE(ApplyIdwWeights(jacobian, information, 120, 30.0, stats));

    EXPECT_EQ(stats.cntVoters_, 3u);
    EXPECT_NEAR(information(0, 0), 0.75, g_tolerance);
    EXPECT_NEAR(information(1, 0), 0.75, g_tolerance);
    EXPECT_NEAR(information(2, 0), 1.5, g_tolerance);
    EXPECT_DOUBLE_EQ(information(3, 0), 1.0);
    EXPECT_DOUBLE_EQ(information(4, 0), 1.0);
    EXPECT_DOUBLE_EQ(information(5, 0), 1.0);
    EXPECT_NEAR(stats.sumWeights_, 6.0, g_tolerance);
}

/** @brief 全部法向达到仰角上限时，单位权重保留原信息和水平信息谱。 */
TEST(IdwObservation, KeepsBaseInformationWithNoVoters)
{
    const double z          = std::sqrt(0.75);
    const MatrixXd jacobian = PointPlaneRows({Vector3d::UnitZ(), Vector3d(0.5, 0.0, z), Vector3d(0.0, -0.5, -z)});
    MatrixXd information(3, 1);
    information << 11.0, 20.0, 52.0;
    IdwStats stats;
    ASSERT_TRUE(ApplyIdwWeights(jacobian, information, 120, 30.0, stats));
    EXPECT_DOUBLE_EQ(information(0, 0), 11.0);
    EXPECT_DOUBLE_EQ(information(1, 0), 20.0);
    EXPECT_DOUBLE_EQ(information(2, 0), 52.0);
    EXPECT_EQ(stats.cntVoters_, 0u);
    EXPECT_DOUBLE_EQ(stats.minWeight_, 1.0);
    EXPECT_DOUBLE_EQ(stats.maxWeight_, 1.0);
    EXPECT_DOUBLE_EQ(stats.sumWeights_, 3.0);
    EXPECT_NEAR(stats.minInfoBefore_, 5.0, g_tolerance);
    EXPECT_NEAR(stats.maxInfoBefore_, 13.0, g_tolerance);
    EXPECT_DOUBLE_EQ(stats.minInfoAfter_, stats.minInfoBefore_);
    EXPECT_DOUBLE_EQ(stats.maxInfoAfter_, stats.maxInfoBefore_);
}

/** @brief 两行共享一侧边界，另一侧小票量分别跨过取倒数的阈值。 */
TEST(IdwObservation, AppliesDensityFloorBeforeInterpolation)
{
    MatrixXd information = MatrixXd::Ones(2, 1);
    IdwStats stats;
    for (const double fraction : {0.5e-6, 2e-6})
    {
        const double angle = fraction * (g_pi / 2.0);
        const Vector3d normal(std::cos(angle), std::sin(angle), 0.0);
        const MatrixXd jacobian = PointPlaneRows({Vector3d::UnitX(), normal});
        information.setOnes();
        ASSERT_TRUE(ApplyIdwWeights(jacobian, information, 4, 30.0, stats));
        const double expectedFirstWeight = (fraction < 1e-6 ? 2.0 : 1.0) / (2.0 - fraction);
        EXPECT_NEAR(information(0, 0), expectedFirstWeight, g_tolerance);
        EXPECT_NEAR(information(1, 0), 2.0 - expectedFirstWeight, g_tolerance);
    }
}

/** @brief 拒绝空行、错误矩阵形状、零法向和非有限输入。 */
TEST(IdwObservation, RejectsInvalidRowsAndInformation)
{
    const MatrixXd jacobian    = PointPlaneRows({Vector3d::UnitX(), Vector3d::UnitY(), Vector3d::UnitZ()});
    const MatrixXd information = MatrixXd::Ones(3, 1);
    ExpectRejected(MatrixXd(0, 12), MatrixXd(0, 1));
    ExpectRejected(jacobian.leftCols(11), information);
    MatrixXd widerJacobian     = MatrixXd::Zero(3, 13);
    widerJacobian.leftCols(12) = jacobian;
    ExpectRejected(widerJacobian, information);
    ExpectRejected(jacobian, information.topRows(2));
    ExpectRejected(jacobian, information.transpose());

    const double infinity    = std::numeric_limits<double>::infinity();
    const double nan         = std::numeric_limits<double>::quiet_NaN();
    MatrixXd invalidJacobian = jacobian;
    invalidJacobian.block<1, 3>(2, 0).setZero();
    ExpectRejected(invalidJacobian, information);
    invalidJacobian(2, 0) = infinity;
    ExpectRejected(invalidJacobian, information);
    invalidJacobian       = jacobian;
    invalidJacobian(2, 8) = nan;
    ExpectRejected(invalidJacobian, information);
    for (const double invalidValue : {0.0, -1.0, infinity, nan})
    {
        MatrixXd invalidInformation = information;
        invalidInformation(2, 0)    = invalidValue;
        ExpectRejected(jacobian, invalidInformation);
    }
}

/** @brief 整周箱数必须为范围内偶数，仰角上限必须在 0° 到 90° 之间。 */
TEST(IdwObservation, RejectsInvalidConfiguration)
{
    const MatrixXd jacobian    = PointPlaneRows({Vector3d::UnitX()});
    const MatrixXd information = MatrixXd::Ones(1, 1);
    for (const int bins : {2, 5, 361, 362}) ExpectRejected(jacobian, information, bins);
    const double infinity = std::numeric_limits<double>::infinity();
    const double nan      = std::numeric_limits<double>::quiet_NaN();
    for (const double maxElevationDeg : {-1.0, 0.0, 90.0, 91.0, infinity, nan})
        ExpectRejected(jacobian, information, 120, maxElevationDeg);
}

/** @brief 加权导致逆方差溢出或下溢到零时，之前的行也须保持原值。 */
TEST(IdwObservation, RejectsUnrepresentableWeightedInformationAtomically)
{
    const auto x             = Vector3d::UnitX();
    const auto y             = Vector3d::UnitY();
    const MatrixXd fewerRows = PointPlaneRows({x, x, y});
    MatrixXd information     = MatrixXd::Ones(3, 1);
    information(2, 0)        = std::numeric_limits<double>::max();
    ExpectRejected(fewerRows, information);

    const double diagonal   = std::sqrt(0.5);
    const MatrixXd moreRows = PointPlaneRows({x, x, x, x, x, y, Vector3d(diagonal, diagonal, 0.0)});
    information             = MatrixXd::Ones(7, 1);
    information(4, 0)       = std::numeric_limits<double>::denorm_min();
    ExpectRejected(moreRows, information);
}

/** @brief 水平信息诊断溢出时，只标记对应信息谱缺失。 */
TEST(IdwObservation, KeepsObservationValidWhenOnlySpectrumOverflows)
{
    const auto x            = Vector3d::UnitX();
    const MatrixXd jacobian = PointPlaneRows({x, x, x, Vector3d::UnitY()});
    const double maxDouble  = std::numeric_limits<double>::max();
    MatrixXd information    = MatrixXd::Constant(4, 1, 0.4 * maxDouble);
    information(3, 0)       = 17.0;
    IdwStats stats;
    ASSERT_TRUE(ApplyIdwWeights(jacobian, information, 120, 30.0, stats));
    EXPECT_TRUE(information.allFinite());
    EXPECT_NEAR(information(0, 0) / maxDouble, 0.4 * (2.0 / 3.0), g_tolerance);
    EXPECT_NEAR(information(3, 0), 34.0, g_tolerance);
    EXPECT_TRUE(std::isnan(stats.minInfoBefore_));
    EXPECT_TRUE(std::isnan(stats.maxInfoBefore_));
    EXPECT_TRUE(std::isfinite(stats.minInfoAfter_));
    EXPECT_NEAR(stats.maxInfoAfter_ / maxDouble, 0.8, g_tolerance);
}
}  // namespace
