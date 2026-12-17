/** @file genz_observation_tests.cpp @brief GenZ 分类、混合信息与共享对角滤波更新的合成判据。 */
#include <gtest/gtest.h>
#include <omp.h>

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "observation/genz.h"
#include "observation/genz_pca.h"
#include "observation/idw.h"
#include "observation/update_guard.h"
#include "observation/weight_config.h"
#include "use-ikfom.hpp"

namespace
{
using namespace pv_lio_plus::observation;
using Eigen::Vector3d;

constexpr double g_scaleM = 0.4;
constexpr double g_sigmaM = 0.2;

/** @brief 五个平面邻点，首点与质心不同。 */
std::vector<Vector3d> PlanarNeighborhood()
{
    return {{0.125, 0.25, 0.5}, {0.5, 0.125, 0.5}, {0.25, 0.5, 0.5}, {-0.5, 0.25, 0.5}, {-0.25, -0.25, 0.5}};
}

/** @brief 覆盖无匹配、少邻点、五点平面及世界系旋转/平移。 */
TEST(GenzClassification, NeighborCountAndWorldFrameChange)
{
    GenzMatch match;
    match.sourceIndex_ = 17;
    match.pointLidar_  = Vector3d(3.0, -2.0, 1.0);
    auto neighbors     = PlanarNeighborhood();
    const std::vector<Vector3d> sparse(neighbors.begin(), neighbors.end() - 1);
    EXPECT_FALSE(ClassifyGenzMatch({}, 4.0, match));
    ASSERT_TRUE(ClassifyGenzMatch(sparse, 4.0, match));
    EXPECT_EQ(match.kind_, GenzMatchKind::Point);
    EXPECT_TRUE(match.normalWorld_.isZero());
    ASSERT_TRUE(ClassifyGenzMatch(neighbors, 4.0, match));
    EXPECT_EQ(match.kind_, GenzMatchKind::Plane);
    EXPECT_TRUE(match.targetWorld_.isApprox(neighbors.front()));
    EXPECT_NEAR(std::abs(match.normalWorld_.z()), 1.0, 1e-12);
    EXPECT_EQ(match.sourceIndex_, 17u);
    EXPECT_TRUE(match.pointLidar_.isApprox(Vector3d(3.0, -2.0, 1.0)));

    const Eigen::AngleAxisd rotate(0.73, Vector3d(1.0, -2.0, 3.0).normalized());
    for (auto& neighbor : neighbors) neighbor = rotate * neighbor + Vector3d(5.0, -7.0, 9.0);
    ASSERT_TRUE(ClassifyGenzMatch(neighbors, 4.0, match));
    EXPECT_EQ(match.kind_, GenzMatchKind::Plane);
    EXPECT_NEAR(std::abs(match.normalWorld_.dot(rotate * Vector3d::UnitZ())), 1.0, 1e-12);
}

/** @brief 核对零迹、近零迹、共线和近共线回退，以及平面度的两侧。 */
TEST(GenzClassification, RejectsAmbiguousNormalsAndUsesPlanarityRatio)
{
    GenzMatch match;
    const std::vector<Vector3d> duplicate(5, Vector3d::Ones());
    const std::vector<Vector3d> collinear{{0, 0, 0}, {0, 0, 0}, {0.25, 0, 0}, {-0.5, 0, 0}, {0.75, 0, 0}};
    auto nearlyCollinear       = collinear;
    nearlyCollinear.back().z() = 1e-8;
    auto smallPlane            = PlanarNeighborhood();
    for (auto& neighbor : smallPlane) neighbor *= 1e-8;
    const std::array<const std::vector<Vector3d>*, 4> degenerate{&duplicate, &collinear, &nearlyCollinear, &smallPlane};
    for (const auto* neighbors : degenerate)
    {
        ASSERT_TRUE(ClassifyGenzMatch(*neighbors, 4.0, match));
        EXPECT_EQ(match.kind_, GenzMatchKind::Point);
        EXPECT_TRUE(match.normalWorld_.isZero());
    }
    std::vector<Vector3d> axes{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 0.4}, {0, 0, -0.4}};
    ASSERT_TRUE(ClassifyGenzMatch(axes, 4.0, match));
    EXPECT_EQ(match.kind_, GenzMatchKind::Plane);
    axes[4].z() = 0.5;
    axes[5].z() = -0.5;
    ASSERT_TRUE(ClassifyGenzMatch(axes, 4.0, match));
    EXPECT_EQ(match.kind_, GenzMatchKind::Point);
}

/** @brief 分别触发非法邻点、协方差溢出、分解失败及非有限分解输出。 */
TEST(GenzClassification, RejectsInvalidCovarianceAndSpectrum)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    GenzMatch match;
    EXPECT_FALSE(ClassifyGenzMatch({Vector3d(nan, 0, 0)}, 4.0, match));
    auto neighbors       = PlanarNeighborhood();
    neighbors.back().z() = nan;
    EXPECT_FALSE(ClassifyGenzMatch(neighbors, 4.0, match));
    neighbors.back().z() = 1e200;
    EXPECT_FALSE(ClassifyGenzMatch(neighbors, 4.0, match));

    const Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();
    EXPECT_FALSE(detail::ClassifyGenzSpectrum(Eigen::NoConvergence, Vector3d(0.0, 1.0, 2.0), axes, 3.0, 1e-13, match));
    EXPECT_FALSE(detail::ClassifyGenzSpectrum(Eigen::Success, Vector3d(nan, 1.0, 2.0), axes, 3.0, 1e-13, match));
    auto invalidAxes  = axes;
    invalidAxes(2, 0) = nan;
    EXPECT_FALSE(detail::ClassifyGenzSpectrum(Eigen::Success, Vector3d(0.0, 1.0, 2.0), invalidAxes, 3.0, 1e-13, match));
}

/** @brief 构造两套非单位姿态，以同时激活四组扰动列。 */
state_ikfom ExampleState()
{
    state_ikfom state;
    state.pos          = Vector3d(0.3, -0.7, 1.2);
    state.rot          = Eigen::Quaterniond(Eigen::AngleAxisd(0.35, Vector3d(0.2, 0.7, -0.4).normalized()));
    state.offset_R_L_I = Eigen::Quaterniond(Eigen::AngleAxisd(-0.28, Vector3d(-0.4, 0.3, 0.8).normalized()));
    state.offset_T_L_I = Vector3d(0.12, -0.08, 0.04);
    return state;
}

/** @brief 一点面一点点，点点三轴误差不同以区分共同范数和逐分量加权。 */
GenzMatches ExamplePair()
{
    GenzMatches matches(2);
    matches[0].kind_        = GenzMatchKind::Plane;
    matches[0].pointLidar_  = Vector3d(0.42, -0.31, 2.1);
    matches[0].targetWorld_ = Vector3d(1.4, -1.6, 3.4);
    matches[0].normalWorld_ = Vector3d(-0.3, 0.5, 0.8).normalized();
    matches[1].pointLidar_  = Vector3d(-0.25, 0.37, 0.81);
    matches[1].targetWorld_ = Vector3d(0.4, -0.6, 2.0);
    return matches;
}

/** @brief 使用与生产入口相同的坐标约定装配观测行。 */
bool BuildAtState(const state_ikfom& state, const GenzMatches& matches, bool isEstimatingExtrinsics, double scaleM,
                  double sigmaM, GenzObservationRows& rows)
{
    Eigen::Isometry3d worldFromImu = Eigen::Isometry3d::Identity();
    worldFromImu.linear()          = state.rot.toRotationMatrix();
    worldFromImu.translation()     = state.pos;
    Eigen::Isometry3d imuFromLidar = Eigen::Isometry3d::Identity();
    imuFromLidar.linear()          = state.offset_R_L_I.toRotationMatrix();
    imuFromLidar.translation()     = state.offset_T_L_I;
    return BuildGenzObservation(matches, worldFromImu, imuFromLidar, isEstimatingExtrinsics, scaleM, sigmaM, rows);
}

/** @brief 独立使用流形状态四元数的点变换计算固定配对残差。 */
Eigen::Vector4d OracleResidual(const state_ikfom& state, const GenzMatches& matches)
{
    Eigen::Vector4d error;
    const auto displacement = [&state](const GenzMatch& match) -> Vector3d {
        return state.rot * (state.offset_R_L_I * match.pointLidar_ + state.offset_T_L_I) + state.pos -
               match.targetWorld_;
    };
    error(0)        = matches.front().normalWorld_.dot(displacement(matches.front()));
    error.tail<3>() = displacement(matches.back());
    return error;
}

/** @brief 用真实 boxplus 逐列中心差分，固定配对与法向。 */
Eigen::Matrix<double, 4, 12> OracleJacobian(const state_ikfom& state, const GenzMatches& matches)
{
    Eigen::Matrix<double, 4, 12> jacobian;
    constexpr double epsilon = 1e-6;
    for (int column = 0; column < 12; ++column)
    {
        Eigen::Matrix<double, state_ikfom::DOF, 1> delta = Eigen::Matrix<double, state_ikfom::DOF, 1>::Zero();
        delta(column)                                    = epsilon;
        state_ikfom plus                                 = state;
        state_ikfom minus                                = state;
        plus.boxplus(delta);
        minus.boxplus(delta, -1.0);
        jacobian.col(column) = (OracleResidual(plus, matches) - OracleResidual(minus, matches)) / (2.0 * epsilon);
    }
    return jacobian;
}

/** @brief 点面和点点的测量量为负残差，外参与状态共用正确列序。 */
TEST(GenzObservation, RightPerturbationAndExtrinsicSwitch)
{
    const auto state   = ExampleState();
    const auto matches = ExamplePair();
    GenzObservationRows enabled, disabled;
    ASSERT_TRUE(BuildAtState(state, matches, true, g_scaleM, g_sigmaM, enabled));
    ASSERT_TRUE(BuildAtState(state, matches, false, g_scaleM, g_sigmaM, disabled));
    ASSERT_EQ(enabled.jacobian_.rows(), 4);
    ASSERT_EQ(enabled.jacobian_.cols(), 12);
    const auto jacobian = OracleJacobian(state, matches);
    EXPECT_TRUE(enabled.jacobian_.isApprox(jacobian, 1e-8));
    EXPECT_TRUE(enabled.innovation_.isApprox(-OracleResidual(state, matches), 1e-12));
    EXPECT_TRUE(disabled.jacobian_.leftCols<6>().isApprox(jacobian.leftCols<6>(), 1e-8));
    EXPECT_TRUE(disabled.jacobian_.rightCols<6>().isZero(0.0));
    EXPECT_TRUE(disabled.innovation_.isApprox(enabled.innovation_, 1e-12));
    EXPECT_TRUE(disabled.information_.isApprox(enabled.information_, 1e-12));
}

/** @brief 直接用平方残差定义计算参考信息，与生产中的稳定比值实现独立。 */
double OracleInformation(double fraction, double squaredError, double scaleM, double sigmaM)
{
    return fraction * std::pow(scaleM * scaleM / (scaleM * scaleM + squaredError), 2) / (sigmaM * sigmaM);
}

/** @brief 验证按 1:1 匹配点计数、共同点权重、梯度和信息矩阵及二次型。 */
TEST(GenzObservation, MixedQuadraticAndMetricScales)
{
    const auto state            = ExampleState();
    const auto matches          = ExamplePair();
    const Eigen::Vector4d error = OracleResidual(state, matches);
    const auto jacobian         = OracleJacobian(state, matches);
    const double planeWeight    = OracleInformation(0.5, error(0) * error(0), g_scaleM, g_sigmaM);
    const double pointWeight    = OracleInformation(0.5, error.tail<3>().squaredNorm(), g_scaleM, g_sigmaM);
    GenzObservationRows rows;
    ASSERT_TRUE(BuildAtState(state, matches, true, g_scaleM, g_sigmaM, rows));
    ASSERT_EQ(rows.information_.rows(), 4);
    EXPECT_NEAR(rows.information_(0), planeWeight, 1e-12);
    EXPECT_TRUE(rows.information_.col(0).tail<3>().isConstant(pointWeight, 1e-12));
    const Eigen::Matrix<double, 12, 12> information =
        planeWeight * jacobian.row(0).transpose() * jacobian.row(0) +
        pointWeight * jacobian.bottomRows<3>().transpose() * jacobian.bottomRows<3>();
    const Eigen::Matrix<double, 12, 1> gradient = -planeWeight * jacobian.row(0).transpose() * error(0) -
                                                  pointWeight * jacobian.bottomRows<3>().transpose() * error.tail<3>();
    const auto weights = rows.information_.col(0).asDiagonal();
    EXPECT_TRUE((rows.jacobian_.transpose() * weights * rows.jacobian_).isApprox(information, 1e-8));
    EXPECT_TRUE((rows.jacobian_.transpose() * weights * rows.innovation_).isApprox(gradient, 1e-8));
    const auto delta               = Eigen::Matrix<double, 12, 1>::LinSpaced(-0.02, 0.03);
    const Eigen::Vector4d stacked  = rows.jacobian_ * delta - rows.innovation_;
    const Eigen::Vector4d expected = jacobian * delta + error;
    EXPECT_NEAR(stacked.dot(weights * stacked),
                planeWeight * std::pow(expected(0), 2) + pointWeight * expected.tail<3>().squaredNorm(), 1e-9);

    GenzObservationRows scaled;
    ASSERT_TRUE(BuildAtState(state, matches, true, g_scaleM, 2 * g_sigmaM, scaled));
    EXPECT_TRUE(scaled.information_.isApprox(0.25 * rows.information_, 1e-12));
    ASSERT_TRUE(BuildAtState(state, matches, true, 2 * g_scaleM, g_sigmaM, scaled));
    EXPECT_NEAR(scaled.information_(0), OracleInformation(0.5, error(0) * error(0), 2 * g_scaleM, g_sigmaM), 1e-12);
    EXPECT_NEAR(scaled.information_(1), OracleInformation(0.5, error.tail<3>().squaredNorm(), 2 * g_scaleM, g_sigmaM),
                1e-12);
    ASSERT_TRUE(BuildAtState(state, {matches.front()}, true, g_scaleM, g_sigmaM, scaled));
    ASSERT_EQ(scaled.information_.rows(), 1);
    EXPECT_NEAR(scaled.information_(0), 2 * planeWeight, 1e-12);
    ASSERT_TRUE(BuildAtState(state, {matches.back()}, true, g_scaleM, g_sigmaM, scaled));
    ASSERT_EQ(scaled.information_.rows(), 3);
    EXPECT_TRUE(scaled.information_.col(0).isConstant(2 * pointWeight, 1e-12));
}

/** @brief 世界系旋转保持信息标量，右扰动列中的平移按新坐标变换。 */
TEST(GenzObservation, NormalEquationsTransformWithWorldFrame)
{
    const auto state   = ExampleState();
    const auto matches = ExamplePair();
    const Eigen::Quaterniond rotation(Eigen::AngleAxisd(1.1, Vector3d(-0.5, 0.3, 0.7).normalized()));
    const Vector3d translation(2.0, 4.0, -3.0);
    auto rotatedState   = state;
    rotatedState.rot    = rotation * state.rot;
    rotatedState.pos    = rotation * Vector3d(state.pos) + translation;
    auto rotatedMatches = matches;
    for (auto& match : rotatedMatches)
    {
        match.targetWorld_ = rotation * match.targetWorld_ + translation;
        match.normalWorld_ = rotation * match.normalWorld_;
    }
    GenzObservationRows rows, rotated;
    ASSERT_TRUE(BuildAtState(state, matches, true, g_scaleM, g_sigmaM, rows));
    ASSERT_TRUE(BuildAtState(rotatedState, rotatedMatches, true, g_scaleM, g_sigmaM, rotated));
    EXPECT_TRUE(rotated.information_.isApprox(rows.information_, 1e-12));
    EXPECT_NEAR(rotated.innovation_(0), rows.innovation_(0), 1e-12);
    EXPECT_TRUE(rotated.innovation_.tail<3>().isApprox(rotation * rows.innovation_.tail<3>(), 1e-12));

    Eigen::Matrix<double, 12, 12> transform = Eigen::Matrix<double, 12, 12>::Identity();
    transform.block<3, 3>(0, 0)             = rotation.toRotationMatrix();
    const auto weightedTranspose            = rows.jacobian_.transpose() * rows.information_.col(0).asDiagonal();
    const auto rotatedWeightedTranspose     = rotated.jacobian_.transpose() * rotated.information_.col(0).asDiagonal();
    const Eigen::Matrix<double, 12, 12> expectedInformation =
        transform * (weightedTranspose * rows.jacobian_) * transform.transpose();
    const Eigen::Matrix<double, 12, 1> expectedGradient = transform * (weightedTranspose * rows.innovation_);
    EXPECT_TRUE((rotatedWeightedTranspose * rotated.jacobian_).isApprox(expectedInformation, 1e-11));
    EXPECT_TRUE((rotatedWeightedTranspose * rotated.innovation_).isApprox(expectedGradient, 1e-11));
}

/** @brief 通过真实滤波回调注入第二次迭代的失败原因。 */
enum class GenzFailure
{
    None,
    TooFewRows,
    NonfiniteInformation
};

/** @brief 记录 23 行输入和首次校正后进入第二次线性化的证据。 */
struct GenzGuardInput
{
    GenzMatches matches_            = GenzMatches(9);
    GenzFailure failure_            = GenzFailure::None;
    int cntCallbacks_               = 0;
    bool isRejected_                = false;
    bool hasIntermediateCorrection_ = false;
};

thread_local GenzGuardInput* g_guardInput = nullptr;

/** @brief 与节点用同一个行数门，失败后保持本帧拒绝。 */
void GenzGuardObservation(state_ikfom& state, esekfom::dyn_share_datastruct<double>& data)
{
    auto& input = *g_guardInput;
    ++input.cntCallbacks_;
    if (input.isRejected_)
    {
        data.valid = false;
        return;
    }
    double sigmaM = g_sigmaM;
    if (input.cntCallbacks_ == 2)
    {
        input.hasIntermediateCorrection_ = !state.pos.isZero(1e-8);
        if (input.failure_ == GenzFailure::TooFewRows) input.matches_.pop_back();
        if (input.failure_ == GenzFailure::NonfiniteInformation) sigmaM = 1e-160;
    }

    GenzObservationRows rows;
    data.valid = BuildAtState(state, input.matches_, true, g_scaleM, sigmaM, rows);
    if (data.valid)
    {
        data.h_x = std::move(rows.jacobian_);
        data.h   = std::move(rows.innovation_);
        data.R   = std::move(rows.information_);
    }
    input.isRejected_ = !ValidScalarRows(data, state_ikfom::DOF);
    data.valid        = !input.isRejected_;
}

/** @brief 真实滤波进入 23 行更新，少行或信息失效后恢复预测 x/P。 */
TEST(GenzObservationGuard, RollsBackAnIntermediateCorrection)
{
    using Filter = esekfom::esekf<state_ikfom, 12, input_ikfom>;
    const state_ikfom predicted;
    const Filter::cov predictedCov = Filter::cov::Identity();
    for (const auto failure : {GenzFailure::None, GenzFailure::TooFewRows, GenzFailure::NonfiniteInformation})
    {
        GenzGuardInput input;
        input.failure_ = failure;
        for (std::size_t i = 0; i < input.matches_.size(); ++i)
        {
            auto& match        = input.matches_[i];
            match.pointLidar_  = Vector3d(0.1 * i, -0.2 * (i % 3), 0.6 + 0.25 * (i % 2));
            match.targetWorld_ = match.pointLidar_ + Vector3d(0.04, 0.03, -0.05);
            if (i >= 7)
            {
                match.kind_        = GenzMatchKind::Plane;
                match.normalWorld_ = Vector3d::UnitZ();
            }
        }
        std::array<double, state_ikfom::DOF> limits;
        limits.fill(0.001);
        Filter filter(predicted, predictedCov);
        filter.init_dyn_share(get_f, df_dx, df_dw, GenzGuardObservation, 2, limits.data());
        g_guardInput           = &input;
        const bool isConverged = RunGuardedUpdate(filter, input.isRejected_,
                                                  [&filter]() { return filter.update_iterated_dyn_share_diagonal(); });
        g_guardInput           = nullptr;
        EXPECT_GT(input.cntCallbacks_, 1);
        EXPECT_TRUE(input.hasIntermediateCorrection_);
        Eigen::Matrix<double, state_ikfom::DOF, 1> stateDelta;
        filter.get_x().boxminus(stateDelta, predicted);
        if (failure == GenzFailure::None)
        {
            EXPECT_FALSE(input.isRejected_);
            EXPECT_FALSE(stateDelta.isZero(1e-8));
            EXPECT_FALSE(filter.get_P().isApprox(predictedCov, 1e-8));
        }
        else
        {
            EXPECT_FALSE(isConverged);
            EXPECT_TRUE(input.isRejected_);
            EXPECT_TRUE(stateDelta.isZero(1e-12));
            EXPECT_TRUE(filter.get_P().isApprox(predictedCov, 0.0));
        }
    }
}

using DiagonalTestFilter = esekfom::esekf<state_ikfom, 12, input_ikfom>;

/** @brief 为真实滤波器提供可控的单轴约束和线性化失效时序。 */
struct DiagonalTestInput
{
    int cntRows_;
    int cntValidCallbacks_;
    int cntCallbacks_ = 0;
    bool hasIntermediateCorrection_ = false;
};

DiagonalTestInput* g_diagonalInput = nullptr;

/** @brief 每一行观测位置 X，信息为 4 m⁻²，目标位置为 0.5 m。 */
void ObserveDiagonalTest(state_ikfom& state, esekfom::dyn_share_datastruct<double>& data)
{
    auto& input = *g_diagonalInput;
    input.hasIntermediateCorrection_ |= std::fabs(state.pos.x()) > 1e-8;
    data.valid = ++input.cntCallbacks_ <= input.cntValidCallbacks_;
    if (!data.valid) return;

    data.h_x = Eigen::MatrixXd::Zero(input.cntRows_, 12);
    data.h_x.col(0).setOnes();
    data.h = Eigen::VectorXd::Constant(input.cntRows_, 0.5 - state.pos.x());
    data.R = Eigen::VectorXd::Constant(input.cntRows_, 4.0);
}

/** @brief 没有后验的观测不能写图，即使已经产生中间状态。 */
TEST(DiagonalObservationUpdate, RestoresPredictionWhenNoPosteriorIsCommitted)
{
    for (int cntValidCallbacks : {0, 1})
    {
        const state_ikfom predicted;
        const auto predictedCov = DiagonalTestFilter::cov::Identity();
        DiagonalTestFilter filter(predicted, predictedCov);
        std::array<double, state_ikfom::DOF> limits;
        limits.fill(1e-6);
        filter.init_dyn_share(get_f, df_dx, df_dw, ObserveDiagonalTest, 1, limits.data());
        DiagonalTestInput input{24, cntValidCallbacks};
        g_diagonalInput = &input;
        bool hasPosterior = true;
        EXPECT_FALSE(filter.update_iterated_dyn_share_diagonal(&hasPosterior));
        g_diagonalInput = nullptr;

        EXPECT_EQ(input.cntCallbacks_, 2);
        EXPECT_EQ(input.hasIntermediateCorrection_, cntValidCallbacks == 1);
        EXPECT_FALSE(hasPosterior);
        Eigen::Matrix<double, state_ikfom::DOF, 1> stateDelta;
        filter.get_x().boxminus(stateDelta, predicted);
        EXPECT_TRUE(stateDelta.isZero(1e-12));
        EXPECT_TRUE(filter.get_P().isApprox(predictedCov, 0.0));
        bool isMapUpdated = false;
        CommitAcceptedMapUpdate(!hasPosterior, [&]() { isMapUpdated = true; });
        EXPECT_FALSE(isMapUpdated);
    }
}

/** @brief 使用一维闭式后验跨过旧少行分支，区分收敛和后验提交。 */
TEST(DiagonalObservationUpdate, SupportsPositiveRowCountsBelowStateDimension)
{
    for (int cntRows : {0, 1, 22, 23, 24})
    {
        DiagonalTestFilter filter(state_ikfom{}, DiagonalTestFilter::cov::Identity());
        std::array<double, state_ikfom::DOF> limits;
        limits.fill(1e-6);
        // 一轮迭代的大改变量不会标为收敛，但有观测时必须提交后验。
        filter.init_dyn_share(get_f, df_dx, df_dw, ObserveDiagonalTest, 0, limits.data());
        DiagonalTestInput input{cntRows, 1};
        g_diagonalInput = &input;
        bool hasPosterior = false;
        EXPECT_FALSE(filter.update_iterated_dyn_share_diagonal(&hasPosterior));
        g_diagonalInput = nullptr;

        EXPECT_EQ(hasPosterior, cntRows > 0);
        const double posteriorVariance = 1.0 / (1.0 + 4.0 * cntRows);
        EXPECT_NEAR(filter.get_x().pos.x(), 0.5 * (1.0 - posteriorVariance), 1e-12);
        EXPECT_NEAR(filter.get_P()(0, 0), posteriorVariance, 1e-12);
    }
}

/** @brief 用 18 个 X 向和 6 个 Y 向点面行，核对 IDW 进入真实滤波后的均值与协方差。 */
TEST(DiagonalObservationUpdate, AppliesIdwToInformationExactlyOnce)
{
    const auto observe = [](state_ikfom& state, esekfom::dyn_share_datastruct<double>& data) {
        data.h_x.setZero(24, 12);
        data.h_x.col(0).head(18).setOnes();
        data.h_x.col(1).tail(6).setOnes();
        data.h.resize(24);
        data.h.head(18).setConstant(0.5 - state.pos.x());
        data.h.tail(6).setConstant(-0.25 - state.pos.y());
        data.R.resize(24, 1);
        data.R.col(0).head(18).setConstant(2.0);
        data.R.col(0).tail(6).setConstant(4.0);

        IdwStats stats;
        data.valid = ApplyIdwWeights(data.h_x, data.R, 120, 30.0, stats) && ValidScalarRows(data, state_ikfom::DOF);
    };

    DiagonalTestFilter filter(state_ikfom{}, DiagonalTestFilter::cov::Identity());
    std::array<double, state_ikfom::DOF> limits;
    limits.fill(1e-6);
    filter.init_dyn_share(get_f, df_dx, df_dw, observe, 0, limits.data());
    bool hasPosterior = false;
    filter.update_iterated_dyn_share_diagonal(&hasPosterior);
    ASSERT_TRUE(hasPosterior);

    // 权重分别为 2/3 和 2，两轴观测信息分别为 24、48，单位先验各加 1。
    EXPECT_NEAR(filter.get_x().pos.x(), 12.0 / 25.0, 1e-12);
    EXPECT_NEAR(filter.get_x().pos.y(), -12.0 / 49.0, 1e-12);
    EXPECT_NEAR(filter.get_P()(0, 0), 1.0 / 25.0, 1e-12);
    EXPECT_NEAR(filter.get_P()(1, 1), 1.0 / 49.0, 1e-12);
    EXPECT_NEAR(filter.get_P()(2, 2), 1.0, 1e-12);
}

/** @brief 启动校验只允许 GenZ 和 ikdtree 默认权重配对。 */
TEST(GenzObservationConfig, BackendWeightAndNumericDomain)
{
    EXPECT_NO_THROW(ValidateObservationModelConfig("genz_hybrid", "ikdtree", "backend_default", 0.1, 0.1));
    EXPECT_NO_THROW(ValidateObservationModelConfig("backend_default", "ivox", "geman_mcclure", 0.0, 0.0));
    EXPECT_THROW(ValidateObservationModelConfig("typo", "ikdtree", "backend_default", 0.1, 0.1), std::invalid_argument);
    EXPECT_THROW(ValidateObservationModelConfig("genz_hybrid", "ikdtree", "geman_mcclure", 0.1, 0.1),
                 std::invalid_argument);
    for (const auto* backend : {"voxelmap", "voxelmap_plus", "ivox", "c3p_voxelmap", "octvox", "r_voxelmap", "hvox",
                                "i_octree", "ig_lio_plane", "bievr"})
        EXPECT_THROW(ValidateObservationModelConfig("genz_hybrid", backend, "backend_default", 0.1, 0.1),
                     std::invalid_argument);
    for (const double invalid :
         {0.0, -0.1, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        EXPECT_THROW(ValidateObservationModelConfig("genz_hybrid", "ikdtree", "backend_default", invalid, 0.1),
                     std::invalid_argument);
        EXPECT_THROW(ValidateObservationModelConfig("genz_hybrid", "ikdtree", "backend_default", 0.1, invalid),
                     std::invalid_argument);
    }
    EXPECT_THROW(ValidateObservationModelConfig("genz_hybrid", "ikdtree", "backend_default", 0.1, 1e-160),
                 std::invalid_argument);
}
}  // namespace
