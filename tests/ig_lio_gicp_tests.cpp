/** @file ig_lio_gicp_tests.cpp @brief iG-LIO GICP 原生格、白化和帧回滚的合成参照。 */
#include <gtest/gtest.h>

#include <Eigen/Cholesky>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "observation/ig_lio_gicp.h"
#include "observation/update_guard.h"
#include "observation/weight_config.h"
#include "use-ikfom.hpp"

namespace
{
namespace ig = pv_lio_plus::ig_lio_native;
using namespace pv_lio_plus::observation;
using Eigen::Isometry3d;
using Eigen::Matrix3d;
using Eigen::Vector3d;

/** @brief 六个可精确 float 表示的同格点，已知最小轴为 (1, 1, -1)。 */
std::vector<Vector3d> TiltedPlane(double origin)
{
    const auto center = Vector3d::Constant(origin + 0.5).eval();
    const Vector3d first(0.125, 0.0, 0.125), second(0.0, 0.125, 0.125), third(0.125, -0.125, 0.0);
    return {center + first, center - first, center + second, center - second, center + third, center - third};
}

/** @brief 构造指定质心的 z 常量网格点，全部偏移严格小于半格。 */
std::vector<Vector3d> HorizontalPlane(const Vector3d &center)
{
    const Vector3d first(0.125, 0.0, 0.0), second(0.0, 0.125, 0.0), third(0.125, -0.125, 0.0);
    return {center + first, center - first, center + second, center - second, center + third, center - third};
}

/** @brief 检查候选按原生 1/7/19/27 邻域读取、不触碰 LRU，并可在命中时停止。 */
TEST(IgGicpGridQuery, KeepsNativeOrderAndByValueStatistics)
{
    for (const int method : {1, 7, 19, 26})
    {
        ig::Config config;
        config.resolution_    = 1.0;
        config.searchMethod_  = method;
        config.gridMaxPoints_ = 5;
        ig::VoxelMap map(config);
        const auto points = TiltedPlane(0.0);
        const ig::CellKey base{0, 0, 0};
        ASSERT_TRUE(map.AddCloud({points.begin(), points.end() - 1}));
        ig::GridStats stats;
        ASSERT_TRUE(map.GetGridStats(base, stats));
        ASSERT_EQ(stats.count_, 5U);
        EXPECT_TRUE(map.VisitGridCandidates(Vector3d::Constant(0.5), [](const ig::GridCandidate &candidate) {
            Matrix3d shape;
            EXPECT_FALSE(BuildIgGicpTargetShape(candidate, 1.0, shape));
            return true;
        }));
        ASSERT_TRUE(map.AddCloud({points.back()}));
        ASSERT_TRUE(map.GetGridStats(base, stats));
        ASSERT_EQ(stats.count_, 6U);
        ASSERT_EQ(stats.retainedPointCount_, 5U);
        std::vector<ig::CellKey> expected{base};
        const std::array<ig::CellKey, 4> otherKeys{{{1, 0, 0}, {-1, 0, 0}, {1, 1, 0}, {1, 1, 1}}};
        for (std::size_t i = 0; i < otherKeys.size(); ++i)
        {
            const auto &key = otherKeys[i];
            map.AddCloud(HorizontalPlane(Vector3d(key[0] + 0.5, key[1] + 0.5, key[2] + 0.5)));
            if (method >= std::array<int, 4>{7, 7, 19, 26}[i]) expected.push_back(key);
        }

        const auto orderBefore = map.GridStatsSnapshot();
        std::vector<ig::CellKey> actual;
        ig::GridCandidate center{};
        EXPECT_TRUE(map.VisitGridCandidates(Vector3d::Constant(0.5), [&](ig::GridCandidate candidate) {
            actual.push_back(candidate.cellKey_);
            if (candidate.cellKey_ == base) center = candidate;
            return false;
        }));
        ASSERT_EQ(actual, expected);
        EXPECT_EQ(center.count_, stats.count_);
        EXPECT_TRUE(center.centroid_.isApprox(stats.centroid_, 0.0));
        double sumSquares = 0.0;
        for (const auto &point : points) sumSquares += point.squaredNorm();
        EXPECT_DOUBLE_EQ(center.squaredNormSum_, sumSquares);
        Matrix3d shape;
        EXPECT_TRUE(BuildIgGicpTargetShape(center, 1.0, shape));
        EXPECT_TRUE(map.VisitGridCandidates(Vector3d::Constant(0.5), [&](const ig::GridCandidate &candidate) {
            EXPECT_EQ(candidate.cellKey_, base);
            return true;
        }));
        const auto orderAfter = map.GridStatsSnapshot();
        ASSERT_EQ(orderAfter.size(), orderBefore.size());
        for (std::size_t i = 0; i < orderAfter.size(); ++i) EXPECT_EQ(orderAfter[i].cellKey_, orderBefore[i].cellKey_);

        if (method == 1)
        {
            EXPECT_TRUE(map.VisitGridCandidates(Vector3d(-1e-15, 0.5, 0.5), [&](const ig::GridCandidate &candidate) {
                EXPECT_EQ(candidate.cellKey_, otherKeys[1]);
                return true;
            }));
        }
        EXPECT_FALSE(map.VisitGridCandidates(Vector3d(std::numeric_limits<std::int32_t>::max(), 0.5, 0.5),
                                             [](const ig::GridCandidate &) { return false; }));
    }
}

/** @brief 原生矩在远原点应保守拒绝不可分离的谱；近原点允许相等的切向特征值。 */
TEST(IgGicpTargetShape, RequiresReliableSmallestAxis)
{
    const Vector3d normal   = Vector3d(1.0, 1.0, -1.0).normalized();
    const Matrix3d expected = Matrix3d::Identity() - 0.999 * normal * normal.transpose();
    for (const auto origin : {0.0, 32768.0, 1048576.0, 16777216.0})
    {
        ig::Config config;
        config.resolution_ = 1.0;
        ig::VoxelMap map(config);
        ASSERT_TRUE(map.AddCloud(TiltedPlane(origin)));
        Matrix3d shape;
        bool hasCandidate = false;
        bool isValid      = false;
        EXPECT_TRUE(map.VisitGridCandidates(Vector3d::Constant(origin + 0.5), [&](const ig::GridCandidate &candidate) {
            hasCandidate = true;
            isValid      = BuildIgGicpTargetShape(candidate, 1.0, shape);
            return true;
        }));
        ASSERT_TRUE(hasCandidate);
        EXPECT_EQ(isValid, origin <= 32768.0);
        if (isValid) EXPECT_TRUE(shape.isApprox(expected, 1e-9));
    }

    ig::GridCandidate candidate{{0, 0, 0}, 6, Vector3d::Zero(), Matrix3d::Zero(), 6.0};
    Matrix3d shape;
    EXPECT_FALSE(BuildIgGicpTargetShape(candidate, 1.0, shape));  // 重复点
    candidate.sampleCovariance_(0, 0) = 1.0;
    EXPECT_FALSE(BuildIgGicpTargetShape(candidate, 1.0, shape));  // 共线点
    candidate.sampleCovariance_.diagonal() << 1.0, 1.0, 2.0;
    EXPECT_FALSE(BuildIgGicpTargetShape(candidate, 1.0, shape));  // 最小谱重根
    candidate.sampleCovariance_(0, 0) = -0.1;
    EXPECT_FALSE(BuildIgGicpTargetShape(candidate, 1.0, shape));  // 明显负谱
    candidate.sampleCovariance_(0, 0) = 0.0;
    candidate.sampleCovariance_(0, 1) = 0.1;
    EXPECT_FALSE(BuildIgGicpTargetShape(candidate, 1.0, shape));  // 明显不对称
    candidate.sampleCovariance_(0, 1) = 0.0;
    candidate.sampleCovariance_(2, 2) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(BuildIgGicpTargetShape(candidate, 1.0, shape));
}

/** @brief 按真实状态顺序构造两个齐次变换。 */
std::array<Isometry3d, 2> PoseTransforms(const state_ikfom &state)
{
    std::array<Isometry3d, 2> pose{Isometry3d::Identity(), Isometry3d::Identity()};
    pose[0].linear()      = state.rot.toRotationMatrix();
    pose[0].translation() = state.pos;
    pose[1].linear()      = state.offset_R_L_I.toRotationMatrix();
    pose[1].translation() = state.offset_T_L_I;
    return pose;
}

/** @brief 用 IKFoM boxplus 中心差分求米制 Jacobian；每列只移动状态中的对应块。 */
Eigen::Matrix<double, 3, 12> OracleJacobian(const state_ikfom &state, const Vector3d &pointLidar)
{
    const auto transform = [&pointLidar](const state_ikfom &s) -> Vector3d {
        return s.rot * (s.offset_R_L_I * pointLidar + s.offset_T_L_I) + s.pos;
    };
    Eigen::Matrix<double, 3, 12> jacobian;
    for (Eigen::Index column = 0; column < jacobian.cols(); ++column)
    {
        constexpr double epsilon = 1e-6;
        auto delta               = Eigen::Matrix<double, state_ikfom::DOF, 1>::Zero().eval();
        delta(column)            = epsilon;
        state_ikfom plus = state, minus = state;
        plus.boxplus(delta);
        minus.boxplus(delta, -1.0);
        jacobian.col(column) = (transform(plus) - transform(minus)) / (2.0 * epsilon);
    }
    return jacobian;
}

/** @brief 白化和直接求逆给出同一梯度；大残差时作者曲率缺少 IRLS 保留的径向项。 */
TEST(IgGicpWhitening, MatchesBoxplusAndDirectInformation)
{
    state_ikfom state;
    state.rot          = Eigen::Quaterniond(Eigen::AngleAxisd(0.43, Vector3d(1.0, 2.0, 3.0).normalized()));
    state.pos          = Vector3d(1.0, 2.0, -0.4);
    state.offset_R_L_I = Eigen::Quaterniond(Eigen::AngleAxisd(-0.97, Vector3d(2.0, -1.0, 0.4).normalized()));
    state.offset_T_L_I = Vector3d(0.08, 0.15, -0.13);
    const auto pose    = PoseTransforms(state);
    IgGicpMatch match;
    match.pointLidar_ = Vector3d(0.8, -0.3, 1.2);
    match.shapeLidar_ << .6, .12, -.05, .12, .9, .19, -.05, .19, .4;
    match.shapeWorld_ << .72, .24, -.12, .24, .39, .15, -.12, .15, .86;
    const Matrix3d rotation = (state.rot * state.offset_R_L_I).toRotationMatrix();
    const Matrix3d joint =
        match.shapeWorld_ + rotation * match.shapeLidar_ * rotation.transpose() + 0.001 * Matrix3d::Identity();
    const Matrix3d information = joint.ldlt().solve(Matrix3d::Identity());
    const Vector3d world       = state.rot * (state.offset_R_L_I * match.pointLidar_ + state.offset_T_L_I) + state.pos;
    const Vector3d direction(0.31, -0.24, 0.17);
    const double directionNorm = std::sqrt(direction.dot(information * direction));
    for (const double norm : {0.0, 0.4, 9.99999, 10.00001, 20.0})
    {
        const Vector3d residual = (norm / directionNorm) * direction;
        match.centroidWorld_    = world - residual;
        for (const bool estimateExtrinsics : {false, true})
        {
            auto jacobian = OracleJacobian(state, match.pointLidar_);
            if (!estimateExtrinsics) jacobian.rightCols<6>().setZero();
            IgGicpBlock block;
            ASSERT_TRUE(LinearizeIgGicp(match, pose[0], pose[1], estimateExtrinsics, block));
            EXPECT_TRUE((block.jacobian_.leftCols<3>() * jacobian).isApprox(block.jacobian_, 1e-8));
            EXPECT_LT((block.jacobian_.leftCols<3>() * residual + block.innovation_).norm(), 1e-12);
            EXPECT_NEAR(block.squaredDistance_, norm * norm, 1e-11);
            const double weight = norm <= 10.0 ? 100.0 : 1000.0 / norm;
            EXPECT_NEAR(block.information_, weight, 1e-11);
            const auto expectedInformation = (weight * jacobian.transpose() * information * jacobian).eval();
            const auto expectedGradient    = (jacobian.transpose() * information * residual).eval();
            EXPECT_TRUE((block.information_ * block.jacobian_.transpose() * block.jacobian_)
                            .isApprox(expectedInformation, 1e-8));
            EXPECT_LT((block.information_ * block.jacobian_.transpose() * block.innovation_ + weight * expectedGradient)
                          .norm(),
                      1e-6);

            const double rhoSecond = norm <= 10.0 ? 0.0 : -5.0 / (norm * norm * norm);
            const auto author =
                (expectedInformation + 200.0 * rhoSecond * expectedGradient * expectedGradient.transpose()).eval();
            auto radial      = Eigen::Matrix<double, 12, 1>::Zero().eval();
            radial.head<3>() = residual;
            if (norm > 10.0)
            {
                EXPECT_NEAR(radial.dot(author * radial), 0.0, 1e-5);
                EXPECT_NEAR(radial.dot(expectedInformation * radial), weight * norm * norm, 1e-5);
                EXPECT_NEAR(radial.dot(weight * expectedGradient), weight * norm * norm, 1e-5);
            }
            else
            {
                EXPECT_TRUE(author.isApprox(expectedInformation, 0.0));
            }
        }
    }
}

/** @brief 拒绝不对称、奇异、近奇异和非有限输入，允许经 λ 正则的半正定输入。 */
TEST(IgGicpWhitening, RejectsInvalidJointCovariance)
{
    IgGicpMatch match;
    match.shapeWorld_.diagonal() << 1.0, 1.0, 0.0;
    const auto pose = Isometry3d::Identity();
    IgGicpBlock block;
    EXPECT_TRUE(LinearizeIgGicp(match, pose, pose, false, block));
    match.shapeLidar_(2, 2) = -0.001;
    EXPECT_FALSE(LinearizeIgGicp(match, pose, pose, false, block));
    match.shapeLidar_(2, 2) = std::nextafter(-0.001, 0.0);
    EXPECT_FALSE(LinearizeIgGicp(match, pose, pose, false, block));
    match.shapeLidar_.setZero();
    match.shapeLidar_(0, 1) = 0.01;
    EXPECT_FALSE(LinearizeIgGicp(match, pose, pose, false, block));
    match.shapeLidar_.setZero();
    match.centroidWorld_.x() = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(LinearizeIgGicp(match, pose, pose, false, block));
}

/** @brief 用生产数据类型填充测试的 LiDAR 系去畸变扫描。 */
pcl::PointXYZINormal CloudPoint(float x, float y, float z)
{
    pcl::PointXYZINormal point{};
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
}

/** @brief 多个点落在同格时仍只占一个支持；第四次重查可跳过先前的中心对应。 */
TEST(IgGicpFrame, CountsOccupiedCellsAndRerunsSearchWithFourthCallbackGate)
{
    IgGicpCloud raw, registration;
    for (const auto &xy :
         std::array<std::array<float, 2>, 5>{{{0.5f, 0.5f}, {-0.5f, 0.5f}, {1.5f, 0.5f}, {0.5f, -0.5f}, {0.5f, 1.5f}}})
        for (int i = 0; i < 3; ++i) raw.push_back(CloudPoint(xy[0], xy[1], 0.5f));
    registration.push_back(CloudPoint(0.5f, 0.5f, 0.5f));
    ig::Config config;
    config.resolution_ = 1.0;
    ig::VoxelMap map(config);
    auto center = HorizontalPlane(Vector3d(0.5, 0.5, 0.875));
    ASSERT_TRUE(map.AddCloud({center.begin(), center.end() - 1}));
    ASSERT_TRUE(map.AddCloud(HorizontalPlane(Vector3d(1.5, 0.5, 0.5))));
    std::size_t cntQueries      = 0;
    const IgGicpGridQuery query = [&](const Vector3d &point, const ig::GridCandidateVisitor &visit) {
        ++cntQueries;
        return map.VisitGridCandidates(point, visit);
    };
    IgGicpObservation observation;
    IgGicpRows rows;
    const auto pose = Isometry3d::Identity();
    observation.BeginFrame(raw, registration, 1.0f, 1.0);
    EXPECT_FALSE(observation.Evaluate(pose, pose, false, query, 3, rows, true));
    EXPECT_TRUE(observation.Pairs().empty());
    EXPECT_EQ(observation.Diagnostics().cntSourceInsufficient_, 1U);
    EXPECT_EQ(cntQueries, 0U);

    raw.push_back(CloudPoint(-0.5f, -0.5f, 0.5f));
    observation.BeginFrame(raw, registration, 1.0f, 1.0);
    ASSERT_TRUE(observation.Evaluate(pose, pose, false, query, 3, rows));
    EXPECT_TRUE(observation.Pairs().empty());
    EXPECT_EQ(observation.Diagnostics().cntTargetInsufficient_, 1U);
    EXPECT_NEAR(rows.innovation_.squaredNorm(), 1.0 / 2.001, 1e-12);
    ASSERT_TRUE(map.AddCloud({center.back()}));

    observation.BeginFrame(raw, registration, 1.0f, 1.0);
    for (int i = 0; i < 2; ++i)
    {
        ASSERT_TRUE(observation.Evaluate(pose, pose, false, query, 3, rows));
        EXPECT_NEAR(rows.innovation_.squaredNorm(), 0.375 * 0.375 / 0.003, 1e-10);
        EXPECT_EQ(observation.Diagnostics().cntGateRejected_, 0U);
    }
    const auto rowsWithoutPairs = rows;
    ASSERT_TRUE(observation.Evaluate(pose, pose, false, query, 3, rows, true));
    EXPECT_TRUE(rows.jacobian_.isApprox(rowsWithoutPairs.jacobian_, 0.0));
    EXPECT_TRUE(rows.innovation_.isApprox(rowsWithoutPairs.innovation_, 0.0));
    EXPECT_TRUE(rows.information_.isApprox(rowsWithoutPairs.information_, 0.0));
    ASSERT_EQ(observation.Pairs().size(), 1U);
    const ig::CellKey centerKey{0, 0, 0};
    EXPECT_EQ(observation.Pairs().front().sourceIndex_, 0U);
    EXPECT_EQ(observation.Pairs().front().targetKey_, centerKey);
    EXPECT_TRUE(observation.Pairs().front().pointLidar_.isApprox(Vector3d::Constant(0.5), 0.0));
    EXPECT_TRUE(observation.Pairs().front().centroidWorld_.isApprox(Vector3d(0.5, 0.5, 0.875), 0.0));
    EXPECT_TRUE(observation.Pairs().front().residualWorldM_.isApprox(Vector3d(0.0, 0.0, -0.375), 0.0));
    EXPECT_DOUBLE_EQ(observation.Pairs().front().squaredDistance_, rows.innovation_.squaredNorm());

    ASSERT_TRUE(observation.Evaluate(pose, pose, false, query, 3, rows, true));
    EXPECT_NEAR(rows.innovation_.squaredNorm(), 1.0 / 2.001, 1e-12);
    EXPECT_EQ(observation.Diagnostics().cntGateRejected_, 1U);
    EXPECT_EQ(cntQueries, 5U);
    ASSERT_EQ(observation.Pairs().size(), 1U);
    const ig::CellKey neighborKey{1, 0, 0};
    EXPECT_EQ(observation.Pairs().front().targetKey_, neighborKey);
    EXPECT_TRUE(observation.Pairs().front().residualWorldM_.isApprox(-Vector3d::UnitX(), 0.0));
    EXPECT_FALSE(observation.Evaluate(pose, pose, false, query, 4, rows, true));
    EXPECT_EQ(observation.Diagnostics().cntCorrespondences_, 1U);
    EXPECT_TRUE(observation.Pairs().empty());
}

/** @brief 在真实 IKFoM 的第二次线性化丢掉一个对应，其他观测仍走生产装配。 */
struct GuardRun
{
    IgGicpObservation observation_;
    const ig::VoxelMap *map_;
    int cntCallbacks_               = 0;
    bool shouldDrop_                = true;
    bool isRejected_                = false;
    bool hasIntermediateCorrection_ = false;
};

thread_local GuardRun *g_guardRun = nullptr;

/** @brief 复用生产行验证和粘性拒绝，让真实滤波器仍执行首轮校正。 */
void GuardedGicpCallback(state_ikfom &state, esekfom::dyn_share_datastruct<double> &data)
{
    auto &run = *g_guardRun;
    if (run.isRejected_)
    {
        data.valid = false;
        return;
    }
    if (++run.cntCallbacks_ == 2) run.hasIntermediateCorrection_ = !state.pos.isZero(1e-8);
    const auto pose = PoseTransforms(state);
    int cntPoints   = 0;
    IgGicpRows rows;
    data.valid = run.observation_.Evaluate(
        pose[0], pose[1], false,
        [&](const Vector3d &point, const ig::GridCandidateVisitor &visit) {
            ++cntPoints;
            if (run.shouldDrop_ && run.cntCallbacks_ == 2 && cntPoints == 8) return true;
            return run.map_->VisitGridCandidates(point, visit);
        },
        state_ikfom::DOF, rows);
    if (data.valid)
    {
        data.h_x = std::move(rows.jacobian_);
        data.h   = std::move(rows.innovation_);
        data.R   = std::move(rows.information_);
    }
    run.isRejected_ = !ValidScalarRows(data, state_ikfom::DOF);
    data.valid      = !run.isRejected_;
}

/** @brief 七对/八对跨行数门，后续少行恢复预测并跳过写入，下一帧可正常恢复。 */
TEST(IgGicpFrame, RollsBackOnSevenCorrespondencesAndRecoversNextFrame)
{
    ig::Config config;
    config.resolution_ = 1.0;
    ig::VoxelMap map(config);
    IgGicpCloud raw, registration;
    for (int x = -2; x <= 2; ++x)
    {
        for (int y = -2; y <= 2; ++y)
        {
            raw.push_back(CloudPoint(x + 0.5f, y + 0.5f, 0.5f));
            if (std::abs(x) <= 1 && std::abs(y) <= 1 && !(x == 1 && y == 1))
            {
                registration.push_back(raw.back());
                ASSERT_TRUE(map.AddCloud(HorizontalPlane(Vector3d(x + 0.5, y + 0.5, 0.625))));
            }
        }
    }
    ASSERT_EQ(registration.size(), 8U);
    GuardRun run;
    run.map_     = &map;
    using Filter = esekfom::esekf<state_ikfom, 12, input_ikfom>;
    const state_ikfom predicted;
    const Filter::cov predictionCov = Filter::cov::Identity();
    Filter filter(predicted, predictionCov);
    std::array<double, state_ikfom::DOF> limits;
    limits.fill(0.001);
    filter.init_dyn_share(get_f, df_dx, df_dw, GuardedGicpCallback, 4, limits.data());

    const auto update = [&]() {
        run.cntCallbacks_ = 0;
        run.observation_.BeginFrame(raw, registration, 1.0f, 1.0);
        g_guardRun             = &run;
        const bool isConverged = RunGuardedUpdate(filter, run.isRejected_,
                                                  [&filter]() { return filter.update_iterated_dyn_share_diagonal(); });
        g_guardRun             = nullptr;
        return isConverged;
    };
    const auto insert       = [&]() { ASSERT_TRUE(map.AddCloud(HorizontalPlane(Vector3d(5.5, 5.5, 5.5)))); };
    const auto originalSize = map.Size();
    EXPECT_FALSE(update());
    EXPECT_TRUE(run.hasIntermediateCorrection_);
    EXPECT_TRUE(run.isRejected_);
    EXPECT_EQ(run.observation_.Diagnostics().cntCorrespondences_, 7U);
    Eigen::Matrix<double, state_ikfom::DOF, 1> stateDelta;
    filter.get_x().boxminus(stateDelta, predicted);
    EXPECT_TRUE(stateDelta.isZero(1e-12));
    EXPECT_TRUE(filter.get_P().isApprox(predictionCov, 0.0));
    CommitAcceptedMapUpdate(run.isRejected_, insert);
    EXPECT_EQ(map.Size(), originalSize);

    run.shouldDrop_ = false;
    update();
    EXPECT_FALSE(run.isRejected_);
    EXPECT_EQ(run.observation_.Diagnostics().cntCorrespondences_, 8U);
    filter.get_x().boxminus(stateDelta, predicted);
    EXPECT_FALSE(stateDelta.isZero(1e-8));
    EXPECT_FALSE(filter.get_P().isApprox(predictionCov, 1e-8));
    CommitAcceptedMapUpdate(run.isRejected_, insert);
    EXPECT_EQ(map.Size(), originalSize + 1);
}

/** @brief GICP 仅支持原生 iG 地图和默认权重；验证预热及可表示的网格尺度。 */
TEST(IgGicpConfig, RequiresItsMapAndValidNumericDomain)
{
    EXPECT_NO_THROW(ValidateObservationModelConfig("ig_lio_gicp_irls", "ig_lio_plane", "backend_default", 0.0, 0.0));
    EXPECT_THROW(ValidateObservationModelConfig("ig_lio_gicp_irls", "ikdtree", "backend_default", 0.0, 0.0),
                 std::invalid_argument);
    EXPECT_THROW(ValidateObservationModelConfig("ig_lio_gicp_irls", "ig_lio_plane", "geman_mcclure", 0.1, 0.1),
                 std::invalid_argument);
    EXPECT_NO_THROW(ValidateIgGicpConfig(0, 4, 0.5, 0.5));
    EXPECT_THROW(ValidateIgGicpConfig(-1, 4, 0.5, 0.5), std::invalid_argument);
    EXPECT_THROW(ValidateIgGicpConfig(20, -1, 0.5, 0.5), std::invalid_argument);
    for (const double invalid :
         {0.0, -0.1, 1e-42, 1e40, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
        EXPECT_THROW(ValidateIgGicpConfig(20, 4, invalid, 0.5), std::invalid_argument);
    for (const double invalid : {0.0, -0.1, 1e-200, 1e200})
        EXPECT_THROW(ValidateIgGicpConfig(20, 4, 0.5, invalid), std::invalid_argument);
}
}  // namespace

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
