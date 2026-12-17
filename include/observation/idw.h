/** @file idw.h @brief 点面观测的方向逆密度权重。 */
#pragma once

#include <Eigen/Core>
#include <cstddef>

namespace pv_lio_plus::observation
{
/** @brief 单次线性化的投票、归一化权重及水平平移信息谱。 */
struct IdwStats
{
    std::size_t cntVoters_ = 0;  ///< 绝对仰角低于上限的行数。
    double minWeight_      = 0.0;
    double maxWeight_      = 0.0;
    double sumWeights_     = 0.0;  ///< 含未投票行，归一化后与观测行数一致。

    // 同组行加权前后的水平信息特征值，单位 m⁻²。不可表示时为 NaN。
    double minInfoBefore_ = 0.0;
    double maxInfoBefore_ = 0.0;
    double minInfoAfter_  = 0.0;
    double maxInfoAfter_  = 0.0;
};

bool ApplyIdwWeights(const Eigen::MatrixXd& jacobian, Eigen::MatrixXd& information, int bins, double maxElevationDeg,
                     IdwStats& stats);
}  // namespace pv_lio_plus::observation
