/** @file genz_pca.h @brief GenZ 局部协方差特征分解结果的分类。 */
#pragma once

#include <Eigen/Eigenvalues>

#include "observation/genz.h"

namespace pv_lio_plus::observation::detail
{
bool ClassifyGenzSpectrum(Eigen::ComputationInfo info, const Eigen::Vector3d& eigenvalues,
                          const Eigen::Matrix3d& eigenvectors, double trace, double epsilon, GenzMatch& match);
}  // namespace pv_lio_plus::observation::detail
