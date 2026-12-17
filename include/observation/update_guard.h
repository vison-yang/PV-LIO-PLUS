/** @file update_guard.h @brief 校验标量观测行并在受保护帧失效时恢复预测。 */
#pragma once

#include <utility>

namespace pv_lio_plus::observation
{
/** @brief 按调用方门槛校验行数、雅可比尺寸和信息项数，要求各项有限且信息为正。 */
template <typename Measurement>
bool ValidScalarRows(const Measurement &data, int minRows)
{
    return data.valid && minRows > 0 && data.h.size() >= minRows && data.h_x.rows() == data.h.size() &&
           data.h_x.cols() == 12 && data.R.size() == data.h.size() && data.h_x.allFinite() && data.h.allFinite() &&
           data.R.allFinite() && (data.R.array() > 0.0).all();
}

/** @brief 帧首保存预测并复位拒绝标志，帧内拒绝或异常时恢复状态和协方差。 */
template <typename Filter, typename Update>
bool RunGuardedUpdate(Filter &filter, bool &isRejected, Update &&update)
{
    auto predictedState = filter.get_x();
    auto predictedCov   = filter.get_P();
    isRejected          = false;
    try
    {
        const bool isConverged = std::forward<Update>(update)();
        if (!isRejected) return isConverged;
    } catch (...)
    {
        filter.change_x(predictedState);
        filter.change_P(predictedCov);
        throw;
    }
    filter.change_x(predictedState);
    filter.change_P(predictedCov);
    return false;
}

/** @brief 拒绝的观测帧跳过插入和局部窗口移动。 */
template <typename UpdateMap>
void CommitAcceptedMapUpdate(bool isRejected, UpdateMap &&updateMap)
{
    if (!isRejected) std::forward<UpdateMap>(updateMap)();
}
}  // namespace pv_lio_plus::observation
