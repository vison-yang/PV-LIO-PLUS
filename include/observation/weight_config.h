/** @file weight_config.h @brief 独立权重组件的启动配置约束。 */
#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace pv_lio_plus::observation
{
inline constexpr int g_defaultIdwBins               = 120;   ///< 整周默认分箱数。
inline constexpr double g_defaultIdwMaxElevationDeg = 30.0;  ///< 默认仰角绝对值上限，单位度。

/** @brief 检查整周分箱数量及仰角上限，供加载器和权重计算共同使用。 */
inline bool IsValidIdwConfig(int bins, double maxElevationDeg)
{
    return bins >= 4 && bins <= 360 && bins % 2 == 0 && std::isfinite(maxElevationDeg) && maxElevationDeg > 0.0 &&
           maxElevationDeg < 90.0;
}

/** @brief 只验证已开启组件的参数；禁止把未支持组合静默当作后端默认值。 */
inline void ValidateWeightConfig(const std::string &model, const std::string &backend, double scaleM,
                                 int idwBins               = g_defaultIdwBins,
                                 double idwMaxElevationDeg = g_defaultIdwMaxElevationDeg)
{
    if (model == "backend_default") return;
    if (model != "geman_mcclure" && model != "idw")
        throw std::invalid_argument("unknown observation/weight_model: " + model);
    if (backend != "ikdtree" && backend != "ivox" && backend != "i_octree" && backend != "ig_lio_plane")
        throw std::invalid_argument(model == "idw" ? "IDW requires ikdtree/ivox/i_octree/ig_lio_plane"
                                                   : "GM requires ikdtree/ivox/i_octree/ig_lio_plane");
    if (model == "geman_mcclure" && (!std::isfinite(scaleM) || scaleM <= 0.0))
        throw std::invalid_argument("observation/gm_scale_m must be positive and finite");
    if (model == "idw" && !IsValidIdwConfig(idwBins, idwMaxElevationDeg))
        throw std::invalid_argument(
            "observation/idw_bins must be even in [4, 360] and "
            "observation/idw_max_elevation_deg must be finite in (0, 90)");
}

/** @brief 检查观测与地图兼容性，自带信息模型的观测禁止叠加 GM 或 IDW。 */
inline void ValidateObservationModelConfig(const std::string &model, const std::string &backend,
                                           const std::string &weightModel, double scaleM, double sigmaM)
{
    if (model == "backend_default") return;
    if (model == "ig_lio_gicp_irls")
    {
        if (backend != "ig_lio_plane" || weightModel != "backend_default")
            throw std::invalid_argument("ig_lio_gicp_irls requires ig_lio_plane and observation/weight_model=backend_default");
        return;
    }
    if (model != "genz_hybrid") throw std::invalid_argument("unknown observation/model: " + model);
    if (backend != "ikdtree" || weightModel != "backend_default")
        throw std::invalid_argument("genz_hybrid requires ikdtree and observation/weight_model=backend_default");
    if (!std::isfinite(scaleM) || scaleM <= 0.0)
        throw std::invalid_argument("observation/genz_scale_m must be positive and finite");
    const double variance = sigmaM * sigmaM;
    if (sigmaM <= 0.0 || !std::isfinite(variance) || variance <= 0.0 || !std::isfinite(1.0 / variance))
        throw std::invalid_argument(
            "observation/genz_sigma_m must be positive with finite positive variance and information");
}

/** @brief 检查非负预热帧数、公共 float 降采样尺度和目标容差的米制尺度。 */
inline void ValidateIgGicpConfig(int preheatFrames, int maxIterations, double leafSizeM, double gridSizeM)
{
    if (preheatFrames < 0)
        throw std::invalid_argument("observation/ig_gicp_preheat_frames must be nonnegative");
    if (maxIterations < 0) throw std::invalid_argument("mapping/max_iteration must be nonnegative for GICP");
    if (!(leafSizeM > 0.0) || leafSizeM > std::numeric_limits<float>::max() ||
        !std::isfinite(1.0f / static_cast<float>(leafSizeM)))
        throw std::invalid_argument("GICP requires a positive mapping/down_sample_size with a finite float reciprocal");
    const double gridSizeM2 = gridSizeM * gridSizeM;
    if (!(gridSizeM > 0.0) || !std::isfinite(gridSizeM2) || gridSizeM2 <= 0.0)
        throw std::invalid_argument("GICP requires a positive mapping/ig_lio_resolution with a finite nonzero square");
}
}  // namespace pv_lio_plus::observation
