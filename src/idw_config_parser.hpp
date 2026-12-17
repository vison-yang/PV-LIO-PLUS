/** @file idw_config_parser.hpp @brief IDW 的 ROS 原始参数类型校验。 */
#pragma once

#include <xmlrpcpp/XmlRpcValue.h>

namespace pv_lio_plus::detail
{
/** @brief 只接受 ROS 整数类型，防止小数被静默截断。 */
inline bool ParseIdwBins(const XmlRpc::XmlRpcValue& value, int& bins)
{
    if (value.getType() != XmlRpc::XmlRpcValue::TypeInt) return false;
    bins = static_cast<int>(value);
    return true;
}

/** @brief 接受 ROS 整数或浮点类型作为仰角，不接受字符串和布尔值。 */
inline bool ParseIdwMaxElevationDeg(const XmlRpc::XmlRpcValue& value, double& maxElevationDeg)
{
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt)
        maxElevationDeg = static_cast<int>(value);
    else if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble)
        maxElevationDeg = static_cast<double>(value);
    else
        return false;
    return true;
}
}  // namespace pv_lio_plus::detail
