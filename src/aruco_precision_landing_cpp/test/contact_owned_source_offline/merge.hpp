// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_persistent_forest_offline/persistent_axis.hpp"
namespace aruco_precision_landing_cpp::owned_source_offline
{
using Json=persistent_forest_offline::Json;
/**
 * @brief 合并同一轴全部独立owner的原并集p/v/a及J，按原Taylor公式重建共同参考。
 * @param parts 必须完整覆盖同一population、同一原时刻/样本的各分区；不能直接消费局部中心。
 * @param axis 原0..5通道；origin原秒制参考，不得混入其它帧或改变实际UAV状态。
 * @return 原单轴当前外盒/参考/retained清单，H0且不授源/控制资格。
 * @throws invalid_argument 非有限/错版/缺失重复/失败/非法排空证明；runtime_error 空全类或FP错误。
 */
Json merge_current(const Json & parts,int axis,double origin);
/**
 * @brief 对完整n/A/b的binary64值作不可歧义SHA256，只绑定实际矩阵，不替代证书。
 * @param problem 原完整稳定box增广P，n2/7、全部有限；不读档案最优或GT。
 * @return 64个小写十六进制字符；n/长度按LE uint64、A/b按LE IEEE754 binary64顺序。
 * @throws invalid_argument 非法形状/数值；runtime_error 不支持的数值格式或散列失败。
 */
std::string fingerprint(const native_support_offline::Problem & problem);
}
