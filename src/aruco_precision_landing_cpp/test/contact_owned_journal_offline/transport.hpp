// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_prediction_journal_offline/journal.hpp"
namespace aruco_precision_landing_cpp::owned_journal_offline
{
using Json=nlohmann::json;
/**
 * @brief 仅重编码分区证明和控制记录；row_caps按JSON类型/binary64位合并连续run。
 * @param record 拥有的原记录，控制域须全部有限，cap数组有限非负且长度不超过2048。
 * @return CPJCB001对象：控制记录嵌入frame，cap事件无状态RLE，其余证据完整保留。
 * @throws invalid_argument 非法结构/cap/保留名字/非有限控制；无模型、GT、时钟或授权副作用。
 */
Json pack(Json record);
/**
 * @brief 从已验证CPJ对象逐位恢复原记录，检查完整run覆盖，不依赖上一帧或档案。
 * @param record 原CPJ对象；RLE总长<=2048，count正整数，cap有限非负，不能重复row_caps。
 * @return 原JSON对象；原物理时间、所有失败与数值类型/符号位保持，不授源或命令资格。
 * @throws invalid_argument 非法包/长度/类型/冲突/非有限控制，不补齐或跳过坏记录。
 */
Json unpack(Json record);
}
