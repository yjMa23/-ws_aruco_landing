// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "envelope.hpp"
namespace aruco_precision_landing_cpp::demand_publication_offline
{
/** @brief 一个原模型owner的完整现场业务与所有失败前缀；日志拥有，非预测源资格。 */
struct Transaction
{
  bool complete{false};std::int64_t begin_ns{},finish_ns{};double begin_ms{},finish_ms{};int groups{},coefficients{},native_calls{},phases{},upper_calls{},lower_calls{};
  std::vector<Leaf> leaves;std::string journal;
};
/**
 * @brief 原owner冷准备→当前/未来需求发现→1088中本分区系数提案，全部CPJ/失败保留。
 * @param input 固定原当前P/spec/参考的白名单JSON，不消费旧点/λ/误差界。
 * @param assignment 原assigned/population绑定的本分区身份；准备成本在本owner时钟内。
 * @param core 全局准备前单调时钟；deadline完整事务绝对watchdog。
 * @param journal_path 默认空保留内存；显式新路径逐记录实际flush，已有文件拒绝，不覆盖证据。
 * @return 拥有原证明/计数/时钟；异常锁定complete=false，不重试、不改P或实际状态。
 * @throws runtime_error 目标文件已存在或输出失败；不得覆盖已有证据。
 * @note 仅离线，无GT或控制副作用；所有现场native及严格phase均实际计费。
 */
Transaction transact(const Json & input,const Json & assignment,p::d::Clock::time_point core,p::d::Clock::time_point deadline,const std::string & journal_path={});
}
