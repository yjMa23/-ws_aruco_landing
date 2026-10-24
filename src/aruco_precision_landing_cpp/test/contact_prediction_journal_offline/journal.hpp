// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <nlohmann/json.hpp>
#include <cstddef>
#include <iosfwd>
#include <string>

namespace aruco_precision_landing_cpp::prediction_journal_offline
{
using Json=nlohmann::json;
constexpr std::size_t kMaxPayload=16*1024*1024;
/**
 * @brief 写出原JSONL或显式CPJCB001证明日志，不修改模型/时钟/控制状态。
 * @details 输入为原JSON解析或内部构造的UTF-8日志对象，含字符串record。
 * CBOR路径仅对拥有的记录副本按原dump语义将非有限数转null；轨迹仍原JSON。
 */
class Writer
{
public:
  /**
   * @brief 绑定调用者持有的流；framed=true时立即写8字节magic。
   * @param sparse_weights 默认false；true须framed，对显式upper/group实际权重作无损正零省略。
   * @throws runtime_error 写入失败；不隐藏已输出的原始前缀。
   */
  Writer(std::ostream & output,bool framed,bool sparse_weights=false);
  /**
   * @brief 保留完整记录并写出；默认JSON保持原dump及行尾。
   * @param record 日志副本，不是模型参数；framed域容器深度<=64、payload<=16MiB。
   * @param flush 是否等待本ostream flush完成，供原周期计时边界使用。
   * @throws invalid_argument 非对象/record/域错误；JSON异常或runtime_error 编码/IO失败。
   */
  void write(Json record,bool flush=false);
private:
  std::ostream & output_;
  bool framed_;
  bool sparse_weights_;
};
/** @brief 读取并校验固定magic；空/截断/坏magic或IO异常抛runtime_error，不补字节。 */
void read_magic(std::istream & input);
/**
 * @brief 读取一条有界日志，严格检查tag/类型/深度后恢复原canonical JSON行内容。
 * @param canonical 成功才替换；不含行尾，失败或干净EOF保持调用者旧值。
 * @return 有完整记录为true，干净EOF为false；不证明source或任务完整性。
 * @throws std::exception 截断/超界/坏tag/非法编码/类型/非有限/IO错误，不跳过数据。
 */
bool read_record(std::istream & input,std::string & canonical);
}
