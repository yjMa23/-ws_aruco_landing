// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <chrono>
#include <ostream>

namespace aruco_precision_landing_cpp
{
#ifdef CONTACT_COMMON_RECORD_TERMINATION_PERIODS
inline constexpr bool kRecordCommonTerminationPeriods = true;
#else
inline constexpr bool kRecordCommonTerminationPeriods = false;
#endif

/** @brief 单个测试controller tick的原wall timer记录；仅新增显式once标志，无控制/plant引用。 */
struct ContactCommonPeriodRecord
{
  bool recorded{false};
  double elapsed_s{0.};

  /**
   * @brief 保存原CONTROL_PERIOD字段；once时重复出口返回第一次测量，不跨正常physical积分重测。
   * @param events 测试event输出流；写失败行为由原流配置决定。
   * @param start 原controller入口steady clock。
   * @param time_s absolute离线时刻，单位s。
   * @param before 原baseline入口状态。
   * @param after 原baseline更新后状态。
   * @param held 原缓存保持标签。
   * @param terminal 原terminal标签。
   * @param once 默认编译开关；OFF保持每次显式调用都写，ON每tick最多一次。
   * @return 实际elapsed秒。只写events与自身记录，不改变失败原因、owner或执行状态。
   */
  double emit(std::ostream & events, std::chrono::steady_clock::time_point start,
    double time_s, int before, int after, bool held, bool terminal,
    bool once = kRecordCommonTerminationPeriods)
  {
    if (once && recorded) {return elapsed_s;}
    elapsed_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    events << "{\"kind\":\"CONTROL_PERIOD\",\"time\":" << time_s << ",\"elapsed\":" << elapsed_s
      << ",\"legacy_before\":" << before << ",\"legacy_after\":" << after << ",\"held\":" << held
      << ",\"terminal\":" << terminal << "}\n";
    recorded=true;return elapsed_s;
  }
};
}  // namespace aruco_precision_landing_cpp
