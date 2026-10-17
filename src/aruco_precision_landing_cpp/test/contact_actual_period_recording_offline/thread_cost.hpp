// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cerrno>
#include <cstdint>
#include <sys/resource.h>
#include <time.h>
#include <system_error>
namespace aruco_precision_landing_cpp::actual_period_recording
{
/** @brief 同一Linux线程的CPU纳秒/上下文切换/缺页原始计数；不代替墙钟时限。 */
struct ThreadCost
{
  std::int64_t cpu_ns{};long voluntary{},involuntary{},minor_faults{},major_faults{};
};
/**
 * @brief 读取线程CPU和Linux rusage，保留原计数以区分计算与系统停顿。
 * @return 当前原始单线程累计量，无调度/时钟/物理状态修改。
 * @throws std::system_error 采样失败；禁止将未知成本默认为零。
 */
inline ThreadCost sample_thread_cost()
{
  timespec cpu{};rusage usage{};
  if(::clock_gettime(CLOCK_THREAD_CPUTIME_ID,&cpu)!=0 || ::getrusage(RUSAGE_THREAD,&usage)!=0){throw std::system_error(errno,std::generic_category(),"offline thread cost sample");}
  return {std::int64_t(cpu.tv_sec)*1000000000+cpu.tv_nsec,usage.ru_nvcsw,usage.ru_nivcsw,usage.ru_minflt,usage.ru_majflt};
}
}  // namespace aruco_precision_landing_cpp::actual_period_recording
