// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_actual_period_recording_offline/thread_cost.hpp"
#include <chrono>
#include <functional>
#include <ostream>
#include <utility>

namespace aruco_precision_landing_cpp::observed_static_offline
{
/** @brief 保留原周期wall/CPU计量点，通过锁保护回调读取并行plant的首触历史；不供控制反馈。 */
class PeriodTiming
{
public:
  PeriodTiming(std::ostream & out,std::chrono::steady_clock::time_point begin,int cycle,
    double now,const bool & continuation,std::function<bool()> contacted)
  :out_(out),begin_(begin),cycle_(cycle),now_(now),continuation_(continuation),
    contacted_(std::move(contacted)),cost_(actual_period_recording::sample_thread_cost()){}
  ~PeriodTiming() noexcept(false)
  {
    out_<<cycle_<<','<<now_<<',';
    const auto end=std::chrono::steady_clock::now();
    const auto cost=actual_period_recording::sample_thread_cost();
    out_<<std::chrono::duration<double>(end-begin_).count()<<','<<continuation_<<','<<contacted_()
      <<','<<double(cost.cpu_ns-cost_.cpu_ns)*1e-9<<','<<cost.voluntary-cost_.voluntary
      <<','<<cost.involuntary-cost_.involuntary<<','<<cost.minor_faults-cost_.minor_faults
      <<','<<cost.major_faults-cost_.major_faults
      <<','<<std::chrono::duration<double>(std::chrono::steady_clock::now()-begin_).count()<<'\n';
  }
  PeriodTiming(const PeriodTiming &)=delete;
  PeriodTiming & operator=(const PeriodTiming &)=delete;
private:
  std::ostream & out_;std::chrono::steady_clock::time_point begin_;int cycle_;double now_;
  const bool & continuation_;std::function<bool()> contacted_;
  actual_period_recording::ThreadCost cost_;
};
}
