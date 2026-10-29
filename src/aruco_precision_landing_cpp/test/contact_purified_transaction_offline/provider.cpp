// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "provider.hpp"
namespace aruco_precision_landing_cpp::purified_transaction_offline
{
physical_interpolation_offline::Json transform(const row_cone_offline::Model & model,
  const std::vector<double> & q,demand_witness_offline::Upper & upper,row_cone_offline::Clock::time_point deadline)
{
  using Json=physical_interpolation_offline::Json;const auto start=row_cone_offline::Clock::now();const bool attempted=upper.oracle.admitted&&upper.full_backend_certificate;
  Json info={{"kind","CURRENT_NATIVE_PURIFICATION"},{"attempted",attempted},{"selected",false},{"model_id",model.id},{"revision",model.revision},{"kernel_s",nullptr}};
  if(attempted) {
    const auto & native=upper.raw.fallback.backend;const auto rows=model.problem.b.size();std::vector<double> mapped;const auto * dual=&native.dual;
    // 持久native没有稳定box行；只映射输入副本，原signed dual及冷路径保持原样。
    if(native.dual.size()!=rows&&upper.initial_rows<=upper.physical_rows&&upper.physical_rows+2*model.problem.columns==rows&&native.dual.size()==upper.physical_rows) {
      mapped.assign(rows,0.);for(std::size_t k=0;k<native.dual.size();++k) {mapped[k<upper.initial_rows?k:k+2*model.problem.columns]=native.dual[k];}dual=&mapped;
    }
    const auto result=positive_dual_offline::purify(model.problem,q,*dual,native.certified_bound,deadline);Json residual=Json::array();for(auto value:result.residual) {residual.push_back({value.lo,value.hi});}
    const bool selected=result.valid&&result.tight&&!result.rows.empty();info["selected"]=selected;info["valid"]=result.valid;info["tight"]=result.tight;info["reason"]=result.reason;info["rows"]=result.rows;info["weights"]=result.weights;info["residual"]=residual;info["upper"]=result.valid?Json(result.upper):Json(nullptr);info["native_bound"]=native.certified_bound;info["steps"]=result.steps;info["pivots"]=result.pivots;info["zero_steps"]=result.zero_steps;info["erased_weight_max"]=result.erased_weight_max;info["kernel_s"]=result.total_s;
    if(selected) {
      // 所有权重均由本次同P/q消元生成；Frame会再次在自己的当前P上认证，原raw/候选点不改。
      upper.oracle.weights.assign(model.problem.b.size()+2*model.problem.columns,0.);
      for(std::size_t k=0;k<result.rows.size();++k) {upper.oracle.weights.at(result.rows[k])=result.weights[k];}
    }
  }
  info["total_s"]=std::chrono::duration<double>(row_cone_offline::Clock::now()-start).count();return info;
}
}
