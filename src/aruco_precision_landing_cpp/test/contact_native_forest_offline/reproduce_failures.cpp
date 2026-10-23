// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "forest.hpp"
#include "equilibrated.hpp"
#include <iostream>
int main()
{
  namespace a=aruco_precision_landing_cpp::native_forest_offline;namespace f=aruco_precision_landing_cpp::incremental_halfspace_offline;namespace n=aruco_precision_landing_cpp::native_support_offline;
  try {
    a::Json input;std::cin>>input;bool all_reproduced=true,all_recovered=true;
    for(const auto & job:input) {
      const auto & x=job["spec"];f::Specification s;s.channel=job["axis"];s.first=x["first"];s.reference=x["reference"];s.offset=x["offset"];s.frequency=x["frequency"];s.radius=x["radius"];s.amplitude=x["amplitude"];s.harmonic=x["harmonic"];s.product_factor=x["product_factor"];s.scale=x["scale"].get<std::vector<double>>();
      a::History h;const auto & history=job["history"];
      for(std::size_t i=0;i<history["times"].size();++i) {h.push_back({history["times"][i],history["values"][i],history["errors"][i]});}
      f::FixedLeaf leaf(s,h,{static_cast<int>(s.scale.size()),job["extra_a"].get<std::vector<double>>(),job["extra_b"].get<std::vector<double>>()});
      const auto & p=leaf.problem();const auto hash=a::stored_matrix_sha256(p);if(hash!=job["expected_matrix_sha256"].get<std::string>()) {throw std::runtime_error("reproduction matrix SHA mismatch");}
      const bool phase=job["q"].is_null();const auto q=phase?std::vector<double>{}:job["q"].get<std::vector<double>>();const auto old=n::solve(p,q,phase);const auto retry=a::retry_equilibrated(p,q,phase);
      const bool reproduced=old.status==job["raw_failure"]["status"].get<int>() && !old.valid;
      a::Json resolution=nullptr;bool resolved=retry.mapped.valid;
      if(!phase && !resolved) {
        const auto feasibility=a::retry_equilibrated(p,{},true);
        if(feasibility.mapped.valid && feasibility.mapped.certified_bound>1e-10) {
          resolved=true;resolution={{"classification","CERTIFIED_EMPTY_BRANCH_NO_SUPPORT_OPTIMUM"},{"phase_lower",feasibility.mapped.certified_bound},{"phase_mapped_dual",feasibility.mapped.dual},{"row_scales",feasibility.row_scales}};
        }else {
          leaf.support(q);const auto precise=leaf.support_precise(q);const auto & b=precise.certificate;
          resolved=precise.stop==aruco_precision_landing_cpp::reoptimized_support_offline::Stop::kNumericOptimum;
          resolution={{"classification","PRECISE_BASIS"},{"resolved",resolved},{"stop",static_cast<int>(precise.stop)},{"pivots",precise.pivots},{"bound",b.bound},{"rows",std::vector<int>(b.rows.begin(),b.rows.begin()+b.size)},{"weights",std::vector<double>(b.weights.begin(),b.weights.begin()+b.size)},{"primal",precise.primal},{"total_s",precise.total_s}};
        }
      }
      all_reproduced&=reproduced;all_recovered&=resolved;
      std::cout<<a::Json{{"id",job["id"]},{"matrix_sha256",hash},{"columns",p.columns},{"rows",p.b.size()},{"phase",phase},{"q",q},
        {"original_failure_reproduced",reproduced},{"original_status",old.status},{"original_primal",old.primal},{"original_dual",old.dual},
        {"retry_status",retry.raw.status},{"retry_valid",retry.mapped.valid},{"retry_raw_primal",retry.raw.primal},{"retry_raw_dual",retry.raw.dual},
        {"row_scales",retry.row_scales},{"objective_scale",retry.objective_scale},{"mapped_dual",retry.mapped.dual},{"mapped_bound",retry.mapped.certified_bound},{"retry_whole_s",retry.whole_s},
        {"original_a",p.a},{"original_b",p.b},{"resolution",resolution},{"classified_or_recovered",resolved}}.dump()<<'\n';
    }
    std::cout<<a::Json{{"all_original_reproduced",all_reproduced},{"all_failures_classified_or_recovered",all_recovered}}.dump()<<'\n'<<std::flush;return all_reproduced && all_recovered?0:1;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 3;}
}
