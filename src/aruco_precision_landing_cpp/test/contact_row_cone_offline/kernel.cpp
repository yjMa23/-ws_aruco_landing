// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "kernel.hpp"
#include "completion.hpp"
#include <algorithm>
#include <array>
#include <cfenv>
#include <set>
#include <stdexcept>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::row_cone_offline
{
namespace
{
void need(bool ok) {if(!ok) {throw std::runtime_error("ROW_CONE_INVALID");}}
void environment() {need(std::fegetround()==FE_TONEAREST&&(_mm_getcsr()&0xe040)==0);}
void within(Clock::time_point deadline) {if(Clock::now()>=deadline) {throw std::runtime_error("DEADLINE");}}
void finite(const std::vector<double> & a) {for(double v:a) {need(std::isfinite(v));}}
double coefficient(const Problem & p,int row,int k)
{const int m=p.b.size();return row<m?p.a[row*p.columns+k]:((row-m)/2==k?((row-m)%2?-1.:1.):0.);}
double rhs(const Problem & p,int row) {return row<static_cast<int>(p.b.size())?p.b[row]:1.;}
double score(const Problem & p,const Query & q,const std::vector<int> & rows,const std::vector<double> & weights)
{
  // solve已核验n为2/7且q同维，只用前n槽并保持逐列/绝对值的原累加次序。
  double value=q.constant.midpoint();std::array<double,7> r;std::copy(q.q.begin(),q.q.end(),r.begin());
  for(std::size_t j=0;j<rows.size();++j) {value+=weights[j]*rhs(p,rows[j]);for(int k=0;k<p.columns;++k) {r[k]-=weights[j]*coefficient(p,rows[j],k);}}
  for(int k=0;k<p.columns;++k) {value+=std::abs(r[k]);}return value;
}
Proof certify(const Problem & p,const Query & q,int family,const std::vector<int> & rows,const std::vector<double> & weights)
{
  Proof out;out.leaf=q.leaf;out.family=family;out.rows=rows;out.weights=weights;Interval sum=q.constant;
  for(double v:q.q) {out.residual.emplace_back(v);}
  for(std::size_t j=0;j<rows.size();++j) {need(std::isfinite(weights[j])&&weights[j]>=0.);if(weights[j]==0.) {continue;}
    sum=sum+Interval(weights[j])*Interval(rhs(p,rows[j]));for(int k=0;k<p.columns;++k) {out.residual[k]=out.residual[k]-Interval(weights[j])*Interval(coefficient(p,rows[j],k));}}
  for(auto v:out.residual) {sum=sum+Interval(v.magnitude());}out.upper=sum.hi;return out;
}
}
void Frame::synchronize(std::uint64_t generation,double observed,double now,double valid_until,const std::vector<Model> & models,
  std::shared_ptr<const std::vector<Model>> owned_models)
{
  valid_=false;need(generation>generation_);generation_=generation;environment();
  need(std::isfinite(observed)&&std::isfinite(now)&&std::isfinite(valid_until)&&observed>observed_&&now>=last_&&observed<=now&&now-observed<=.05&&now<=valid_until);
  need(!owned_models||(owned_models.get()==&models&&owned_models.use_count()>0));
  observed_=observed;last_=now;valid_until_=valid_until;models_.clear();owned_models_.reset();families_.clear();factors_.clear();points_.clear();last_group_=-1;
  need(!models.empty()&&models.size()<=4096);std::set<int> ids;
  for(const auto & m:models) {const auto & p=m.problem;need(m.id>=0&&m.axis>=0&&m.axis<6&&ids.insert(m.id).second&&(p.columns==2||p.columns==7)&&p.b.size()<=2048&&p.a.size()==p.b.size()*p.columns);finite(p.a);finite(p.b);}
  if(owned_models) {owned_models_=std::move(owned_models);}else {models_=models;}points_.resize(models.size());valid_=true;
}
int Frame::family(int axis,int columns,int rows,const std::vector<int> & ids,int group,int leaf)
{
  if(ids.empty()||ids.size()>static_cast<std::size_t>(columns)) {return -1;}int count=0;
  for(std::size_t i=0;i<families_.size();++i) {const auto & f=families_[i];if(f.axis==axis) {++count;}
    if(f.axis==axis&&f.columns==columns&&f.rows==rows&&f.ids==ids) {return static_cast<int>(i);}}
  need(count<256);const int id=families_.size();families_.push_back({axis,columns,rows,group,leaf,ids});factors_.emplace_back();return id;
}
bool Frame::trial(int id,const Model & model,const Query & q,bool complete_signed,Clock::time_point deadline,
  Result & out,std::vector<double> & candidate,Expansion & expanded,const std::vector<int> * & rows,
  const std::vector<double> * & weights,bool & negative)
{
  within(deadline);const auto & f=families_[id];const auto & p=model.problem;const int n=p.columns;auto & cache=factors_[id];auto it=cache.find(q.leaf);
  if(it==cache.end()) {Factor factor;const int k=f.ids.size();Eigen::MatrixXd matrix(n,k);
    for(int j=0;j<k;++j) {for(int r=0;r<n;++r) {matrix(r,j)=coefficient(p,f.ids[j],r);}}
    Eigen::HouseholderQR<Eigen::MatrixXd> qr(matrix);factor.r=qr.matrixQR().topLeftCorner(k,k).template triangularView<Eigen::Upper>();
    factor.q=qr.householderQ()*Eigen::MatrixXd::Identity(n,k);factor.usable=factor.r.allFinite()&&factor.q.allFinite();
    for(int j=0;j<k;++j) {factor.usable=factor.usable&&factor.r(j,j)!=0.;}
    it=cache.emplace(q.leaf,std::move(factor)).first;++out.factorizations;
  }
  ++out.trials;auto & factor=it->second;if(!factor.usable) {++out.numeric_rejections;return false;}
  Eigen::Map<const Eigen::VectorXd> direction(q.q.data(),n);Eigen::VectorXd lambda=factor.r.triangularView<Eigen::Upper>().solve(factor.q.transpose()*direction);
  if(!lambda.allFinite()) {++out.numeric_rejections;return false;}negative=lambda.minCoeff()<0.;
  if(negative&&!complete_signed) {++out.negative_rejections;return false;}
  candidate.assign(lambda.data(),lambda.data()+lambda.size());rows=&f.ids;weights=&candidate;
  if(negative) {++out.completed_trials;
    if(!factor.completion_ready) {for(int row:f.ids) {within(deadline);factor.opposites.push_back(opposite_rows(p,row));}factor.completion_ready=true;++out.completion_preparations;}
    expand_rows(f.ids,candidate,factor.opposites,expanded);if(!expanded.valid) {++out.completion_rejections;return false;}
    rows=&expanded.rows;weights=&expanded.weights;
  }
  return true;
}
Result Frame::solve(int group,const std::vector<Query> & queries,const std::function<Oracle(int)> & oracle,double now,Clock::time_point deadline,
  const std::function<std::vector<Interval>(int)> & lower,bool deferred,bool initial_lower,bool complete_signed)
{
  const auto start=Clock::now();
  try {
    environment();within(deadline);need(valid_&&group==last_group_+1&&std::isfinite(now)&&now>=last_&&now-observed_<=.05&&now<=valid_until_);last_=now;last_group_=group;need(!queries.empty());need(!initial_lower||lower);
    const auto & models=owned_models_?*owned_models_:models_;
    std::set<int> ids;for(const auto & q:queries) {need(q.leaf>=0&&q.leaf<static_cast<int>(models.size())&&ids.insert(q.leaf).second);const auto & m=models[q.leaf];need(q.revision==m.revision&&q.q.size()==static_cast<std::size_t>(m.problem.columns));finite(q.q);}
    std::vector<Query> sorted=queries;std::sort(sorted.begin(),sorted.end(),[&](const Query & a,const Query & b){return models[a.leaf].id<models[b.leaf].id;});
    const auto & first=models[sorted.front().leaf];const int n=first.problem.columns,m=first.problem.b.size();
    for(const auto & q:sorted) {const auto & model=models[q.leaf];need(model.axis==first.axis&&model.problem.columns==n&&model.problem.b.size()==static_cast<std::size_t>(m));}
    std::vector<double> candidate;candidate.reserve(n);Expansion expanded;expanded.rows.reserve(21);expanded.weights.reserve(21);
    if(m>=2) {family(first.axis,n,m,{m-2},-1,-1);family(first.axis,n,m,{m-1},-1,-1);}
    struct CachedQuery
    {
      std::size_t families{},points{};int eligible{},family{-1},lower_group{-1},lower_leaf{-1};
      double score{},lower{-std::numeric_limits<double>::infinity()};std::vector<int> rows;std::vector<double> weights,signed_weights;
    };
    Result out;std::vector<bool> visited(sorted.size(),false),requested(sorted.size(),false);std::map<int,Proof> direct;std::vector<CachedQuery> cached(sorted.size());
    for(std::size_t i=0;i<sorted.size();++i) {const auto & q=sorted[i];const auto & p=models[q.leaf].problem;
      out.proofs.push_back(certify(p,q,-1,{},{}));++out.proof_certifications;cached[i].score=score(p,q,{},{});}
    auto refresh=[&](int active=-1) {
        out.lower=-std::numeric_limits<double>::infinity();out.lower_group=-1;out.lower_leaf=-1;
        for(std::size_t index=0;index<sorted.size();++index) {
          within(deadline);const auto & q=sorted[index];const auto & p=models[q.leaf].problem;
          // 同一组拥有不可变P/q/c，旧族前缀结果逐位相同；保留数值赢家而非当前证明的score。
          auto & saved=cached[index];out.trial_reuses+=saved.eligible;out.point_reuses+=saved.points;bool changed=false;
          if(!deferred||static_cast<int>(index)==active) {
          for(std::size_t id=saved.families;id<families_.size();++id) {const auto & f=families_[id];if(f.axis!=first.axis||f.columns!=n||f.rows!=m) {continue;}
            ++saved.eligible;
            const std::vector<int> * rows=nullptr;const std::vector<double> * weights=nullptr;bool negative=false;
            if(!trial(id,models[q.leaf],q,complete_signed,deadline,out,candidate,expanded,rows,weights,negative)) {continue;}
            const double value=score(p,q,*rows,*weights);
            // scratch只活到下一试算；严格赢家必须复制拥有，不能把后续覆盖传入缓存或证明。
            if(std::isfinite(value)&&value<saved.score) {saved.score=value;saved.family=id;saved.rows=*rows;saved.weights=*weights;if(negative) {saved.signed_weights=candidate;}else {saved.signed_weights.clear();}changed=true;}
          }
          saved.families=families_.size();if(changed) {auto proof=certify(p,q,saved.family,saved.rows,saved.weights);++out.proof_certifications;
            proof.signed_weights=saved.signed_weights;
            if(proof.upper<out.proofs[index].upper) {out.proofs[index]=std::move(proof);}}
          }
          if(direct.count(q.leaf)&&direct.at(q.leaf).upper<out.proofs[index].upper) {out.proofs[index]=direct.at(q.leaf);}
          for(std::size_t point_id=saved.points;point_id<points_[q.leaf].size();++point_id) {const auto & point=points_[q.leaf][point_id];Interval value=q.constant;for(int k=0;k<n;++k) {value=value+Interval(q.q[k])*point.coordinates[k];}
            ++out.point_dot_calls;if(value.lo>saved.lower) {saved.lower=value.lo;saved.lower_group=point.group;saved.lower_leaf=point.leaf;}}
          saved.points=points_[q.leaf].size();
          // 仍按原叶顺序重建全局最大值；严格大于才更新，保留原平手来源。
          if(saved.lower>out.lower) {out.lower=saved.lower;out.lower_group=saved.lower_group;out.lower_leaf=saved.lower_leaf;}
        }
      };
    auto request_lower=[&](std::size_t index) {
        within(deadline);need(!requested[index]);
        const auto & q=sorted[index];auto point=lower(q.leaf);within(deadline);need(point.size()==static_cast<std::size_t>(n));
        out.lower_requests.push_back({q.leaf,-1,out.proofs[index].upper,{},point});points_[q.leaf].push_back({group,q.leaf,std::move(point)});requested[index]=true;
      };
    auto visit=[&](std::size_t index) {
        within(deadline);need(!visited[index]);const auto & q=sorted[index];const auto data=oracle(q.leaf);need(data.admitted&&data.weights.size()==static_cast<std::size_t>(m+2*n)&&(data.point.size()==static_cast<std::size_t>(n)||(lower&&data.point.empty())));finite(data.weights);
        std::vector<int> rows;std::vector<double> weights;for(int i=0;i<m+2*n;++i) {need(data.weights[i]>=0.);if(data.weights[i]>0.) {rows.push_back(i);weights.push_back(data.weights[i]);}}
        auto source=certify(models[q.leaf].problem,q,-2,rows,weights);++out.proof_certifications;const int fid=family(first.axis,n,m,rows,group,q.leaf);
        out.visits.push_back({q.leaf,fid,out.proofs[index].upper,data.weights,data.point});direct[q.leaf]=std::move(source);
        if(!data.point.empty()) {points_[q.leaf].push_back({group,q.leaf,data.point});}visited[index]=true;
        // 尚无严格L时立即支付同叶原认证；不能先把numeric或后来点当下界供全局剪枝。
        if(initial_lower&&out.lower_leaf<0) {request_lower(index);}
      };
    refresh();if(out.lower_leaf<0&&!lower) {visit(0);refresh();}
    while(true) {
      within(deadline);std::size_t top=0;for(std::size_t i=1;i<out.proofs.size();++i) {if(out.proofs[i].upper>out.proofs[top].upper) {top=i;}}
      out.upper=out.proofs[top].upper;need(out.upper>=out.lower);out.tight=out.lower_leaf>=0&&out.upper-out.lower<=1e-9*std::max(1.,std::abs(out.lower));
      if(out.tight) {break;}
      // 未刷新叶仍持有同P/q的安全U；只为可能决定最大值的叶付新族成本，绝不按数值score剪枝。
      if(deferred&&cached[top].families<families_.size()) {refresh(static_cast<int>(top));continue;}
      if(!visited[top]) {visit(top);}
      else if(lower&&!requested[top]) {
        // 上界不依赖非空点；只有全局gap确实需要该叶时才支付完整严格点证明。
        request_lower(top);
      } else {break;}refresh();
    }
    out.math_ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();if(!out.tight) {valid_=false;}return out;
  } catch(...) {valid_=false;throw;}
}
Result Frame::proposal(const std::vector<Query> & queries,double now,Clock::time_point deadline)
{
  const auto start=Clock::now();
  try {
    environment();within(deadline);need(valid_&&std::isfinite(now)&&now>=last_&&now-observed_<=.05&&now<=valid_until_);last_=now;
    need(!queries.empty());const auto & models=owned_models_?*owned_models_:models_;std::set<int> ids;
    for(const auto & q:queries) {need(q.leaf>=0&&q.leaf<static_cast<int>(models.size())&&ids.insert(q.leaf).second);
      const auto & m=models[q.leaf];need(q.revision==m.revision&&q.q.size()==static_cast<std::size_t>(m.problem.columns));finite(q.q);
      need(std::isfinite(q.constant.lo)&&std::isfinite(q.constant.hi)&&q.constant.lo<=q.constant.hi);}
    auto sorted=queries;std::sort(sorted.begin(),sorted.end(),[&](const Query & a,const Query & b){return models[a.leaf].id<models[b.leaf].id;});
    const auto & first=models[sorted.front().leaf];
    for(const auto & q:sorted) {const auto & m=models[q.leaf];need(m.axis==first.axis&&m.problem.columns==first.problem.columns&&m.problem.b.size()==first.problem.b.size());}
    Result out;out.lower=-std::numeric_limits<double>::infinity();out.upper=-std::numeric_limits<double>::infinity();
    std::vector<double> candidate;candidate.reserve(first.problem.columns);Expansion expanded;expanded.rows.reserve(21);expanded.weights.reserve(21);
    for(const auto & q:sorted) {within(deadline);const auto & m=models[q.leaf];auto best=certify(m.problem,q,-1,{},{});++out.proof_certifications;
      for(std::size_t id=0;id<families_.size();++id) {const auto & f=families_[id];if(f.axis!=m.axis||f.columns!=m.problem.columns||f.rows!=static_cast<int>(m.problem.b.size())) {continue;}
        const std::vector<int> * rows=nullptr;const std::vector<double> * weights=nullptr;bool negative=false;
        if(!trial(id,m,q,true,deadline,out,candidate,expanded,rows,weights,negative)) {continue;}
        // 每个已有族均重核原行证书后比较，不能用未认证score冒充最紧有效提案。
        auto proof=certify(m.problem,q,id,*rows,*weights);++out.proof_certifications;
        if(negative) {proof.signed_weights=candidate;}if(proof.upper<best.upper) {best=std::move(proof);}
      }
      need(std::isfinite(best.upper));out.upper=std::max(out.upper,best.upper);out.proofs.push_back(std::move(best));
    }
    within(deadline);out.math_ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();return out;
  }catch(...) {valid_=false;throw;}
}

}
