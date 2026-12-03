#pragma once

#include "../contact_dynamic_window_support_numerical_domain_offline/screen.hpp"

namespace signed_gap
{
using namespace support_domain;

inline I read_interval(const Json & x)
{
  const auto endpoints = numbers<2>(x,100.);
  return {endpoints[0],endpoints[1]};
}

inline I intersect(I a, I b)
{
  return {std::max(a.lo,b.lo),std::min(a.hi,b.hi)};
}

/** @brief 外包固定 FRD 足对的净空变化率（m/s）。
 * @param n 起点机体系甲板向上单位法向。
 * @param b 起点机体系 NED 北轴。
 * @param d FRD 足杆臂差（m）。
 * @param w 当前段 FRD 机体角速盒（rad/s）。
 * @param r 当前段绕北轴的有符号甲板角速（rad/s）。
 * @param W 当前段机体角速范数上界（rad/s）。
 * @param B 起点至段末机体转动路径上界（rad）。
 * @param D 起点至段末甲板转动路径上界（rad）。
 * @return 含参考轴与法向旋转误差的闭区间。
 * @throws Unsupported 区间运算产生非有限值。
 */
inline I derivative(const V & n, const V & b, const V & d, const V & w, I r, I W, I B, I D)
{
  const V projection = cross(n,d);
  I rate;
  for (std::size_t axis = 0; axis < d.size(); ++axis) {
    rate = rate + (r*b[axis]-w[axis])*projection[axis];
  }
  const I H = abs_interval(r);
  // 两个误差项分别包围法向偏移和北轴变换偏移。
  const double error = (norm(d)*((H+W)*(B+D)+H*B)).hi;
  return rate + I(-error,error);
}

/** @brief 用原域查询验证决定左态，再生成每足对端点和时限内净空变化外包。
 * @param request 原数值域请求，限已知合成 roll 和采用网格左态。
 * @return 原查询及对每个目标的有符号必要条件，或拒绝原因。
 * @throws Unsupported 派生区间超域或与原变化界不相交。
 */
inline Json evaluate_signed(const Json & request)
{
  const Json old = query(request);
  if (old.at("status") != "SCREENED") {return old;}
  const double now = time(request.at("decision_s"));
  if (time(request.at("next_adoption_s")) != now ||
    old.at("bound_source") != "KNOWN_MOTION_SYNTHETIC")
  {
    return status("UNKNOWN","SIGNED_DOMAIN_REQUIRES_ANALYTIC_ADOPTION_LEFT");
  }
  const auto u = numbers<4>(request.at("previous").at("u"),100.);
  const auto roll = numbers<3>(request.at("forecast").at("roll"),1.);
  const Q body = orientation(request.at("state").at("q_wxyz"));
  const V b = rotate(body,V{1.,0.,0.},true);
  V n;
  for (std::size_t axis = 0; axis < n.size(); ++axis) {
    n[axis] = read_interval(old.at("body_normal_frd").at(axis));
  }
  const std::array<V,4> feet{{{-.125,-.132,.227},{.125,-.132,.227},
    {-.125,.132,.227},{.125,.132,.227}}};
  Json targets = Json::array();
  for (const auto & target : old.at("candidates")) {
    if (target.at("status") != "SCREENED") {return target;}
    Json pairs = Json::array();
    for (const auto & pair : target.at("pairs")) {
      const auto i = pair.at("i").get<std::size_t>(), j = pair.at("j").get<std::size_t>();
      const V d{feet[i][0]-feet[j][0],feet[i][1]-feet[j][1],feet[i][2]-feet[j][2]};
      I B, integral, prefix;
      Json terms = Json::array();
      for (const auto & segment : target.at("segments")) {
        const int k = segment.at("k").get<int>();
        const auto envelope = box(u,k);
        V w;
        for (std::size_t axis = 0; axis < w.size(); ++axis) {
          w[axis] = {envelope.lo[axis+1].lo,envelope.hi[axis+1].hi};
        }
        const I dt = read_interval(segment.at("duration_s"));
        const I W = norm(w);
        B = B + dt*W;
        const double a = time(segment.at("start_s")), end = time(segment.at("end_s"));
        const I D = nonnegative(I(end)-now)*read_interval(old.at("deck_rate_bound_radps"));
        const I phase = roll[1]*(I(a,end)-origin)+roll[2];
        const I r = I(roll[0])*roll[1]*trig(phase,false);
        const I rate = derivative(n,b,d,w,r,W,B,D);
        const I partial = integral + I(0.,dt.hi)*rate;
        prefix = {std::min(prefix.lo,partial.lo),std::max(prefix.hi,partial.hi)};
        const I delta = dt*rate;
        integral = integral + delta;
        terms.push_back({{"k",k},{"body_rate_frd_radps",bounds(w)},
          {"deck_roll_rate_radps",bounds(r)},{"gap_rate_mps",bounds(rate)},
          {"gap_change_m",bounds(delta)}});
      }
      const double cap = pair.at("change_upper_m").get<double>();
      const I change = intersect(integral,I(-cap,cap));
      const I any_change = intersect(prefix,I(-cap,cap));
      const I initial = read_interval(pair.at("gap_difference_m"));
      const double prior = pair.at("remaining_lower_m").get<double>();
      pairs.push_back({{"i",i},{"j",j},{"initial_gap_m",bounds(initial)},
        {"old_change_m",bounds(I(-cap,cap))},{"old_remaining_lower_m",prior},
        {"endpoint_change_m",bounds(change)},{"prefix_change_m",bounds(any_change)},
        {"endpoint_remaining_lower_m",std::max(prior,abs_interval(initial+change).lo)},
        {"prefix_remaining_lower_m",std::max(prior,abs_interval(initial+any_change).lo)},
        {"segments",terms}});
    }
    targets.push_back({{"s",target.at("s")},{"pairs",pairs}});
  }
  return {{"status","SCREENED"},{"old",old},{"targets",targets}};
}
}  // namespace signed_gap
