#pragma once

#include "interval.hpp"

#include <nlohmann/json.hpp>
#include <cstring>
#include <stdexcept>
#include <string>

namespace support_domain
{
using Json = nlohmann::json;
using Command = std::array<double, 4>;
using Box = std::array<I, 4>;
constexpr double origin = 1000., deadline = 1002., margin = 1e-9;
constexpr int epoch = 20260923, ticks = 40;
constexpr Command lower{0., -1.5, -1.5, -1.5}, upper{30., 1.5, 1.5, 1.5};
constexpr Command slew{3., .15, .15, .15};

inline Json status(const char * state, const char * reason)
{
  return {{"status", state}, {"reason", reason}};
}
inline Json bounds(I a) {return {a.lo, a.hi};}
template<std::size_t N>
Json bounds(const std::array<I,N> & a)
{
  Json result = Json::array();
  for (I x : a) {result.push_back(bounds(x));}
  return result;
}

inline double number(const Json & x, double bound)
{
  if (!x.is_number()) {throw std::invalid_argument("number");}
  // 所有参与运算的量均远小于 2^53，先拒绝可能有损的整数转换。
  if (x.is_number_unsigned() && x.get<std::uint64_t>() > 9007199254740992ULL) {
    throw Unsupported{};
  }
  if (x.is_number_integer() && !x.is_number_unsigned() &&
    (x.get<std::int64_t>() < -9007199254740992LL || x.get<std::int64_t>() > 9007199254740992LL))
  {
    throw Unsupported{};
  }
  const double value = x.get<double>();
  if (!std::isfinite(value)) {throw std::invalid_argument("nonfinite");}
  if (std::abs(value) > bound) {throw Unsupported{};}
  return value;
}
template<std::size_t N>
std::array<double,N> numbers(const Json & x, double bound)
{
  if (!x.is_array() || x.size() != N) {throw std::invalid_argument("array");}
  std::array<double,N> result;
  for (std::size_t i = 0; i < N; ++i) {result[i] = number(x[i], bound);}
  return result;
}
inline double time(const Json & x)
{
  const double t = number(x, 1003.);
  if (t < 999.) {throw Unsupported{};}
  return t;
}
inline bool same_epoch(const Json & x)
{
  return x.is_number_integer() && x == epoch;
}
inline double tick_time(int index) {return (20000 + index) / 20.;}

inline int grid_index(double t)
{
  for (int i = 0; i <= ticks; ++i) {
    if (t == tick_time(i)) {return i;}
  }
  return -1;
}

inline Q orientation(const Json & x)
{
  const auto raw = numbers<4>(x, 1.000000001);
  Q q{raw[0],raw[1],raw[2],raw[3]};
  const I length = norm(q);
  if (abs_interval(length-1.).hi > margin) {throw Unsupported{};}
  for (I & component : q) {component = component / length;}
  return q;
}

struct Deck
{
  bool analytic;
  std::array<double,3> roll{};
  Q current{};
  I omega;

  Q at(double t, Json & trace) const
  {
    if (!analytic) {return current;}
    const I phase = I(roll[1])*(I(t)-origin)+roll[2];
    const I angle = roll[0]*trig(phase, true);
    trace = {{"phase_rad",bounds(phase)}, {"roll_rad",bounds(angle)}};
    return {trig(angle*.5, false), trig(angle*.5, true), 0., 0.};
  }
};

struct Envelope
{
  Box lo, hi;
};

inline Envelope box(const Command & u, int k)
{
  Envelope result;
  for (std::size_t i = 0; i < u.size(); ++i) {
    const I change = I(k)*slew[i];
    const I l = I(u[i])-change, h = I(u[i])+change;
    result.lo[i] = {std::max(lower[i],l.lo), std::max(lower[i],l.hi)};
    result.hi[i] = min_interval(upper[i],h);
  }
  return result;
}
inline const char * excluded(double required_lower, double allowed_upper)
{
  return required_lower > (I(allowed_upper)+margin).hi ? "EXCLUDED" : "NOT_EXCLUDED";
}

inline Json reference(const Command & command, const Envelope & envelope)
{
  double violation = 0.;
  for (std::size_t i = 0; i < command.size(); ++i) {
    violation = std::max({violation, (envelope.lo[i]-command[i]).lo,
      (I(command[i])-envelope.hi[i]).lo});
  }
  return {{"lower_endpoint_intervals",bounds(envelope.lo)}, {"upper_endpoint_intervals",bounds(envelope.hi)},
    {"violation_lower",violation}, {"status",excluded(violation,0.)}};
}

inline I append_segment(Json & segments, int k, double a, double b, I speed)
{
  if (b <= a) {return 0.;}
  const I duration = nonnegative(I(b)-a);
  segments.push_back({{"k",k},{"start_s",a},{"end_s",b},{"duration_s",bounds(duration)},
    {"worst_rate_radps",bounds(speed)}});
  return duration*speed;
}

inline Json candidate(double t, double now, int next, double tc, double nominal,
  const std::array<double,2> & window, const Q & body, const Q & deck_now,
  const V & body_normal, const Deck & deck, const Command & u, const std::array<I,ticks> & speeds)
{
  Json segments = Json::array();
  I body_path = append_segment(segments,0,now,std::min(t,tick_time(next)),
    norm(V{u[1],u[2],u[3]}));
  for (int i = next; i < ticks && tick_time(i) < t; ++i) {
    body_path = body_path + append_segment(segments,i-next+1,tick_time(i),
      std::min(t,tick_time(i+1)),speeds[i-next]);
  }
  const I deck_path = (I(t)-now)*deck.omega;
  const I path = nonnegative(body_path+deck_path);
  constexpr double pi_lower = 3.141592653589793;
  const double normal_change = path.hi >= pi_lower ? 2. :
    std::min(2., (2.*trig(I(path.hi)*.5,true)).hi);

  const std::array<V,4> feet{{{-.125,-.132,.227},{.125,-.132,.227},
    {-.125,.132,.227},{.125,.132,.227}}};
  double spread = 0.;
  Json pairs = Json::array();
  for (std::size_t i = 0; i < feet.size(); ++i) {
    for (std::size_t j = i+1; j < feet.size(); ++j) {
      V d;
      I gap;
      for (int axis = 0; axis < 3; ++axis) {
        d[axis] = feet[i][axis]-feet[j][axis];
        gap = gap + body_normal[axis]*d[axis];
      }
      const double change = (norm(d)*normal_change).hi;
      const double remaining = nonnegative(abs_interval(gap)-change).lo;
      spread = std::max(spread,remaining);
      pairs.push_back({{"i",i},{"j",j},{"gap_difference_m",bounds(gap)},{"distance_m",bounds(norm(d))},
        {"change_upper_m",change},{"remaining_lower_m",remaining}});
    }
  }

  const I path_with_margin = I(path.hi)+margin;
  const double chord_limit = path_with_margin.hi >= pi_lower ? 2. :
    (2.*trig(I(path_with_margin.hi)*.25,true)).hi;
  const I initial_chord = chord(body,deck_now);
  double required = initial_chord.lo;
  Json fixed = {{"scope","FIXED_ATTITUDE_ONLY"}, {"initial_chord",bounds(initial_chord)},
    {"allowed_chord_upper",chord_limit}};
  if (deck.analytic || t == now) {
    Json trace;
    const Q target = deck.at(t,trace);
    const I target_chord = chord(body,target);
    required = std::max(required,target_chord.lo);
    fixed.update(Json{{"target_chord",bounds(target_chord)},{"target_q_wxyz",bounds(target)},
      {"target_analytic",trace}});
  }
  fixed["status"] = required > chord_limit ? "EXCLUDED" : "NOT_EXCLUDED";

  // 0.100 s 的十进制 quiet 要求也包在常量解析的相邻浮点数内。
  const I quiet = (I(deadline)-outward(.1,.1))-t;
  return {{"s",t},{"status","SCREENED"},{"segments",segments},{"body_path_rad",bounds(body_path)},
    {"deck_path_rad",bounds(deck_path)},{"relative_path_rad",bounds(path)},
    {"relative_path_upper_rad",path.hi},{"normal_change_upper",normal_change},{"pairs",pairs},
    {"spread_lower_m",spread},{"fixed_deck_aligned",fixed},{"four_gaps_4mm",excluded(spread,.004)},
    {"four_positive_loads_2mm",excluded(spread,.002)},{"lead_s",bounds(I(t)-now)},
    {"to_tc_s",bounds(I(tc)-t)},{"from_search_start_s",bounds(I(t)-window[0])},
    {"to_search_end_s",bounds(I(window[1])-t)},{"to_nominal_touch_s",bounds(I(nominal)-t)},
    {"inside_nominal_search_window",window[0]<=t && t<=window[1]},
    {"contact_reserve_s",bounds(I(deadline)-t)},{"quiet_reserve_s",bounds(quiet)},
    {"quiet_clock",excluded(-quiet.hi,0.)},{"one_second_time_reserve_s",bounds(I(deadline-1.)-t)},
    {"entry_and_dwell","UNKNOWN_NO_TRANSLATION_IMPACT_CONTACT_OR_CONTINUOUS_QUIET_PROOF"}};
}

/** @brief 对同 epoch 的离线绝对时间请求执行自由飞行必要条件筛选，无控制副作用。 */
inline Json evaluate(const Json & q)
{
  if (q.at("schema") != "support_readiness_query_v1") {return status("REJECT","SCHEMA");}
  if (!same_epoch(q.at("epoch"))) {return status("REJECT","EPOCH");}
  if (time(q.at("origin_s")) != origin || time(q.at("deadline_s")) != deadline) {
    throw Unsupported{};
  }
  const double now = time(q.at("decision_s")), next_time = time(q.at("next_adoption_s"));
  const double tc = time(q.at("tc_s")), nominal = time(q.at("nominal_touch_s"));
  const auto window = numbers<2>(q.at("nominal_search_window_s"),1003.);
  for (double t : window) {if (t < 999.) {throw Unsupported{};}}
  const int next = grid_index(next_time);
  if (now > deadline) {return status("REJECT","DEADLINE_EXPIRED");}
  if (now < origin || tc < origin || tc > window[0] || window[0] > nominal ||
    nominal > window[1] || window[1] > deadline || next < 0 || next_time < now ||
    (next > 0 && now <= tick_time(next-1)))
  {
    return status("REJECT","TIME_ORDER_OR_ADOPTION_GRID");
  }
  const auto & state = q.at("state");
  if (state.is_null()) {return status("UNKNOWN","MISSING_ACTUAL_STATE");}
  if (time(state.at("sample_s")) != now || !same_epoch(state.at("epoch"))) {
    return status("REJECT","STATE_IDENTITY_OR_TIME");
  }
  if (state.at("contacted").get<bool>()) {
    return status("UNKNOWN","ALREADY_CONTACTED_FREE_FLIGHT_INAPPLICABLE");
  }
  if (!q.contains("previous") || q.at("previous").is_null()) {
    return status("UNKNOWN","MISSING_PREVIOUS");
  }
  const auto & prev = q.at("previous");
  const auto id = prev.at("identity").get<std::string>();
  const double adopted = time(prev.at("adopted_s"));
  if (id.empty() || id != q.at("expected_previous_identity") || !same_epoch(prev.at("epoch")) ||
    adopted > now || adopted >= next_time)
  {
    return status("REJECT","PREVIOUS_IDENTITY_OR_ADOPTION_TIME");
  }
  if (next == 0 ? adopted != 999.996 : adopted != tick_time(next-1)) {
    if (grid_index(adopted) < 0) {return status("REJECT","PREVIOUS_OFF_ADOPTION_GRID");}
    return status("UNKNOWN","STALE_PREVIOUS");
  }
  const auto u = numbers<4>(prev.at("u"),100.);
  for (std::size_t i = 0; i < u.size(); ++i) {
    if (u[i] < lower[i] || u[i] > upper[i]) {return status("REJECT","PREVIOUS_OUTSIDE_BOX");}
  }
  constexpr auto rate_field = "omega_body_frd_radps";
  if (!state.contains(rate_field) || state.at(rate_field).is_null()) {
    return status("UNKNOWN","MISSING_ACTUAL_BODY_RATE");
  }
  const auto actual_rate = numbers<3>(state.at(rate_field),10.);
  if (!std::equal(actual_rate.begin(),actual_rate.end(),u.begin()+1)) {
    return status("UNKNOWN","ACTUAL_BODY_RATE_MISMATCH");
  }

  const auto & forecast = q.at("forecast");
  if (forecast.is_null()) {return status("UNKNOWN","MISSING_FORECAST");}
  if (!same_epoch(forecast.at("epoch")) ||
    forecast.at("identity") != q.at("expected_forecast_identity") ||
    forecast.at("identity").get<std::string>().empty())
  {
    return status("REJECT","FORECAST_IDENTITY");
  }
  const bool analytic = forecast.at("source") == "KNOWN_MOTION_SYNTHETIC";
  if (!analytic && forecast.at("source") != "PUBLISHED_NODE") {
    return status("UNKNOWN","FORECAST_SOURCE");
  }
  if (!forecast.contains("issued_s") || !forecast.contains("available_s") ||
    forecast.at("issued_s").is_null() || forecast.at("available_s").is_null()) {
    return status("UNKNOWN","UNISSUED_FORECAST");
  }
  const double issued = time(forecast.at("issued_s")), available = time(forecast.at("available_s"));
  if (issued > now || available > now) {return status("REJECT","FUTURE_FORECAST");}
  const double from = time(forecast.at("valid_from_s")), to = time(forecast.at("valid_to_s"));
  if (issued > available || from > to || time(forecast.at("node_s")) != now) {
    return status("REJECT","FORECAST_TIME_ORDER_OR_CURRENT_NODE");
  }
  if (now < from || now > to) {return status("UNKNOWN","FORECAST_EXPIRED");}

  Deck deck{analytic,{}, {}, 0.};
  if (analytic) {
    deck.roll = numbers<3>(forecast.at("roll"),1.);
    if (std::abs(deck.roll[0]) > .1) {throw Unsupported{};}
    deck.omega = abs_interval(I(deck.roll[0])*deck.roll[1]);
  } else {
    if (!forecast.contains("omega_bound_radps") || forecast.at("omega_bound_radps").is_null()) {
      return status("UNKNOWN","MISSING_DECK_RATE_BOUND");
    }
    const double omega = number(forecast.at("omega_bound_radps"),10.);
    if (omega < 0.) {return status("REJECT","INVALID_DECK_RATE_BOUND");}
    deck.omega = omega;
    deck.current = orientation(forecast.at("deck_frd_q_wxyz"));
  }
  const Q body = orientation(state.at("q_wxyz"));
  Json trace;
  const Q deck_now = deck.at(now,trace);
  const V body_normal = rotate(body,rotate(deck_now,V{0.,0.,-1.}),true);
  Json output = {{"status","SCREENED"},{"decision_s",now},{"bound_source",forecast.at("source")},
    {"candidate_scope","CONDITIONAL_NO_CONTACT_BEFORE_TARGET"},{"deck_rate_bound_radps",bounds(deck.omega)},
    {"body_q_wxyz",bounds(body)},{"current_deck_aligned_q_wxyz",bounds(deck_now)},
    {"current_analytic",trace},{"body_normal_frd",bounds(body_normal)},{"tc_s",tc},
    {"nominal_search_window_s",window},{"nominal_touch_s",nominal},{"deadline_s",deadline},
    {"quiet_cutoff_s",bounds(I(deadline)-outward(.1,.1))},{"one_second","INSUFFICIENT_OBSERVATION"},
    {"candidates",Json::array()}};
  std::array<I,ticks> speeds;
  for (int k = 1; k <= ticks-next; ++k) {
    const auto envelope = box(u,k);
    V worst;
    for (int axis = 0; axis < 3; ++axis) {
      const I a = abs_interval(envelope.lo[axis+1]), b = abs_interval(envelope.hi[axis+1]);
      worst[axis] = {std::max(a.lo,b.lo),std::max(a.hi,b.hi)};
    }
    speeds[k-1] = norm(worst);
  }

  if (q.contains("reference_command")) {
    const auto & r = q.at("reference_command");
    const auto command = numbers<4>(r.at("u"),100.);
    const double at = time(r.at("adoption_s"));
    const int index = grid_index(at);
    output["same_reference_vector_at_next_adoption"] = reference(command,box(u,1));
    output["same_reference_vector_at_next_adoption"].update(Json{
      {"s",next_time},{"scope","FIXED_VECTOR_IF_REQUESTED_AT_NEXT_ADOPTION"}});
    output["reference_command"] = index >= next ? reference(command,box(u,index-next+1)) :
      status("UNKNOWN","REFERENCE_ADOPTION_NOT_ON_REACHABLE_GRID");
    output["reference_command"].update(Json{{"scope","FIXED_REFERENCE_ONLY"},{"adoption_s",at},{"u",command}});
  }

  const auto & candidates = q.at("candidates");
  if (!candidates.is_array() || candidates.empty() || candidates.size() > 256) {
    return status("REJECT","CANDIDATE_COUNT");
  }
  for (const auto & item : candidates) {
    const double t = time(item.at("s"));
    Json row;
    if (t < now || t > deadline || t > to) {
      row = t < now ? status("REJECT","TARGET_BEFORE_DECISION") :
        t > deadline ? status("REJECT","TARGET_AFTER_DEADLINE") : status("UNKNOWN","FORECAST_HORIZON");
      row["s"] = t;
    } else {
      row = candidate(t,now,next,tc,nominal,window,body,deck_now,body_normal,deck,u,speeds);
    }
    output["candidates"].push_back(row);
  }
  return output;
}

/** @brief 验证浮点环境与 JSON 请求，返回带版本的筛选、拒绝或未知结果。 */
inline Json query(const Json & request)
{
  Json result;
  volatile double tiny = std::numeric_limits<double>::denorm_min();
  volatile double two = 2.;
  const double product = tiny*two;
  constexpr double expected = 0x0.0000000000002p-1022;
  // DAZ 也会影响浮点比较，因此直接检查次正规结果的位表示。
  if (std::fegetround() != FE_TONEAREST || std::memcmp(&product,&expected,sizeof(double)) != 0) {
    result = status("UNKNOWN","UNSUPPORTED_FLOAT_ENVIRONMENT");
  } else {
    try {
      result = evaluate(request);
    } catch (const Unsupported &) {
      result = status("UNKNOWN","UNSUPPORTED_NUMERIC_DOMAIN");
    } catch (const std::exception &) {
      result = status("REJECT","INVALID_REQUEST_STRUCTURE_OR_NUMBER");
    }
  }
  result["version"] = "support_readiness_numerical_domain_v1";
  result["numeric_domain"] = "FROZEN_BINARY64_1000_1002";
  result["scope"] = "OFFLINE_NECESSARY_CONDITIONS";
  return result;
}
}  // namespace support_domain
