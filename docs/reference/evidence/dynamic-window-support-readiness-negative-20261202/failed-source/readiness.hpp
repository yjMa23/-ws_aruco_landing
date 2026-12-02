#pragma once

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace support_readiness
{
using Json = nlohmann::json;
using Quaternion = Eigen::Quaterniond;
using Vector = Eigen::Vector3d;
using Command = std::array<double, 4>;

inline constexpr double tick = .05;
inline constexpr double eps = 1e-9;
inline constexpr double initial_adoption_lead_s = .004;
inline constexpr Command lower{0., -1.5, -1.5, -1.5};
inline constexpr Command upper{30., 1.5, 1.5, 1.5};
inline constexpr Command slew{3., .15, .15, .15};
inline const std::array<Vector, 4> feet{
  Vector(-.125, -.132, .227), Vector(.125, -.132, .227),
  Vector(-.125, .132, .227), Vector(.125, .132, .227)};

inline Json status(const char * result, const char * reason)
{
  return {{"status", result}, {"reason", reason}};
}

inline bool finite(const Json & value)
{
  if (value.is_number_float()) {return std::isfinite(value.get<double>());}
  return !value.is_structured() || std::all_of(value.begin(), value.end(), finite);
}

template<std::size_t N>
std::array<double, N> numbers(const Json & value)
{
  if (!value.is_array() || value.size() != N ||
    !std::all_of(value.begin(), value.end(), [](const Json & x) {return x.is_number();}))
  {
    throw std::invalid_argument("numeric array");
  }
  return value.get<std::array<double, N>>();
}

inline Quaternion orientation(const Json & value)
{
  const auto q = numbers<4>(value);
  Quaternion rotation(q[0], q[1], q[2], q[3]);
  if (std::abs(rotation.norm() - 1.) > eps) {
    throw std::domain_error("quaternion norm");
  }
  return rotation.normalized();
}

inline std::pair<Command, Command> box(const Command & previous, int k)
{
  Command lo{}, hi{};
  for (std::size_t i = 0; i < previous.size(); ++i) {
    lo[i] = std::max(lower[i], previous[i] - k * slew[i] - eps);
    hi[i] = std::min(upper[i], previous[i] + k * slew[i] + eps);
  }
  return {lo, hi};
}

inline const char * excluded(double needed, double limit)
{
  return needed > limit + eps ? "EXCLUDED" : "NOT_EXCLUDED";
}

/**
 * @brief 从同 epoch 的采用左态筛选未来自由飞行时刻的必要条件。
 * @param q JSON 查询，使用绝对秒、NED/FRD、wxyz 四元数和 N、rad/s 指令。
 * @return 逐候选条件及具名拒绝或未知状态。无外部状态或控制副作用。
 * @throws Json::exception 查询结构不符时由 query() 转成具名拒绝。
 */
inline Json evaluate(const Json & q)
{
  if (!finite(q)) {return status("REJECT", "NONFINITE_INPUT");}
  if (q.at("schema") != "support_readiness_query_v1") {return status("REJECT", "SCHEMA");}
  const double now = q.at("decision_s"), origin = q.at("origin_s"), deadline = q.at("deadline_s");
  const double tc = q.at("tc_s"), nominal = q.at("nominal_touch_s");
  const auto window = numbers<2>(q.at("nominal_search_window_s"));
  const double next = q.at("next_adoption_s");
  if (now > deadline + eps) {return status("REJECT", "DEADLINE_EXPIRED");}
  if (now < origin || deadline - origin > 10. || tc < origin || tc > window[0] ||
    window[0] > nominal || nominal > window[1] || window[1] > deadline ||
    next < now - eps || next > now + tick + eps ||
    std::abs((next-origin) - tick*std::round((next-origin)/tick)) > eps)
  {
    return status("REJECT", "TIME_ORDER_OR_ADOPTION_GRID");
  }
  const auto & state = q.at("state");
  if (state.is_null()) {return status("UNKNOWN", "MISSING_ACTUAL_STATE");}
  if (state.at("sample_s") != now || state.at("epoch") != q.at("epoch")) {
    return status("REJECT", "STATE_IDENTITY_OR_TIME");
  }
  if (state.at("contacted").get<bool>()) {
    return status("UNKNOWN", "ALREADY_CONTACTED_FREE_FLIGHT_INAPPLICABLE");
  }
  const Quaternion body = orientation(state.at("q_wxyz"));
  if (!q.contains("previous") || q.at("previous").is_null()) {return status("UNKNOWN", "MISSING_PREVIOUS");}
  const auto & prev = q.at("previous");
  const auto id = prev.at("identity").get<std::string>();
  const double adopted = prev.at("adopted_s");
  if (id.empty() || id != q.at("expected_previous_identity") || prev.at("epoch") != q.at("epoch") ||
    adopted > now + eps || adopted >= next - eps)
  {
    return status("REJECT", "PREVIOUS_IDENTITY_OR_ADOPTION_TIME");
  }
  // 原点左态来自冻结初始采用。此后 previous 必须来自同一采用格。
  const double previous_offset = adopted - origin;
  const bool initial = std::abs(next - origin) <= eps &&
    std::abs(previous_offset + initial_adoption_lead_s) <= eps;
  if (!initial && (previous_offset < 0. ||
    std::abs(previous_offset - tick * std::round(previous_offset/tick)) > eps))
  {
    return status("REJECT", "PREVIOUS_OFF_ADOPTION_GRID");
  }
  if (next - adopted > tick + eps) {return status("UNKNOWN", "STALE_PREVIOUS");}
  const auto u = numbers<4>(prev.at("u"));
  for (std::size_t i = 0; i < u.size(); ++i) {
    if (u[i] < lower[i] || u[i] > upper[i]) {return status("REJECT", "PREVIOUS_OUTSIDE_BOX");}
  }
  constexpr auto rate_field = "omega_body_frd_radps";
  if (!state.contains(rate_field) || state.at(rate_field).is_null()) {
    return status("UNKNOWN", "MISSING_ACTUAL_BODY_RATE");
  }
  const auto actual_rate = numbers<3>(state.at(rate_field));
  // 自由飞行冻结模型直接采用指令角速。左态不一致时不能用该指令传播。
  if (!std::equal(actual_rate.begin(), actual_rate.end(), u.begin() + 1)) {
    return status("UNKNOWN", "ACTUAL_BODY_RATE_MISMATCH");
  }

  const auto & forecast = q.at("forecast");
  if (forecast.is_null()) {return status("UNKNOWN", "MISSING_FORECAST");}
  if (forecast.at("epoch") != q.at("epoch") ||
    forecast.at("identity") != q.at("expected_forecast_identity") ||
    forecast.at("identity").get<std::string>().empty())
  {
    return status("REJECT", "FORECAST_IDENTITY");
  }
  const bool analytic = forecast.at("source") == "KNOWN_MOTION_SYNTHETIC";
  if (!analytic && forecast.at("source") != "PUBLISHED_NODE") {
    return status("UNKNOWN", "FORECAST_SOURCE");
  }
  if (!forecast.contains("issued_s") || !forecast.contains("available_s") ||
    forecast.at("issued_s").is_null() || forecast.at("available_s").is_null()) {
    return status("UNKNOWN", "UNISSUED_FORECAST");
  }
  const double issued = forecast.at("issued_s"), available = forecast.at("available_s");
  if (issued > now || available > now) {return status("REJECT", "FUTURE_FORECAST");}
  const double from = forecast.at("valid_from_s"), to = forecast.at("valid_to_s");
  if (issued > available || from > to || forecast.at("node_s") != now) {
    return status("REJECT", "FORECAST_TIME_ORDER_OR_CURRENT_NODE");
  }
  if (now < from - eps || now > to + eps) {return status("UNKNOWN", "FORECAST_EXPIRED");}

  std::array<double, 3> wave{};
  if (analytic) {
    wave = numbers<3>(forecast.at("roll"));
    // 线性相位的极值在端点。即使振幅为零，也必须能计算相位后再取正弦。
    const double phase_span = wave[1] * (std::min(to, deadline) - origin);
    if (!std::isfinite(phase_span) || !std::isfinite(phase_span + wave[2])) {
      return status("REJECT", "UNSUPPORTED_ANALYTIC_ROLL");
    }
  }
  if (!analytic && (!forecast.contains("omega_bound_radps") || forecast.at("omega_bound_radps").is_null())) {
    return status("UNKNOWN", "MISSING_DECK_RATE_BOUND");
  }
  const double omega = analytic ? std::abs(wave[0] * wave[1]) :
    forecast.at("omega_bound_radps").get<double>();
  if (!std::isfinite(omega) || omega < 0. || omega > 1e4) {
    return status("REJECT", "INVALID_DECK_RATE_BOUND");
  }
  // D = S Rx(roll), so deck-aligned FRD is D S = Rx(roll).
  const auto aligned = [&](double t) {
      return Quaternion(Eigen::AngleAxisd(
        wave[0] * std::sin(wave[1] * (t - origin) + wave[2]), Vector::UnitX()));
    };
  const Quaternion deck_frd = analytic ? aligned(now) : orientation(forecast.at("deck_frd_q_wxyz"));
  const Vector body_normal = body.conjugate() * (deck_frd * -Vector::UnitZ());
  if (!deck_frd.coeffs().allFinite() || !body_normal.allFinite()) {
    return status("REJECT", "NONFINITE_DERIVED_GEOMETRY");
  }

  Json output = {{"status", "SCREENED"}, {"decision_s", now}, {"bound_source", forecast.at("source")},
    {"deck_rate_bound_radps", omega},
    {"current_deck_aligned_q_wxyz", {deck_frd.w(), deck_frd.x(), deck_frd.y(), deck_frd.z()}},
    {"candidate_scope", "CONDITIONAL_NO_CONTACT_BEFORE_TARGET"},
    {"quiet_cutoff_s", deadline - .1}, {"one_second", "INSUFFICIENT_OBSERVATION"},
    {"candidates", Json::array()}};
  const auto [next_lo, next_hi] = box(u, 1);
  output["next_adoption"] = {{"s", next}, {"lower", next_lo}, {"upper", next_hi}};
  output["relaxed_boxes"] = Json::array({{{"k", 0}, {"lower", u}, {"upper", u}}});
  for (int k = 1; (k-1)*tick <= deadline-next+eps; ++k) {
    const auto [lo, hi] = box(u, k);
    output["relaxed_boxes"].push_back({{"k", k}, {"lower", lo}, {"upper", hi}});
  }
  if (q.contains("reference_command")) {
    const auto & reference = q.at("reference_command");
    const auto command = numbers<4>(reference.at("u"));
    const double time = reference.at("adoption_s");
    const auto command_status = [&](const Command & lo, const Command & hi) {
        double violation = 0.;
        for (std::size_t i = 0; i < command.size(); ++i) {
          violation = std::max({violation, lo[i]-command[i], command[i]-hi[i]});
        }
        return excluded(violation, 0.);
      };
    output["same_reference_vector_at_next_adoption"] = {
      {"scope", "FIXED_VECTOR_IF_REQUESTED_AT_NEXT_ADOPTION"},
      {"s", next}, {"status", command_status(next_lo, next_hi)}};
    auto & result = output["reference_command"];
    result = {{"scope", "FIXED_REFERENCE_ONLY"}, {"adoption_s", time}, {"status", "UNKNOWN"},
      {"reason", "REFERENCE_ADOPTION_NOT_ON_REACHABLE_GRID"}};
    const double grid_offset = (time - next) / tick;
    if (time >= next - eps && time <= deadline + eps &&
      std::abs(grid_offset - std::round(grid_offset)) * tick <= eps)
    {
      const auto [lo, hi] = box(u, 1 + static_cast<int>(std::round(grid_offset)));
      result = {{"scope", "FIXED_REFERENCE_ONLY"}, {"adoption_s", time},
        {"at_next_adoption", std::abs(time-next) <= eps}, {"u", command},
        {"lower", lo}, {"upper", hi}, {"status", command_status(lo, hi)}};
    }
  }

  const auto & candidates = q.at("candidates");
  if (!candidates.is_array() || candidates.empty() || candidates.size() > 256) {
    return status("REJECT", "CANDIDATE_COUNT");
  }
  for (const auto & candidate : candidates) {
    const double t = candidate.at("s");
    Json row = {{"s", t}, {"lead_s", t-now}, {"to_tc_s", tc-t},
      {"from_search_start_s", t-window[0]}, {"to_search_end_s", window[1]-t},
      {"to_nominal_touch_s", nominal-t}, {"contact_reserve_s", deadline-t},
      {"quiet_reserve_s", deadline-.1-t}, {"one_second_time_reserve_s", deadline-1.-t},
      {"quiet_clock", excluded(t, deadline-.1)},
      {"inside_nominal_search_window", t >= window[0]-eps && t <= window[1]+eps}};
    if (t < now - eps || t > deadline + eps || t > to + eps) {
      row.update(status(t > deadline + eps || t < now - eps ? "REJECT" : "UNKNOWN",
        t < now - eps ? "TARGET_BEFORE_DECISION" :
        t > deadline + eps ? "TARGET_AFTER_DEADLINE" : "FORECAST_HORIZON"));
      output["candidates"].push_back(row);
      continue;
    }

    // Only the overlap with each held interval contributes, including a partial root interval.
    double rate_path = 0.;
    Json segments = Json::array();
    const double held = std::max(0., std::min(t, next) - now);
    if (held > 0.) {
      rate_path = held * Eigen::Map<const Vector>(u.data() + 1).norm();
      segments.push_back({{"k", 0}, {"duration_s", held}});
    }
    for (int k = 1; ; ++k) {
      const double remaining_time = (t-next) - (k-1)*tick;
      const double duration = std::min(remaining_time, tick);
      if (duration <= 0.) {break;}
      const auto [lo, hi] = box(u, k);
      Vector worst;
      for (int j = 0; j < 3; ++j) {worst[j] = std::max(std::abs(lo[j+1]), std::abs(hi[j+1]));}
      rate_path += duration * worst.norm();
      segments.push_back({{"k", k}, {"duration_s", duration}});
    }
    const double deck_path = std::max(0., t-now) * omega;
    const double path = rate_path + deck_path + eps;
    const double chord = 2.*std::sin(std::min(std::acos(-1.), path)/2.);
    double minimum_spread = 0.;
    Json pairs = Json::array();
    for (std::size_t i = 0; i < feet.size(); ++i) {
      for (std::size_t j = i+1; j < feet.size(); ++j) {
        const Vector d = feet[i]-feet[j];
        const double difference = body_normal.dot(d);
        const double change = d.norm()*chord + eps;
        const double remaining = std::max(0., std::abs(difference)-change);
        minimum_spread = std::max(minimum_spread, remaining);
        pairs.push_back({{"i", i}, {"j", j}, {"gap_difference_m", difference},
          {"change_upper_m", change}, {"remaining_lower_m", remaining}});
      }
    }
    row.update(Json{{"status", "SCREENED"}, {"body_path_rad", rate_path},
      {"deck_path_rad", deck_path}, {"relative_path_upper_rad", path}, {"segments", segments},
      {"pairs", pairs}, {"spread_lower_m", minimum_spread},
      {"four_gaps_4mm", excluded(minimum_spread, .004)},
      {"four_positive_loads_2mm", excluded(minimum_spread, .002)},
      {"entry_and_dwell", "UNKNOWN_NO_TRANSLATION_IMPACT_CONTACT_OR_CONTINUOUS_QUIET_PROOF"}});
    // In moving deck coordinates the initial angle to identity must fit the relative path.
    const Quaternion initial = body.conjugate()*deck_frd;
    const double initial_angle = 2.*std::atan2(initial.vec().norm(), std::abs(initial.w()));
    Json fixed = {{"status", excluded(initial_angle, path)}, {"initial_relative_angle_rad", initial_angle},
      {"scope", "FIXED_ATTITUDE_ONLY"}};
    if (analytic || t == now) {
      const Quaternion target = analytic ? aligned(t) : deck_frd;
      const Quaternion relative = body.conjugate()*target;
      const double angle = 2.*std::atan2(relative.vec().norm(), std::abs(relative.w()));
      if (!std::isfinite(angle)) {return status("REJECT", "NONFINITE_DERIVED_GEOMETRY");}
      fixed["target_inertial_angle_rad"] = angle;
      fixed["status"] = excluded(std::max(initial_angle, angle), path);
    }
    row["fixed_deck_aligned"] = fixed;
    output["candidates"].push_back(row);
  }
  return finite(output) ? output : status("REJECT", "NONFINITE_DERIVED_GEOMETRY");
}

/** @brief 执行离线 JSON 查询，非法输入转换为具名拒绝，无控制副作用。 */
inline Json query(const Json & request)
{
  try {
    return evaluate(request);
  } catch (const std::domain_error &) {
    return status("REJECT", "INVALID_QUATERNION");
  } catch (const std::exception &) {
    return status("REJECT", "INVALID_REQUEST_STRUCTURE");
  }
}
}  // namespace support_readiness
