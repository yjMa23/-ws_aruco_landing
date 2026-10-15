// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "terminal_nmpc_full_duration.hpp"
#include "terminal_nmpc_snapshot.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace aruco_precision_landing_cpp
{
namespace
{
constexpr double kDt = .05;
constexpr double kSmallDt = .005;
constexpr double kMarginTolerance = 1e-8;
constexpr double kIntegrationTolerance = 1e-9;
constexpr double kExactComparisonTolerance = 1e-10;

template<typename Values>
void json_values(std::ostream & out, const Values & values)
{
  out << '[';
  bool first = true;
  for (const auto & value : values) {
    if (!first) {out << ',';}
    first = false;
    out << value;
  }
  out << ']';
}

void json_vector(std::ostream & out, const Eigen::Vector3d & value)
{
  json_values(out, std::array<double, 3>{value.x(), value.y(), value.z()});
}

void json_state(std::ostream & out, const TerminalNominalState & x)
{
  const auto & q = x.orientation_body_frd_to_ned;
  out << "{\"p\":"; json_vector(out, x.position_com_ned_m);
  out << ",\"v\":"; json_vector(out, x.velocity_com_ned_mps);
  out << ",\"q_wxyz\":"; json_values(out, std::array<double, 4>{q.w(), q.x(), q.y(), q.z()});
  out << '}';
}

void json_control(std::ostream & out, const TerminalNominalControl & u)
{
  json_values(out, std::array<double, 4>{u.collective_thrust_n,
    u.body_rate_sp_frd_radps.x(), u.body_rate_sp_frd_radps.y(), u.body_rate_sp_frd_radps.z()});
}

void json_evaluation(std::ostream & out, const TerminalContinuousEvaluation & e)
{
  out << "{\"path39\":"; json_values(out, e.path_margins);
  out << ",\"terminal42\":"; json_values(out, e.terminal_margins);
  out << ",\"gap_m\":"; json_values(out, e.gap_m);
  out << ",\"normal_speed_mps\":"; json_values(out, e.normal_speed_mps);
  out << ",\"tangential_speed_mps\":"; json_values(out, e.tangential_speed_mps);
  out << ",\"ep\":"; json_vector(out, e.position_error_deck_m);
  out << ",\"ev\":"; json_vector(out, e.velocity_error_deck_mps);
  out << ",\"eR\":"; json_vector(out, e.attitude_error_rad);
  out << ",\"eOmega\":"; json_vector(out, e.angular_rate_error_deck_radps);
  out << ",\"smooth_J_ns\":" << e.smooth_impulse_ns
      << ",\"smooth_E_j\":" << e.smooth_energy_j
      << ",\"smooth_separating_mps\":" << e.smooth_separating_speed_mps
      << ",\"raw_J_ns\":" << e.raw_impulse_ns
      << ",\"raw_E_j\":" << e.raw_energy_j
      << ",\"raw_separating_mps\":" << e.raw_separating_speed_mps << '}';
}

double rotation_error(const TerminalNominalState & a, const TerminalNominalState & b)
{
  const Eigen::Quaterniond dq = a.orientation_body_frd_to_ned.conjugate() *
    b.orientation_body_frd_to_ned;
  return 2.0 * std::atan2(dq.vec().norm(), std::abs(dq.w()));
}

void compare_states(
  const TerminalNominalState & primary, const TerminalNominalState & reference,
  double * position_error, double * velocity_error, double * attitude_error)
{
  *position_error = std::max(*position_error,
    (primary.position_com_ned_m - reference.position_com_ned_m).cwiseAbs().maxCoeff());
  *velocity_error = std::max(*velocity_error,
    (primary.velocity_com_ned_mps - reference.velocity_com_ned_mps).cwiseAbs().maxCoeff());
  *attitude_error = std::max(*attitude_error, rotation_error(primary, reference));
}

bool record_sample(
  TerminalFullDurationResult * result, const TerminalOfflineScenarioConfig & config,
  const TerminalNominalState & state, const TerminalNominalControl & control,
  const TerminalNominalControl & previous, double time, int cycle, bool right_limit,
  const TerminalNominalState * finer = nullptr, const TerminalNominalState * analytic = nullptr)
{
  TerminalContinuousSample sample;
  sample.time_s = time; sample.cycle = cycle; sample.command_right_limit = right_limit;
  sample.state = state; sample.control = control; sample.previous_control = previous;
  sample.finer_replay_state = finer ? *finer : state;
  sample.analytic_state = analytic ? *analytic : state;
  compare_states(state, sample.finer_replay_state, &sample.replay_errors_p_v_rotation[0],
    &sample.replay_errors_p_v_rotation[1], &sample.replay_errors_p_v_rotation[2]);
  compare_states(state, sample.analytic_state, &sample.analytic_errors_p_v_rotation[0],
    &sample.analytic_errors_p_v_rotation[1], &sample.analytic_errors_p_v_rotation[2]);
  if (!TerminalContinuousPlant::evaluate(state, control, previous, config.model, config.deck,
      time, &sample.evaluation, &result->failure_reason))
  {
    result->status = "ACTUAL_EVALUATION_FAIL";
    return false;
  }
  result->samples.push_back(sample);
  const double path = *std::min_element(
    sample.evaluation.path_margins.begin(), sample.evaluation.path_margins.end());
  const double gap = *std::min_element(sample.evaluation.gap_m.begin(), sample.evaluation.gap_m.end());
  result->minimum_path_margin = std::min(result->minimum_path_margin, path);
  result->minimum_raw_gap_m = std::min(result->minimum_raw_gap_m, gap);
  result->maximum_constraint_violation = std::max(result->maximum_constraint_violation, -path);
  if (path < -kMarginTolerance || gap < 0.0) {
    result->status = "ACTUAL_PLANT_FAIL";
    result->failure_reason = "actual path39/raw gap violated at cycle=" +
      std::to_string(cycle) + ", time=" + std::to_string(time) +
      (right_limit ? ", command right limit" : ", executed substep/left limit");
    return false;
  }
  return true;
}

double percentile(std::vector<double> values, double probability)
{
  if (values.empty()) {return 0.0;}
  std::sort(values.begin(), values.end());
  const double index = probability * (values.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(index));
  const auto hi = static_cast<std::size_t>(std::ceil(index));
  return values[lo] + (index - lo) * (values[hi] - values[lo]);
}

void write_episode(const std::filesystem::path & directory, const TerminalFullDurationResult & r,
  const TerminalOfflineScenarioConfig & config)
{
  const auto path = directory / "episode.json";
  if (std::filesystem::exists(path)) {throw std::runtime_error("episode evidence already exists");}
  std::ofstream out(path);
  out << std::setprecision(std::numeric_limits<double>::max_digits10);
  out << "{\"schema\":\"fixed-terminal-continuous-offline-v1\",\"scenario\":" <<
    std::quoted(r.scenario) << ",\"status\":" << std::quoted(r.status) <<
    ",\"reason\":" << std::quoted(r.failure_reason) << ",\"success\":" <<
    (r.success ? "true" : "false") << ",\"completed_cycles\":" << r.completed_cycles <<
    ",\"backend_calls\":" << r.backend_calls << ",\"warm_count\":" << r.warm_count <<
    ",\"executed_duration_s\":" << r.executed_duration_s <<
    ",\"fixed_terminal_time_s\":" << r.fixed_terminal_time_s <<
    ",\"minimum_path_margin\":" << r.minimum_path_margin <<
    ",\"minimum_raw_gap_m\":" << r.minimum_raw_gap_m <<
    ",\"interval_scope\":\"NUMERICAL_INTERVAL_ENVELOPE_NO_FORMAL_ROUNDOFF_PROOF\",\"minimum_interval_bound_m\":" <<
    r.minimum_interval_bound_m << ",\"maximum_constraint_violation\":" << r.maximum_constraint_violation;
  out << ",\"replay_errors_p_v_rotation\":";
  json_values(out, std::array<double, 3>{r.replay_max_position_error_m,
    r.replay_max_velocity_error_mps, r.replay_max_rotation_error_rad});
  out << ",\"analytic_errors_p_v_rotation\":";
  json_values(out, std::array<double, 3>{r.exact_max_position_error_m,
    r.exact_max_velocity_error_mps, r.exact_max_rotation_error_rad});
  out << ",\"solve_whole_mean_p95_p99_max_s\":";
  const auto & times = r.whole_solve_times_s;
  json_values(out, std::array<double, 4>{times.empty() ? 0.0 :
    std::accumulate(times.begin(), times.end(), 0.0) / times.size(),
    percentile(times, .95), percentile(times, .99), times.empty() ? 0.0 :
    *std::max_element(times.begin(), times.end())});
  out << ",\"replay_max_margin_error\":" << r.replay_max_margin_error <<
    ",\"analytic_max_margin_error\":" << r.exact_max_margin_error;
  const auto & motion = config.deck;
  out << ",\"synthetic_config\":{\"epoch\":" << config.epoch <<
    ",\"epoch_origin_s\":" << config.epoch_origin_s << ",\"variant\":" << static_cast<int>(config.variant) <<
    ",\"motion\":" << static_cast<int>(motion.motion) << ",\"origin_ned_m\":";
  json_vector(out, motion.origin_ned_m);
  out << ",\"translation_velocity_ned_mps\":"; json_vector(out, motion.translation_velocity_ned_mps);
  out << ",\"heave_roll_pitch_amplitude_frequency_phase\":";
  json_values(out, std::array<double, 9>{motion.heave_amplitude_m, motion.heave_angular_frequency_radps,
    motion.heave_phase_rad, motion.roll_amplitude_rad, motion.roll_angular_frequency_radps,
    motion.roll_phase_rad, motion.pitch_amplitude_rad, motion.pitch_angular_frequency_radps,
    motion.pitch_phase_rad}); out << '}';
  out << ",\"request_absolute_times_s\":"; json_values(out, r.request_times_s);
  out << ",\"horizons\":"; json_values(out, r.horizons);
  out << ",\"whole_solve_times_s\":"; json_values(out, r.whole_solve_times_s);
  out << ",\"solve_statuses\":[";
  for (std::size_t i = 0; i < r.solve_statuses.size(); ++i) {
    if (i) {out << ',';}
    out << std::quoted(TerminalNmpcSolver::status_string(r.solve_statuses[i]));
  }
  out << "],\"actual_final\":"; json_state(out, r.actual_final_state);
  out << ",\"actual_terminal\":";
  if (r.actual_terminal_valid) {json_evaluation(out, r.actual_terminal);} else {out << "null";}
  out << ",\"commands\":[";
  for (std::size_t i = 0; i < r.commands.size(); ++i) {
    if (i) {out << ',';}
    const auto & c = r.commands[i];
    out << "{\"start\":" << c.start_time_s << ",\"duration\":" << c.duration_s << ",\"u\":";
    json_control(out, c.control); out << '}';
  }
  out << "],\"samples\":[";
  for (std::size_t i = 0; i < r.samples.size(); ++i) {
    if (i) {out << ',';}
    const auto & s = r.samples[i];
    out << "{\"time\":" << s.time_s << ",\"cycle\":" << s.cycle << ",\"right_limit\":" <<
      (s.command_right_limit ? "true" : "false") << ",\"state\":";
    json_state(out, s.state); out << ",\"u\":"; json_control(out, s.control);
    out << ",\"a\":"; json_control(out, s.previous_control);
    out << ",\"evaluation\":"; json_evaluation(out, s.evaluation);
    out << ",\"finer_replay_state\":"; json_state(out, s.finer_replay_state);
    out << ",\"analytic_state\":"; json_state(out, s.analytic_state);
    out << ",\"replay_errors_p_v_rotation\":"; json_values(out, s.replay_errors_p_v_rotation);
    out << ",\"analytic_errors_p_v_rotation\":"; json_values(out, s.analytic_errors_p_v_rotation);
    out << '}';
  }
  out << "],\"interval_bounds_m\":[";
  for (std::size_t i = 0; i < r.interval_bounds_m.size(); ++i) {
    if (i) {out << ',';}
    json_values(out, r.interval_bounds_m[i]);
  }
  out << "]}\n";
  out.flush();
  if (!out) {throw std::runtime_error("cannot save full-duration evidence");}
}
}  // namespace

TerminalFullDurationResult TerminalNmpcFullDuration::run(
  const TerminalOfflineScenarioConfig & config, const std::filesystem::path & evidence_dir,
  std::optional<TerminalDiagnosticInitialization> initialization)
{
  if (!std::filesystem::create_directory(evidence_dir)) {
    throw std::runtime_error("full-duration evidence needs a fresh directory");
  }
  TerminalFullDurationResult result;
  result.scenario = config.name;
  result.fixed_terminal_time_s = config.epoch_origin_s + 1.0;
  auto current = config.initial_state;
  auto replay = current;
  auto exact = current;
  auto previous = config.initial_previous_control;
  TerminalNmpcSolver solver;
  result.actual_final_state = current;
  bool running = record_sample(&result, config, current, previous, previous, 0.0, 0, false);
  for (int cycle = 0; running && cycle < 20; ++cycle) {
    const double t0 = cycle * kDt;
    auto request = terminal_nmpc_replay::make_request(config, current, previous, cycle);
    request.fixed_terminal_time_s = result.fixed_terminal_time_s;
    const int n = TerminalNmpcSolver::active_horizon_steps(request);
    const auto solve = solver.diagnose_once(request, initialization.value_or(cycle == 0 ?
      TerminalDiagnosticInitialization::kResetCold : TerminalDiagnosticInitialization::kExistingWarm));
    result.request_times_s.push_back(request.request_time_s);
    result.horizons.push_back(n);
    result.whole_solve_times_s.push_back(solve.elapsed_s);
    result.solve_statuses.push_back(solve.semantic_status);
    result.backend_calls += static_cast<int>(solve.attempts.size());
    result.warm_count += solve.warm_start_accepted ? 1 : 0;
    const auto cycle_dir = evidence_dir / ("request_" + std::to_string(cycle));
    std::filesystem::create_directory(cycle_dir);
    terminal_nmpc_replay::Snapshot snapshot;
    snapshot.request = request;
    snapshot.initialization_available = !solve.attempts.empty();
    snapshot.initialization.active_steps = n;
    if (!solve.attempts.empty()) {snapshot.initialization = solve.attempts.front().initial;}
    terminal_nmpc_replay::write_snapshot_json(cycle_dir / "request.json", snapshot);
    terminal_nmpc_replay::write_result_json(cycle_dir / "result.json", solve);
    if (solve.semantic_status != TerminalSolveStatus::kValidatedCandidate || !solve.candidate) {
      result.status = TerminalNmpcSolver::status_string(solve.semantic_status);
      result.failure_reason = solve.failure_reason;
      // A backend failure must not produce an executable command or advance any plant clock.
      if (solve.candidate) {throw std::runtime_error("failure exposed candidate");}
      break;
    }
    if (n != 20 - cycle || solve.candidate->active_steps != n) {
      result.status = "ACTIVE_HORIZON_MISMATCH";
      result.failure_reason = "fixed terminal prefix mismatch; no command applied";
      break;
    }
    const auto applied = solve.candidate->u.front();
    result.commands.push_back({t0, 0.0, applied});
    // The ideal body rate changes at this boundary. Keep both sides of the physical jump.
    running = record_sample(&result, config, current, applied, previous, t0, cycle, true, &replay, &exact);
    for (int small = 0; running && small < 10; ++small) {
      const double left_time = t0 + small * kSmallDt;
      TerminalNominalState next, replay_half, replay_next, exact_next;
      std::string reason;
      if (!TerminalContinuousPlant::step(current, applied, config.model, kSmallDt, &next, &reason) ||
        !TerminalContinuousPlant::step(replay, applied, config.model, kSmallDt / 2, &replay_half, &reason) ||
        !TerminalContinuousPlant::step(replay_half, applied, config.model, kSmallDt / 2, &replay_next, &reason) ||
        !TerminalContinuousPlant::exact_zoh(exact, applied, config.model, kSmallDt, &exact_next, &reason))
      {
        result.status = "CONTINUOUS_INTEGRATION_FAIL";
        result.failure_reason = reason;
        running = false;
        break;
      }
      std::array<double, 20> lower{};
      if (!TerminalContinuousPlant::interval_lower_bounds(current, next, applied,
          config.model, config.deck, left_time, kSmallDt, &lower, &reason))
      {
        result.status = "INTERVAL_EVALUATION_FAIL";
        result.failure_reason = reason;
        running = false;
        break;
      }
      // Valid integration is an executed step, including a first actual physical violation.
      current = next; replay = replay_next; exact = exact_next;
      result.actual_final_state = current;
      result.executed_duration_s = left_time + kSmallDt;
      result.commands.back().duration_s = (small + 1) * kSmallDt;
      result.interval_bounds_m.push_back(lower);
      result.minimum_interval_bound_m = std::min(result.minimum_interval_bound_m,
        *std::min_element(lower.begin(), lower.end()));
      compare_states(current, replay, &result.replay_max_position_error_m,
        &result.replay_max_velocity_error_mps, &result.replay_max_rotation_error_rad);
      compare_states(current, exact, &result.exact_max_position_error_m,
        &result.exact_max_velocity_error_mps, &result.exact_max_rotation_error_rad);
      running = record_sample(&result, config, current, applied, previous,
        left_time + kSmallDt, cycle, false, &replay, &exact);
      if (running) {
        TerminalContinuousEvaluation replay_evaluation, exact_evaluation;
        if (!TerminalContinuousPlant::evaluate(replay, applied, previous, config.model,
            config.deck, left_time + kSmallDt, &replay_evaluation, &reason) ||
          !TerminalContinuousPlant::evaluate(exact, applied, previous, config.model,
            config.deck, left_time + kSmallDt, &exact_evaluation, &reason))
        {
          result.status = "INDEPENDENT_EVALUATION_FAIL";
          result.failure_reason = reason;
          running = false;
        } else {
          const auto & primary = result.samples.back().evaluation;
          for (std::size_t j = 0; j < 42; ++j) {
            result.replay_max_margin_error = std::max(result.replay_max_margin_error,
              std::abs(primary.terminal_margins[j] - replay_evaluation.terminal_margins[j]));
            result.exact_max_margin_error = std::max(result.exact_max_margin_error,
              std::abs(primary.terminal_margins[j] - exact_evaluation.terminal_margins[j]));
          }
          for (std::size_t j = 0; j < 39; ++j) {
            result.replay_max_margin_error = std::max(result.replay_max_margin_error,
              std::abs(primary.path_margins[j] - replay_evaluation.path_margins[j]));
            result.exact_max_margin_error = std::max(result.exact_max_margin_error,
              std::abs(primary.path_margins[j] - exact_evaluation.path_margins[j]));
          }
        }
      }
      if (running && result.minimum_interval_bound_m < 0.0) {
        result.status = "INTERVAL_UNRESOLVED";
        result.failure_reason = "numerical between-sample geometry lower bound negative";
        running = false;
      }
      if (running && (std::max({result.replay_max_position_error_m,
          result.replay_max_velocity_error_mps, result.replay_max_rotation_error_rad}) > kIntegrationTolerance ||
          std::max({result.exact_max_position_error_m,
          result.exact_max_velocity_error_mps, result.exact_max_rotation_error_rad}) > kExactComparisonTolerance))
      {
        result.status = "INDEPENDENT_INTEGRATION_DISAGREEMENT";
        result.failure_reason = "pre-registered finer-step/analytic comparison gate failed";
        running = false;
      }
    }
    if (!running) {break;}
    previous = applied;
    ++result.completed_cycles;
  }
  if (running && result.completed_cycles == 20) {
    std::string reason;
    result.actual_terminal_valid = TerminalContinuousPlant::evaluate(current, previous, previous,
      config.model, config.deck, 1.0, &result.actual_terminal, &reason);
    if (!result.actual_terminal_valid) {
      result.status = "ACTUAL_TERMINAL_EVALUATION_FAIL";
      result.failure_reason = reason;
    } else {
      const double terminal = *std::min_element(result.actual_terminal.terminal_margins.begin(),
        result.actual_terminal.terminal_margins.end());
      result.maximum_constraint_violation = std::max(result.maximum_constraint_violation, -terminal);
      const double gap = *std::min_element(result.actual_terminal.gap_m.begin(), result.actual_terminal.gap_m.end());
      result.success = terminal >= -kMarginTolerance && gap >= 0.0;
      result.status = result.success ? "PRECONTACT_ENVELOPE_REACHED" : "ACTUAL_TERMINAL_FAIL";
      if (!result.success) {result.failure_reason = "actual terminal42/raw geometry gate failed";}
    }
  }
  write_episode(evidence_dir, result, config);
  return result;
}
}  // namespace aruco_precision_landing_cpp
