// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_variant_reservation_offline/contact_variant_reservation_test.cpp"

namespace aruco_precision_landing_cpp
{
namespace
{
void write_vertical_bound(std::ostream & out, const std::string & stem,
  const ContactUncertaintyInput & initial, const ContactUncertaintyInput & terminal,
  const ContactVerticalReachabilityResult & bound)
{
  out << std::setprecision(17) << "{\"stem\":" << std::quoted(stem)
      << ",\"valid\":" << bound.valid << ",\"applicable\":" << bound.applicable
      << ",\"not_excluded\":" << bound.not_excluded;
  const auto number = [&](const char * name, double value) {
      out << ",\"" << name << "\":";
      if (std::isfinite(value)) {out << value;} else {out << "null";}
    };
  number("required", bound.required_position_lower_m);
  number("reachable", bound.reachable_position_upper_m);
  number("terminal_velocity", bound.terminal_velocity_upper_mps);
  number("separation", bound.separation_lower_m);
  number("velocity_separation", bound.velocity_separation_lower_mps);
  number("previous_thrust_error", initial.previous_thrust_error_n);
  number("previous_rate_error", initial.previous_rate_error_radps);
  out << ",\"initial_ball\":";
  emit(out, std::array<double, 4>{initial.uav.position_m, initial.uav.velocity_mps,
    initial.uav.orientation_rad, initial.uav.angular_velocity_radps});
  out << ",\"terminal_ball\":";
  emit(out, std::array<double, 4>{terminal.deck_error.position_m, terminal.deck_error.velocity_mps,
    terminal.deck_error.orientation_rad, terminal.deck_error.angular_velocity_radps});
  out << "}\n";
}

TEST(FrozenActualHistory, OriginalRequestsAndActualPreviousKeepTheirOrderedDonors)
{
  int method = -1, scene = -1;
  std::unique_ptr<ContactTerminalCandidate> binder;
  for (const auto & row : frozen_variant_requests) {
    if (row.method != method || row.scene != scene) {
      binder = std::make_unique<ContactTerminalCandidate>(window_test::synthetic_epoch());
      method = row.method; scene = row.scene;
    }
    auto in = frozen_input(row);
    in.use_cold_gap_reservation = row.variant == 1 || row.variant == 2;
    ASSERT_FALSE(std::filesystem::exists(row.stem+"_request.json"));
    const auto started = std::chrono::steady_clock::now();
    const auto result = binder->evaluate(in);
    const double complete = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    save(row, in, *binder, result);
    std::ofstream call(row.stem+"_complete_call.json");
    call << std::setprecision(17) << "{\"elapsed_s\":" << complete << "}\n";
    if (result.status == ContactTerminalStatus::kUnreachable) {
      EXPECT_TRUE(row.stem == "method_7_scene_3_tick_278_attempt_0" ||
        row.stem == "method_7_scene_3_tick_277_attempt_1" ||
        row.stem == "method_7_scene_3_tick_276_attempt_1" || row.stem == "method_7_scene_3_tick_277_attempt_0");
      EXPECT_FALSE(binder->diagnostics());
      EXPECT_GT(result.vertical_reachability.separation_lower_m, 0.);
      auto terminal = in.initial.execution;
      terminal.deck = in.request.trajectory.nodes.at(TerminalNmpcSolver::active_horizon_steps(in.request));
      terminal.deck_error = {.0001, .0001, .0001, .0001};
      std::ofstream out(row.stem+"_vertical_bound.json");
      write_vertical_bound(out, row.stem, in.initial.execution, terminal, result.vertical_reachability);
      continue;
    }
    ASSERT_TRUE(binder->diagnostics()) << row.stem;
    EXPECT_FALSE(binder->diagnostics()->candidate);
    EXPECT_FALSE(binder->diagnostics()->attempts.empty());
    if (row.method == 5 && row.scene < 4 && TerminalNmpcSolver::active_horizon_steps(in.request) == 1) {
      EXPECT_EQ(result.status, ContactTerminalStatus::kBound) << row.stem << ": " << result.reason;
      EXPECT_LE(complete, .05);
    }
    if (row.method == 6 && row.scene == 4 && row.cycle == 272 &&
      frozen_variant_requests.size() == 2)
    {
      EXPECT_EQ(result.status, ContactTerminalStatus::kBound) << result.reason;
      EXPECT_EQ(binder->diagnostics()->attempts.front().reset_reason,
        "cold reset: previous applied control does not match validated history");
      // 模块耗时单列；完整controller周期必须另测，不能据此宣称原deadline修复。
      EXPECT_LE(complete, .05);
    }
  }
}

TEST(FrozenReservationBoundary, ResetFailureAndSequenceGapKeepTheOriginalColdLower)
{
  if (frozen_variant_requests.size() != 2) {GTEST_SKIP();}
  for (int kind = 0; kind < 3; ++kind) {
    auto first = frozen_input(frozen_variant_requests.front()); first.use_cold_gap_reservation = true;
    auto next = frozen_input(frozen_variant_requests.back()); next.use_cold_gap_reservation = true;
    ContactTerminalCandidate binder(window_test::synthetic_epoch());
    ASSERT_EQ(binder.evaluate(first).status, ContactTerminalStatus::kBound);
    if (kind == 0) {
      binder.reset(window_test::synthetic_epoch());
      next.initial.expected_generation = binder.generation();
    } else if (kind == 1) {
      auto bad = next; bad.request.x0.orientation_body_frd_to_ned = {0., 0., 0., 0.};
      EXPECT_EQ(binder.evaluate(bad).status, ContactTerminalStatus::kInvalidInput);
      EXPECT_FALSE(binder.diagnostics());
    } else {
      ++next.request.request_sequence;
    }
    const auto cold = ContactCandidateReservation::cold_gap_seed(next.request, next.packet,
      next.initial.execution, next.thrust_error_n, next.rate_error_radps);
    ASSERT_TRUE(cold);
    const auto result = binder.evaluate(next);
    auto row = frozen_variant_requests.back(); row.stem = "boundary_"+std::to_string(kind);
    row.sequence = next.request.request_sequence;
    terminal_nmpc_replay::Snapshot snapshot; snapshot.request = next.request;
    terminal_nmpc_replay::write_snapshot_json(row.stem+"_request.json", snapshot);
    ASSERT_TRUE(binder.diagnostics()); ASSERT_FALSE(binder.diagnostics()->attempts.empty());
    terminal_nmpc_replay::write_result_json(row.stem+"_result.json", *binder.diagnostics());
    const ContactTerminalContext context{next.initial, row.terminal,
      next.thrust_error_n, next.rate_error_radps, row.sequence};
    if (const auto * witness = binder.view(context)) {
      terminal_nmpc_replay::write_result_json(row.stem+"_witness.json", witness->solve);
    }
    EXPECT_EQ(result.status, ContactTerminalStatus::kBound) << result.reason;
    EXPECT_FALSE(binder.diagnostics()->warm_start_accepted);
    ASSERT_TRUE(binder.diagnostics()->attempts.front().constraint_lower_bounds);
    const auto & actual = *binder.diagnostics()->attempts.front().constraint_lower_bounds;
    EXPECT_EQ(actual.path, cold->path); EXPECT_EQ(actual.terminal, cold->terminal);
    EXPECT_FALSE(binder.diagnostics()->candidate);
  }
}

TEST(FrozenReservationCausality, ResolvedChannelsKeepTheirSubmittedLower)
{
  if (frozen_variant_requests.front().variant != 1) {GTEST_SKIP();}
  auto in = frozen_input(frozen_variant_requests.front());
  const auto lower = ContactCandidateReservation::cold_gap_seed(in.request, in.packet,
    in.initial.execution, in.thrust_error_n, in.rate_error_radps);
  ASSERT_TRUE(lower); TerminalNmpcSolver solver;
  const auto solved = solver.solve_with_lower_bounds(in.request, *lower, false, true);
  ASSERT_TRUE(solved.candidate) << solved.failure_reason;
  terminal_nmpc_replay::Snapshot snapshot; snapshot.request = in.request;
  terminal_nmpc_replay::write_snapshot_json("causal_math_request.json", snapshot);
  terminal_nmpc_replay::write_result_json("causal_math_nominal.json", solved);
  ContactPredictionGuard guard(in.request.expected_epoch, ContactPredictionClock::kSynthetic,
    ContactPredictionPurpose::kOfflineKnownSynthetic);
  ASSERT_EQ(guard.ingest(in.packet, in.initial.now_s), ContactPredictionStatus::kAccepted);
  ContactCandidateRolloutRequest roll; roll.initial = in.initial; roll.points = in.points;
  roll.terminal_interval_begin_s = in.terminal_interval_begin_s;
  for (int k = 0; k < solved.active_steps; ++k) {
    roll.holds.push_back({in.request.trajectory.epoch_origin_s+in.request.trajectory.node_times_s[k+1],
      solved.candidate->u[k], in.thrust_error_n, in.rate_error_radps});
  }
  auto covered = ContactCandidateRollout::build(guard, roll);
  ASSERT_TRUE(covered.plan); ASSERT_TRUE(covered.coverage.valid);
  // 只隔离lower映射：这些注入余量不作为实际coverage/witness、命令或执行证据。
  for (auto & cell : covered.coverage.cells) {cell.path_lower.setConstant(.05);}
  covered.coverage.terminal_lower.setConstant(.05);
  const auto resolved = ContactCandidateReservation::advance(in.request, *solved.candidate, covered, *lower, true);
  ASSERT_TRUE(resolved);
  for (int j = 0; j < 39; ++j) {
    if (j < 20 || j >= 36) {EXPECT_DOUBLE_EQ(resolved->path[0][j], lower->path[0][j]);}
  }
  Eigen::Matrix<double, 39, 1> nominal;
  ASSERT_TRUE(TerminalNominalModel::path_margins(solved.candidate->z[0].state,
    solved.candidate->z[0].previous_control, solved.candidate->u[0], in.request.trajectory.nodes[0], in.request.parameters, &nominal));
  Eigen::Matrix<double, 42, 1> terminal;
  ASSERT_TRUE(TerminalNmpcSolver::variant_terminal_margins(solved.candidate->z[solved.active_steps].state,
    solved.candidate->z[solved.active_steps].previous_control, in.request.trajectory.nodes[solved.active_steps],
    in.request.parameters, in.request.variant, &terminal));
  const double terminal_base = std::max(lower->terminal[20], std::max(0., terminal[20]-.05+1e-7));
  EXPECT_DOUBLE_EQ(resolved->terminal[20], terminal_base+std::max(terminal_base-lower->terminal[20], 0.));
  covered.coverage.cells.front().path_lower[28] = -.01;
  const auto failed = ContactCandidateReservation::advance(in.request, *solved.candidate, covered, *lower, true);
  ASSERT_TRUE(failed); EXPECT_GT(failed->path[0][28], lower->path[0][28]);
  EXPECT_DOUBLE_EQ(failed->path[0][5], lower->path[0][5]);
  const double epsilon = ContactCandidateReservation::kPositiveReserve;
  covered.coverage.cells.front().path_lower[5] = epsilon;
  const auto edge = ContactCandidateReservation::advance(in.request, *solved.candidate, covered, *lower, true);
  ASSERT_TRUE(edge);
  const double base = std::max(lower->path[0][5], std::max(0., nominal[5]-epsilon+epsilon));
  EXPECT_DOUBLE_EQ(edge->path[0][5], base+std::max(base-lower->path[0][5], 0.));
  covered.coverage.cells.front().path_lower[5] = std::nextafter(epsilon, INFINITY);
  const auto above = ContactCandidateReservation::advance(in.request, *solved.candidate, covered, *lower, true);
  ASSERT_TRUE(above); EXPECT_DOUBLE_EQ(above->path[0][5], lower->path[0][5]);
  for (double value : std::array<double, 4>{-1., NAN, INFINITY, 1e12+1.}) {
    auto bad = *lower; bad.path[0][5] = value;
    EXPECT_FALSE(ContactCandidateReservation::advance(in.request, *solved.candidate, covered, bad, true));
  }
}

TEST(FrozenThrustSlewCapture, OriginalN6ThroughN9MustBeExcludedBeforeBackend)
{
  bool found = false;
  for (auto row : frozen_variant_requests) {
    if (row.stem != "method_7_scene_3_tick_278_attempt_0" &&
      row.stem != "method_7_scene_3_tick_277_attempt_1" &&
      row.stem != "method_7_scene_3_tick_276_attempt_1" &&
      row.stem != "method_7_scene_3_tick_277_attempt_0") {continue;}
    found = true; auto in = frozen_input(row); row.stem = "slew_probe_" + row.stem;
    ContactTerminalCandidate binder(window_test::synthetic_epoch());
    const auto result = binder.evaluate(in); save(row, in, binder, result);
    EXPECT_EQ(result.status, ContactTerminalStatus::kUnreachable) << result.reason;
    EXPECT_FALSE(binder.diagnostics());
    EXPECT_TRUE(result.vertical_reachability.applicable);
    EXPECT_GT(result.vertical_reachability.separation_lower_m, .014);
  }
  if (!found) {GTEST_SKIP();}
}

TEST(FrozenThrustSlewCapture, OriginalRollHistoryKeepsActualPreviousAndNoValidatedDonor)
{
  ContactTerminalCandidate binder(window_test::synthetic_epoch()); int count = 0;
  for (const auto & row : frozen_variant_requests) {
    if (row.method != 7 || row.scene != 3) {continue;}
    ++count; const auto in = frozen_input(row);
    const auto result = binder.evaluate(in); save(row, in, binder, result);
    EXPECT_TRUE(result.status == ContactTerminalStatus::kSolverRejected ||
      result.status == ContactTerminalStatus::kUnreachable) << result.reason;
    if (binder.diagnostics()) {
      EXPECT_FALSE(binder.diagnostics()->candidate);
      EXPECT_EQ(binder.diagnostics()->attempts.front().reset_reason,
        "cold reset: no previous validated candidate");
    } else {
      EXPECT_EQ(result.status, ContactTerminalStatus::kUnreachable);
      EXPECT_TRUE(result.vertical_reachability.applicable);
      EXPECT_GT(result.vertical_reachability.separation_lower_m, 0.);
    }
  }
  if (!count) {GTEST_SKIP();} else {EXPECT_EQ(count, 15);}
}

TEST(FrozenThrustSlewCapture, AllOriginalInputsAndExpandedBallsKeepConservativeBounds)
{
  if (frozen_variant_requests.size() != 121) {GTEST_SKIP();}
  std::ofstream out("all_vertical_bounds.jsonl");
  for (const auto & row : frozen_variant_requests) {
    const auto in = frozen_input(row);
    ContactPredictionGuard guard(in.request.expected_epoch, ContactPredictionClock::kSynthetic,
      ContactPredictionPurpose::kOfflineKnownSynthetic);
    ASSERT_EQ(guard.ingest(in.packet, in.initial.now_s), ContactPredictionStatus::kAccepted);
    ASSERT_EQ(in.points.back().time_s, row.terminal);
    auto use = in.initial; use.point_index = in.points.back().point_index;
    use.execution_anchor_time_s = row.terminal;
    use.interval_begin_s = in.terminal_interval_begin_s; use.interval_end_s = row.terminal;
    // 独立边界读者须使用实际guard误差球，不能以手工.0001替代其外扩值。
    const auto prepared = guard.prepare(use); ASSERT_TRUE(prepared.contact_input);
    const auto terminal = *prepared.contact_input;
    const auto bound = ContactTerminalCandidate::screen_vertical(in.initial.execution, terminal,
      TerminalNmpcSolver::active_horizon_steps(in.request));
    ASSERT_TRUE(bound.valid); write_vertical_bound(out, row.stem, in.initial.execution, terminal, bound);
    if (row.stem != "method_7_scene_3_tick_278_attempt_0" &&
      row.stem != "method_7_scene_3_tick_277_attempt_1" &&
      row.stem != "method_7_scene_3_tick_276_attempt_1" &&
      row.stem != "method_7_scene_3_tick_277_attempt_0") {continue;}
    const int n = TerminalNmpcSolver::active_horizon_steps(in.request);
    for (int channel = 0; channel < 6; ++channel) {
      auto a = in.initial.execution;
      if (channel == 0) {a.uav.position_m += .01;}
      if (channel == 1) {a.uav.velocity_mps += .01;}
      if (channel == 2) {a.uav.orientation_rad += .01;}
      if (channel == 3) {a.previous_thrust_error_n += 1.;}
      if (channel == 4) {a.previous_control.collective_thrust_n -= 1.;}
      if (channel == 5) {a.previous_rate_error_radps += .01;}
      const auto wide = ContactTerminalCandidate::screen_vertical(a, terminal, n);
      ASSERT_TRUE(wide.valid); ASSERT_TRUE(wide.applicable);
      EXPECT_LE(wide.separation_lower_m, bound.separation_lower_m);
    }
    for (double value : std::array<double, 3>{-1., NAN, INFINITY}) {
      auto a = in.initial.execution; a.previous_thrust_error_n = value;
      EXPECT_FALSE(ContactTerminalCandidate::screen_vertical(a, terminal, n).valid);
      a = in.initial.execution; a.previous_rate_error_radps = value;
      EXPECT_FALSE(ContactTerminalCandidate::screen_vertical(a, terminal, n).valid);
    }
    auto a = in.initial.execution; a.previous_control.collective_thrust_n = NAN;
    EXPECT_FALSE(ContactTerminalCandidate::screen_vertical(a, terminal, n).valid);
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
