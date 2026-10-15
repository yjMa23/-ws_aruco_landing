// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_terminal_offline/contact_terminal_candidate_test.cpp"
#include <chrono>
#include "aruco_precision_landing_cpp/contact_delay_prefix.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
ContactAdoptedControl adopted(const ContactTerminalCandidateInput & in)
{
  return {in.request.previous_control, in.request.request_time_s, in.request.expected_epoch, 1};
}
Eigen::Vector4d ball(const ContactRigidBodyErrorBounds & b)
{
  return {b.position_m, b.velocity_mps, b.orientation_rad, b.angular_velocity_radps};
}
void save_prefix(const std::string & name, const ContactTerminalCandidateInput & in,
  const ContactDelayPrefixResult & result, double elapsed_s)
{
  exclusive(name + "_prefix.json");
  std::ofstream o(name + "_prefix.json"); o << std::setprecision(17);
  o << "{\"original_x0\":"; array(o, TerminalNominalModel::pack_state(in.request.x0));
  o << ",\"physical\":"; array(o, TerminalNominalModel::pack_parameters(in.request.parameters));
  o << ",\"control\":"; array(o, TerminalNominalModel::pack_control(in.request.previous_control));
  o << ",\"initial_ball\":"; array(o, ball(in.initial.execution.uav));
  o << ",\"thrust_error\":" << in.initial.execution.previous_thrust_error_n;
  o << ",\"rate_error\":" << in.initial.execution.previous_rate_error_radps;
  o << ",\"Tc\":" << in.request.request_time_s << ",\"T\":" << *in.request.fixed_terminal_time_s;
  o << ",\"path_feasible\":" << (result.prefix.coverage.path_feasible ? "true" : "false");
  o << ",\"path\":"; array(o, result.prefix.coverage.path_lower);
  o << ",\"cells\":[";
  for (std::size_t k = 0; k < result.prefix.plan->cells.size(); ++k) {
    if (k) {o << ',';} const auto & c = result.prefix.plan->cells[k];
    o << "{\"a\":" << c.left.execution_anchor_time_s << ",\"b\":" << c.right.execution_anchor_time_s;
    o << ",\"x\":"; array(o, TerminalNominalModel::pack_state(c.right.execution.state));
    o << ",\"ball\":"; array(o, ball(c.right.execution.uav)); o << '}';
  }
  o << "],\"future_x0\":"; array(o, TerminalNominalModel::pack_state(result.future->request.x0));
  o << ",\"future_ball\":"; array(o, ball(result.future->initial.execution.uav));
  o << ",\"Ta\":" << result.future->request.request_time_s;
  o << ",\"prepare_elapsed_s\":" << elapsed_s;
  o << ",\"commands\":0,\"plant_advances\":0,\"runtime_qualified\":false,\"formal_qualified\":false}\n";
  terminal_nmpc_replay::Snapshot s; s.request = in.request; s.initialization_available = false;
  terminal_nmpc_replay::write_snapshot_json(name + "_original.json", s);
  s.request = result.future->request;
  terminal_nmpc_replay::write_snapshot_json(name + "_future.json", s);
}
class ContactDelayPrefixScenes : public ::testing::TestWithParam<int> {};
TEST_P(ContactDelayPrefixScenes, SameOriginalSourceAndFixedTerminalTime)
{
  auto in = input(static_cast<TerminalOfflineScenarioId>(GetParam()));
  in.reserve_constraint_margins = in.extrapolate_reservation_increments = true;
  const auto start = std::chrono::steady_clock::now();
  const auto r = prepare_contact_delay_prefix(in, adopted(in));
  const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  ASSERT_TRUE(r.future) << r.reason; ASSERT_TRUE(r.prefix.plan);
  ASSERT_EQ(r.prefix.plan->cells.size(), 10U); EXPECT_TRUE(r.prefix.coverage.path_feasible);
  const auto & f = *r.future;
  EXPECT_EQ(f.request.fixed_terminal_time_s, in.request.fixed_terminal_time_s);
  EXPECT_EQ(f.request.trajectory.node_times_s, in.request.trajectory.node_times_s);
  ASSERT_EQ(f.request.trajectory.nodes.size(), 21U); ASSERT_EQ(f.packet.points.size(), 201U);
  for (int k = 0; k < 21; ++k) {
    EXPECT_EQ(TerminalNominalModel::pack_deck_node(f.request.trajectory.nodes[k]),
      TerminalNominalModel::pack_deck_node(in.request.trajectory.nodes[k]));
  }
  EXPECT_EQ(f.initial.expected_generation, in.initial.expected_generation);
  EXPECT_EQ(f.initial.point_index, 10U); EXPECT_EQ(f.points.size(), 191U);
  EXPECT_EQ(f.request.request_time_s, in.points[10].time_s);
  EXPECT_EQ(f.request.trajectory.evaluation_time_s, in.request.request_time_s);
  EXPECT_EQ(TerminalNmpcSolver::active_horizon_steps(f.request), 19);
  save_prefix("scene_" + std::to_string(GetParam()), in, r, elapsed_s);
  ContactTerminalCandidate original(in.request.expected_epoch);
  save("scene_" + std::to_string(GetParam()) + "_original_source", original, in, {});
  ContactTerminalCandidate planner(f.request.expected_epoch); const auto bound = planner.evaluate(f);
  save("scene_" + std::to_string(GetParam()) + "_bound", planner, f, bound);
  ASSERT_EQ(bound.status, ContactTerminalStatus::kBound) << bound.reason;
  const auto * w = planner.view(context(f)); ASSERT_TRUE(w); ASSERT_TRUE(w->solve.candidate);
  EXPECT_EQ(w->solve.active_steps, 19); EXPECT_TRUE(w->rollout.coverage.path_feasible);
  EXPECT_TRUE(w->rollout.coverage.terminal_feasible);
  const auto & params = w->solve.attempts.back().initial.submitted_runtime_parameters;
  for (int k = 0; k <= 19; ++k) {
    const auto d = TerminalNominalModel::pack_deck_node(in.request.trajectory.nodes[k + 1]);
    for (int j = 0; j < 19; ++j) {EXPECT_EQ(params[k][j], d[j]);}
  }
  // 未来witness不能冒充Tc的当前状态，即使source/T及序号相同。
  EXPECT_EQ(planner.view(context(in)), nullptr); EXPECT_EQ(planner.view(context(f)), nullptr);
}
INSTANTIATE_TEST_SUITE_P(OriginalFive, ContactDelayPrefixScenes, ::testing::Range(0, 5));

TEST(ContactDelayPrefix, IndependentDevelopmentMeanAndPropagatedBalls)
{
  for (int k = 0; k < 50; ++k) {
    auto in = input(TerminalOfflineScenarioId::kStatic); small(in);
    in.request.previous_control.collective_thrust_n += .02 * std::sin(k);
    in.request.previous_control.body_rate_sp_frd_radps = {.02 * std::sin(k), .02 * std::cos(k), .01};
    in.initial.execution.control = in.initial.execution.previous_control = in.request.previous_control;
    in.initial.execution.previous_thrust_error_n = .001;
    in.initial.execution.previous_rate_error_radps = .0001;
    const auto start = std::chrono::steady_clock::now();
    const auto r = prepare_contact_delay_prefix(in, adopted(in));
    const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    ASSERT_TRUE(r.future) << k << r.reason;
    save_prefix("development_" + std::to_string(k), in, r, elapsed_s);
    auto larger = in; larger.initial.execution.uav.position_m += .0001;
    larger.initial.execution.uav.velocity_mps += .0001; larger.initial.execution.uav.orientation_rad += .0001;
    larger.initial.execution.previous_thrust_error_n += .001; larger.initial.execution.previous_rate_error_radps += .0001;
    const auto rr = prepare_contact_delay_prefix(larger, adopted(larger)); ASSERT_TRUE(rr.prefix.plan);
    EXPECT_TRUE((ball(rr.prefix.plan->cells.back().right.execution.uav).array() >=
      ball(r.future->initial.execution.uav).array()).all());
    EXPECT_TRUE((rr.prefix.coverage.path_lower.array() <= r.prefix.coverage.path_lower.array()).all());
    EXPECT_FALSE(rr.prefix.coverage.path_feasible && !r.prefix.coverage.path_feasible);
  }
}

TEST(ContactDelayPrefix, InvalidAdoptionSourceAndTimingProduceNoFuture)
{
  for (int k = 0; k < 23; ++k) {
    auto in = input(TerminalOfflineScenarioId::kStatic); auto a = adopted(in);
    if (k == 0) {a.epoch++;} if (k == 1) {a.sequence = 0;} if (k == 2) {a.adopted_time_s = NAN;}
    if (k == 3) {a.adopted_time_s = std::nextafter(in.request.request_time_s, INFINITY);}
    if (k == 4) {a.control.collective_thrust_n += .01;} if (k == 5) {a.adopted_time_s = 0;}
    if (k == 6) {in.request.initial_node_index = 1;} if (k == 7) {in.request.fixed_terminal_time_s.reset();}
    if (k == 8) {in.request.fixed_terminal_time_s = in.points[10].time_s; in.points.resize(11);}
    if (k == 9) {in.initial.now_s += .001;} if (k == 10) {in.initial.execution.state.position_com_ned_m.x() += .001;}
    if (k == 11) {in.packet.tail_or_ood = true;} if (k == 12) {in.packet.channels[0].trusted_horizon_s = .01;}
    if (k == 13) {in.points.erase(in.points.begin() + 10);} if (k == 14) {in.points[10].point_index = 256;}
    if (k == 15) {in.packet.points[10].mean.position_ned_m.x() = .01;}
    if (k == 16) {in.initial.expected_generation = 0;} if (k == 17) {in.initial.execution.previous_thrust_error_n = NAN;}
    if (k == 18) {in.packet.epoch++;} if (k == 19) {in.packet.maximum_observation_age_s = .02;}
    if (k == 20) {in.request.trajectory.known_synthetic = false;}
    if (k == 21) {in.points[11].time_s = in.points[10].time_s;}
    if (k == 22) {
      in.request.trajectory.source_time_s -= .001;
      in.packet.origin_time_s = in.packet.observation_time_s = in.packet.publish_time_s = in.packet.receive_time_s = in.request.trajectory.source_time_s;
      for (std::size_t j = 0; j < in.points.size(); ++j) {in.packet.points[j].mean.relative_time_s = in.points[j].time_s - in.packet.origin_time_s;}
    }
    const auto r = prepare_contact_delay_prefix(in, a); EXPECT_FALSE(r.future) << k; EXPECT_FALSE(r.reason.empty()) << k;
  }
}

TEST(ContactDelayPrefix, UnsafeHeldControlPrefixRejected)
{
  auto in = input(TerminalOfflineScenarioId::kStatic);
  in.request.previous_control.collective_thrust_n = 0;
  in.initial.execution.previous_control = in.initial.execution.control = in.request.previous_control;
  // 初态仍合法，显式大位置球使前缀路径不合格；不通过换求解输入救援。
  in.initial.execution.uav.position_m = .3;
  const auto r = prepare_contact_delay_prefix(in, adopted(in)); EXPECT_FALSE(r.future);
  ASSERT_TRUE(r.prefix.plan); EXPECT_FALSE(r.prefix.coverage.path_feasible);
}

TEST(ContactDelayPrefix, EverySupportedRemainingHorizonUsesOriginalSelectedNodes)
{
  exclusive("grid_requests.jsonl"); std::ofstream out("grid_requests.jsonl"); out << std::setprecision(17);
  for (int n = 2; n <= 20; ++n) {
    const auto in = input(TerminalOfflineScenarioId::kStatic, 1, n);
    const auto r = prepare_contact_delay_prefix(in, adopted(in)); ASSERT_TRUE(r.future) << n << r.reason;
    const auto & req = r.future->request;
    EXPECT_EQ(TerminalNmpcSolver::active_horizon_steps(req), n - 1);
    EXPECT_EQ(r.future->points.size(), static_cast<std::size_t>((n - 1) * 10 + 1));
    EXPECT_EQ(*req.fixed_terminal_time_s, req.trajectory.epoch_origin_s + req.trajectory.node_times_s[n]);
    EXPECT_TRUE(TerminalNmpcSolver::validate_request(req));
    auto bad = req; bad.fixed_terminal_time_s = req.request_time_s; EXPECT_FALSE(TerminalNmpcSolver::validate_request(bad));
    bad.fixed_terminal_time_s = req.request_time_s + 1; EXPECT_FALSE(TerminalNmpcSolver::validate_request(bad));
    // 过去node0的几何不能误用于未来x0；选中node1的坏几何必须在backend前拒绝。
    bad = req; bad.trajectory.nodes[0].position_ned_m.x() = 100;
    EXPECT_TRUE(TerminalNmpcSolver::validate_request(bad));
    bad.trajectory.nodes[1].position_ned_m.x() = 100;
    EXPECT_FALSE(TerminalNmpcSolver::validate_request(bad));
    out << "{\"original_N\":" << n << ",\"future_N\":" << n - 1 << ",\"offset\":" << req.initial_node_index
        << ",\"Ta\":" << req.request_time_s << ",\"T\":" << *req.fixed_terminal_time_s
        << ",\"selected_terminal_node\":" << req.trajectory.epoch_origin_s + req.trajectory.node_times_s[n] << "}\n";
  }
}

TEST(ContactDelayPrefix, WarmColdResetAndInvalidOffsetClearHistory)
{
  const auto first = prepare_contact_delay_prefix(input(TerminalOfflineScenarioId::kStatic),
    adopted(input(TerminalOfflineScenarioId::kStatic))); ASSERT_TRUE(first.future);
  const auto req = first.future->request; TerminalNmpcSolver solver;
  const auto one = solver.solve(req); ASSERT_TRUE(one.candidate) << one.failure_reason;
  terminal_nmpc_replay::write_result_json("history_first.json", one);
  auto next = req; next.request_time_s += .05; next.request_sequence++;
  next.previous_control = one.candidate->u[0];
  ASSERT_TRUE(TerminalNominalModel::rk4_step(req.x0, next.previous_control, req.parameters, .05, &next.x0));
  auto cfg = TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  next.trajectory = TerminalSyntheticDeckTrajectory::generate(cfg.deck, .05, req.expected_epoch,
    req.trajectory.epoch_origin_s, req.trajectory.provenance);
  const auto warm = solver.solve(next); ASSERT_TRUE(warm.candidate) << warm.failure_reason;
  EXPECT_TRUE(warm.warm_start_accepted); terminal_nmpc_replay::write_result_json("history_warm.json", warm);
  solver.reset(); const auto cold = solver.solve(next); ASSERT_TRUE(cold.candidate);
  EXPECT_FALSE(cold.warm_start_accepted); terminal_nmpc_replay::write_result_json("history_reset.json", cold);
  for (int offset : {-1, 2}) {
    auto bad = next; bad.initial_node_index = offset; const auto failed = solver.solve(bad);
    EXPECT_FALSE(failed.candidate); EXPECT_FALSE(failed.solver_called);
    terminal_nmpc_replay::write_result_json("history_invalid_" + std::to_string(offset) + ".json", failed);
    const auto fresh = solver.solve(next); ASSERT_TRUE(fresh.candidate); EXPECT_FALSE(fresh.warm_start_accepted);
  }
  auto rolling = req; rolling.fixed_terminal_time_s.reset(); EXPECT_FALSE(TerminalNmpcSolver::validate_request(rolling));
  terminal_nmpc_replay::Snapshot s; s.request = rolling; s.initialization_available = false;
  EXPECT_THROW(terminal_nmpc_replay::write_snapshot("unsupported_offset.bin", s), std::runtime_error);
  EXPECT_FALSE(std::filesystem::exists("unsupported_offset.bin"));
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
