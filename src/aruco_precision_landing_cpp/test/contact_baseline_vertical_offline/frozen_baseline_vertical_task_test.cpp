// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// Reuse sealed scene/CSV helpers; original bridge tests remain separately registered and unchanged.
#include "../contact_baseline_offline/frozen_baseline_bridge_test.cpp"
#include "frozen_baseline_vertical_task.hpp"
#include "frozen_vertical_profiles.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
FrozenVerticalInput vertical_input(int k, double height = .6)
{
  FrozenVerticalInput in; in.horizontal = fixture(); in.now_s = 1000. + .05*k;
  auto & e = *in.horizontal.tracking.estimated_state;
  e.position_ned.setZero(); e.velocity_ned.setZero(); e.sample_time_s = in.now_s;
  in.body.position_ned_m = {0., 0., -height};
  in.deck_vertical_velocity_ned_mps = 0.; in.land_status.px4_land_status_valid = true;
  return in;
}

TEST(FrozenBaselineVertical, DefaultYamlNeverAuthorizesDescent)
{
  EXPECT_FALSE(frozen_vertical_profiles::descent_enabled); EXPECT_FALSE(frozen_vertical_profiles::final_enabled);
  for (const auto mode : kModes) {
    FrozenBaselineVerticalTask task(mode); FrozenVerticalOutput out;
    for (int k = 0; k < 80; ++k) {
      out = task.update(vertical_input(k)); ASSERT_TRUE(out.setpoint); EXPECT_FALSE(out.descent);
      EXPECT_EQ(out.after, FrozenVerticalState::Wait); EXPECT_FLOAT_EQ(out.setpoint->position[2], -5.f);
      EXPECT_TRUE(std::isnan(out.setpoint->velocity[2]));
    }
    EXPECT_TRUE(out.window.window_open);
  }
}

TEST(FrozenBaselineVertical, InvalidTrackerHoldsActualPositionAndClearsAllFeedforward)
{
  for (const auto mode : kModes) {
    FrozenBaselineVerticalTask task(mode, true, true); auto in = vertical_input(0);
    const auto first = task.update(in); ASSERT_TRUE(first.setpoint);
    in = vertical_input(1); in.horizontal.tracking.estimated_state.reset();
    const auto held = task.update(in); ASSERT_TRUE(held.setpoint); EXPECT_FALSE(held.horizontal);
    EXPECT_TRUE(held.held_latest_position); EXPECT_EQ(held.after, first.after);
    for (int j = 0; j < 3; ++j) {
      EXPECT_FLOAT_EQ(held.setpoint->position[j], first.setpoint->position[j]);
      EXPECT_TRUE(std::isnan(held.setpoint->velocity[j])); EXPECT_TRUE(std::isnan(held.setpoint->acceleration[j]));
    }
    const auto next = task.update(vertical_input(2)); ASSERT_TRUE(next.horizontal);
    if (mode != kModes[0]) {EXPECT_FALSE(next.horizontal->mpc.warm_start_applied);}
  }
}

TEST(FrozenBaselineVertical, RelativeAndFinalUseOriginalHeightPhasesAndTerminalRule)
{
  for (const auto mode : kModes) {
    FrozenBaselineVerticalTask task(mode, true, true); double h = .6;
    bool descend = false, test_height = false, final = false;
    for (int k = 0; k < 500; ++k) {
      auto in = vertical_input(k, h); const auto out = task.update(in); ASSERT_TRUE(out.setpoint);
      if (out.descent || out.final) {h = out.height_reference_m;}
      descend |= out.after == FrozenVerticalState::Descend;
      test_height |= out.after == FrozenVerticalState::TestHeight;
      final |= out.after == FrozenVerticalState::Final;
      if (out.before == FrozenVerticalState::Final && mode != kModes[0]) {
        ASSERT_TRUE(out.horizontal); EXPECT_TRUE(out.horizontal->terminal_disengaged);
        EXPECT_FALSE(out.horizontal->mpc.solver_called); EXPECT_TRUE(std::isnan(out.setpoint->acceleration[0]));
      }
    }
    EXPECT_TRUE(descend && test_height && final); EXPECT_NEAR(h, .05, 1e-12);
  }
}

TEST(FrozenBaselineVertical, OriginalCandidateFreezesThenIndependentConfirmationRequiresHandoff)
{
  FrozenBaselineVerticalTask task(kModes[1], true, true); double h = .6; int k = 0;
  for (; k < 400; ++k) {
    const auto out = task.update(vertical_input(k, h)); ASSERT_TRUE(out.setpoint);
    if (out.descent || out.final) {h = out.height_reference_m;}
    if (out.before == FrozenVerticalState::Final && h <= .15) {++k; break;}
  }
  ASSERT_LT(k, 400); double frozen = -1.; bool confirmed = false;
  for (int j = 0; j < 14; ++j, ++k) {
    auto in = vertical_input(k, .15); in.land_status.ground_contact = true;
    in.land_status.maybe_landed = true; in.land_status.close_to_ground = true;
    const auto out = task.update(in);
    if (out.touchdown.confirmed_latched) {
      EXPECT_EQ(out.after, FrozenVerticalState::ContactHandoff); EXPECT_FALSE(out.setpoint); confirmed = true; break;
    }
    ASSERT_TRUE(out.final);
    if (j == 0) {
      EXPECT_EQ(out.touchdown.status, TouchdownStatus::kAirborne);
      EXPECT_EQ(out.detector_after_control.status, TouchdownStatus::kCandidate);
      EXPECT_EQ(out.after, FrozenVerticalState::Final);
    } else {
      EXPECT_EQ(out.after, FrozenVerticalState::Candidate);
      if (frozen < 0.) {frozen = out.height_reference_m;}
      EXPECT_DOUBLE_EQ(out.height_reference_m, frozen);
    }
  }
  EXPECT_TRUE(confirmed); EXPECT_FALSE(task.update(vertical_input(k + 1)).setpoint);
}

TEST(FrozenBaselineVertical, OriginalRecoveryWaitLocksReentry)
{
  FrozenBaselineVerticalTask task(kModes[0], true, true); double h = .6; bool triggered = false, locked = false;
  for (int k = 0; k < 240; ++k) {
    auto in = vertical_input(k, h);
    if (k == 24) {in.short_visual_loss = true; in.horizontal.tracking.visual_fresh = false; triggered = true;}
    const auto out = task.update(in); ASSERT_TRUE(out.setpoint);
    if (out.descent) {h = out.height_reference_m;}
    if (out.reentry_locked) {
      locked = true; EXPECT_EQ(out.after, FrozenVerticalState::Wait); EXPECT_GE(h, 2.);
      EXPECT_NE(out.descent->phase, RelativeDescentPhase::kDescending);
    }
  }
  EXPECT_TRUE(triggered && locked);
}

TEST(FrozenBaselineVertical, AbortAndInvalidClockBodyHaveNoCommandOrPlant)
{
  for (int kind = 0; kind < 8; ++kind) {
    FrozenBaselineVerticalTask task(kModes[0], true, true); ASSERT_TRUE(task.update(vertical_input(0)).setpoint);
    auto in = vertical_input(1);
    if (kind == 0) {in.manual_abort = true;}
    if (kind == 1) {in.now_s = 999.;}
    if (kind == 2) {in.now_s = 1000.;}
    if (kind == 3) {in.horizontal.tracking.dt_s = NAN;}
    if (kind == 4) {in.body.position_ned_m.x() = INFINITY;}
    if (kind == 5) {in.body.position_ned_m.x() = 1e300;}
    if (kind == 6) {in.horizontal.yaw_rad = NAN;}
    if (kind == 7) {in.body.orientation_body_to_ned.w() = 2.;}
    const auto failed = task.update(in); EXPECT_EQ(failed.after, FrozenVerticalState::Abort);
    EXPECT_FALSE(failed.setpoint); EXPECT_FALSE(failed.horizontal);
    EXPECT_FALSE(task.update(vertical_input(2)).setpoint);
  }
}

TEST(FrozenBaselineVertical, OriginalClassesReproduceLockedWaitReferenceMotion)
{
  FrozenBaselineVerticalTask task(kModes[0], true, true);
  LandingWindow window(frozen_vertical_profiles::window());
  RelativeDescentController descent(frozen_vertical_profiles::descent());
  FrozenVerticalState state = FrozenVerticalState::Track; bool locked = false, observed = false;
  double h = .6; auto trace = fresh("original_lock_audit.csv");
  trace << "step,before,after,locked,window,actual_ref,original_ref,original_phase\n";
  for (int k = 0; k < 240; ++k) {
    auto in = vertical_input(k, h);
    if (k == 24) {in.short_visual_loss = true; in.horizontal.tracking.visual_fresh = false;}
    LandingWindowResult w;
    if (state != FrozenVerticalState::Track) {
      w = window.update({in.horizontal.tracking.visual_fresh, true, true, 0., 0., 0., 0., 0., h, in.now_s});
    }
    const bool start = state == FrozenVerticalState::Wait && !locked && w.window_open;
    std::optional<RelativeDescentOutput> original;
    // 原node may_start_descent含锁，continue_relative_height_hold和update_relative_descent不含锁。
    if (state == FrozenVerticalState::Descend || state == FrozenVerticalState::TestHeight ||
      state == FrozenVerticalState::Recover || start || (state == FrozenVerticalState::Wait && descent.initialized()))
    {
      original = descent.update({h, w.window_open, true,
        state == FrozenVerticalState::Recover || (!in.horizontal.tracking.visual_fresh && in.short_visual_loss), .05});
      ASSERT_TRUE(original);
    }
    const auto before = state; const auto actual = task.update(in); ASSERT_TRUE(actual.setpoint);
    if (state == FrozenVerticalState::Track) {state = FrozenVerticalState::Wait; window.reset(); descent.reset();}
    else if (start) {state = FrozenVerticalState::Descend;}
    else if (original) {
      if (state == FrozenVerticalState::Recover && original->phase == RelativeDescentPhase::kPaused && original->height_reference_m >= 2.) {
        state = FrozenVerticalState::Wait; locked = true; window.reset();
      } else if (original->phase == RelativeDescentPhase::kRecovering) {state = FrozenVerticalState::Recover;}
      else if (state == FrozenVerticalState::Descend && original->phase == RelativeDescentPhase::kTestHeightHold) {state = FrozenVerticalState::TestHeight;}
      EXPECT_NEAR(actual.height_reference_m, original->height_reference_m, 1e-9);
      h = original->height_reference_m;
      observed |= locked && state == FrozenVerticalState::Wait && original->phase == RelativeDescentPhase::kDescending;
    }
    EXPECT_EQ(actual.before, before); EXPECT_EQ(actual.after, state); EXPECT_EQ(actual.reentry_locked, locked);
    trace << k << ',' << static_cast<int>(before) << ',' << static_cast<int>(state) << ',' << locked << ',' << w.window_open
      << ',' << actual.height_reference_m << ',' << (original ? original->height_reference_m : 0.) << ','
      << (original ? static_cast<int>(original->phase) : -1) << '\n';
  }
  EXPECT_TRUE(observed);
}

TEST(FrozenBaselineVertical, FifteenHeightDrivenFinitePrecontactEpisodes)
{
  auto controls = fresh("controls.csv"), plant = fresh("plant.csv"), points = fresh("points.csv");
  auto tasklog = fresh("task.csv"), margins = fresh("margins.csv"), metrics = fresh("metrics.csv"), trial = fresh("boundary_trials.csv");
  controls << "group,step,dt,scale,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,spx,spy,spz,svx,svy,svz,sax,say,saz,yaw,yawspeed,ovx,ovy,ovz,oax,oay,oaz,tx,ty,tz,dqw,dqx,dqy,dqz,wx,wy,wz,T,body_tz\n";
  plant << "group,step,time,px,py,pz,vx,vy,vz,qw,qx,qy,qz\n";
  points << "group,step,gpx,gpy,gpz,gvx,gvy,gvz,gax,gay,gaz,qw,qx,qy,qz,pwx,pwy,pwz,prevT,px,py,pz,vx,vy,vz,ax,ay,az\n";
  tasklog << "group,step,time,before,after,window,reject,duration,held,locked,ref,descend_phase,final_phase,touchdown,detector_after,called,success,warm,used_rule,wall_s,api_s,native_s\n";
  margins << "group,step,time"; for (int j = 0; j < 39; ++j) {margins << ",p" << j;}
  for (int j = 0; j < 42; ++j) {margins << ",t" << j;} margins << '\n';
  metrics << "group,scene,profile,commands,steps,end_time,stop_reason,min_path,min_terminal,min_gap,wall_max,miss50ms,landing_success\n";
  trial << "group,step,time,px,py,pz,vx,vy,vz,qw,qx,qy,qz,min_gap\n";
  const auto parameters = TerminalNominalModel::synthetic_development_parameters();
  auto physical = fresh("physical.csv"); physical << "index,value\n";
  const auto packed = TerminalNominalModel::pack_parameters(parameters);
  for (int j = 0; j < packed.size(); ++j) {physical << j << ',' << packed[j] << '\n';}
  for (int profile = 0; profile < 3; ++profile) {for (int id = 0; id < 5; ++id) {
    const std::string group = "profile" + std::to_string(profile) + "_scene" + std::to_string(id);
    FrozenBaselineVerticalTask task(kModes[profile], true, true); NativePositionRateAdapter native(kScale);
    const auto motion = scene(id); TerminalNominalState x; x.position_com_ned_m = {.04, -.025, -5.};
    x.orientation_body_frd_to_ned = Eigen::Quaterniond(Eigen::AngleAxisd(.005, Eigen::Vector3d::UnitX()) * Eigen::AngleAxisd(-.007, Eigen::Vector3d::UnitY()));
    TerminalNominalControl previous{14.715, Eigen::Vector3d::Zero()}; state_record(plant, group, 0, x);
    double min_path = INFINITY, min_terminal = INFINITY, min_gap = INFINITY, wall_max = 0.;
    int small_steps = 0, commands = 0, misses = 0; std::string stop = "BUDGET_EXPIRED"; bool stopped = false;
    for (int k = 0; k < 600 && !stopped; ++k) {
      const double t = k*.05; const auto start = std::chrono::steady_clock::now();
      RigidPointKinematics com; com.position_ned_m = x.position_com_ned_m; com.velocity_ned_mps = x.velocity_com_ned_mps;
      com.acceleration_ned_mps2 = 9.81*Eigen::Vector3d::UnitZ() - previous.collective_thrust_n/1.5*(x.orientation_body_frd_to_ned*Eigen::Vector3d::UnitZ());
      const auto body = shift_rigid_body_point(com, x.orientation_body_frd_to_ned, previous.body_rate_sp_frd_radps,
        Eigen::Vector3d::Zero(), -parameters.r_bg_body_m); ASSERT_TRUE(body);
      const auto source = TerminalSyntheticDeckTrajectory::generate(motion, t, 20260923, 1000., "EXPLICIT_SYNTHETIC_BASELINE_VERTICAL");
      ASSERT_TRUE(TerminalSyntheticDeckTrajectory::validate(source, 20260923));
      auto in = vertical_input(k); auto & estimate = *in.horizontal.tracking.estimated_state;
      estimate.position_ned = source.nodes[0].position_ned_m; estimate.velocity_ned = source.nodes[0].velocity_ned_mps;
      in.body.position_ned_m = body->position_ned_m; in.body.velocity_ned_mps = body->velocity_ned_mps;
      in.body.acceleration_ned_mps2 = body->acceleration_ned_mps2; in.body.orientation_body_to_ned = x.orientation_body_frd_to_ned;
      // source采用甲板Up轴；原window的roll/pitch对应水平FRD姿态，先去除固定Rx(pi)。
      const auto dq = source.nodes[0].orientation_deck_up_to_ned * Eigen::Quaterniond(0., 1., 0., 0.);
      in.deck_roll_rad = std::atan2(2*(dq.w()*dq.x()+dq.y()*dq.z()), 1-2*(dq.x()*dq.x()+dq.y()*dq.y()));
      in.deck_pitch_rad = std::asin(std::clamp(2*(dq.w()*dq.y()-dq.z()*dq.x()), -1., 1.));
      in.deck_vertical_velocity_ned_mps = estimate.velocity_ned.z(); DeckMotionPrediction prediction;
      for (int j = 0; j <= 20; ++j) {
        DeckMotionPredictionPoint p; p.relative_time_s = j*.05;
        p.position_ned_m = source.nodes[j].position_ned_m - body->position_ned_m; prediction.points.push_back(p);
      }
      in.horizontal.prediction = prediction;
      const auto call_start = std::chrono::steady_clock::now(); const auto out = task.update(in);
      const auto middle = std::chrono::steady_clock::now(); ASSERT_TRUE(out.setpoint) << group << '/' << k;
      const auto applied = native.update(in.body, *out.setpoint, .05); const auto end = std::chrono::steady_clock::now(); ASSERT_TRUE(applied);
      const double api_s = std::chrono::duration<double>(middle-call_start).count();
      const double native_s = std::chrono::duration<double>(end-middle).count();
      const double wall = std::chrono::duration<double>(end-start).count(); wall_max = std::max(wall_max, wall); misses += wall > .05;
      tasklog << group << ',' << k << ',' << t << ',' << static_cast<int>(out.before) << ',' << static_cast<int>(out.after)
        << ',' << out.window.window_open << ',' << out.window.reject_reasons << ',' << out.window.satisfied_duration_s
        << ',' << out.held_latest_position << ',' << out.reentry_locked << ',' << out.height_reference_m
        << ',' << (out.descent ? static_cast<int>(out.descent->phase) : -1) << ',' << (out.final ? static_cast<int>(out.final->phase) : -1)
        << ',' << static_cast<int>(out.touchdown.status) << ',' << static_cast<int>(out.detector_after_control.status)
        << ',' << out.horizontal->mpc.solver_called << ',' << out.horizontal->mpc.success
        << ',' << out.horizontal->mpc.warm_start_applied << ',' << out.horizontal->selected_rule_fallback << ',' << wall << ',' << api_s << ',' << native_s << '\n';
      points << group << ',' << k; values(points, com.position_ned_m); values(points, com.velocity_ned_mps); values(points, com.acceleration_ned_mps2);
      const auto & q = x.orientation_body_frd_to_ned; points << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z();
      values(points, previous.body_rate_sp_frd_radps); points << ',' << previous.collective_thrust_n;
      values(points, body->position_ned_m); values(points, body->velocity_ned_mps); values(points, body->acceleration_ned_mps2); points << '\n';
      controls << group << ',' << k << ",0.05,29.43"; values(controls, in.body.position_ned_m); values(controls, in.body.velocity_ned_mps); values(controls, in.body.acceleration_ned_mps2);
      controls << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z(); const auto & sp = *out.setpoint;
      values(controls, sp.position); values(controls, sp.velocity); values(controls, sp.acceleration); controls << ',' << sp.yaw << ',' << sp.yawspeed;
      controls << ',' << applied->local.vx << ',' << applied->local.vy << ',' << applied->local.vz; values(controls, applied->local.acceleration);
      values(controls, applied->local.thrust); values(controls, applied->attitude.q_d); values(controls, applied->body_rate_frd_radps);
      controls << ',' << applied->collective_thrust_n << ',' << applied->attitude.thrust_body[2] << '\n'; ++commands;
      TerminalNominalControl u{applied->collective_thrust_n, applied->body_rate_frd_radps};
      for (int j = 0; j < 10; ++j) {
        TerminalNominalState next, exact; ASSERT_TRUE(TerminalContinuousPlant::step(x, u, parameters, .005, &next));
        ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(x, u, parameters, .005, &exact));
        EXPECT_LE((TerminalNominalModel::pack_state(next)-TerminalNominalModel::pack_state(exact)).cwiseAbs().maxCoeff(), 1e-10);
        const int step = small_steps + 1; TerminalContinuousEvaluation e;
        ASSERT_TRUE(TerminalContinuousPlant::evaluate(next, u, previous, parameters, motion, step*.005, &e));
        const double gap = *std::min_element(e.gap_m.begin(), e.gap_m.end());
        if (gap <= 0.) {
          trial << group << ',' << step << ',' << step*.005; values(trial, next.position_com_ned_m); values(trial, next.velocity_com_ned_mps);
          trial << ',' << next.orientation_body_frd_to_ned.w() << ',' << next.orientation_body_frd_to_ned.x()
            << ',' << next.orientation_body_frd_to_ned.y() << ',' << next.orientation_body_frd_to_ned.z() << ',' << gap << '\n';
          stop = "PRECONTACT_MODEL_LIMIT"; stopped = true; break;
        }
        x = next; ++small_steps; min_gap = std::min(min_gap, gap); state_record(plant, group, small_steps, x);
        Eigen::Matrix<double,39,1> pm; Eigen::Matrix<double,42,1> tm;
        ASSERT_TRUE(TerminalNominalModel::path_margins(x, previous, u, e.deck, parameters, &pm));
        ASSERT_TRUE(TerminalNominalModel::terminal_margins(x, u, e.deck, parameters, &tm));
        min_path = std::min(min_path, pm.minCoeff()); min_terminal = std::min(min_terminal, tm.minCoeff());
        margins << group << ',' << small_steps << ',' << small_steps*.005; values(margins, pm); values(margins, tm); margins << '\n';
      }
      previous = u;
    }
    metrics << group << ',' << id << ',' << profile << ',' << commands << ',' << small_steps << ',' << small_steps*.005
      << ',' << stop << ',' << min_path << ',' << min_terminal << ',' << min_gap << ',' << wall_max << ',' << misses << ",null\n";
  }}
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
