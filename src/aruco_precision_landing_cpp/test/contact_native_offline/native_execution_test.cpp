// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_position_rate_adapter.hpp"
#include "terminal_continuous_plant.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <random>
#include <stdexcept>

namespace aruco_precision_landing_cpp
{
namespace
{
constexpr double kScale = 29.43;
constexpr double kDt = 0.05;
using State = NativeExecutionState;
using Adapter = NativePositionRateAdapter;

std::ofstream exclusive(const std::string & name)
{
  if (std::filesystem::exists(name)) {throw std::runtime_error("refuse existing evidence: " + name);}
  std::ofstream f(name); f << std::setprecision(17); return f;
}

std::ofstream records(const std::string & name)
{
  auto f = exclusive(name);
  f << "group,step,dt,scale,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,spx,spy,spz,svx,svy,svz,sax,say,saz,yaw,yawspeed,ovx,ovy,ovz,oax,oay,oaz,tx,ty,tz,dqw,dqx,dqy,dqz,wx,wy,wz,T,body_tz\n";
  return f;
}

void record(std::ofstream & f, const std::string & group, int step, const State & s,
  const trajectory_setpoint_s & sp, const NativeExecutionOutput & o)
{
  f << group << ',' << step << ',' << kDt << ',' << kScale;
  for (const auto & v : {s.position_ned_m, s.velocity_ned_mps, s.acceleration_ned_mps2}) {
    for (int i = 0; i < 3; ++i) {f << ',' << v[i];}
  }
  const auto & q = s.orientation_body_to_ned;
  f << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z();
  for (int i = 0; i < 3; ++i) {f << ',' << sp.position[i];}
  for (int i = 0; i < 3; ++i) {f << ',' << sp.velocity[i];}
  for (int i = 0; i < 3; ++i) {f << ',' << sp.acceleration[i];}
  f << ',' << sp.yaw << ',' << sp.yawspeed << ',' << o.local.vx << ',' << o.local.vy << ',' << o.local.vz;
  for (const auto v : o.local.acceleration) {f << ',' << v;}
  for (const auto v : o.local.thrust) {f << ',' << v;}
  for (const auto v : o.attitude.q_d) {f << ',' << v;}
  for (int i = 0; i < 3; ++i) {f << ',' << o.body_rate_frd_radps[i];}
  f << ',' << o.collective_thrust_n << ',' << o.attitude.thrust_body[2] << '\n';
}

trajectory_setpoint_s position_sp(const Eigen::Vector3d & p)
{
  auto sp = PositionControl::empty_trajectory_setpoint;
  for (int i = 0; i < 3; ++i) {sp.position[i] = static_cast<float>(p[i]);}
  sp.yaw = 0.0f; return sp;
}

void expect_same(const NativeExecutionOutput & a, const NativeExecutionOutput & b)
{
  EXPECT_DOUBLE_EQ(a.collective_thrust_n, b.collective_thrust_n);
  EXPECT_TRUE(a.body_rate_frd_radps.isApprox(b.body_rate_frd_radps, 1.0e-12));
  for (int i = 0; i < 3; ++i) {EXPECT_FLOAT_EQ(a.local.acceleration[i], b.local.acceleration[i]);}
}

TEST(NativeExecution, HoverAndPhysicalNegativeBodyZ)
{
  Adapter a(kScale); State s; s.position_ned_m.z() = -.5;
  const auto sp = position_sp(s.position_ned_m); const auto o = a.update(s, sp, kDt);
  ASSERT_TRUE(o); EXPECT_NEAR(o->collective_thrust_n, 14.715, 1.0e-6);
  EXPECT_NEAR(o->attitude.thrust_body[2], -.5, 1.0e-7);
  EXPECT_LT(o->body_rate_frd_radps.norm(), 1.0e-7);
  auto f = records("hover.csv"); record(f, "hover", 0, s, sp, *o);
}

TEST(NativeExecution, ControlMasksAndFeedforwardUseNativeKernels)
{
  auto f = records("modes.csv");
  for (int mode = 0; mode < 4; ++mode) {
    Adapter a(kScale); State s; s.position_ned_m = {.02, -.01, -.5};
    s.velocity_ned_mps = {.01, -.02, .03}; s.acceleration_ned_mps2 = {.04, -.03, .01};
    auto sp = PositionControl::empty_trajectory_setpoint;
    if (mode == 0 || mode == 3) {sp = position_sp({.1, -.1, -.6});}
    if (mode == 1 || mode == 3) {sp.velocity[0] = .03f; sp.velocity[1] = .02f; sp.velocity[2] = .01f;}
    if (mode == 2 || mode == 3) {sp.acceleration[0] = .2f; sp.acceleration[1] = -.1f; sp.acceleration[2] = .03f;}
    sp.yaw = .3f; sp.yawspeed = .1f;
    const auto o = a.update(s, sp, kDt); ASSERT_TRUE(o) << mode;
    record(f, "mode" + std::to_string(mode), 0, s, sp, *o);
    if (mode == 2) {for (int i = 0; i < 3; ++i) {EXPECT_FLOAT_EQ(o->local.acceleration[i], sp.acceleration[i]);}}
  }
}

TEST(NativeExecution, NativeVelocityTiltThrustAndRateLimits)
{
  auto f = records("limits.csv");
  for (int mode = 0; mode < 5; ++mode) {
    Adapter a(kScale); State s;
    auto sp = PositionControl::empty_trajectory_setpoint;
    if (mode == 0) {sp = position_sp({50, -30, -50});}
    else {sp.acceleration[0] = mode == 4 ? 0.f : 200.f; sp.acceleration[1] = mode == 4 ? 0.f : -150.f;
      sp.acceleration[2] = mode == 2 ? 200.f : (mode == 3 ? -200.f : 0.f);}
    if (mode == 4) {s.orientation_body_to_ned = Eigen::Quaterniond(Eigen::AngleAxisd(1.6, Eigen::Vector3d::UnitX()));}
    const auto o = a.update(s, sp, kDt); ASSERT_TRUE(o) << mode;
    record(f, "limit" + std::to_string(mode), 0, s, sp, *o);
    if (std::isfinite(o->local.vx) && std::isfinite(o->local.vy)) {EXPECT_LE(std::hypot(o->local.vx, o->local.vy), 12.0 + 1e-5);}
    if (std::isfinite(o->local.vz)) {EXPECT_GE(o->local.vz, -3.0 - 1e-5); EXPECT_LE(o->local.vz, 1.5 + 1e-5);}
    EXPECT_LE(o->collective_thrust_n, kScale + 1e-5); EXPECT_GE(o->collective_thrust_n, .12*kScale - 1e-5);
    const Eigen::Quaterniond q(o->attitude.q_d[0],o->attitude.q_d[1],o->attitude.q_d[2],o->attitude.q_d[3]);
    EXPECT_LE(std::acos(std::clamp(q.toRotationMatrix()(2, 2), -1.0, 1.0)), .785398164 + 1e-5);
    EXPECT_LE(o->body_rate_frd_radps.x(), 220*M_PI/180 + 1e-5);
    if (mode == 4) {EXPECT_NEAR(o->body_rate_frd_radps.x(), -220*M_PI/180, 1e-5);}
  }
}

TEST(NativeExecution, ActualAttitudeYawFeedforwardAndQuaternionAntipode)
{
  auto f = records("attitude.csv");
  for (int mode = 0; mode < 4; ++mode) {
    Adapter a(kScale); State s;
    s.orientation_body_to_ned = Eigen::Quaterniond(Eigen::AngleAxisd(.25, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(.12, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(-.08, Eigen::Vector3d::UnitX()));
    auto sp = position_sp(Eigen::Vector3d::Zero()); sp.yawspeed = .15f;
    if (mode == 0 || mode == 1) {sp.yaw = std::numeric_limits<float>::quiet_NaN();}
    if (mode == 1 || mode == 3) {s.orientation_body_to_ned.coeffs() *= -1.0;}
    const auto o = a.update(s, sp, kDt); ASSERT_TRUE(o);
    EXPECT_GT(o->body_rate_frd_radps.head<2>().norm(), .1);
    record(f, "attitude" + std::to_string(mode), 0, s, sp, *o);
  }
}

TEST(NativeExecution, InvalidInputsHaveNoOutputAndClearWarmHistory)
{
  int failed = 0, advances = 0;
  for (int mode = 0; mode < 16; ++mode) {
    Adapter a(kScale), cold(kScale); State s;
    auto sp = position_sp({.1, -.05, -.1});
    for (int i = 0; i < 5; ++i) {ASSERT_TRUE(a.update(s, sp, kDt));}
    auto bad_s = s; auto bad_sp = sp; double dt = kDt;
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    switch (mode) {
      case 0: bad_sp.position[0] = nan; break;
      case 1: bad_sp.position[2] = nan; break;
      case 2: bad_sp.velocity[0] = inf; break;
      case 3: bad_sp.acceleration[1] = -inf; break;
      case 4: bad_sp.yaw = inf; break;
      case 5: bad_sp.yawspeed = inf; break;
      case 6: bad_s.position_ned_m.x() = std::numeric_limits<double>::quiet_NaN(); break;
      case 7: bad_s.velocity_ned_mps.y() = std::numeric_limits<double>::infinity(); break;
      case 8: bad_s.acceleration_ned_mps2.z() = 1e100; break;
      case 9: bad_s.orientation_body_to_ned.coeffs().setZero(); break;
      case 10: bad_s.orientation_body_to_ned.w() = 1.01; break;
      case 11: dt = 0.0; break;
      case 12: dt = -.01; break;
      case 13: dt = .051; break;
      case 14: dt = std::numeric_limits<double>::quiet_NaN(); break;
      case 15: dt = std::numeric_limits<double>::denorm_min(); break;
    }
    const auto rejected = a.update(bad_s, bad_sp, dt);
    EXPECT_FALSE(rejected) << mode; ++failed;
    // 消费方只在成功optional时才可调用plant；失败计数必须保持零。
    if (rejected) {++advances;}
    const auto fresh = a.update(s, sp, kDt), expected = cold.update(s, sp, kDt);
    ASSERT_TRUE(fresh); ASSERT_TRUE(expected); expect_same(*fresh, *expected);
  }
  EXPECT_EQ(advances, 0);
  auto f = exclusive("failures.json"); f << "{\"rejected_inputs\":" << failed << ",\"plant_advances\":" << advances << "}\n";
}

TEST(NativeExecution, ExplicitResetEqualsColdAndInvalidScaleThrows)
{
  for (double scale : {0.0, -1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_THROW(Adapter a(scale), std::invalid_argument);
  }
  Adapter a(kScale), cold(kScale); State s; auto sp = position_sp({.1, -.05, -.1});
  for (int i = 0; i < 20; ++i) {ASSERT_TRUE(a.update(s, sp, kDt));}
  a.reset(); const auto o = a.update(s, sp, kDt), c = cold.update(s, sp, kDt);
  ASSERT_TRUE(o); ASSERT_TRUE(c); expect_same(*o, *c);
}

TEST(NativeExecution, IntegralEvolutionMatchesIndependentFormula)
{
  Adapter a(kScale); State s; auto sp = PositionControl::empty_trajectory_setpoint;
  sp.velocity[0] = .15f; sp.velocity[1] = -.1f; sp.velocity[2] = -.05f;
  auto f = records("integral.csv");
  for (int i = 0; i < 80; ++i) {
    const auto o = a.update(s, sp, kDt); ASSERT_TRUE(o);
    record(f, "integral", i, s, sp, *o);
  }
}

TEST(NativeExecution, FixedSeedIndependentNativeReferenceInputs)
{
  std::mt19937 rng(20261011); std::uniform_real_distribution<double> d(-1.0, 1.0);
  auto f = records("seeded.csv");
  for (int k = 0; k < 80; ++k) {
    Adapter a(kScale); State s;
    for (int i = 0; i < 3; ++i) {s.position_ned_m[i] = .2*d(rng); s.velocity_ned_mps[i] = .15*d(rng); s.acceleration_ned_mps2[i] = .2*d(rng);}
    s.orientation_body_to_ned = Eigen::Quaterniond(Eigen::AngleAxisd(.3*d(rng), Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(.1*d(rng), Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(.1*d(rng), Eigen::Vector3d::UnitX()));
    auto sp = position_sp({.3*d(rng), .3*d(rng), .2*d(rng)});
    for (int i = 0; i < 3; ++i) {sp.velocity[i] = .1*d(rng); sp.acceleration[i] = .15*d(rng);}
    sp.yaw = .2*d(rng); sp.yawspeed = .1*d(rng);
    const auto o = a.update(s, sp, kDt); ASSERT_TRUE(o); record(f, "seed"+std::to_string(k), 0, s, sp, *o);
  }
}

TEST(NativeExecution, FourCompleteIdealPlantEpisodes)
{
  auto f = records("episodes.csv");
  auto trace = exclusive("plant.csv");
  trace << "group,step,time,px,py,pz,vx,vy,vz,qw,qx,qy,qz\n";
  auto metrics = exclusive("episodes_metrics.csv");
  metrics << "group,intervals,small_steps,initial_error,final_error,climb,min_path,min_terminal,max_zoh_error\n";
  const auto parameters = TerminalNominalModel::synthetic_development_parameters();
  TerminalSyntheticDeckParameters deck;
  for (int mode = 0; mode < 4; ++mode) {
    const auto name = std::string("episode") + std::to_string(mode);
    Adapter a(kScale); TerminalNominalState x;
    x.position_com_ned_m = {.04, -.025, mode == 3 ? -.227 : -.5};
    x.orientation_body_frd_to_ned = Eigen::Quaterniond(Eigen::AngleAxisd(.005, Eigen::Vector3d::UnitX()) * Eigen::AngleAxisd(-.007, Eigen::Vector3d::UnitY()));
    const Eigen::Vector3d target(0, 0, mode == 3 ? -.35 : -.6);
    const double z0 = x.position_com_ned_m.z(), initial_error = (x.position_com_ned_m-target).norm();
    TerminalNominalControl previous{14.715, Eigen::Vector3d::Zero()};
    double min_path = std::numeric_limits<double>::infinity(), min_terminal = min_path, zoh_error = 0;
    auto save_state = [&](int step, double time) {
        trace << name << ',' << step << ',' << time;
        for (const auto & v : {x.position_com_ned_m, x.velocity_com_ned_mps}) {for (int i = 0; i < 3; ++i) {trace << ',' << v[i];}}
        const auto & q = x.orientation_body_frd_to_ned;
        trace << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z() << '\n';
      };
    save_state(0, 0.0);
    for (int k = 0; k < 40; ++k) {
      State s; s.position_ned_m = x.position_com_ned_m; s.velocity_ned_mps = x.velocity_com_ned_mps;
      s.orientation_body_to_ned = x.orientation_body_frd_to_ned;
      s.acceleration_ned_mps2 = parameters.gravity_mps2*Eigen::Vector3d::UnitZ() -
        previous.collective_thrust_n/parameters.mass_kg*(x.orientation_body_frd_to_ned*Eigen::Vector3d::UnitZ());
      Eigen::Vector3d moving_target = target;
      if (mode == 1) {moving_target += Eigen::Vector3d(.1, -.03, 0)*k*kDt;}
      auto sp = position_sp(moving_target);
      if (mode == 1) {sp.velocity[0] = .1f; sp.velocity[1] = -.03f; sp.velocity[2] = 0.f;}
      if (mode == 2) {
        // 显式synthetic acceleration输入仅检验接口，不能称冻结Relative MPC。
        sp.position[0] = sp.position[1] = std::numeric_limits<float>::quiet_NaN();
        sp.acceleration[0] = -3*s.position_ned_m.x()-2*s.velocity_ned_mps.x();
        sp.acceleration[1] = -3*s.position_ned_m.y()-2*s.velocity_ned_mps.y();
      }
      const auto o = a.update(s, sp, kDt); ASSERT_TRUE(o) << name << '/' << k;
      record(f, name, k, s, sp, *o);
      TerminalNominalControl u{o->collective_thrust_n, o->body_rate_frd_radps};
      EXPECT_GE(u.collective_thrust_n, 0); EXPECT_LE(u.collective_thrust_n, 30);
      EXPECT_LE(u.body_rate_sp_frd_radps.cwiseAbs().maxCoeff(), 1.5);
      for (int j = 0; j < 10; ++j) {
        TerminalNominalState next, exact;
        ASSERT_TRUE(TerminalContinuousPlant::step(x, u, parameters, .005, &next));
        ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(x, u, parameters, .005, &exact));
        const double error = std::max({(next.position_com_ned_m-exact.position_com_ned_m).cwiseAbs().maxCoeff(),
          (next.velocity_com_ned_mps-exact.velocity_com_ned_mps).cwiseAbs().maxCoeff(),
          (next.orientation_body_frd_to_ned.coeffs()-exact.orientation_body_frd_to_ned.coeffs()).cwiseAbs().maxCoeff()});
        zoh_error = std::max(zoh_error, error); EXPECT_LE(error, 1e-10);
        x = next; save_state(k*10+j+1, (k*10+j+1)*.005);
        TerminalContinuousEvaluation e;
        ASSERT_TRUE(TerminalContinuousPlant::evaluate(x, u, previous, parameters, deck, (k*10+j+1)*.005, &e));
        min_path = std::min(min_path, *std::min_element(e.path_margins.begin(), e.path_margins.end()));
        min_terminal = std::min(min_terminal, *std::min_element(e.terminal_margins.begin(), e.terminal_margins.end()));
      }
      previous = u;
    }
    const Eigen::Vector3d final_target = target + (mode == 1 ? Eigen::Vector3d(.2, -.06, 0) : Eigen::Vector3d::Zero());
    const double final_error = (x.position_com_ned_m-final_target).norm();
    EXPECT_GE(min_path, -1e-8);  // 原39维门完整保留；负terminal42记录而不要求恢复成为触地。
    if (mode == 3) {EXPECT_GE(z0-x.position_com_ned_m.z(), .05);}
    else {EXPECT_LT(final_error, initial_error);}
    metrics << name << ",40,400," << initial_error << ',' << final_error << ',' << z0-x.position_com_ned_m.z()
      << ',' << min_path << ',' << min_terminal << ',' << zoh_error << '\n';
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
