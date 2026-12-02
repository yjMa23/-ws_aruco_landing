// SPDX-License-Identifier: Apache-2.0
#include <iostream>
#include <stdexcept>

#include <nlohmann/json.hpp>
#include "contact_postcapture_evaluator.hpp"
#include "contact_window_interface_offline/window_safety.hpp"

namespace
{
using namespace aruco_precision_landing_cpp;
using J = nlohmann::json;
using V = Eigen::Vector3d;
using E = ContactPostcaptureEvaluator;
constexpr double origin = 1000., begin = 1001.8, end = 1002., dt = .005, hold = .05;
constexpr double local_begin = 1.8, local_end = 2., lambda = 10.;
constexpr char source[] = "LOCAL_ZOH";
constexpr char node_source[] = "KNOWN_MOTION_SYNTHETIC_analytic_heave_roll";

void need(bool pass, const char * reason)
{
  if (!pass) {throw std::runtime_error(reason);}
}

template<typename Derived>
J array(const Eigen::MatrixBase<Derived> & a)
{
  return std::vector<double>(a.derived().data(), a.derived().data() + a.size());
}

V vector(const J & a)
{
  auto v = a.get<std::array<double, 3>>();
  return {v[0], v[1], v[2]};
}

TerminalNominalControl command(const J & a)
{
  auto u = a.get<std::array<double, 4>>();
  return {u[0], V(u[1], u[2], u[3])};
}

J pack(const TerminalNominalControl & u) {return array(TerminalNominalModel::pack_control(u));}
J pack(const PostcaptureState & s) {return {{"packed", array(E::pack(s))}, {"contacted", s.contacted}};}
J pack(const PostcaptureCacheIdentity & i)
{
  return {{"epoch", i.epoch}, {"source_epoch", i.source_epoch}, {"sequence", i.adoption_sequence},
    {"source", i.source}, {"created_abs_s", i.created_time_s},
    {"adopted_abs_s", i.adopted_time_s}, {"input_abs_s", i.input_time_s}};
}
J optional_bool(std::optional<bool> q) {return q ? J(*q) : J(nullptr);}

struct Cache
{
  PostcaptureCacheIdentity id;
  TerminalNominalControl u;
};

struct Node
{
  std::uint64_t epoch, sequence;
  std::string source;
  double time, issued;
  TerminalDeckNode deck;
  V acceleration, alpha_world;
};

struct Setup
{
  TerminalNominalParameters model;
  PostcaptureParameters contact;
  TerminalSyntheticDeckParameters motion;
  PostcaptureState state;
  Cache previous;
  std::uint64_t epoch;
  double z_target;
};

Setup setup(const J & in)
{
  Setup s{};
  const auto & c = in.at("model");
  auto & m = s.model;
  m.evidence = in.at("evidence");
  m.mass_kg = c.at("mass_kg");
  m.gravity_mps2 = c.at("gravity_mps2");
  m.r_bg_body_m = vector(c.at("r_bg_body_m"));
  m.r_bc_body_m = vector(c.at("r_bc_body_m"));
  m.r_dc_deck_m = vector(in.at("target"));
  m.deck_half_length_x_m = c.at("deck_half_length_x_m");
  m.deck_half_width_y_m = c.at("deck_half_width_y_m");
  m.restitution = c.at("restitution");
  m.smooth_positive_epsilon_mps = c.at("smooth_positive_epsilon_mps");
  for (int i = 0; i < 3; ++i) {
    m.inertia_com_body_kgm2.row(i) = vector(c.at("inertia_com_body_kgm2").at(i));
  }
  for (int i = 0; i < 4; ++i) {
    m.support_points_body_m[i] = vector(c.at("support_points_body_m").at(i));
  }
  const auto & scene = in.at("scene");
  need(scene.at("id") == "analytic_heave_roll" && scene.at("seed") == 0 &&
    scene.at("plant_step_s") == dt && scene.at("planning_step_s") == hold &&
    in.at("origin") == origin && in.at("deadline") == end && in.at("start") == begin,
    "FROZEN_SCENE");
  const auto k = scene.at("contact").get<std::array<double, 5>>();
  s.contact = {k[0], k[1], k[2], k[3], k[4]};
  const auto h = vector(scene.at("heave")), r = vector(scene.at("roll"));
  s.motion.motion = TerminalSyntheticDeckMotion::kCombined;
  s.motion.heave_amplitude_m = h.x();
  s.motion.heave_angular_frequency_radps = h.y();
  s.motion.heave_phase_rad = h.z();
  s.motion.roll_amplitude_rad = r.x();
  s.motion.roll_angular_frequency_radps = r.y();
  s.motion.roll_phase_rad = r.z();
  const auto & x = in.at("state");
  const auto q = x.at("q").get<std::array<double, 4>>();
  s.state = {{vector(x.at("p")), vector(x.at("v")), Eigen::Quaterniond(q[0], q[1], q[2], q[3])},
    vector(x.at("omega")), x.at("contacted")};
  s.epoch = in.at("epoch");
  const auto & p = in.at("previous");
  need(p.at("identity") == "SEALED_FIXED:35" && p.at("epoch") == s.epoch &&
    p.at("sequence") == 35 && p.at("created_abs_s") == 1001.75 &&
    p.at("adopted_abs_s") == 1001.75, "ARCHIVE_PREVIOUS_IDENTITY");
  s.previous = {{s.epoch, s.epoch, 35, "SEALED_FIXED", 1001.75, 1001.75, 1001.75},
    command(p.at("u"))};
  s.z_target = m.r_dc_deck_m.z() + (m.r_bc_body_m - m.r_bg_body_m).z() -
    2. * m.mass_kg * m.gravity_mps2 * std::sin(r.x()) / (4. * k[0] * k[2]);
  return s;
}

double tick_time(unsigned tick) {return local_begin + tick * hold;}

// 仅签发本 tick 的解析节点。振幅、频率与相位不会传入反馈函数。
Node issue(const Setup & s, const PostcaptureEvaluation & e, unsigned tick)
{
  const double t = tick_time(tick), now = origin + t;
  const auto & m = s.motion;
  const double wh = m.heave_angular_frequency_radps, wr = m.roll_angular_frequency_radps;
  const double roll = m.roll_amplitude_rad * std::sin(wr * t + m.roll_phase_rad);
  return {s.epoch, 36 + tick, node_source, now, now, e.original.deck,
    V(0., 0., -wh * wh * e.original.deck.position_ned_m.z()), V(-wr * wr * roll, 0., 0.)};
}

/** @brief 只依据已签发同刻节点和原模型导数计算一次 SI 请求及原投影。
 *  身份、当前状态或几何非法时抛出具名错误。无模型推进及外部副作用。
 */
TerminalNominalControl feedback(double now, unsigned tick, std::uint64_t epoch,
  const Node * node, const PostcaptureState & s, const Cache * old,
  const PostcaptureEvaluation & e, const TerminalNominalParameters & m,
  double z_target, double tau, TerminalNominalControl & request)
{
  need(std::isfinite(now), "INVALID_TIME");
  need(now < end, "DEADLINE_EXPIRED");
  need(tick < 4 && now == origin + tick_time(tick), "INVALID_TICK_TIME");
  need(node && std::isfinite(node->issued) && node->issued <= now, "FORECAST_NOT_ISSUED");
  need(node->time == now && node->issued == now, "FORECAST_STALE_OR_WRONG_TIME");
  need(node->epoch == epoch && node->sequence == 36 + tick &&
    node->source == node_source, "FORECAST_IDENTITY");
  need(old, "MISSING_PREVIOUS");
  const double prior = tick == 0 ? 1001.75 : origin + tick_time(tick - 1);
  need(E::valid_identity(old->id) && old->id.epoch == epoch &&
    old->id.adoption_sequence == 35 + tick && old->id.source == (tick ? source : "SEALED_FIXED") &&
    old->id.created_time_s == prior && old->id.adopted_time_s == prior &&
    old->id.input_time_s == prior, "PREVIOUS_IDENTITY");
  const Eigen::Vector4d u = TerminalNominalModel::pack_control(old->u);
  need(u.allFinite() && u[0] >= 0. && u[0] <= 30. &&
    (u.tail<3>().array().abs() <= 1.5).all(), "INVALID_PREVIOUS");
  need(s.contacted, "NOT_CONTACTED");
  need(E::pack(s).allFinite() && TerminalNominalModel::validate_state(s.physical) &&
    std::abs(s.physical.orientation_body_frd_to_ned.norm() - 1.) <= 1e-10, "INVALID_STATE");
  need(e.derivative.allFinite() && E::sampled_quiet(true, e, m).has_value(), "INVALID_EVALUATION");
  for (const auto & p : e.rho) {
    need(std::abs(p.x()) <= m.deck_half_length_x_m &&
      std::abs(p.y()) <= m.deck_half_width_y_m, "OUTSIDE_FOOTPRINT");
  }
  const auto & deck = node->deck;
  need(deck.position_ned_m.allFinite() && deck.velocity_ned_mps.allFinite() &&
    deck.angular_velocity_deck_radps.allFinite() && node->acceleration.allFinite() &&
    node->alpha_world.allFinite() &&
    std::abs(deck.orientation_deck_up_to_ned.norm() - 1.) <= 1e-10, "INVALID_GEOMETRY");
  const Eigen::Matrix3d r = s.physical.orientation_body_frd_to_ned.toRotationMatrix();
  const Eigen::Matrix3d d = deck.orientation_deck_up_to_ned.toRotationMatrix();
  const Eigen::Matrix3d flip = V(1., -1., -1.).asDiagonal();
  const V n = d.col(2), w = d * deck.angular_velocity_deck_radps;
  const double alignment = n.dot(-r.col(2));
  need(window_safety::feedback_alignment_safe(alignment), "UNSAFE_ALIGNMENT");
  const Eigen::AngleAxisd error(r.transpose() * d * flip);
  need(std::isfinite(error.angle()) && error.angle() < std::acos(-1.) - 1e-10, "INVALID_GEOMETRY");
  // 法向本身随甲板转动，法向加速度需保留两个乘积求导项。
  const V nd = w.cross(n), ndd = node->alpha_world.cross(n) + w.cross(nd);
  const V p = s.physical.position_com_ned_m - deck.position_ned_m;
  const V v = s.physical.velocity_com_ned_mps - deck.velocity_ned_mps;
  const double zd = n.dot(v) + nd.dot(p);
  const double a_old = n.dot(e.derivative.segment<3>(3) - node->acceleration) +
    2. * nd.dot(v) + ndd.dot(p);
  const double a_ref = -2. * lambda * zd - lambda * lambda * (n.dot(p) - z_target);
  const V alpha = r.transpose() * node->alpha_world +
    2. * lambda * (r.transpose() * w - s.omega_body_radps) +
    lambda * lambda * error.angle() * error.axis();
  request = {u[0] + m.mass_kg * (a_ref - a_old) / alignment,
    u.tail<3>() + tau * (alpha - e.derivative.tail<3>())};
  const auto projected = window_safety::project(old->u, request);
  need(projected.has_value(), "INVALID_PROJECTION");
  return *projected;
}

PostcaptureEvaluation evaluate(const Setup & s, const PostcaptureState & x,
  const TerminalNominalControl & u, const TerminalNominalControl & old, double t)
{
  PostcaptureEvaluation e;
  need(E::evaluate(x, u, old, s.model, s.contact, s.motion, t, &e), "ORIGINAL_EVALUATION_FAILURE");
  return e;
}

J metrics(const Setup & s, const PostcaptureEvaluation & e)
{
  J j{{"normal_n", array(e.normal_force_n)}, {"attitude_rad", array(e.original.attitude_error_rad)},
    {"rate_radps", array(e.original.angular_rate_error_deck_radps)},
    {"derivative", array(e.derivative)}, {"integral_rate", array(e.integral_rate)},
    {"energy_j", e.energy_j}, {"path39", e.original.path_margins},
    {"loaded_feet", (e.normal_force_n.array() > 0.).count()},
    {"quiet", optional_bool(E::sampled_quiet(true, e, s.model))}};
  for (unsigned i = 0; i < 4; ++i) {
    j["rho_m"].push_back(array(e.rho[i]));
    j["separated_feet"].push_back(e.rho[i].z() > 0.);
    j["relative_mps"].push_back(array(e.relative_velocity[i]));
    j["force_ned_n"].push_back(array(e.force_ned[i]));
  }
  return j;
}

void emit(const J & j) {std::cout << j.dump() << std::endl;}

void check(const Setup & s, const J & in)
{
  const auto e = evaluate(s, s.state, s.previous.u, s.previous.u, local_begin);
  need(E::sampled_quiet(true, e, s.model) == true, "INITIAL_NOT_QUIET");
  const auto node = issue(s, e, 0);
  TerminalNominalControl req;
  auto law = [&](double now, const Node * n, const Cache * old, const PostcaptureState & x,
      const PostcaptureEvaluation * evaluation = nullptr) {
    return feedback(now, 0, s.epoch, n, x, old,
      evaluation ? *evaluation : e, s.model, s.z_target, s.contact.rate_time_constant_s, req);
  };
  const auto actual = law(begin, &node, &s.previous, s.state);
  const auto ref = TerminalNominalModel::pack_control(command(in.at("first_command")));
  const double request_error = (TerminalNominalModel::pack_control(req) - ref).cwiseAbs().maxCoeff();
  const double adopted_error = (TerminalNominalModel::pack_control(actual) - ref).cwiseAbs().maxCoeff();
  const auto adopted_eval = evaluate(s, s.state, actual, s.previous.u, local_begin);
  need(E::sampled_quiet(true, adopted_eval, s.model) == true, "INITIAL_ADOPT_NOT_QUIET");
  emit({{"kind", "INITIAL_CHECK"}, {"request_error_si", request_error},
    {"adopted_error_si", adopted_error}, {"requested", pack(req)}, {"adoptable", pack(actual)},
    {"metrics", metrics(s, adopted_eval)}});
  need(request_error <= 1e-10 && adopted_error <= 1e-10, "FIRST_COMMAND_MISMATCH");

  auto rejects = [&](const char * expected, auto fixture) {
    try {fixture();} catch (const std::runtime_error & err) {
      need(std::string(err.what()) == expected, "WRONG_REJECTION");
      emit({{"kind", "NEGATIVE_CHECK"}, {"rejection", expected}});
      return;
    }
    throw std::runtime_error("NEGATIVE_CHECK_ACCEPTED");
  };
  auto run = [&](const Node * n, const Cache * p, const PostcaptureState & x) {
    return law(begin, n, p, x);
  };
  Node n = node;
  Cache p = s.previous;
  PostcaptureState x = s.state;
  rejects("FORECAST_NOT_ISSUED", [&] {run(nullptr, &p, x);});
  n.issued = begin + hold;
  rejects("FORECAST_NOT_ISSUED", [&] {run(&n, &p, x);});
  n.issued = begin - hold;
  rejects("FORECAST_STALE_OR_WRONG_TIME", [&] {run(&n, &p, x);});
  n = node; n.time -= hold;
  rejects("FORECAST_STALE_OR_WRONG_TIME", [&] {run(&n, &p, x);});
  n = node; ++n.epoch;
  rejects("FORECAST_IDENTITY", [&] {run(&n, &p, x);});
  n = node; ++n.sequence;
  rejects("FORECAST_IDENTITY", [&] {run(&n, &p, x);});
  n = node;
  rejects("MISSING_PREVIOUS", [&] {run(&n, nullptr, x);});
  ++p.id.adoption_sequence;
  rejects("PREVIOUS_IDENTITY", [&] {run(&n, &p, x);});
  p = s.previous; ++p.id.source_epoch;
  rejects("PREVIOUS_IDENTITY", [&] {run(&n, &p, x);});
  p = s.previous; p.id.adopted_time_s = begin;
  rejects("PREVIOUS_IDENTITY", [&] {run(&n, &p, x);});
  p = s.previous; p.u.collective_thrust_n = std::numeric_limits<double>::infinity();
  rejects("INVALID_PREVIOUS", [&] {run(&n, &p, x);});
  p = s.previous;
  x.physical.position_com_ned_m.x() = std::numeric_limits<double>::quiet_NaN();
  rejects("INVALID_STATE", [&] {run(&n, &p, x);});
  x = s.state; x.contacted = false;
  rejects("NOT_CONTACTED", [&] {run(&n, &p, x);});
  x = s.state;
  rejects("DEADLINE_EXPIRED", [&] {law(end, &n, &p, x);});
  rejects("INVALID_TICK_TIME", [&] {law(begin + dt, &n, &p, x);});
  auto outside = e;
  outside.rho[0].x() = 2. * s.model.deck_half_length_x_m;
  rejects("OUTSIDE_FOOTPRINT", [&] {law(begin, &n, &p, x, &outside);});
  n.deck.orientation_deck_up_to_ned = x.physical.orientation_body_frd_to_ned;
  rejects("UNSAFE_ALIGNMENT", [&] {run(&n, &p, x);});
}

void run(const Setup & s, int & adoptions, int & steps, int & accepted, double & last)
{
  auto x = s.state;
  auto old = s.previous;
  PostcaptureDwellExclusion exclusion(local_begin);
  emit({{"kind", "START"}, {"absolute_s", begin}, {"epoch_s", local_begin},
    {"state", pack(x)}, {"preset_previous", pack(old.u)}, {"preset_origin", pack(old.id)},
    {"physical_first_contact", "NOT_APPLICABLE"},
    {"deck_half_extent_m", {s.model.deck_half_length_x_m, s.model.deck_half_width_y_m}}});
  for (unsigned tick = 0; tick < 4; ++tick) {
    const double t = tick_time(tick), now = origin + t;
    const auto e = evaluate(s, x, old.u, old.u, t);
    const auto n = issue(s, e, tick);
    TerminalNominalControl request;
    const auto u = feedback(now, tick, s.epoch, &n, x, &old, e, s.model, s.z_target,
      s.contact.rate_time_constant_s, request);
    const auto adopted_eval = evaluate(s, x, u, old.u, t);
    const auto quiet = E::sampled_quiet(true, adopted_eval, s.model);
    need(quiet.has_value(), "INVALID_ADOPT_METRICS");
    if (tick == 0) {need(exclusion.observe(t, quiet), "INVALID_DWELL_ORDER");}
    // 后续采用与上一接受端点是同一状态和同一 quiet 判定，重复时刻只进日志。
    const Cache active{{s.epoch, s.epoch, 36 + tick, source, now, now, now}, u};
    need(E::valid_identity(active.id), "ADOPTION_IDENTITY");
    ++adoptions;
    emit({{"kind", "ADOPT"}, {"absolute_s", now}, {"epoch_s", t}, {"state", pack(x)},
      {"identity", pack(active.id)}, {"previous_identity", tick ? pack(old.id) : J(nullptr)},
      {"old", pack(old.u)}, {"u", pack(u)}, {"requested", pack(request)},
      {"node", {{"source", n.source}, {"epoch", n.epoch}, {"sequence", n.sequence},
        {"issued_abs_s", n.issued}, {"node_abs_s", n.time},
        {"p_ned_m", array(n.deck.position_ned_m)}, {"v_ned_mps", array(n.deck.velocity_ned_mps)},
        {"q_xyzw", array(n.deck.orientation_deck_up_to_ned.coeffs())},
        {"omega_deck_radps", array(n.deck.angular_velocity_deck_radps)},
        {"accel_ned_mps2", array(n.acceleration)}, {"alpha_ned_radps2", array(n.alpha_world)}}},
      {"old_metrics", metrics(s, e)}, {"metrics", metrics(s, adopted_eval)}});
    for (unsigned j = 0; j < 10; ++j) {
      // 沿接受的半步端点取原积分器时钟，避免浮点重复时刻。
      const double start = last;
      PostcaptureStep step;
      ++steps;
      const bool ok = E::step(x, u, old.u, s.model, s.contact, s.motion, start, dt, &step);
      J points = J::array();
      bool in_order = true;
      for (const auto & p : step.dwell_points) {
        points.push_back({{"epoch_s", p.time_s}, {"quiet", optional_bool(p.quiet)}});
        in_order = exclusion.observe(p.time_s, p.quiet) && in_order;
      }
      const double reached = ok && !step.dwell_points.empty() ? step.dwell_points.back().time_s : start;
      PostcaptureEvaluation endpoint;
      const bool evaluated = ok && E::evaluate(step.next, u, old.u, s.model, s.contact,
        s.motion, reached, &endpoint);
      emit({{"kind", "STEP"}, {"start_epoch_s", start}, {"start_abs_s", origin + start},
        {"end_epoch_s", reached}, {"end_abs_s", origin + reached}, {"dt_s", dt},
        {"identity", pack(active.id)}, {"u", pack(u)}, {"old", pack(old.u)},
        {"before", pack(x)}, {"next_or_trial", pack(step.next)}, {"accepted", ok},
        {"metrics", evaluated ? metrics(s, endpoint) : J(nullptr)},
        {"internal", points}, {"integrals", array(step.integrals)}, {"post_dt", step.post_dt},
        {"internal_rejected", step.internal_rejected}, {"max_local_ratio", step.max_local_ratio},
        {"precontact_duration_s", step.precontact_duration_s}, {"first_contact", step.first_contact},
        {"failure", step.failure}});
      if (ok) {x = step.next; last = reached; ++accepted;}
      need(ok, step.failure.c_str());
      need(!step.first_contact && step.precontact_duration_s == 0. && x.contacted, "UNEXPECTED_EVENT");
      need(evaluated && E::sampled_quiet(true, endpoint, s.model).has_value(), "INVALID_ENDPOINT");
      for (const auto & p : endpoint.rho) {
        need(std::abs(p.x()) <= s.model.deck_half_length_x_m &&
          std::abs(p.y()) <= s.model.deck_half_width_y_m, "OUTSIDE_FOOTPRINT");
      }
      need(in_order, "INVALID_DWELL_ORDER");
    }
    old = active;
  }
  // 原积分器的累计浮点时钟与绝对截止点仅有舍入误差。
  need(std::abs(last - local_end) <= 1e-12 && origin + last == end, "DEADLINE_MISMATCH");
  const auto upper = exclusion.upper_bound_s(last);
  need(upper.has_value(), "INVALID_DWELL_BOUND");
  emit({{"kind", "DWELL_EXCLUSION"}, {"upper_s", *upper}, {"domain_end_epoch_s", last}});
}
}  // namespace

/** @brief 从 stdin 接收冻结输入。check 只评价点，run 最多推进原模型 40 步。
 *  逐行输出 adopted/accepted 证据，具名失败以非零码退出。
 */
int main(int argc, char ** argv)
{
  int adoptions = 0, steps = 0, accepted = 0;
  double last = local_begin;
  try {
    need(argc == 2, "USAGE_CHECK_OR_RUN");
    J in;
    std::cin >> in;
    const auto s = setup(in);
    if (std::string(argv[1]) == "check") {
      check(s, in);
      return 0;
    }
    need(std::string(argv[1]) == "run" && !in.contains("first_command"), "INVALID_RUN_INPUT");
    run(s, adoptions, steps, accepted, last);
  } catch (const std::exception & e) {
    emit({{"kind", "END"}, {"failure", e.what()}, {"adoptions", adoptions}, {"attempted", steps},
      {"accepted", accepted}, {"last_epoch_s", last}, {"last_abs_s", origin + last}});
    return 1;
  }
  emit({{"kind", "END"}, {"failure", ""}, {"adoptions", adoptions}, {"attempted", steps},
    {"accepted", accepted}, {"last_epoch_s", last}, {"last_abs_s", origin + last}});
}
