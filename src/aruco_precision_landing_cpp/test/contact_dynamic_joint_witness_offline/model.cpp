// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "../terminal_nmpc_offline/terminal_continuous_plant.hpp"

#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>

namespace
{
using namespace aruco_precision_landing_cpp;
using Json = nlohmann::json;

TerminalNominalParameters parameters;
TerminalSyntheticDeckParameters motion;
std::array<double, 3> impact_limits;

Eigen::Vector3d vec(const Json & json)
{
  const auto data = json.get<std::array<double, 3>>();
  return Eigen::Map<const Eigen::Vector3d>(data.data());
}

TerminalNominalState state(const double * x)
{
  return {Eigen::Map<const Eigen::Vector3d>(x), Eigen::Map<const Eigen::Vector3d>(x + 3),
    Eigen::Quaterniond(x[6], x[7], x[8], x[9])};
}

TerminalNominalControl control(const double * u)
{
  return {u[0], Eigen::Map<const Eigen::Vector3d>(u + 1)};
}

bool advance(const TerminalNominalState & x, const TerminalNominalControl & u, double h,
  TerminalNominalState & y)
{
  if (h == 0.0) {
    y = x;
    return true;
  }
  return TerminalContinuousPlant::exact_zoh(x, u, parameters, h, &y);
}

bool evaluate(const TerminalNominalState & x, const TerminalNominalControl & u,
  const TerminalNominalControl & previous, double t, double * row)
{
  TerminalContinuousEvaluation result;
  if (!TerminalContinuousPlant::evaluate(x, u, previous, parameters, motion, t, &result)) {
    return false;
  }
  std::copy(result.path_margins.begin(), result.path_margins.end(), row);
  std::copy(result.terminal_margins.begin(), result.terminal_margins.end(), row + 39);
  const auto & rb = x.orientation_body_frd_to_ned;
  const auto & rd = result.deck.orientation_deck_up_to_ned;
  const Eigen::Vector3d n_body = rb.conjugate() * (rd * Eigen::Vector3d::UnitZ());
  const Eigen::Matrix3d inv_inertia = parameters.inertia_com_body_kgm2.inverse();
  for (int i = 0; i < 4; ++i) {
    const Eigen::Vector3d arm = parameters.support_points_body_m[i] - parameters.r_bg_body_m;
    const Eigen::Vector3d rho = rd.conjugate() *
      (x.position_com_ned_m + rb * arm - result.deck.position_ned_m);
    const Eigen::Vector3d foot_velocity =
      x.velocity_com_ned_mps + rb * u.body_rate_sp_frd_radps.cross(arm);
    // 甲板平面投影点的刚体速度，保留全向量供独立门和证据核对。
    const Eigen::Vector3d relative = rd.conjugate() *
      (foot_velocity - result.deck.velocity_ned_mps) -
      result.deck.angular_velocity_deck_radps.cross(Eigen::Vector3d{rho.x(), rho.y(), 0.0});
    Eigen::Map<Eigen::Vector3d>(row + 81 + 3 * i) = relative;
    const Eigen::Vector3d b = arm.cross(n_body);
    const double effective_mass = 1.0 / (1.0 / parameters.mass_kg + b.dot(inv_inertia * b));
    const double vn = result.normal_speed_mps[i];
    const double root = std::hypot(vn, parameters.smooth_positive_epsilon_mps);
    const double closing = 0.5 * (root - vn);
    row[93 + 3 * i] = 1.0 -
      (1.0 + parameters.restitution) * effective_mass * closing / impact_limits[0];
    row[94 + 3 * i] = 1.0 - 0.5 * effective_mass * closing * closing / impact_limits[1];
    row[95 + 3 * i] = 1.0 -
      (0.5 * (root + vn) + parameters.restitution * closing) / impact_limits[2];
  }
  row[105] = result.normal_center_speed_mps;
  row[106] = result.tangential_center_speed_mps;
  row[107] = result.raw_impulse_ns;
  row[108] = result.raw_energy_j;
  row[109] = result.raw_separating_speed_mps;
  return true;
}
}  // namespace

/** @brief 从已核对 SHA 的 JSON 文件初始化单进程只读合成模型，失败返回 0。 */
extern "C" int witness_configure(const char * config, const char * input)
{
  try {
    Json cfg, ref;
    std::ifstream(config) >> cfg;
    std::ifstream(input) >> ref;
    const auto & model = cfg.at("model");
    parameters.evidence = cfg.at("evidence");
    parameters.mass_kg = model.at("mass_kg");
    parameters.gravity_mps2 = model.at("gravity_mps2");
    for (int i = 0; i < 3; ++i) {
      parameters.inertia_com_body_kgm2.row(i) = vec(model.at("inertia_com_body_kgm2").at(i));
    }
    parameters.r_bg_body_m = vec(model.at("r_bg_body_m"));
    parameters.r_bc_body_m = vec(model.at("r_bc_body_m"));
    parameters.r_dc_deck_m = vec(ref.at("target_offset_deck_m"));
    for (int i = 0; i < 4; ++i) {
      parameters.support_points_body_m[i] = vec(model.at("support_points_body_m").at(i));
    }
    parameters.deck_half_length_x_m = model.at("deck_half_length_x_m");
    parameters.deck_half_width_y_m = model.at("deck_half_width_y_m");
    parameters.restitution = model.at("restitution");
    parameters.smooth_positive_epsilon_mps = model.at("smooth_positive_epsilon_mps");
    const auto & limits = cfg.at("constraints");
    impact_limits = {limits.at("impact_impulse_max_ns"), limits.at("impact_energy_max_j"),
      limits.at("impact_separating_speed_max_mps")};
    const auto & scene = ref.at("scene");
    motion.motion = TerminalSyntheticDeckMotion::kCombined;
    const auto heave = vec(scene.at("heave"));
    const auto roll = vec(scene.at("roll"));
    motion.heave_amplitude_m = heave.x();
    motion.heave_angular_frequency_radps = heave.y();
    motion.heave_phase_rad = heave.z();
    motion.roll_amplitude_rad = roll.x();
    motion.roll_angular_frequency_radps = roll.y();
    motion.roll_phase_rad = roll.z();
    return 1;
  } catch (const Json::exception &) {
    return 0;
  }
}

/** @brief 在指定保持段内解析评价状态、39/42 原门、全足速、逐足冲击和中心指标。 */
extern "C" int witness_point(const double * x, const double * u, const double * previous,
  double start, double h, double * y, double * row)
{
  TerminalNominalState next;
  if (!advance(state(x), control(u), h, next) ||
    !evaluate(next, control(u), control(previous), start + h, row)) {return 0;}
  Eigen::Map<Eigen::Vector3d>{y} = next.position_com_ned_m;
  Eigen::Map<Eigen::Vector3d>{y + 3} = next.velocity_com_ned_mps;
  const auto & q = next.orientation_body_frd_to_ned;
  y[6] = q.w(); y[7] = q.x(); y[8] = q.y(); y[9] = q.z();
  return 1;
}

/** @brief 同一 ZOH 段已复算的端点给出米制 20 维连续几何下界。 */
extern "C" int witness_interval(const double * x, const double * y, const double * u,
  double start, double dt, double * row)
{
  std::array<double, 20> bounds;
  if (!TerminalContinuousPlant::interval_lower_bounds(
      state(x), state(y), control(u), parameters, motion, start, dt, &bounds)) {return 0;}
  std::copy(bounds.begin(), bounds.end(), row);
  return 1;
}

/** @brief 搜索用稠密网格，逐 tick 从相同保持左态求十个子段端点。 */
extern "C" int witness_grid(const double * initial, const double * prior,
  const double * commands, double * rows)
{
  std::array<double, 10> x, y;
  std::copy_n(initial, 10, x.begin());
  for (int tick = 0; tick < 16; ++tick) {
    const double * u = commands + 4 * tick;
    const double * previous = tick == 0 ? prior : u - 4;
    for (int j = 0; j <= 10; ++j) {
      if (!witness_point(x.data(), u, previous, 1.0 + tick * 0.05, j * 0.005,
          y.data(), rows + (11 * tick + j) * 110)) {return 0;}
    }
    x = y;
  }
  return 1;
}
