// SPDX-License-Identifier: Apache-2.0
#include <iostream>
#include <stdexcept>

#include <nlohmann/json.hpp>
#include "contact_postcapture_evaluator.hpp"
#include "contact_window_interface_offline/window_safety.hpp"

namespace
{
using namespace aruco_precision_landing_cpp;
using Json = nlohmann::json;
using V3 = Eigen::Vector3d;

V3 vector(const Json & a)
{
  return {a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>()};
}

Json array(const V3 & v)
{
  return {v.x(), v.y(), v.z()};
}
}  // namespace

/** @brief 核对单批最多 18 个固定状态点，或调用原命令投影。JSON 从 stdin 输入，
 *  结果输出至 stdout。原评价或投影失败时以非零退出码拒绝；不推进模型状态。
 */
int main()
{
  try {
    Json input;
    std::cin >> input;
    const auto old = input.at("old").get<std::array<double, 4>>();
    const TerminalNominalControl previous{old[0], V3(old[1], old[2], old[3])};
    if (input.contains("request")) {
      const auto u = input.at("request").get<std::array<double, 4>>();
      const auto projected = window_safety::project(previous, {u[0], V3(u[1], u[2], u[3])});
      if (!projected) {throw std::runtime_error("original projection rejected request");}
      const auto p = TerminalNominalModel::pack_control(*projected);
      std::cout << Json({p[0], p[1], p[2], p[3]}).dump() << '\n';
      return 0;
    }
    const auto & points = input.at("points");
    if (!points.is_array() || points.size() > 18) {
      throw std::runtime_error("point budget");
    }
    const auto & c = input.at("model");
    TerminalNominalParameters m;
    m.evidence = input.at("evidence");
    m.mass_kg = c.at("mass_kg");
    m.gravity_mps2 = c.at("gravity_mps2");
    m.r_bg_body_m = vector(c.at("r_bg_body_m"));
    m.r_bc_body_m = vector(c.at("r_bc_body_m"));
    m.r_dc_deck_m = vector(input.at("target"));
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
    const auto contact = input.at("contact").get<std::array<double, 5>>();
    const PostcaptureParameters compliant{
      contact[0], contact[1], contact[2], contact[3], contact[4]};
    Json output = Json::array();
    for (const auto & point : points) {
      const auto & q = point.at("q").get<std::array<double, 4>>();
      const PostcaptureState s{
        {vector(point.at("p")), vector(point.at("v")), Eigen::Quaterniond(q[0], q[1], q[2], q[3])},
        vector(point.at("omega")), true};
      const auto u = point.at("u").get<std::array<double, 4>>();
      const TerminalNominalControl command{u[0], V3(u[1], u[2], u[3])};
      TerminalSyntheticDeckParameters motion;
      motion.motion = TerminalSyntheticDeckMotion::kCombined;
      const auto heave = vector(point.at("heave")), roll = vector(point.at("roll"));
      motion.heave_amplitude_m = heave.x();
      motion.heave_angular_frequency_radps = heave.y();
      motion.heave_phase_rad = heave.z();
      motion.roll_amplitude_rad = roll.x();
      motion.roll_angular_frequency_radps = roll.y();
      motion.roll_phase_rad = roll.z();

      // 每个角点、原采用和投影请求均相对于归档的真实 previous。
      PostcaptureEvaluation e;
      if (!ContactPostcaptureEvaluator::evaluate(
          s, command, previous, m, compliant, motion, point.at("t"), &e))
      {
        throw std::runtime_error("original evaluator rejected diagnostic point");
      }
      const auto quiet = ContactPostcaptureEvaluator::sampled_quiet(true, e, m);
      Json row{{"quiet", quiet ? Json(*quiet) : Json(nullptr)},
        {"derivative", std::vector<double>(e.derivative.data(), e.derivative.data() + 13)},
        {"normal", std::vector<double>(e.normal_force_n.data(), e.normal_force_n.data() + 4)},
        {"attitude_error", array(e.original.attitude_error_rad)},
        {"rate_error", array(e.original.angular_rate_error_deck_radps)}};
      for (int j = 0; j < 4; ++j) {
        row["rho"].push_back(array(e.rho[j]));
        row["relative"].push_back(array(e.relative_velocity[j]));
        row["force"].push_back(array(e.force_ned[j]));
      }
      output.push_back(row);
    }
    std::cout << output.dump() << '\n';
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
