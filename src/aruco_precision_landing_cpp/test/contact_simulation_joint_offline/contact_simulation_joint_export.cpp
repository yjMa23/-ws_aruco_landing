// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <filesystem>
#include <iomanip>
#include <iostream>
#include "simulation_joint_input.hpp"
#include "general_opportunity_input.hpp"

using namespace aruco_precision_landing_cpp;
namespace
{
std::vector<std::string> fields(const std::string & line)
{
  std::stringstream stream(line); std::string value; std::vector<std::string> out;
  while (std::getline(stream, value, ',')) {out.push_back(value);}
  return out;
}
ContactPredictionPoint point(const std::vector<std::string> & a)
{
  if (a.size() != 26) {throw std::runtime_error("dense row width mismatch");}
  ContactPredictionPoint x; auto & m = x.mean;
  m.relative_time_s = std::stod(a[2]); m.position_ned_m = {std::stod(a[3]), std::stod(a[4]), std::stod(a[5])};
  m.velocity_ned_mps = {std::stod(a[6]), std::stod(a[7]), std::stod(a[8])};
  m.acceleration_ned_mps2 = {std::stod(a[9]), std::stod(a[10]), std::stod(a[11])};
  m.orientation_deck_to_ned = Eigen::Quaterniond(std::stod(a[12]), std::stod(a[13]), std::stod(a[14]), std::stod(a[15]));
  m.angular_velocity_ned_radps = {std::stod(a[16]), std::stod(a[17]), std::stod(a[18])};
  m.angular_acceleration_ned_radps2 = {std::stod(a[19]), std::stod(a[20]), std::stod(a[21])};
  x.error = {std::stod(a[22]), std::stod(a[23]), std::stod(a[24]), std::stod(a[25])}; x.required_channels = 15;
  return x;
}
}  // namespace
/** @brief 忠实消费已验证loader的完整5x601源；仅forecast转换和current-anchor数学，不执行plant。 */
int main(int argc, char ** argv)
{
  try {
    if (argc != 6) {throw std::runtime_error("requires packets.csv dense.csv expected-proof new-output-directory fixed_first_state|estimated_current_mean_math");}
    const std::string fixture = argv[5];
    if (fixture != "fixed_first_state" && fixture != "estimated_current_mean_math") {throw std::runtime_error("unknown explicit math fixture");}
    const std::string expected = argv[3];
    if (expected != ContactPredictionGuard::kSimulationJointDerivedProofSha256) {
      throw std::runtime_error("unknown expected derived proof");
    }
    const std::filesystem::path out(argv[4]);
    if (std::filesystem::exists(out)) {throw std::runtime_error("refuse existing output");}
    std::filesystem::create_directories(out);
    std::ifstream packets(argv[1]), dense(argv[2]);
    if (!packets || !dense) {throw std::runtime_error("missing immutable inputs");}
    std::string line, pending; std::getline(packets, line); std::getline(dense, pending); std::getline(dense, pending);
    std::ofstream origins(out / "origins.csv"), converted(out / "converted.csv"), endpoints(out / "endpoints.csv"), margins(out / "current_anchor_margins.csv"), inputs(out / "current_anchor_inputs.csv"), generated(out / "generated_endpoints.csv");
    origins << "episode,tick,epoch,sequence,source_accepted,source_reason,guard_status,has_payload,H_s,endpoints,runtime,commands,plant_advance,fixture,generator_status,generated_endpoints,generator_reason\n";
    generated << "episode,tick,index,time_s\n"; generated << std::setprecision(17);
    converted << "episode,tick,index,wx_deck,wy_deck,wz_deck,omega_radius_deck,position_radius,velocity_radius,orientation_radius,inverse_exact,old_forward_exact\n";
    endpoints << "episode,tick,index,time_s,H_s,reason\n";
    margins << "episode,tick"; for (int k = 0; k < 39; ++k) {margins << ",path_" << k;}
    for (int k = 0; k < 42; ++k) {margins << ",terminal_" << k;} margins << '\n';
    inputs << "episode,tick"; for (int k = 0; k < 90; ++k) {inputs << ",input_" << k;} inputs << '\n';
    converted << std::setprecision(17); endpoints << std::setprecision(17); margins << std::setprecision(17); inputs << std::setprecision(17);
    auto base = simulation_joint_offline::first_actual();
    std::size_t origin_count = 0, accepted_count = 0, converted_count = 0, endpoint_count = 0, old_mismatch = 0, input_rejections = 0, generated_count = 0;
    while (std::getline(packets, line)) {
      const auto a = fields(line); if (a.size() != 27) {throw std::runtime_error("packet row width mismatch");}
      ContactPredictionPacket p;
      p.epoch = std::stoull(a[4]); p.sequence = std::stoull(a[5]);
      p.clock = a[6] == "SYNTHETIC" ? ContactPredictionClock::kSynthetic : ContactPredictionClock::kUnknown;
      p.position_frame = a[7] == "LOCAL_NED" ? ContactPredictionFrame::kLocalNed : ContactPredictionFrame::kUnknown;
      p.simulation_domain = a[8] == "CANONICAL_SIMULATION_EXACT_ODOMETRY" ?
        ContactPredictionDomain::kCanonicalSimulationExactOdometry : ContactPredictionDomain::kUnknown;
      p.origin_time_s = std::stod(a[9]); p.observation_time_s = std::stod(a[10]);
      p.publish_time_s = std::stod(a[11]); p.receive_time_s = std::stod(a[12]);
      p.prediction_valid = a[13] == "1"; const bool source_accepted = a[15] == "1";
      // CSV index follows its exact header: valid13/supported14/accepted15/H16/status17.
      const double horizon = std::stod(a[16]); p.artifact_sha256 = a[18];
      p.simulation_qualification_sha256 = a[19]; p.simulation_derived_proof_sha256 = expected;
      p.artifact_id = a[0]; p.deck_motion = {2,5,3,1};
      for (auto & c : p.channels) {c = {ContactPredictionScope::kSimulationJointContinuous, horizon};}
      while (!pending.empty()) {
        const auto d = fields(pending);
        if (d[0] != a[0] || d[1] != a[3]) {break;}
        p.points.push_back(point(d)); if (!std::getline(dense, pending)) {pending.clear();}
      }
      if (source_accepted && p.points.size() != 201) {throw std::runtime_error("accepted suffix missing");}
      if (!source_accepted && !p.points.empty()) {throw std::runtime_error("H0 source has dense payload");}
      // 本导出按各独立origin检查；invalid clock不自动沿整episode解锁同一缓存。
      ContactPredictionGuard guard(p.epoch, ContactPredictionClock::kSynthetic, ContactPredictionPurpose::kOfflineSimulationJoint, expected);
      std::string reason; const auto status = guard.ingest(p, p.origin_time_s, &reason);
      if ((status == ContactPredictionStatus::kAccepted) != source_accepted) {
        throw std::runtime_error("actual source acceptance differs: " + a[0] + "/" + a[3] + ": " + reason);
      }
      auto in = base; in.packet = p; in.points.clear(); in.request.expected_epoch = p.epoch;
      in.request.request_sequence = p.sequence; in.request.request_time_s = p.origin_time_s;
      in.initial.epoch = p.epoch; in.initial.expected_generation = guard.generation(); in.initial.source_sequence = p.sequence;
      in.initial.now_s = in.initial.execution_anchor_time_s = in.initial.interval_begin_s = in.initial.interval_end_s = p.origin_time_s;
      ContactPredictionUseResult prepared;
      int generator_status = -1; std::size_t generated_endpoints = 0; std::string generator_reason = a[17];
      if (source_accepted) {
        if (fixture == "estimated_current_mean_math") {
          // 独立当前估计域夹具；不替换固定状态负例、不填入未来实际状态或GT。
          const auto & m = p.points.front().mean;
          const Eigen::Vector3d offset = m.orientation_deck_to_ned * Eigen::Vector3d(0, 0, .202);
          auto & state = in.request.x0;
          state.position_com_ned_m = m.position_ned_m + offset;
          state.velocity_com_ned_mps = m.velocity_ned_mps + m.angular_velocity_ned_radps.cross(offset);
          state.orientation_body_frd_to_ned = m.orientation_deck_to_ned * Eigen::Quaterniond(0,1,0,0);
          in.request.previous_control.body_rate_sp_frd_radps = state.orientation_body_frd_to_ned.toRotationMatrix().transpose() * m.angular_velocity_ned_radps;
          in.initial.execution.state = state;
          in.initial.execution.control = in.initial.execution.previous_control = in.request.previous_control;
        }
        ++accepted_count; prepared = guard.prepare(in.initial);
        if (!prepared.contact_input || prepared.runtime_qualified) {throw std::runtime_error("accepted current source not consumable");}
        in.request.trajectory.epoch = p.epoch; in.request.trajectory.epoch_origin_s = p.origin_time_s;
        in.request.trajectory.source_time_s = in.request.trajectory.evaluation_time_s = p.origin_time_s;
        in.request.trajectory.provenance = p.artifact_id; in.request.trajectory.nodes.clear(); in.request.trajectory.node_times_s.clear();
        in.request.fixed_terminal_time_s = p.origin_time_s + 1.;
        for (std::size_t k = 0; k < p.points.size(); ++k) {
          const auto & x = p.points[k]; const auto & m = x.mean; TerminalDeckNode node;
          node.position_ned_m = m.position_ned_m; node.velocity_ned_mps = m.velocity_ned_mps;
          node.orientation_deck_up_to_ned = m.orientation_deck_to_ned;
          node.angular_velocity_deck_radps = m.orientation_deck_to_ned.toRotationMatrix().transpose() * m.angular_velocity_ned_radps;
          const double radius = x.error.angular_velocity_ned_radps + 2. * std::sin(.5 * x.error.orientation_rad) * m.angular_velocity_ned_radps.norm();
          const bool same = ContactPredictionGuard::mean_matches_deck_node(x, node, ContactPredictionPurpose::kOfflineSimulationJoint);
          const bool old = ContactPredictionGuard::mean_matches_deck_node(x, node, ContactPredictionPurpose::kOfflineKnownSynthetic);
          if (!same) {throw std::runtime_error("inverse identity mismatch");} if (!old) {++old_mismatch;}
          converted << a[0] << ',' << a[3] << ',' << k << ',' << node.angular_velocity_deck_radps.x() << ',' << node.angular_velocity_deck_radps.y() << ',' << node.angular_velocity_deck_radps.z() << ',' << radius << ',' << x.error.position_ned_m << ',' << x.error.velocity_ned_mps << ',' << x.error.orientation_rad << ',' << same << ',' << old << '\n';
          ++converted_count; in.points.push_back({p.origin_time_s + m.relative_time_s,k});
          if (k % 10 == 0) {in.request.trajectory.node_times_s.push_back(m.relative_time_s); in.request.trajectory.nodes.push_back(node);}
        }
        ContactWindowInput window; window.forecast = in;
        const auto opportunities = generate_contact_opportunities(window, p.origin_time_s, ContactPredictionPurpose::kOfflineSimulationJoint, expected);
        generator_status = static_cast<int>(opportunities.status);
        generated_endpoints = opportunities.times_s.size(); generator_reason = opportunities.reason;
        if (opportunities.status != ContactPredictionStatus::kAccepted) {++input_rejections;}
        for (std::size_t k = 0; k < opportunities.times_s.size(); ++k) {
          generated << a[0] << ',' << a[3] << ',' << k << ',' << opportunities.times_s[k] << '\n'; ++generated_count;
        }
        margins << a[0] << ',' << a[3]; for (int k = 0; k < 39; ++k) {margins << ',' << prepared.margins.path_lower[k];}
        for (int k = 0; k < 42; ++k) {margins << ',' << prepared.margins.terminal_lower[k];} margins << '\n';
        const auto & c = *prepared.contact_input; Eigen::Matrix<double,90,1> row;
        row << TerminalNominalModel::pack_state(c.state), TerminalNominalModel::pack_control(c.control),
          TerminalNominalModel::pack_control(c.previous_control), TerminalNominalModel::pack_deck_node(c.deck),
          TerminalNominalModel::pack_parameters(c.parameters), c.uav.position_m, c.uav.velocity_mps,
          c.uav.orientation_rad, c.uav.angular_velocity_radps, c.deck_error.position_m, c.deck_error.velocity_mps,
          c.deck_error.orientation_rad, c.deck_error.angular_velocity_radps, c.thrust_error_n,
          c.previous_thrust_error_n, c.previous_rate_error_radps, c.time_error_s, c.uav_motion.speed_mps,
          c.uav_motion.acceleration_mps2, c.uav_motion.angular_speed_radps, c.uav_motion.angular_acceleration_radps2,
          c.deck_motion.speed_mps, c.deck_motion.acceleration_mps2, c.deck_motion.angular_speed_radps,
          c.deck_motion.angular_acceleration_radps2;
        inputs << a[0] << ',' << a[3]; for (int k = 0; k < 90; ++k) {inputs << ',' << row[k];} inputs << '\n';
      }
      std::replace(generator_reason.begin(), generator_reason.end(), ',', ';');
      origins << a[0] << ',' << a[3] << ',' << p.epoch << ',' << p.sequence << ',' << source_accepted << ',' << a[17] << ',' << static_cast<int>(status) << ',' << bool(prepared.contact_input) << ',' << horizon << ",20,0,0,0," << fixture << ',' << generator_status << ',' << generated_endpoints << ',' << generator_reason << '\n';
      for (int k = 1; k <= 20; ++k) {
        endpoints << a[0] << ',' << a[3] << ',' << k-1 << ',' << p.origin_time_s + k*.05 << ',' << horizon << ',' << (source_accepted ? "ROBUST_GAP_NECESSARY_SET_EMPTY" : a[17]) << '\n'; ++endpoint_count;
      }
      ++origin_count;
    }
    if (!pending.empty() || origin_count != 3005 || accepted_count != 2005 || converted_count != 403005 || endpoint_count != 60100) {throw std::runtime_error("incomplete original corpus");}
    std::ofstream summary(out / "result.json");
    summary << "{\"pass\":true,\"fixture\":\"" << fixture << "\",\"origins\":" << origin_count << ",\"accepted\":" << accepted_count << ",\"H0_retained\":1000,\"converted\":" << converted_count << ",\"supplied_endpoints\":" << endpoint_count << ",\"generated_endpoints\":" << generated_count << ",\"input_rejections\":" << input_rejections << ",\"old_forward_mismatch\":" << old_mismatch << ",\"current_anchor_39_42_rows\":2005,\"commands\":0,\"plant_advance\":0,\"runtime\":false,\"real_H_s\":0}\n";
    std::cout << "consumed " << origin_count << " converted " << converted_count << " endpoints " << endpoint_count << '\n';
    return 0;
  } catch (const std::exception & e) {std::cerr << e.what() << '\n'; return 2;}
}
