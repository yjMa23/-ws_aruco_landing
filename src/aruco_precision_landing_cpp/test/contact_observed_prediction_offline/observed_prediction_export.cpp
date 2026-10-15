// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "observed_prediction.hpp"
#include <charconv>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace op = observed_prediction_offline;
namespace
{
std::vector<std::string_view> cells(const std::string & line)
{
  std::vector<std::string_view> result; std::size_t begin = 0;
  while (true) {
    const auto end = line.find(',', begin);
    result.emplace_back(line.data() + begin,
      (end == std::string::npos ? line.size() : end) - begin);
    if (end == std::string::npos) {return result;}
    begin = end + 1;
  }
}
double number(std::string_view s)
{
  double value = 0.; const auto result = std::from_chars(s.data(), s.data() + s.size(), value);
  if (result.ec != std::errc{} || result.ptr != s.data() + s.size() || !std::isfinite(value)) {
    throw std::runtime_error("invalid numeric CSV");
  }
  return value;
}
std::ofstream output(const std::filesystem::path & path)
{
  if (std::filesystem::exists(path)) {throw std::runtime_error("output exists: " + path.string());}
  std::ofstream stream(path); if (!stream) {throw std::runtime_error("cannot create output");}
  stream.exceptions(std::ios::badbit | std::ios::failbit); stream << std::setprecision(17);
  return stream;
}
op::Mean mean(const std::vector<std::string_view> & v)
{
  if (v.size() != 31) {throw std::runtime_error("prediction schema column count");}
  const auto vector = [&](int i) {return Eigen::Vector3d(number(v[i]), number(v[i + 1]), number(v[i + 2]));};
  op::Mean m; m.tau = number(v[10]); m.p = vector(12); m.v = vector(15); m.a = vector(18);
  m.q = Eigen::Quaterniond(number(v[21]), number(v[22]), number(v[23]), number(v[24]));
  m.w = vector(25); m.alpha = vector(28); return m;
}
void write_mean(std::ostream & stream, const op::Mean & m)
{
  stream << ',' << m.tau;
  for (const auto * v : {&m.p, &m.v, &m.a}) {for (int i = 0; i < 3; ++i) {stream << ',' << (*v)[i];}}
  stream << ',' << m.q.w() << ',' << m.q.x() << ',' << m.q.y() << ',' << m.q.z();
  for (const auto * v : {&m.w, &m.alpha}) {for (int i = 0; i < 3; ++i) {stream << ',' << (*v)[i];}}
}
}

/** @brief 只读流式消费封存预测/gate；完整校验所有origin，只导出预先固定身份。 */
int main(int argc, char ** argv)
{
  try {
    std::map<std::string, std::string> args;
    for (int i = 1; i < argc; i += 2) {
      if (i + 1 >= argc) {throw std::runtime_error("key/value arguments required");}
      args.emplace(argv[i], argv[i + 1]);
    }
    const auto required = [&](const std::string & key) -> std::string {
        if (!args.count(key)) {throw std::runtime_error("missing " + key);}
        return args.at(key);
      };
    std::ifstream prediction(required("--predictions")), gate(required("--gate"));
    std::ifstream bound_file(required("--bounds")), selected_file(required("--selected"));
    if (!prediction || !gate || !bound_file || !selected_file) {throw std::runtime_error("input missing");}
    std::string prediction_header, gate_header, line;
    std::getline(prediction, prediction_header); std::getline(gate, gate_header);
    if (prediction_header != "episode,split,scene,seed,tick,origin_time_s,valid,update_status,observation_age_s,legacy_trusted_horizon_s,tau_s,legacy_trusted,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,wx,wy,wz,alphax,alphay,alphaz" ||
      gate_header != "episode,split,scene,seed,tick,origin_time_s,valid,update_status,accepted_since_initialization,supported_origin")
    {throw std::runtime_error("sealed schema mismatch");}
    std::array<op::Bounds, 21> bounds;
    std::getline(bound_file, line);
    if (line != "tau_s,position_m,velocity_mps,orientation_rad,angular_velocity_radps") {
      throw std::runtime_error("bounds schema mismatch");
    }
    for (int j = 0; j < 21; ++j) {
      if (!std::getline(bound_file, line)) {throw std::runtime_error("incomplete bounds");}
      const auto v = cells(line);
      if (v.size() != 5 || std::abs(number(v[0]) - j * op::kGrid) > op::kMatchBudget) {
        throw std::runtime_error("bounds grid mismatch");
      }
      bounds[j] = op::Bounds{number(v[1]), number(v[2]), number(v[3]), number(v[4])};
      if (!op::finite(bounds[j])) {throw std::runtime_error("invalid bound");}
    }
    if (std::getline(bound_file, line)) {throw std::runtime_error("extra bound row");}
    std::map<std::string, std::uint64_t> selected;
    std::getline(selected_file, line);
    if (line != "episode,epoch") {throw std::runtime_error("selected schema mismatch");}
    while (std::getline(selected_file, line)) {
      const auto v = cells(line); if (v.size() != 2) {throw std::runtime_error("selected row");}
      selected.emplace(std::string(v[0]), static_cast<std::uint64_t>(number(v[1])));
    }
    const std::filesystem::path dir(required("--output"));
    if (!std::filesystem::is_directory(dir)) {throw std::runtime_error("output directory required");}
    auto packets = output(dir / "packets.csv"), dense = output(dir / "dense.csv");
    auto endpoints = output(dir / "endpoints.csv"), coarse_out = output(dir / "coarse.csv");
    packets << "episode,split,seed,tick,epoch,sequence,clock,frame,domain,origin_time_s,observation_time_s,publish_time_s,receive_time_s,valid,supported,accepted,H_s,status,artifact_sha256,qualification_sha256,dense_count,endpoint_count,real_H_s,runtime,execution_qualified,command_count,plant_advance\n";
    dense << "episode,tick,tau_s,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,wx,wy,wz,alphax,alphay,alphaz,position_m,velocity_mps,orientation_rad,angular_velocity_radps\n";
    endpoints << "episode,tick,index,tau_s,H_s,position_radius_m,necessary_gap_width_m,status,consumer\n";
    coarse_out << prediction_header << '\n';
    std::map<std::string, std::size_t> failures, by_episode, support_by_episode;
    std::size_t origins = 0, valid_origins = 0, supported = 0, prediction_rows = 0;
    std::size_t selected_origins = 0, accepted = 0, dense_rows = 0, endpoint_rows = 0;
    std::string current_episode; int previous_tick = -1; int accepted_counter = 0;
    double max_match = 0.;
    while (std::getline(gate, line)) {
      const std::string gate_line = line; const auto g = cells(gate_line);
      if (g.size() != 10) {throw std::runtime_error("gate row width");}
      const std::string episode(g[0]); const int tick = static_cast<int>(number(g[4]));
      if (episode != current_episode) {
        current_episode = episode; previous_tick = -1; accepted_counter = 0;
      }
      if (tick != previous_tick + 1) {throw std::runtime_error("gate tick continuity");}
      previous_tick = tick;
      if (!std::getline(prediction, line)) {throw std::runtime_error("missing prediction origin");}
      const std::string first_line = line; const auto first = cells(first_line);
      if (first.size() != 31 || first[0] != g[0] || first[1] != g[1] || first[2] != g[2] ||
        first[3] != g[3] || number(first[4]) != tick || number(first[5]) != number(g[5]) ||
        number(first[6]) != number(g[6]) || number(first[7]) != number(g[7]))
      {throw std::runtime_error("gate/prediction identity mismatch");}
      const bool valid = number(first[6]) == 1.; const int status = static_cast<int>(number(first[7]));
      const double age = number(first[8]), origin_time = number(first[5]);
      if (status == 0 || status == 2) {accepted_counter = 1;}
      else if (status == 1) {++accepted_counter;}
      else if (status >= 3) {accepted_counter = 0;}
      const bool is_supported = valid && status == 1 && age <= 1e-9 && accepted_counter >= 20;
      if (number(g[8]) != accepted_counter || number(g[9]) != is_supported ||
        std::abs(origin_time - (1000. + tick * .05)) > op::kMatchBudget)
      {throw std::runtime_error("frozen origin gate mismatch");}
      std::vector<op::Mean> means;
      const auto add = [&](const std::string & row) {
          const auto v = cells(row);
          if (v.size() != 31 || v[0] != g[0] || number(v[4]) != tick ||
            number(v[5]) != origin_time || number(v[6]) != valid)
          {throw std::runtime_error("prediction suffix identity mismatch");}
          means.push_back(mean(v)); ++prediction_rows;
          if (selected.count(episode)) {coarse_out << row << '\n';}
        };
      add(first_line);
      for (int j = 1; j < (valid ? 21 : 1); ++j) {
        if (!std::getline(prediction, line)) {throw std::runtime_error("missing prediction suffix");}
        add(line);
      }
      if (valid) {
        const auto problem = op::coarse_failure(means);
        if (!problem.empty()) {throw std::runtime_error(problem + ":" + episode + ":" + std::to_string(tick));}
        for (int j = 1; j < 21; ++j) {
          max_match = std::max(max_match, op::difference(op::advance(means[j - 1], .05), means[j]));
        }
      } else if (means.front().tau != -1.) {throw std::runtime_error("invalid sentinel mismatch");}
      ++origins; valid_origins += valid; supported += is_supported;
      ++by_episode[episode]; support_by_episode[episode] += is_supported;
      if (!selected.count(episode)) {continue;}
      op::Origin origin; origin.epoch = selected.at(episode); origin.sequence = tick + 1;
      origin.origin_time = origin.publish_time = origin.receive_time = origin_time;
      origin.observation_time = origin_time - age; origin.valid = valid; origin.supported = is_supported;
      if (args.count("--artifact-sha")) {origin.artifact_sha = args.at("--artifact-sha");}
      const auto packet = op::build(origin, means, bounds);
      ++selected_origins; accepted += packet.accepted; ++failures[packet.reason];
      packets << episode << ',' << first[1] << ',' << first[3] << ',' << tick << ',' << origin.epoch << ','
        << origin.sequence << ',' << origin.clock << ',' << origin.frame << ',' << origin.domain << ','
        << origin.origin_time << ',' << origin.observation_time << ',' << origin.publish_time << ','
        << origin.receive_time << ',' << valid << ',' << is_supported << ',' << packet.accepted << ','
        << packet.trusted_horizon << ',' << packet.reason << ',' << origin.artifact_sha << ','
        << origin.qualification_sha << ',' << packet.dense.size() << ",20,0,0,0,0,0\n";
      for (const auto & point : packet.dense) {
        dense << episode << ',' << tick; write_mean(dense, point.mean);
        dense << ',' << point.error.p << ',' << point.error.v << ',' << point.error.r << ',' << point.error.w << '\n';
        ++dense_rows;
      }
      for (std::size_t j = 0; j < packet.endpoints.size(); ++j) {
        const auto & e = packet.endpoints[j];
        endpoints << episode << ',' << tick << ',' << j << ',' << e.tau << ',' << packet.trusted_horizon
          << ',' << e.position_radius << ',' << .010 - 2. * e.position_radius << ',' << e.reason << ",UNCONSUMED\n";
        ++endpoint_rows;
      }
    }
    if (std::getline(prediction, line)) {throw std::runtime_error("unused prediction suffix");}
    for (const auto & entry : selected) {
      if (!by_episode.count(entry.first)) {throw std::runtime_error("missing selected identity");}
    }
    auto summary = output(dir / "source_validation.json");
    summary << "{\n\"pass\":true,\"episodes\":" << by_episode.size() << ",\"origins\":" << origins
      << ",\"valid_origins\":" << valid_origins << ",\"supported_origins\":" << supported
      << ",\"prediction_rows\":" << prediction_rows << ",\"coarse_max_match_difference\":" << max_match
      << ",\"selected_origins\":" << selected_origins << ",\"accepted\":" << accepted
      << ",\"dense_rows\":" << dense_rows << ",\"endpoint_rows\":" << endpoint_rows
      << ",\"command_count\":0,\"plant_advance\":0,\"real_H_s\":0,\"runtime\":false,\"status_counts\":{";
    bool comma = false;
    for (const auto & entry : failures) {
      if (comma) {summary << ',';} comma = true; summary << '"' << entry.first << "\":" << entry.second;
    }
    summary << "},\"episode_origins\":{"; comma = false;
    for (const auto & entry : by_episode) {
      if (comma) {summary << ',';} comma = true; summary << '"' << entry.first << "\":" << entry.second;
    }
    summary << "}}\n";
    std::cout << "origins=" << origins << " selected=" << selected_origins << " accepted=" << accepted
      << " dense=" << dense_rows << " max_match=" << std::setprecision(17) << max_match << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n'; return 2;
  }
}
