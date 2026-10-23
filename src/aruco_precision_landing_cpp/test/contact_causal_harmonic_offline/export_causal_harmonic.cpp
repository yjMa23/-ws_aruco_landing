// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "causal_harmonic.hpp"
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace c = aruco_precision_landing_cpp::causal_harmonic_offline;
namespace
{
using Clock = std::chrono::steady_clock;
double elapsed(Clock::time_point start) {return std::chrono::duration<double>(Clock::now() - start).count();}
std::vector<std::string> split(const std::string & line)
{
  std::stringstream stream(line); std::vector<std::string> fields; std::string field;
  while (std::getline(stream, field, ',')) {fields.push_back(field);}
  return fields;
}
double number(const std::string & field)
{
  std::size_t end = 0; const double value = std::stod(field, &end);
  if (end != field.size() || !std::isfinite(value)) {throw std::runtime_error("invalid numeric CSV field");}
  return value;
}
std::ofstream fresh(const std::filesystem::path & path)
{
  if (std::filesystem::exists(path)) {throw std::runtime_error("refuse existing output");}
  std::ofstream stream(path); stream.exceptions(std::ios::badbit | std::ios::failbit);
  stream << std::setprecision(17); return stream;
}
std::vector<double> values(const c::Point & p)
{
  std::vector<double> out;
  for (const auto * vector : {&p.position, &p.velocity, &p.acceleration}) {
    for (int i = 0; i < 3; ++i) {out.push_back((*vector)[i]);}
  }
  out.insert(out.end(), {p.rotation.w(), p.rotation.x(), p.rotation.y(), p.rotation.z()});
  for (const auto * vector : {&p.omega, &p.alpha}) {for (int i = 0; i < 3; ++i) {out.push_back((*vector)[i]);}}
  for (int i = 0; i < 12; ++i) {out.push_back(p.chart[i]);}
  for (int i = 0; i < 12; ++i) {for (int j = i; j < 12; ++j) {out.push_back(p.shape(i, j));}}
  return out;
}
void digest(std::uint64_t & hash, double value)
{
  std::uint64_t bits; std::memcpy(&bits, &value, sizeof(bits));
  for (int i = 0; i < 8; ++i) {hash ^= (bits >> (8 * i)) & 255U; hash *= 1099511628211ULL;}
}
}

int main(int argc, char ** argv)
{
  try {
    if (argc != 4) {throw std::runtime_error("expected observations.csv new-output-dir prefixes|stream");}
    const bool prefix_mode = std::string(argv[3]) == "prefixes";
    if (!prefix_mode && std::string(argv[3]) != "stream") {throw std::runtime_error("unknown mode");}
    std::ifstream input(argv[1]); if (!input) {throw std::runtime_error("observation input unavailable");}
    const std::filesystem::path output(argv[2]);
    if (!std::filesystem::create_directory(output)) {throw std::runtime_error("new output directory required");}
    auto records = fresh(output / "predictions.csv"), journal = fresh(output / "journal.csv"), parameters = fresh(output / "parameters.csv");
    records << "episode,tick,origin,tau,grid_motion_valid";
    for (const auto * prefix : {"p", "v", "a"}) {for (int i = 0; i < 3; ++i) {records << ',' << prefix << i;}}
    records << ",qw,qx,qy,qz,w0,w1,w2,alpha0,alpha1,alpha2";
    for (int i = 0; i < 12; ++i) {records << ",x" << i;}
    for (int i = 0; i < 12; ++i) {for (int j = i; j < 12; ++j) {records << ",S" << i << '_' << j;}}
    records << '\n';
    journal << "episode,tick,origin,available,update_status,generation,samples,evaluated,fit_valid,prediction_valid,grid_motion_valid,age,points,digest,update_s,fit_s,predict_s,serialize_s,actual_write_s,through_export_s,H\n";
    parameters << "episode,tick,axis,origin,reference,samples,frequency,b0,b1,b2,b3,rss,variance,best_index,model_count\n";
    std::string line, episode; std::getline(input, line);
    const std::string expected = "episode,split,scene,seed,tick,time_s,available,rel_px,rel_py,rel_pz,qw,qx,qy,qz,uav_px,uav_py,uav_pz,uav_vx,uav_vy,uav_vz";
    if (line != expected) {throw std::runtime_error("unexpected observation schema");}
    c::Estimator estimator; int next_tick = 0, rows = 0, episodes = 0, evaluated = 0, valid = 0, failures = 0;
    while (std::getline(input, line)) {
      const auto begin = Clock::now(); const auto fields = split(line);
      if (fields.size() != 20 || fields[1] != "development") {throw std::runtime_error("development-only complete CSV required");}
      const int tick = static_cast<int>(number(fields[4]));
      if (fields[0] != episode) {
        if (!episode.empty() && next_tick != 601) {throw std::runtime_error("incomplete episode");}
        episode = fields[0]; next_tick = 0; estimator = c::Estimator(); ++episodes;
      }
      if (tick != next_tick++ || tick > 600) {throw std::runtime_error("noncontiguous raw observation ticks");}
      const double now = number(fields[5]); const int available = static_cast<int>(number(fields[6]));
      if (available != 0 && available != 1) {throw std::runtime_error("invalid availability");}
      c::Observation observation; observation.time_s = now;
      for (int i = 0; i < 3; ++i) {observation.relative_position[i] = number(fields[7 + i]); observation.body_position[i] = number(fields[14 + i]);}
      observation.deck_rotation = Eigen::Quaterniond(number(fields[10]), number(fields[11]), number(fields[12]), number(fields[13]));
      int status = -1;
      if (available) {status = static_cast<int>(estimator.update(observation, now));}
      const double update_s = elapsed(begin);
      const bool evaluate = !prefix_mode || tick == 100 || tick == 300 || tick == 400 || tick == 600;
      const auto fit_start = Clock::now(); const auto fit = evaluate ? estimator.fit(now) : std::nullopt;
      const double fit_s = elapsed(fit_start); const auto predict_start = Clock::now();
      std::vector<c::Point> points; bool domain = true;
      if (fit) {
        c::Anchor anchor; anchor.time_s = now; anchor.position = observation.body_position;
        for (int i = 0; i < 3; ++i) {anchor.velocity[i] = number(fields[17 + i]);}
        // 原canonical观测合同给定identity机体姿态/zero角速率；不外推为一般odom误差资格。
        for (int k = 0; k <= 200; ++k) {
          const auto point = c::Estimator::predict(*fit, k / 200., anchor);
          if (!point) {break;}
          domain = domain && point->grid_motion_valid; points.push_back(*point);
        }
      }
      const double predict_s = elapsed(predict_start); const bool complete = points.size() == 201;
      if (fit && !complete) {++failures;}
      const auto serialize_start = Clock::now(); std::ostringstream buffer, model_buffer;
      buffer << std::setprecision(17); model_buffer << std::setprecision(17);
      std::uint64_t hash = 14695981039346656037ULL;
      if (complete) {
        for (int k = 0; k <= 200; ++k) {
          const auto numeric = values(points[k]); digest(hash, k / 200.);
          for (double value : numeric) {digest(hash, value);} digest(hash, points[k].grid_motion_valid ? 1. : 0.);
          if (!prefix_mode && k % 10 != 0) {continue;}
          buffer << episode << ',' << tick << ',' << now << ',' << k / 200. << ',' << points[k].grid_motion_valid;
          for (double value : numeric) {buffer << ',' << value;} buffer << '\n';
        }
        for (int axis = 0; axis < 6; ++axis) {
          const auto & model = fit->models[axis][fit->best[axis]];
          model_buffer << episode << ',' << tick << ',' << axis << ',' << now << ',' << fit->reference_s << ',' << fit->samples << ',' << model.frequency;
          for (double value : model.coefficient) {model_buffer << ',' << value;}
          model_buffer << ',' << model.rss << ',' << fit->variance[axis] << ',' << fit->best[axis] << ',' << fit->models[axis].size() << '\n';
        }
        ++valid;
      }
      const double serialize_s = elapsed(serialize_start); const auto write_start = Clock::now();
      records << buffer.str(); parameters << model_buffer.str(); records.flush(); parameters.flush();
      const double write_s = elapsed(write_start), through_s = elapsed(begin);
      journal << episode << ',' << tick << ',' << now << ',' << available << ',' << status << ',' << estimator.generation() << ',' << estimator.size()
              << ',' << evaluate << ',' << bool(fit) << ',' << complete << ',' << (complete && domain) << ',' << (fit ? fit->age_s : -1.)
              << ',' << points.size() << ',' << hash << ',' << update_s << ',' << fit_s << ',' << predict_s << ',' << serialize_s << ',' << write_s << ',' << through_s << ",0\n";
      journal.flush(); ++rows; evaluated += evaluate;
    }
    if (rows != 3005 || episodes != 5 || next_tick != 601 || (prefix_mode && evaluated != 20)) {throw std::runtime_error("incomplete original development batch");}
    std::cout << "{\"rows\":" << rows << ",\"episodes\":" << episodes << ",\"evaluated\":" << evaluated << ",\"valid\":" << valid
              << ",\"prediction_failures\":" << failures << ",\"H_s\":0,\"calibration_test_read\":false}\n";
    if (failures) {throw std::runtime_error("preserved numerical prediction failures");}
    return 0;
  } catch (const std::exception & error) {std::cerr << error.what() << '\n'; return 1;}
}
