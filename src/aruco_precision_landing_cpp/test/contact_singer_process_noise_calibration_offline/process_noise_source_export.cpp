// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include "process_noise_source.hpp"
using namespace aruco_precision_landing_cpp;
#include "export_support.hpp"

namespace sp = aruco_precision_landing_cpp::singer_process_noise_calibration_offline;

namespace
{
std::ofstream fresh(const std::filesystem::path & path, bool binary = false)
{
  if (std::filesystem::exists(path)) {throw std::runtime_error("refuse existing evidence");}
  std::ofstream output(path, binary ? (std::ios::out | std::ios::binary) : std::ios::out);
  output.exceptions(std::ios::badbit | std::ios::failbit);
  output << std::setprecision(17);
  return output;
}

void record(std::ostream & output, unsigned tick,
  const std::vector<observed_prediction_offline::Mean> & means)
{
  const std::array<std::uint32_t, 2> header{tick, static_cast<std::uint32_t>(means.size())};
  output.write(reinterpret_cast<const char *>(header.data()), sizeof(header));
  for (const auto & mean : means) {
    const std::array<double, 20> values{
      mean.tau, mean.p.x(), mean.p.y(), mean.p.z(), mean.v.x(), mean.v.y(), mean.v.z(),
      mean.a.x(), mean.a.y(), mean.a.z(), mean.q.w(), mean.q.x(), mean.q.y(), mean.q.z(),
      mean.w.x(), mean.w.y(), mean.w.z(), mean.alpha.x(), mean.alpha.y(), mean.alpha.z()};
    output.write(reinterpret_cast<const char *>(values.data()), sizeof(values));
  }
}

sp::source::Input parse(const std::string & line)
{
  std::istringstream stream(line);
  std::vector<std::string> fields;
  std::string value;
  while (std::getline(stream, value, ',')) {fields.push_back(value);}
  if (fields.size() != 20) {throw std::runtime_error("observation count mismatch");}
  const auto number = [&](int index) {
      std::size_t end = 0;
      const double parsed = std::stod(fields[index], &end);
      if (end != fields[index].size() || !std::isfinite(parsed)) {throw std::runtime_error("invalid observation number");}
      return parsed;
    };
  const auto integer = [&](int index, double maximum) {
      const double parsed = number(index);
      if (parsed < 0. || parsed > maximum || parsed != std::floor(parsed)) {throw std::runtime_error("invalid observation integer");}
      return parsed;
    };
  sp::source::Input input;
  input.episode = fields[0];
  input.seed = static_cast<unsigned>(integer(3, 4294967295.));
  input.tick = static_cast<int>(integer(4, 600.));
  input.sequence = input.tick + 1;
  input.origin = number(5);
  input.available = integer(6, 1.) != 0.;
  input.relative_pose.translation = {number(7), number(8), number(9)};
  input.relative_pose.rotation = Eigen::Quaterniond(number(10), number(11), number(12), number(13));
  input.image_body_position = {number(14), number(15), number(16)};
  for (int index = 17; index < 20; ++index) {(void)number(index);}
  return input;
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc != 5 || std::string(argv[1]) != "--input" || std::string(argv[3]) != "--output") {
      throw std::runtime_error("--input OBSERVATIONS.csv --output NEW_DIR required");
    }
    static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559, "IEEE754 binary64 required");
    const std::uint16_t endian = 1;
    if (*reinterpret_cast<const unsigned char *>(&endian) != 1) {throw std::runtime_error("little-endian required");}
    std::ifstream input(argv[2]);
    std::string line;
    const std::string header = "episode,split,scene,seed,tick,time_s,available,rel_px,rel_py,rel_pz,qw,qx,qy,qz,uav_px,uav_py,uav_pz,uav_vx,uav_vy,uav_vz";
    if (!input || !std::getline(input, line) || line != header) {throw std::runtime_error("observation schema mismatch");}
    const std::filesystem::path directory(argv[4]);
    if (!std::filesystem::create_directory(directory)) {throw std::runtime_error("new output directory required");}
    auto coarse = fresh(directory / "coarse.bin", true);
    auto dense = fresh(directory / "dense.bin", true);
    auto metadata = fresh(directory / "frame_meta.csv");
    auto timing = fresh(directory / "timing.csv");
    coarse << "SINGER_COARSE_V1\n";
    dense << "SINGER_DENSE_V1\n";
    metadata << "episode,split,scene,seed,epoch,tick,time,status,valid,age,accepted_count,supported,H,scope\n";
    timing << "frame,input_parse_s,producer_s,through_output_s,through_cost_record_s\n";
    const std::array<const char *, 5> scenes{"static", "constant", "heave", "rollpitch", "combined"};
    std::unique_ptr<sp::Producer> producer;
    std::set<std::string> completed;
    std::string episode, split, scene;
    std::uint64_t epoch = 0;
    int episode_frames = 0, frames = 0;
    std::size_t coarse_points = 0, dense_points = 0;
    while (true) {
      const auto start = std::chrono::steady_clock::now();
      if (!std::getline(input, line)) {break;}
      auto sample = parse(line);
      std::istringstream metadata_stream(line);
      std::array<std::string, 3> identity{};
      for (auto & field : identity) {std::getline(metadata_stream, field, ',');}
      if (sample.episode != episode) {
        if (!episode.empty()) {
          if (episode_frames != 601) {throw std::runtime_error("incomplete episode");}
          completed.insert(episode);
        }
        if (completed.count(sample.episode) || identity[1].empty() || identity[2].empty()) {
          throw std::runtime_error("invalid or repeated episode identity");
        }
        if (std::find(scenes.begin(), scenes.end(), identity[2]) == scenes.end()) {throw std::runtime_error("unregistered scene");}
        episode = sample.episode; split = identity[1]; scene = identity[2]; episode_frames = 0; ++epoch;
        producer = std::make_unique<sp::Producer>(episode, sample.seed, epoch);
      }
      if (identity[1] != split || identity[2] != scene) {throw std::runtime_error("episode role/scene changed");}
      sample.epoch = epoch;
      const auto parsed = std::chrono::steady_clock::now();
      const auto frame = producer->next(sample);
      const auto calculated = std::chrono::steady_clock::now();
      record(coarse, sample.tick, frame.coarse);
      record(dense, sample.tick, frame.dense);
      metadata << episode << ',' << split << ',' << scene << ',' << sample.seed << ',' << epoch << ',' << sample.tick << ',' << sample.origin << ','
               << frame.status << ',' << frame.valid << ',' << frame.age << ',' << frame.accepted_count << ',' << frame.supported << ",0,NOT_CALIBRATED\n";
      const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      timing << frames << ',' << std::chrono::duration<double>(parsed - start).count() << ','
             << std::chrono::duration<double>(calculated - parsed).count() << ',' << wall << ','
             << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() << '\n';
      ++frames; ++episode_frames; coarse_points += frame.coarse.size(); dense_points += frame.dense.size();
    }
    if (frames == 0 || episode_frames != 601) {throw std::runtime_error("empty or incomplete final episode");}
    coarse.close(); dense.close(); metadata.close(); timing.close();
    auto summary = fresh(directory / "summary.json");
    summary << "{\"frames\":" << frames << ",\"episodes\":" << epoch << ",\"coarse_points\":" << coarse_points
            << ",\"dense_points\":" << dense_points << ",\"H\":0,\"scope\":\"NOT_CALIBRATED\",\"GT_into_producer\":false}\n";
    std::cout << "Complete " << frames << " selected-model observation frames; H0; no command or plant output\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
