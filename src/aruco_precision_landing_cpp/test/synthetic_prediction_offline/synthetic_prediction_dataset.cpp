// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "aruco_precision_landing_cpp/deck_motion_estimator.hpp"
#include "aruco_precision_landing_cpp/terminal_synthetic_deck_trajectory.hpp"

#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>

namespace aruco_precision_landing_cpp
{
namespace
{
constexpr double kDt = .05;
constexpr int kTicks = 301;
const std::string kObservationHeader = "episode,split,scene,seed,tick,time_s,available,rel_px,rel_py,rel_pz,qw,qx,qy,qz,uav_px,uav_py,uav_pz,uav_vx,uav_vy,uav_vz";

std::ofstream output(const std::filesystem::path & path)
{
  if (std::filesystem::exists(path)) {throw std::runtime_error("output already exists: " + path.string());}
  std::ofstream stream(path);
  if (!stream) {throw std::runtime_error("cannot create output: " + path.string());}
  stream.exceptions(std::ios::badbit | std::ios::failbit);
  stream << std::setprecision(17);
  return stream;
}
template<class V> void vector_csv(std::ostream & out, const V & value)
{for (int k = 0; k < value.size(); ++k) {out << ',' << value[k];}}
void quaternion_csv(std::ostream & out, const Eigen::Quaterniond & q)
{out << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z();}
Eigen::Quaterniond rotation_exp(const Eigen::Vector3d & v)
{
  if (v.norm() < 1e-12) {return Eigen::Quaterniond::Identity();}
  return Eigen::Quaterniond(Eigen::AngleAxisd(v.norm(), v.normalized()));
}

/** @brief 生成sensor-only源；控制开发用独立五seed复用canonical采样，不生成新test。 */
void generate(
  const std::filesystem::path & directory, bool prospective = false,
  bool controller_development = false)
{
  if (!std::filesystem::create_directory(directory)) {throw std::runtime_error("new dataset directory required");}
  auto config = output(directory / "config.json");
  if (controller_development) {
    config << "{\"schema\":\"controller_development_observation_source_v1\","
      "\"namespace\":\"CONTROLLER_DEVELOPMENT_CANONICAL\",\"split\":\"development\","
      "\"scope\":\"SIMULATION_ONLY_NOT_RUNTIME_QUALIFIED\",\"duration_s\":30,\"dt_s\":0.05,"
      "\"episodes_per_scene\":1,\"seed_base\":1100000000,\"seed_scene_stride\":100000,"
      "\"dropout_pattern_period_s\":15,\"position_noise_std_m\":[0.01,0.01,0.015],"
      "\"rotation_vector_noise_std_rad\":0.003,\"sensor_noise\":\"independent_bounded_uniform\","
      "\"profile_contract\":\"canonical_reference_scenario_fixed_five\","
      "\"prediction_frame\":\"LOCAL_NED_VIRTUAL_INERTIAL_ORIGIN\","
      "\"odometry_assumption\":\"exact_image_time_body_position\","
      "\"dropout_phase_distribution\":\"raw_mt19937_modulo31\","
      "\"estimator_parameters\":\"unchanged_development_selected_inertial_config2\","
      "\"calibration_artifact_refitted\":false,\"controller_test_generated\":false,"
      "\"real_H_s\":0,\"runtime_qualified\":false}\n";
  } else if (prospective) {
    config << "{\"schema\":\"synthetic_joint_trajectory_source_v1\",\"namespace\":\"SYNTHETIC_JOINT_TRAJECTORY_PROSPECTIVE\","
      "\"scope\":\"SIMULATION_ONLY_NOT_RUNTIME_QUALIFIED\",\"duration_s\":30,\"dt_s\":0.05,\"dropout_pattern_period_s\":15,"
      "\"calibration_episodes_per_scene\":99,\"test_episodes_per_scene\":100,\"alpha\":0.01,\"rank\":99,"
      "\"position_noise_std_m\":[0.01,0.01,0.015],\"rotation_vector_noise_std_rad\":0.003,"
      "\"profile_contract\":\"canonical_reference_scenario_fixed_five\",\"prediction_frame\":\"LOCAL_NED_VIRTUAL_INERTIAL_ORIGIN\","
      "\"odometry_assumption\":\"exact_image_time_body_position\",\"dropout_phase_distribution\":\"raw_mt19937_modulo31\","
      "\"estimator_parameters\":\"explicit_development_selected_inertial_config_separately_frozen\",\"real_H_s\":0,\"runtime_qualified\":false}\n";
  } else {
    config << "{\"schema\":\"synthetic_observation_prediction_v1\",\"namespace\":\"SYNTHETIC_OBSERVATION_PREDICTION\","
    "\"scope\":\"SIMULATION_ONLY_NOT_RUNTIME_QUALIFIED\",\"duration_s\":15,\"dt_s\":0.05,"
    "\"replicates_per_scene_split\":8,\"position_noise_std_m\":[0.01,0.01,0.015],"
    "\"rotation_vector_noise_std_rad\":0.003,\"sensor_noise\":\"independent_bounded_uniform\","
    "\"estimator_parameters\":\"unchanged_DeckMotionEstimatorParameters_defaults\","
      "\"legacy_trusted_is_not_calibration\":true,\"real_H_s\":0,\"runtime_qualified\":false}\n";
  }
  auto episodes = output(directory / "episodes.csv"), observations = output(directory / "observations.csv");
  episodes << "episode,split,scene,seed,vx,vy,vz,heave_amp,heave_freq,heave_phase,roll_amp,roll_freq,roll_phase,pitch_amp,pitch_freq,pitch_phase";
  if (prospective) {episodes << ",dropout_phase";}
  episodes << '\n';
  observations << kObservationHeader << '\n';
  const std::array<std::string, 3> splits{"development", "calibration", "test"};
  const std::array<std::string, 5> scenes{"static", "constant", "heave", "rollpitch", "combined"};
  for (int split = controller_development ? 0 : prospective ? 1 : 0;
    split < (controller_development ? 1 : 3); ++split)
  {
    for (int scene = 0; scene < 5; ++scene) {
      const int count = controller_development ? 1 : prospective ? (split == 1 ? 99 : 100) : 8;
      for (int replica = 1; replica <= count; ++replica) {
        const unsigned seed = controller_development ? 1100000000U + scene * 100000U + replica :
          prospective ? (split == 1 ? 210000000 : 310000000) + scene * 100000 + replica : (split + 1) * 10000 + scene * 100 + replica;
        const std::string episode = (controller_development ? "controller_" : prospective ? "prospective_" : "") +
          splits[split] + "_" + scenes[scene] + "_" + std::to_string(seed);
        std::mt19937 random(seed);
        const int dropout_phase = prospective ? random() % 31 : seed % 31;
        TerminalSyntheticDeckParameters p;
        p.motion = static_cast<TerminalSyntheticDeckMotion>(scene);
        p.translation_velocity_ned_mps = {.10, .04, 0.};
        p.heave_amplitude_m = .08; p.heave_angular_frequency_radps = .5; p.heave_phase_rad = .37 * replica;
        p.roll_amplitude_rad = .025; p.roll_angular_frequency_radps = .4; p.roll_phase_rad = .29 * replica;
        p.pitch_amplitude_rad = .02; p.pitch_angular_frequency_radps = .55; p.pitch_phase_rad = .41 * replica;
        if (prospective) {
          // 显式固定canonical离线profile，不随机phase后冒称覆盖原profile。
          p = TerminalSyntheticDeckParameters{}; p.motion = static_cast<TerminalSyntheticDeckMotion>(scene);
          const double pi = 3.14159265358979323846;
          if (scene == 1) {p.translation_velocity_ned_mps = {.15, -.05, 0.};}
          if (scene == 2) {p.heave_amplitude_m = .015; p.heave_angular_frequency_radps = .60; p.heave_phase_rad = .20;}
          if (scene == 3) {
            p.roll_amplitude_rad = 2*pi/180; p.roll_angular_frequency_radps = .50; p.roll_phase_rad = .10;
            p.pitch_amplitude_rad = 1.5*pi/180; p.pitch_angular_frequency_radps = .40; p.pitch_phase_rad = -.20;
          }
          if (scene == 4) {
            p.translation_velocity_ned_mps = {.10, -.03, 0.};
            p.heave_amplitude_m = .010; p.heave_angular_frequency_radps = .50; p.heave_phase_rad = .15;
            p.roll_amplitude_rad = 1.5*pi/180; p.roll_angular_frequency_radps = .45; p.roll_phase_rad = .10;
            p.pitch_amplitude_rad = pi/180; p.pitch_angular_frequency_radps = .35; p.pitch_phase_rad = -.15;
          }
        }
        episodes << episode << ',' << splits[split] << ',' << scenes[scene] << ',' << seed;
        vector_csv(episodes, p.translation_velocity_ned_mps);
        episodes << ',' << p.heave_amplitude_m << ',' << p.heave_angular_frequency_radps << ',' << p.heave_phase_rad
          << ',' << p.roll_amplitude_rad << ',' << p.roll_angular_frequency_radps << ',' << p.roll_phase_rad
          << ',' << p.pitch_amplitude_rad << ',' << p.pitch_angular_frequency_radps << ',' << p.pitch_phase_rad;
        if (prospective) {episodes << ',' << dropout_phase;}
        episodes << '\n';
        const auto noise = [&](double sigma) {return std::sqrt(3.) * sigma * (2. * (double(random()) + .5) / 4294967296. - 1.);};
        for (int tick = 0; tick < (prospective ? 601 : kTicks); ++tick) {
          const double t = tick * kDt;
          const auto truth = TerminalSyntheticDeckTrajectory::generate(p, t, 1, 1000., "sensor_only").nodes.front();
          const Eigen::Vector3d uav{.2 * t, -.1 * t, -5.}, velocity{.2, -.1, 0.};
          const Eigen::Vector3d n{noise(.01), noise(.01), noise(.015)}, angle{noise(.003), noise(.003), noise(.003)};
          const Eigen::Vector3d relative = truth.position_ned_m - uav + n;
          const auto q = rotation_exp(angle) * truth.orientation_deck_up_to_ned;
          const int loss_tick = prospective ? tick % 300 : tick;
          const bool available = ((tick + dropout_phase) % 31 >= 2) && !(loss_tick >= 120 && loss_tick <= 128) && !(loss_tick >= 200 && loss_tick <= 246);
          observations << episode << ',' << splits[split] << ',' << scenes[scene] << ',' << seed << ',' << tick << ',' << 1000. + t << ',' << available;
          vector_csv(observations, relative); quaternion_csv(observations, q);
          vector_csv(observations, uav); vector_csv(observations, velocity); observations << '\n';
        }
      }
    }
  }
}

struct Observation
{
  std::array<std::string, 3> identity;
  unsigned seed{0}; int tick{0}; double time{0.}; bool available{false};
  Pose3d pose; Eigen::Vector3d uav, velocity;
};
/** @brief 先验证全部CSV再建输出；非法输入不产生部分预测文件，不修正时间或测量。 */
std::vector<Observation> load_observations(const std::filesystem::path & path)
{
  std::ifstream stream(path); std::string line;
  if (!stream || !std::getline(stream, line) || line != kObservationHeader) {throw std::runtime_error("invalid observation schema");}
  std::vector<Observation> rows; std::set<std::string> finished; std::string current; double previous = -1.;
  while (std::getline(stream, line)) {
    std::istringstream cells(line); std::vector<std::string> values; std::string cell;
    while (std::getline(cells, cell, ',')) {values.push_back(cell);}
    if (values.size() != 20) {throw std::runtime_error("invalid observation column count");}
    const auto numeric = [&](int i) {
        std::size_t end; const double value = std::stod(values[i], &end);
        if (end != values[i].size() || !std::isfinite(value)) {throw std::runtime_error("nonfinite/invalid observation number");}
        return value;
      };
    Observation row; row.identity = {values[0], values[1], values[2]};
    for (const auto & v : row.identity) {if (v.empty()) {throw std::runtime_error("empty observation identity");}}
    const double seed = numeric(3), tick = numeric(4), available = numeric(6);
    if (seed < 1. || seed > 4294967295. || seed != std::floor(seed) || tick < 0. || tick > 2147483647. || tick != std::floor(tick) || (available != 0. && available != 1.)) {throw std::runtime_error("invalid integer observation fields");}
    row.seed = static_cast<unsigned>(seed); row.tick = static_cast<int>(tick); row.time = numeric(5); row.available = available;
    row.pose.translation = {numeric(7), numeric(8), numeric(9)};
    row.pose.rotation = Eigen::Quaterniond(numeric(10), numeric(11), numeric(12), numeric(13));
    row.uav = {numeric(14), numeric(15), numeric(16)}; row.velocity = {numeric(17), numeric(18), numeric(19)};
    if (current != row.identity[0]) {
      if (!current.empty()) {finished.insert(current);}
      if (finished.count(row.identity[0])) {throw std::runtime_error("noncontiguous episode");}
      current = row.identity[0]; previous = -1.;
    }
    if (row.time <= previous || row.time <= 0.) {throw std::runtime_error("nonmonotonic observation clock");}
    previous = row.time; rows.push_back(row);
  }
  if (rows.empty()) {throw std::runtime_error("empty observation file");}
  return rows;
}

/**
 * @brief 仅由已对齐观测更新原estimator并导出完整预测；无GT/解析场景参数访问。
 * @param input observation CSV，严格递增同域时间、deck-up→NED位姿、图像时刻UAV速度。
 * @param destination 必须不存在；缺帧/拒绝/超时保留valid=0或原trusted flag。
 * @throws std::runtime_error 输入或输出非法；不发布控制、不更改任何旧数据。
 */
void replay(const std::filesystem::path & input, const std::filesystem::path & destination, bool inertial = false, int config_id = 0)
{
  if (config_id < 0 || config_id > 3 || (!inertial && config_id != 0)) {throw std::runtime_error("invalid explicit offline estimator profile");}
  DeckMotionEstimatorParameters parameters;
  if (config_id > 0) {
    parameters.measurement_horizontal_std_m = .01; parameters.measurement_vertical_std_m = .015;
    parameters.measurement_orientation_std_rad = .003;
    parameters.linear_jerk_std_mps3 = .02; parameters.angular_jerk_std_radps3 = .02;
    parameters.kinematic_fit_window_s = config_id == 1 ? 1.0 : config_id == 2 ? 1.5 : .20;
  }
  const auto rows = load_observations(input); auto out = output(destination);
  out << "episode,split,scene,seed,tick,origin_time_s,valid,update_status,observation_age_s,legacy_trusted_horizon_s,tau_s,legacy_trusted,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,wx,wy,wz,alphax,alphay,alphaz\n";
  std::unique_ptr<DeckMotionEstimator> estimator; std::string episode;
  for (const auto & row : rows) {
    if (row.identity[0] != episode) {episode = row.identity[0]; estimator = std::make_unique<DeckMotionEstimator>(parameters);}
    int status = -1;
    if (row.available) {
      auto pose = row.pose;
      if (inertial) {pose.translation += row.uav;}
      status = static_cast<int>(estimator->update(pose, inertial ? Eigen::Vector3d::Zero().eval() : row.velocity, 4, row.time).status);
    }
    const auto prediction = estimator->predict(row.time);
    // shortcut: 配置3仅在20Hz保持≤5样本的原CA-KF fallback，更密采样需重新资格化。
    if (config_id == 3 && estimator->translation_fit_valid()) {throw std::runtime_error("20Hz CA-KF-only profile unexpectedly enabled fit");}
    const auto prefix = [&]() {
        out << row.identity[0] << ',' << row.identity[1] << ',' << row.identity[2] << ',' << row.seed << ',' << row.tick << ',' << row.time;
      };
    if (!prediction) {prefix(); out << ",0," << status << ",-1,0,-1,0"; for (int j = 0; j < 19; ++j) {out << ",0";} out << '\n'; continue;}
    for (const auto & point : prediction->points) {
      prefix(); out << ",1," << status << ',' << prediction->observation_age_s << ',' << prediction->trusted_horizon_s
        << ',' << point.relative_time_s << ',' << point.trusted;
      vector_csv(out, point.position_ned_m); vector_csv(out, point.velocity_ned_mps); vector_csv(out, point.acceleration_ned_mps2);
      quaternion_csv(out, point.orientation_deck_to_ned); vector_csv(out, point.angular_velocity_ned_radps); vector_csv(out, point.angular_acceleration_ned_radps2); out << '\n';
    }
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp

int main(int argc, char ** argv)
{
  try {
    if (argc == 3 && std::string(argv[1]) == "generate") {aruco_precision_landing_cpp::generate(argv[2]);}
    else if (argc == 3 && std::string(argv[1]) == "generate-prospective") {aruco_precision_landing_cpp::generate(argv[2], true);}
    else if (argc == 3 && std::string(argv[1]) == "generate-controller-development") {aruco_precision_landing_cpp::generate(argv[2], true, true);}
    else if (argc == 4 && std::string(argv[1]) == "replay") {aruco_precision_landing_cpp::replay(argv[2], argv[3]);}
    else if (argc == 4 && std::string(argv[1]) == "replay-inertial") {aruco_precision_landing_cpp::replay(argv[2], argv[3], true);}
    else if (argc == 5 && std::string(argv[1]) == "replay-inertial-config" && std::string(argv[4]).size() == 1 && argv[4][0] >= '0' && argv[4][0] <= '3') {aruco_precision_landing_cpp::replay(argv[2], argv[3], true, argv[4][0]-'0');}
    else {throw std::runtime_error("usage: synthetic_prediction_dataset generate NEW_DIR | generate-prospective NEW_DIR | generate-controller-development NEW_DIR | replay OBSERVATIONS NEW_PREDICTIONS | replay-inertial OBSERVATIONS NEW_PREDICTIONS");}
    return 0;
  } catch (const std::exception & error) {std::cerr << error.what() << '\n'; return 2;}
}
