// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "observed_common_source.hpp"
#include <charconv>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string_view>

namespace aruco_precision_landing_cpp::observed_common
{
namespace
{
namespace op = observed_prediction_offline;
const std::array<std::string, 5> kEpisodes{{"prospective_test_static_310000001",
  "prospective_test_constant_310100001", "prospective_test_heave_310200001",
  "prospective_test_rollpitch_310300001", "prospective_test_combined_310400001"}};

std::vector<std::string_view> split(const std::string & line)
{
  std::vector<std::string_view> out; std::size_t begin = 0;
  while (true) {
    const auto end = line.find(',', begin);
    out.emplace_back(line.data() + begin, (end == std::string::npos ? line.size() : end) - begin);
    if (end == std::string::npos) {return out;} begin = end + 1;
  }
}
double numeric(std::string_view s)
{
  double value = 0.; const auto r = std::from_chars(s.data(), s.data() + s.size(), value);
  if (r.ec != std::errc{} || r.ptr != s.data() + s.size() || !std::isfinite(value)) {
    throw std::runtime_error("nonfinite or malformed source CSV");
  }
  return value;
}
int integer(std::string_view s)
{
  const double n = numeric(s);
  if (std::floor(n) != n || n < -1. || n > 2147483647.) {throw std::runtime_error("invalid integer identity");}
  return static_cast<int>(n);
}
struct Csv
{
  std::ifstream input; std::string line; std::map<std::string, std::size_t> columns;
  std::vector<std::string_view> row;
  explicit Csv(const std::filesystem::path & path) : input(path)
  {
    if (!input || !std::getline(input, line)) {throw std::runtime_error("missing source " + path.string());}
    const auto names = split(line);
    for (std::size_t j = 0; j < names.size(); ++j) {columns.emplace(std::string(names[j]), j);}
  }
  bool next()
  {
    if (!std::getline(input, line)) {return false;}
    row = split(line); if (row.size() != columns.size()) {throw std::runtime_error("source CSV width mismatch");}
    return true;
  }
  std::string_view get(const char * key) const {return row.at(columns.at(key));}
  double n(const char * key) const {return numeric(get(key));}
  int i(const char * key) const {return integer(get(key));}
};
int identity(std::string_view name, const std::array<std::string, 5> & identities)
{
  const auto it = std::find(identities.begin(), identities.end(), name);
  if (it == identities.end()) {throw std::runtime_error("unknown source identity");}
  return static_cast<int>(it - identities.begin());
}
template<class F> Eigen::Vector3d vector(const Csv & row, F keys)
{return {row.n(keys[0]), row.n(keys[1]), row.n(keys[2])};}
op::Mean mean(const Csv & row)
{
  op::Mean m; m.tau = row.n("tau_s");
  m.p = vector(row, std::array<const char *, 3>{"px", "py", "pz"});
  m.v = vector(row, std::array<const char *, 3>{"vx", "vy", "vz"});
  m.a = vector(row, std::array<const char *, 3>{"ax", "ay", "az"});
  m.q = Eigen::Quaterniond(row.n("qw"), row.n("qx"), row.n("qy"), row.n("qz"));
  m.w = vector(row, std::array<const char *, 3>{"wx", "wy", "wz"});
  m.alpha = vector(row, std::array<const char *, 3>{"alphax", "alphay", "alphaz"}); return m;
}
Frame & frame(std::array<std::vector<Frame>, 5> & episodes,
  const std::array<std::string, 5> & identities, const Csv & row)
{
  const auto index = identity(row.get("episode"), identities); const int tick = row.i("tick");
  if (tick < 0 || tick > 600) {throw std::runtime_error("source tick outside fixed full episode");}
  return episodes[index].at(tick);
}
void ensure(bool condition, const char * reason)
{if (!condition) {throw std::runtime_error(reason);}}
}

Source::Source(const std::filesystem::path & dir, const std::string & expected_proof_sha)
{
  ensure(ContactPredictionGuard::registered_simulation_derived_proof(expected_proof_sha), "unknown derived continuous proof");
  proof_sha_ = expected_proof_sha;
  const bool development = expected_proof_sha == ContactPredictionGuard::kControllerDevelopmentDerivedProofSha256;
  identities_ = development ? std::array<std::string, 5>{{"controller_development_static_1100000001",
    "controller_development_constant_1100100001", "controller_development_heave_1100200001",
    "controller_development_rollpitch_1100300001", "controller_development_combined_1100400001"}} : kEpisodes;
  for (int j = 0; j < 5; ++j) {episodes_[j].resize(601);}
  Csv packets(dir / "packets.csv"); std::array<int, 5> count{};
  while (packets.next()) {
    const int j = identity(packets.get("episode"), identities_), tick = packets.i("tick");
    ensure(tick == count[j]++ && tick <= 600, "packet identity order"); auto & f = episodes_[j][tick];
    f.episode = identities_[j]; f.seed = static_cast<unsigned>(packets.n("seed")); f.tick = tick;
    f.epoch = packets.i("epoch"); f.sequence = packets.i("sequence");
    f.origin_time = packets.n("origin_time_s"); f.raw_prediction_valid = packets.i("valid");
    f.packet_observation_time = packets.n("observation_time_s");
    f.packet_publish_time = packets.n("publish_time_s"); f.packet_receive_time = packets.n("receive_time_s");
    f.supported = packets.i("supported"); f.continuous_accepted = packets.i("accepted");
    f.trusted_horizon = packets.n("H_s"); f.status = std::string(packets.get("status"));
    ensure(f.seed == (development ? 1100000001U : 310000001U) + j * 100000U &&
      packets.get("split") == (development ? "development" : "test") &&
      f.epoch == static_cast<unsigned>(j + 1) && f.sequence == static_cast<unsigned>(tick + 1) &&
      f.origin_time == 1000. + tick * .05 && packets.get("clock") == "SYNTHETIC" && packets.get("frame") == "LOCAL_NED" &&
      f.packet_publish_time == f.origin_time && f.packet_receive_time == f.origin_time &&
      packets.get("domain") == "CANONICAL_SIMULATION_EXACT_ODOMETRY" && packets.get("artifact_sha256") == op::kArtifactSha &&
      packets.get("qualification_sha256") == op::kQualificationSha && packets.i("endpoint_count") == 20 &&
      packets.i("dense_count") == (f.continuous_accepted ? 201 : 0) && packets.n("real_H_s") == 0. &&
      packets.i("runtime") == 0 && packets.i("execution_qualified") == 0 && packets.i("command_count") == 0 && packets.i("plant_advance") == 0,
      "packet domain/identity/coverage mismatch");
    ensure(f.trusted_horizon == (f.continuous_accepted ? 1. : 0.), "packet H not explicit");
  }
  for (const int n : count) {ensure(n == 601, "incomplete source episode");}
  Csv bounds(dir / "bounds.csv"); int bound_count = 0;
  while (bounds.next()) {
    ensure(bound_count <= 20 && bounds.n("tau_s") == bound_count * .05, "coarse bound grid");
    grid_[bound_count++] = {bounds.n("position_m"), bounds.n("velocity_mps"), bounds.n("orientation_rad"), bounds.n("angular_velocity_radps")};
  }
  ensure(bound_count == 21, "coarse bounds missing");
  Csv coarse(dir / "coarse.csv"); std::array<std::optional<double>, 5> last_accepted{};
  while (coarse.next()) {
    auto & f = frame(episodes_, identities_, coarse); const int j = identity(coarse.get("episode"), identities_);
    ensure(coarse.n("origin_time_s") == f.origin_time && static_cast<unsigned>(coarse.n("seed")) == f.seed &&
      bool(coarse.i("valid")) == f.raw_prediction_valid, "coarse source identity");
    if (f.coarse.empty()) {
      f.update_status = coarse.i("update_status"); f.raw_observation_age = coarse.n("observation_age_s");
      f.legacy_horizon = coarse.n("legacy_trusted_horizon_s");
      if (f.update_status >= 0 && f.update_status <= 2) {last_accepted[j] = f.origin_time;}
      if (f.raw_prediction_valid) {
        ensure(f.raw_observation_age >= 0., "valid mean has unknown age"); f.quality_observation_age = f.raw_observation_age;
        ensure(last_accepted[j] && std::abs(f.origin_time - *last_accepted[j] - f.raw_observation_age) <= 1e-12,
          "source accepted observation age mismatch");
      } else if (last_accepted[j]) {f.quality_observation_age = f.origin_time - *last_accepted[j];}
    }
    if (!f.raw_prediction_valid) {ensure(coarse.n("tau_s") == -1., "invalid mean sentinel changed");continue;}
    ensure(f.coarse.size() < 21 && coarse.n("tau_s") == f.coarse.size() * .05, "coarse complete ordered grid");
    f.coarse.push_back(mean(coarse)); f.legacy_trusted.push_back(coarse.i("legacy_trusted"));
  }
  Csv observations(dir / "observations.csv"); std::array<int, 5> observation_count{};
  while (observations.next()) {
    auto & f = frame(episodes_, identities_, observations);
    ensure(f.tick == observation_count[identity(observations.get("episode"), identities_)]++, "observation tick order");
    ensure(observations.n("time_s") == f.origin_time && static_cast<unsigned>(observations.n("seed")) == f.seed, "observation identity");
    auto & o = f.observation; o.available = observations.i("available");
    o.relative_position = vector(observations, std::array<const char *, 3>{"rel_px", "rel_py", "rel_pz"});
    o.original_body_position = vector(observations, std::array<const char *, 3>{"uav_px", "uav_py", "uav_pz"});
    o.original_body_velocity = vector(observations, std::array<const char *, 3>{"uav_vx", "uav_vy", "uav_vz"});
    o.measured_orientation = Eigen::Quaterniond(observations.n("qw"), observations.n("qx"), observations.n("qy"), observations.n("qz"));
    f.current_visual_fresh = o.available && f.raw_prediction_valid && f.update_status >= 0 && f.update_status <= 2;
  }
  for (const int n : observation_count) {ensure(n == 601, "observation episode missing");}
  Csv gate(dir / "origin_gate.csv"); std::array<int, 5> gate_count{};
  while (gate.next()) {
    auto & f = frame(episodes_, identities_, gate);
    ensure(f.tick == gate_count[identity(gate.get("episode"), identities_)]++, "gate tick order");
    ensure(gate.n("origin_time_s") == f.origin_time && bool(gate.i("valid")) == f.raw_prediction_valid &&
      gate.i("update_status") == f.update_status && bool(gate.i("supported_origin")) == f.supported, "gate/source changed");
    f.accepted_since_initialization = gate.i("accepted_since_initialization");
  }
  for (const int n : gate_count) {ensure(n == 601, "gate episode missing");}
  Csv dense(dir / "dense.csv");
  while (dense.next()) {
    auto & f = frame(episodes_, identities_, dense); ensure(f.continuous_accepted && f.dense.size() < 201, "dense on rejected or overflow origin");
    op::Point p{mean(dense), {dense.n("position_m"), dense.n("velocity_mps"), dense.n("orientation_rad"), dense.n("angular_velocity_radps")}};
    ensure(std::abs(p.mean.tau - f.dense.size() * .005) <= 1e-12 && op::finite(p.mean) && op::finite(p.error), "invalid dense source");
    f.dense.push_back(p);
  }
  Csv endpoints(dir / "endpoints.csv"); std::array<std::array<int, 601>, 5> endpoint_count{};
  while (endpoints.next()) {
    auto & f = frame(episodes_, identities_, endpoints); int & n = endpoint_count[identity(endpoints.get("episode"), identities_)][f.tick];
    const int j = endpoints.i("index"); ensure(j == n++ && j < 20, "endpoint order incomplete");
    f.endpoints[j] = {endpoints.n("tau_s"), endpoints.n("position_radius_m"), std::string(endpoints.get("status"))};
    ensure(f.endpoints[j].tau == (j + 1) * .05 && f.endpoints[j].position_radius == grid_[j + 1].p &&
      endpoints.n("H_s") == f.trusted_horizon && endpoints.get("consumer") == "UNCONSUMED", "endpoint source fields changed");
  }
  for (int j = 0; j < 5; ++j) {
    for (const auto & f : episodes_[j]) {
      ensure(endpoint_count[j][f.tick] == 20 && f.coarse.size() == (f.raw_prediction_valid ? 21U : 0U) &&
        f.dense.size() == (f.continuous_accepted ? 201U : 0U), "origin complete source coverage");
      if (f.raw_prediction_valid) {ensure(op::coarse_failure(f.coarse).empty(), "raw coarse center changed");}
      if (f.continuous_accepted) {
        ensure(f.supported && f.current_visual_fresh && f.raw_observation_age == 0., "accepted source unsupported/stale");
        for (int k = 0; k <= 20; ++k) {
          ensure(op::difference(f.dense[k * 10].mean, f.coarse[k]) == 0. &&
            f.dense[k * 10].error.p == grid_[k].p && f.dense[k * 10].error.v == grid_[k].v &&
            f.dense[k * 10].error.r == grid_[k].r && f.dense[k * 10].error.w == grid_[k].w,
            "coarse/dense original mean or balls changed");
        }
      }
    }
  }
}

const std::vector<Frame> & Source::episode(int identity_index) const
{
  if (identity_index < 0 || identity_index >= 5) {throw std::out_of_range("source identity outside canonical simulation domain");}
  return episodes_[identity_index];
}
}  // namespace aruco_precision_landing_cpp::observed_common
