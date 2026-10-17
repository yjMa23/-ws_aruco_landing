// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include "window_probe.hpp"
using namespace aruco_precision_landing_cpp;
namespace sc = singer_continuous;
namespace op = observed_prediction_offline;
namespace
{
std::vector<std::string> fields(const std::string & line)
{
  std::istringstream stream(line); std::vector<std::string> out; std::string v;
  while (std::getline(stream, v, ',')) {out.push_back(v);} return out;
}
std::ofstream fresh(const std::filesystem::path & p, bool binary = false)
{
  if (std::filesystem::exists(p)) {throw std::runtime_error("refuse existing file");}
  std::ofstream f(p, std::ios::out | (binary ? std::ios::binary : std::ios::openmode(0)));
  f.exceptions(std::ios::badbit | std::ios::failbit); f << std::setprecision(17); return f;
}
op::Mean read_mean(std::istream & in)
{
  std::array<double,20> a; in.read(reinterpret_cast<char *>(a.data()), sizeof(a));
  if (!in) {throw std::runtime_error("truncated original21 mean");}
  op::Mean m; m.tau = a[0]; m.p = {a[1],a[2],a[3]}; m.v = {a[4],a[5],a[6]};
  m.a = {a[7],a[8],a[9]}; m.q = {a[10],a[11],a[12],a[13]};
  m.w = {a[14],a[15],a[16]}; m.alpha = {a[17],a[18],a[19]}; return m;
}
void record(std::ostream & out, unsigned tick, const std::vector<op::Point> & points)
{
  const std::array<std::uint32_t,2> h{tick,static_cast<unsigned>(points.size())};
  out.write(reinterpret_cast<const char *>(h.data()), sizeof(h));
  for (const auto & point : points) {
    const auto & m = point.mean; const auto & b = point.error;
    const std::array<double,24> a{m.tau,m.p.x(),m.p.y(),m.p.z(),m.v.x(),m.v.y(),m.v.z(),
      m.a.x(),m.a.y(),m.a.z(),m.q.w(),m.q.x(),m.q.y(),m.q.z(),m.w.x(),m.w.y(),m.w.z(),
      m.alpha.x(),m.alpha.y(),m.alpha.z(),b.p,b.v,b.r,b.w};
    out.write(reinterpret_cast<const char *>(a.data()), sizeof(a));
  }
}
}
int main(int argc, char ** argv)
{
  try {
    if (argc != 7 || std::string(argv[1]) != "--coarse" || std::string(argv[3]) != "--meta" ||
      std::string(argv[5]) != "--output") {throw std::runtime_error("--coarse BIN --meta CSV --output NEW_DIR");}
    static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
    const std::uint16_t endian = 1;
    if (*reinterpret_cast<const unsigned char *>(&endian) != 1) {throw std::runtime_error("little endian required");}
    std::ifstream coarse(argv[2], std::ios::binary), meta(argv[4]); std::string line;
    if (!std::getline(coarse, line) || line != "SINGER_COARSE_V1") {throw std::runtime_error("coarse schema");}
    if (!std::getline(meta, line) || line != "episode,split,scene,seed,epoch,tick,time,status,valid,age,accepted_count,supported,H,scope") {throw std::runtime_error("meta schema");}
    const std::filesystem::path dir(argv[6]);
    if (!std::filesystem::create_directory(dir)) {throw std::runtime_error("unused output directory required");}
    auto dense = fresh(dir / "continuous.bin", true), out = fresh(dir / "frames.csv");
    auto endpoints = fresh(dir / "endpoints.csv"), timing = fresh(dir / "timing.csv");
    auto constraints = fresh(dir / "probe_constraints.bin", true), inputs = fresh(dir / "probe_inputs.csv");
    constraints << "SINGER_PROBE_PATH39_V1\n";
    inputs << "frame"; for (int j = 0; j < 14; ++j) {inputs << ",value" << j;} inputs << '\n';
    dense << "SINGER_JOINT_CONTINUOUS_V1\n";
    out << "episode,tick,valid,supported,accepted,H,reason,opportunity_status,opportunities,attempts,state,command,source_guard_status,opportunity_reason,window_reason\n";
    endpoints << "episode,tick,tau,position_radius,eligible,attempted,status,reason,elapsed_s\n";
    timing << "frame,input_read_parse_s,builder_s,publisher_window_s,through_output_s,through_cost_record_s\n";
    auto parameters = TerminalNominalModel::synthetic_development_parameters(); TerminalNominalState state; state.position_com_ned_m.z() = -5.;
    TerminalNominalControl previous; previous.collective_thrust_n = parameters.mass_kg * parameters.gravity_mps2;
    unsigned nframes = 0, accepted = 0, attempted = 0; std::size_t npoints = 0;
    std::string episode; int next_tick = 0;
    while (true) {
      const auto start = std::chrono::steady_clock::now(); if (!std::getline(meta, line)) {break;}
      const auto row = fields(line); if (row.size() != 14) {throw std::runtime_error("meta field count");}
      if (episode.empty()) {episode = row[0];} if (episode != row[0]) {throw std::runtime_error("single exact episode required");}
      const int tick = std::stoi(row[5]); if (tick != next_tick++) {throw std::runtime_error("complete ordered ticks required");}
      std::array<std::uint32_t,2> h; coarse.read(reinterpret_cast<char *>(h.data()), sizeof(h));
      if (!coarse || h[0] != unsigned(tick) || (h[1] != 0 && h[1] != 21)) {throw std::runtime_error("coarse/meta identity");}
      std::vector<op::Mean> means; for (unsigned j = 0; j < h[1]; ++j) {means.push_back(read_mean(coarse));}
      op::Origin o; o.epoch = std::stoull(row[4]); o.sequence = tick + 1;
      o.origin_time = o.publish_time = o.receive_time = std::stod(row[6]);
      o.observation_time = o.origin_time - std::stod(row[9]); o.valid = std::stoi(row[8]);
      o.supported = std::stoi(row[11]); o.artifact_sha = sc::kArtifact; o.qualification_sha = sc::kQualification;
      if (means.empty() == o.valid || std::stod(row[12]) != 0. || row[13] != "NOT_CALIBRATED") {throw std::runtime_error("original H0 producer identity");}
      const auto parsed = std::chrono::steady_clock::now(); const auto p = sc::build(o, means);
      const auto built = std::chrono::steady_clock::now(); record(dense, tick, p.dense);
      ContactOpportunityInput opportunities; ContactWindowEvaluation result;
      auto source_status = ContactPredictionStatus::kNoPrediction;
      bool request_rejected = false;
      Eigen::Matrix<double,39,1> path;
      std::array<std::uint32_t,2> path_header{unsigned(tick), 0};
      if (o.valid) {
        auto input = sc::forecast(p, means, episode, state, previous, parameters, 1);
        std::string why;
        if (!TerminalNominalModel::path_margins(state, previous, previous,
          input.forecast.request.trajectory.nodes.front(), parameters, &path, &why)) {throw std::runtime_error(why);}
        path_header[1] = 39;
        ContactPredictionGuard guard(o.epoch, ContactPredictionClock::kSynthetic,
          ContactPredictionPurpose::kOfflineSimulationJoint, sc::kProof);
        source_status = guard.ingest(input.forecast.packet, o.origin_time);
        opportunities = generate_contact_opportunities(input, o.origin_time, ContactPredictionPurpose::kOfflineSimulationJoint, sc::kProof);
        if (p.accepted) {
          if (source_status != ContactPredictionStatus::kAccepted) {throw std::runtime_error("qualified source rejected by shared guard");}
          request_rejected = opportunities.status == ContactPredictionStatus::kInvalidInput &&
            opportunities.reason == "invalid current opportunity input: initial fixed state/control violates frozen hard path geometry/bounds";
          if (opportunities.status != ContactPredictionStatus::kAccepted && !request_rejected) {throw std::runtime_error("unexpected general opportunity rejection: " + opportunities.reason);}
          if (!request_rejected) {input.terminal_times_s = opportunities.times_s;}
          result = sc::probe(input);
          if (result.command || result.evidence) {throw std::runtime_error("negative source probe produced control");}
          if (request_rejected) {
            if (result.state != ContactWindowState::RECOVER || result.attempts.size() != 1 || result.attempts[0].evaluation.status != ContactTerminalStatus::kInvalidInput || result.attempts[0].diagnostics) {throw std::runtime_error("original request geometry gate changed");}
          } else {
            if (result.state != ContactWindowState::WAIT || result.attempts.size() != opportunities.times_s.size()) {throw std::runtime_error("isolated negative task lost original gates: " + result.reason);}
            for (const auto & a : result.attempts) {if (a.evaluation.status != ContactTerminalStatus::kUnreachable || a.evaluation.reason != "ROBUST_GAP_NECESSARY_SET_EMPTY" || a.diagnostics) {throw std::runtime_error("original necessary exclusion changed: " + a.evaluation.reason);}}
          }
        }
      }
      const auto evaluated = std::chrono::steady_clock::now();
      constraints.write(reinterpret_cast<const char *>(path_header.data()), sizeof(path_header));
      if (path_header[1]) {constraints.write(reinterpret_cast<const char *>(path.data()), sizeof(double)*39);}
      inputs << tick;
      for (double v : TerminalNominalModel::pack_state(state)) {inputs << ',' << v;}
      for (double v : TerminalNominalModel::pack_control(previous)) {inputs << ',' << v;} inputs << '\n';
      for (int j = 0; j < 20; ++j) {
        const double time = o.origin_time + p.endpoints[j].tau;
        const auto a = std::find_if(result.attempts.begin(), result.attempts.end(),
          [time](const auto & attempt) {return attempt.terminal_time_s == time;});
        const bool eligible = std::find(opportunities.times_s.begin(), opportunities.times_s.end(), time) != opportunities.times_s.end();
        endpoints << episode << ',' << tick << ',' << p.endpoints[j].tau << ',' << p.endpoints[j].position_radius << ',' << eligible << ',' << (a != result.attempts.end()) << ',';
        if (a != result.attempts.end()) {endpoints << int(a->evaluation.status) << ',' << a->evaluation.reason << ',' << a->evaluation.elapsed_s;}
        else {endpoints << "-1," << (request_rejected ? "REQUEST_GEOMETRY_OR_STATE_REJECTED" : p.accepted ? "STRICT_WIRE_HORIZON_NOT_COVERED" : p.reason) << ",0";}
        endpoints << '\n';
      }
      out << episode << ',' << tick << ',' << o.valid << ',' << o.supported << ',' << p.accepted << ',' << p.trusted_horizon << ',' << p.reason << ',' << int(opportunities.status) << ',' << opportunities.times_s.size() << ',' << result.attempts.size() << ',' << (request_rejected ? "RECOVER_ISOLATED_REQUEST_REJECTION" : p.accepted ? "WAIT_ISOLATED_PROBE" : "NOT_EXECUTED_H0") << ",0," << int(source_status) << ',' << opportunities.reason << ',' << result.reason << '\n';
      const auto seconds = [&](auto t) {return std::chrono::duration<double>(t - start).count();};
      timing << nframes << ',' << seconds(parsed) << ',' << std::chrono::duration<double>(built - parsed).count() << ',' << std::chrono::duration<double>(evaluated - built).count() << ',' << seconds(std::chrono::steady_clock::now());
      timing << ',' << seconds(std::chrono::steady_clock::now()) << '\n';
      ++nframes; accepted += p.accepted; attempted += result.attempts.size(); npoints += p.dense.size();
    }
    if (nframes != 601 || coarse.peek() != EOF) {throw std::runtime_error("complete exact episode required");}
    dense.close(); out.close(); endpoints.close(); timing.close(); constraints.close(); inputs.close();
    auto summary = fresh(dir / "summary.json");
    summary << "{\"frames\":" << nframes << ",\"accepted\":" << accepted << ",\"points\":" << npoints << ",\"attempts\":" << attempted << ",\"isolated_source_probes_only\":true,\"controller_or_plant_executed\":false,\"GOAL\":\"ACTIVE\"}\n";
    return 0;
  } catch (const std::exception & error) {std::cerr << error.what() << '\n'; return 1;}
}
