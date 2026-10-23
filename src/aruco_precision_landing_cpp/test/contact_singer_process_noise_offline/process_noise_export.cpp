// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "process_noise_filter.hpp"
#include <iostream>

using namespace aruco_precision_landing_cpp;
#include "../contact_singer_translation_offline/export_support.hpp"
namespace
{
const std::array<const char *, 5> kScenes{"static", "constant", "heave", "rollpitch", "combined"};
}

int main(int argc, char ** argv)
{
  try {
    if (argc != 2 || std::string(argv[1]).size() != 1 || argv[1][0] < '0' || argv[1][0] > '3')
    {throw std::runtime_error("expected candidate index 0..3");}
    const auto model = static_cast<std::size_t>(argv[1][0] - '0');
    const double amplitude = singer_process_noise_offline::kCandidateAmplitudes[model];
    auto trace = fresh("filter_trace.csv"); trace << "scene,tick,time,status,anchor,initialized";
    for (int axis = 0; axis < 3; ++axis) {
      for (const auto * name : {"p", "v", "a"}) {trace << ',' << name << axis;}
      for (int i = 0; i < 3; ++i) {for (int j = 0; j < 3; ++j) {trace << ",P" << axis << i << j;}}
    }
    trace << ",original_estimator_s,frozen_reference_s,candidate_s,through_output_s,H,scope\n";
    std::cout << std::setprecision(17) <<
      "episode,split,scene,seed,tick,origin_time_s,valid,update_status,observation_age_s,legacy_trusted_horizon_s,tau_s,legacy_trusted,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,wx,wy,wz,alphax,alphay,alphaz\n";
    int count = 0;
    for (int scene = 0; scene < 5; ++scene) {
      singer_translation::Stream baseline(source(), scene, singer_translation::kTimes[1]);
      singer_process_noise_offline::Filter candidate(amplitude);
      for (const auto & raw : source().episode(scene)) {
        const auto start = std::chrono::steady_clock::now(); const auto r = baseline.next(raw); const auto & f = r.baseline;
        const auto middle = std::chrono::steady_clock::now();
        candidate.observe(f.observation.relative_position + f.observation.original_body_position,
          f.update_status, f.origin_time);
        auto values = f.coarse;
        if (f.raw_prediction_valid) {
          for (auto & point : values) {
            const auto x = candidate.predict(f.origin_time + point.tau);
            for (int axis = 0; axis < 3; ++axis) {point.p[axis] = x(axis, 0); point.v[axis] = x(axis, 1); point.a[axis] = x(axis, 2);}
          }
        }
        if (amplitude == .02 && f.raw_prediction_valid) {
          for (std::size_t i = 0; i < values.size(); ++i) {
            const double delta = observed_prediction_offline::difference(values[i], r.candidate[i]);
            if (delta != 0.0) {
              std::cerr << std::setprecision(17) << "g=.02 parity mismatch scene=" << scene << " tick=" << f.tick
                        << " tau=" << values[i].tau << " delta=" << delta
                        << " dp=" << (values[i].p - r.candidate[i].p).transpose()
                        << " dv=" << (values[i].v - r.candidate[i].v).transpose()
                        << " da=" << (values[i].a - r.candidate[i].a).transpose() << '\n';
              throw std::runtime_error("g=.02 candidate differs from frozen model");
            }
          }
        }
        const auto candidate_done = std::chrono::steady_clock::now();
        output(std::cout, f, values, kScenes[scene]);
        if (!std::cout) {throw std::runtime_error("CSV output failed");}
        const auto output_done = std::chrono::steady_clock::now();
        trace << scene << ',' << f.tick << ',' << f.origin_time << ',' << f.update_status << ',' << candidate.anchor() << ',' << candidate.initialized();
        for (int axis = 0; axis < 3; ++axis) {
          for (int i = 0; i < 3; ++i) {trace << ',' << candidate.state()[axis][i];}
          for (int i = 0; i < 3; ++i) {for (int j = 0; j < 3; ++j) {trace << ',' << candidate.covariance()[axis](i, j);}}
        }
        trace << ',' << r.baseline_s << ',' << r.model_s << ',' <<
          std::chrono::duration<double>(candidate_done - middle).count() << ',' <<
          std::chrono::duration<double>(output_done - start).count() << ",0,NOT_CALIBRATED\n";
        ++count;
      }
    }
    if (count != 3005) {throw std::runtime_error("incomplete five-scene development source");}
    trace.close(); std::cout.flush();
    std::cerr << "Complete original 3005 development frames, g=" << amplitude << ", H0/NOT_CALIBRATED\n";
    return 0;
  } catch (const std::exception & error) {std::cerr << error.what() << '\n'; return 1;}
}
