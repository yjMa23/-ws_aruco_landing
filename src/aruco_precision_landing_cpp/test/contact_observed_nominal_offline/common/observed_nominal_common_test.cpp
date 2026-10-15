// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../../contact_observed_common_offline/observed_common_adapter.hpp"
#include "../../contact_common_mission_offline/contact_common_mission_test.cpp"

namespace aruco_precision_landing_cpp
{
namespace
{
TEST(ObservedNominalMission, SameFiveSourcesAndUnchangedApproach)
{
  const char * path = std::getenv("CONTACT_OBSERVED_EXPORT"), * proof = std::getenv("CONTACT_OBSERVED_PROOF");
  ASSERT_NE(path, nullptr); ASSERT_NE(proof, nullptr);
  const observed_common::Source source(path, proof);
  for (int scene = 0; scene < 5; ++scene) {
    const auto evaluation = TerminalNmpcClosedLoop::reference_scenario(static_cast<TerminalOfflineScenarioId>(scene));
    TerminalNominalState initial; initial.position_com_ned_m = {.04, -.025, -5.};
    std::vector<ContactWindowInput> common; common.reserve(600);
    for (int tick = 0; tick < 600; ++tick) {
      common.push_back(observed_common::forecast(source.episode(scene)[tick], source, initial,
        {14.715, Eigen::Vector3d::Zero()}, evaluation.model, 1));
    }
    const auto feedback = [&](const ContactWindowInput &, const TerminalNominalState & x,
        const TerminalNominalControl & previous, int cycle) {
        return observed_common::feedback(source.episode(scene).at(cycle), x, previous, evaluation.model, .5, 2.);
      };
    for (int method = 3; method < 4; ++method) {
      common_mission(scene, method, common, 0, ContactPredictionPurpose::kOfflineObservedNominal,
        observed_common::kDerivedProofSha, source.episode(scene).front().epoch, feedback);
    }
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
