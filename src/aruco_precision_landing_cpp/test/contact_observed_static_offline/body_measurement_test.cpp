// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "body_measurement.hpp"
#include <gtest/gtest.h>
using namespace aruco_precision_landing_cpp;

TEST(ObservedBodyMeasurement,PostcontactUsesSameSampleImuDespiteZeroCommand)
{
  auto model=TerminalNominalModel::synthetic_development_parameters();model.r_bg_body_m={.02,-.01,.03};
  TerminalNominalState state;state.position_com_ned_m={.01,.02,-.2};state.velocity_com_ned_mps={.02,.03,.04};
  state.orientation_body_frd_to_ned=Eigen::Quaterniond(Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitX()));
  const Eigen::Vector3d omega{.13,-.08,.04};
  const TerminalNominalControl command{14.615,Eigen::Vector3d::Zero()};
  const auto measured=observed_static_offline::body_measurement(state,omega,command,model);ASSERT_TRUE(measured);
  const Eigen::Vector3d expected=state.velocity_com_ned_mps+state.orientation_body_frd_to_ned*omega.cross(-model.r_bg_body_m);
  EXPECT_LE((measured->velocity_ned_mps-expected).norm(),1e-16);
  EXPECT_GT((measured->velocity_ned_mps-state.velocity_com_ned_mps).norm(),.001);
}

TEST(ObservedBodyMeasurement,PrecontactRateAdoptionPreservesOriginalTranscription)
{
  const auto model=TerminalNominalModel::synthetic_development_parameters();TerminalNominalState state;
  const TerminalNominalControl command{14.715,{.03,-.02,.01}};
  const RigidPointKinematics com{state.position_com_ned_m,state.velocity_com_ned_mps,
    model.gravity_mps2*Eigen::Vector3d::UnitZ()-command.collective_thrust_n/model.mass_kg*
    (state.orientation_body_frd_to_ned*Eigen::Vector3d::UnitZ())};
  const auto old=shift_rigid_body_point(com,state.orientation_body_frd_to_ned,command.body_rate_sp_frd_radps,
    Eigen::Vector3d::Zero(),-model.r_bg_body_m);
  const auto current=observed_static_offline::body_measurement(state,command.body_rate_sp_frd_radps,command,model);
  ASSERT_TRUE(old);ASSERT_TRUE(current);
  EXPECT_EQ(current->position_ned_m,old->position_ned_m);EXPECT_EQ(current->velocity_ned_mps,old->velocity_ned_mps);
}
