// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_position_rate_adapter.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include "native_default_parameters.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
bool float_representable(double x)
{
  return std::isfinite(x) && std::abs(x) <= std::numeric_limits<float>::max();
}

bool measured_vector_valid(const Eigen::Vector3d & v)
{
  return v.unaryExpr([](double x) {return float_representable(x);}).all();
}

bool setpoint_valid(const trajectory_setpoint_s & s)
{
  for (int i = 0; i < 3; ++i) {
    if (std::isinf(s.position[i]) || std::isinf(s.velocity[i]) || std::isinf(s.acceleration[i])) {
      return false;
    }
  }
  return !std::isinf(s.yaw) && !std::isinf(s.yawspeed);
}

matrix::Vector3f native_vector(const Eigen::Vector3d & v)
{
  return matrix::Vector3f(static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z()));
}
}  // namespace

NativePositionRateAdapter::NativePositionRateAdapter(double thrust_scale_n)
: thrust_scale_n_(thrust_scale_n)
{
  if (!std::isfinite(thrust_scale_n) || thrust_scale_n <= 0.0) {
    throw std::invalid_argument("offline thrust scale must be positive and finite");
  }
  using namespace native_defaults;
  position_.setPositionGains({MPC_XY_P, MPC_XY_P, MPC_Z_P});
  position_.setVelocityGains({MPC_XY_VEL_P_ACC, MPC_XY_VEL_P_ACC, MPC_Z_VEL_P_ACC},
    {MPC_XY_VEL_I_ACC, MPC_XY_VEL_I_ACC, MPC_Z_VEL_I_ACC},
    {MPC_XY_VEL_D_ACC, MPC_XY_VEL_D_ACC, MPC_Z_VEL_D_ACC});
  position_.setVelocityLimits(MPC_XY_VEL_MAX, MPC_Z_VEL_MAX_UP, MPC_Z_VEL_MAX_DN);
  position_.setThrustLimits(MPC_THR_MIN, MPC_THR_MAX);
  position_.setHoverThrust(MPC_THR_HOVER);
  position_.setHorizontalThrustMargin(MPC_THR_XY_MARG);
  constexpr float degrees_to_radians = 0.017453292519943295f;
  position_.setTiltLimit(MPC_TILTMAX_AIR * degrees_to_radians);
  position_.decoupleHorizontalAndVecticalAcceleration(MPC_ACC_DECOUPLE != 0.f);
  attitude_.setProportionalGain({MC_ROLL_P, MC_PITCH_P, MC_YAW_P}, MC_YAW_WEIGHT);
  attitude_.setRateLimit({MC_ROLLRATE_MAX * degrees_to_radians,
    MC_PITCHRATE_MAX * degrees_to_radians, MC_YAWRATE_MAX * degrees_to_radians});
}

void NativePositionRateAdapter::reset()
{
  position_.resetIntegral();
}

std::optional<NativeExecutionOutput> NativePositionRateAdapter::update(
  const NativeExecutionState & state, const trajectory_setpoint_s & setpoint, double dt_s)
{
  const auto fail = [this]() -> std::optional<NativeExecutionOutput> {reset(); return std::nullopt;};
  const auto & q = state.orientation_body_to_ned;
  if (!measured_vector_valid(state.position_ned_m) || !measured_vector_valid(state.velocity_ned_mps) ||
    !measured_vector_valid(state.acceleration_ned_mps2) || !q.coeffs().allFinite() ||
    !std::isfinite(q.norm()) || std::abs(q.norm() - 1.0) > 1.0e-8 ||
    !setpoint_valid(setpoint) || !std::isfinite(dt_s) || dt_s <= 0.0 || dt_s > 0.05 ||
    static_cast<float>(dt_s) <= 0.0f)
  {
    return fail();
  }
  matrix::Quatf actual(static_cast<float>(q.w()), static_cast<float>(q.x()),
    static_cast<float>(q.y()), static_cast<float>(q.z()));
  actual.normalize();  // nativefloat四元数再次单位化，仅消除有效测量转换舍入。
  const PositionControlStates native_state{native_vector(state.position_ned_m),
    native_vector(state.velocity_ned_mps), native_vector(state.acceleration_ned_mps2),
    matrix::Eulerf(actual).psi()};
  position_.setState(native_state);
  position_.setInputSetpoint(setpoint);
  if (!position_.update(static_cast<float>(dt_s))) {return fail();}
  NativeExecutionOutput output;
  position_.getLocalPositionSetpoint(output.local);
  position_.getAttitudeSetpoint(output.attitude);
  attitude_.setAttitudeSetpoint(matrix::Quatf(output.attitude.q_d), output.attitude.yaw_sp_move_rate);
  const auto rates = attitude_.update(actual);
  for (int i = 0; i < 3; ++i) {output.body_rate_frd_radps[i] = rates(i);}
  // FRD推力沿负Z；方向由plant的actual姿态决定，不能直接采用desired姿态。
  output.collective_thrust_n = -output.attitude.thrust_body[2] * thrust_scale_n_;
  if (!rates.isAllFinite() || !std::isfinite(output.collective_thrust_n) || output.collective_thrust_n <= 0.0) {
    return fail();
  }
  return output;
}
}  // namespace aruco_precision_landing_cpp
