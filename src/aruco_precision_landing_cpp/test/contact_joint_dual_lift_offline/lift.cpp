// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "lift.hpp"
#include <cfenv>
#include <stdexcept>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::joint_dual_lift_offline
{
namespace
{
void check(Clock::time_point deadline)
{
  if(Clock::now()>=deadline) {throw std::runtime_error("DEADLINE");}
  if(std::fegetround()!=FE_TONEAREST || (_mm_getcsr()&0xe040)) {throw std::runtime_error("ROUNDING_ENVIRONMENT");}
}
}
DualLift::DualLift(const Matrix & g,const Vector & s,const Vector & w,Clock::time_point deadline)
{
  check(deadline);if(g.rows()<g.cols() || g.cols()<1 || g.cols()>8 || g.rows()>2064 || !g.allFinite() ||
    s.size()!=g.rows() || w.size()!=g.rows() || !s.allFinite() || !w.allFinite() || s.minCoeff()<=0. || w.minCoeff()<=0.)
  {throw std::invalid_argument("LIFT_INPUT");}
  w_=w;q0_=g.transpose()*w;
  d_=(w.array()/s.array()).sqrt();if(!d_.allFinite() || d_.minCoeff()<=0.) {throw std::runtime_error("SQRT_RATIO");}
  qr_.compute((g.array().colwise()*d_.array()).matrix());
  r_=qr_.matrixQR().topLeftCorner(g.cols(),g.cols()).triangularView<Eigen::Upper>();
  if(!q0_.allFinite() || !qr_.matrixQR().allFinite() || !qr_.hCoeffs().allFinite() || !r_.allFinite() || (r_.diagonal().array()==0.).any())
  {throw std::runtime_error("QR_FACTOR");}check(deadline);
}
Vector DualLift::weights(const Vector & q,Clock::time_point deadline) const
{
  check(deadline);if(q.size()!=q0_.size() || !q.allFinite()) {throw std::invalid_argument("LIFT_DIRECTION");}
  const Vector residual=q-q0_;
  Vector projected=Vector::Zero(w_.size());projected.head(q0_.size())=r_.transpose().triangularView<Eigen::Lower>().solve(residual);
  Vector result=w_+(d_.array()*(qr_.householderQ()*projected).array()).matrix();
  if(!result.allFinite()) {throw std::runtime_error("LIFT_NONFINITE");}check(deadline);return result;
}
}
