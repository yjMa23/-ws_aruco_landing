// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "newton.hpp"
#include <cfenv>
#include <stdexcept>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::square_root_joint_support_offline
{
namespace
{
void within(Clock::time_point deadline) {if(Clock::now()>=deadline) {throw std::runtime_error("DEADLINE");}}
void input(bool ok) {if(!ok) {throw std::invalid_argument("NEWTON_INPUT");}}
}
NewtonFactor::NewtonFactor(const Matrix & g,const Vector & s,const Vector & w,Clock::time_point deadline):g_(g),s_(s)
{
  within(deadline);input(g.rows()>=g.cols() && g.cols()>0 && g.cols()<=8 && g.rows()<=2064 &&
    g.allFinite() && s.size()==g.rows() && w.size()==g.rows() && s.allFinite() && w.allFinite() && s.minCoeff()>0. && w.minCoeff()>0.);
  if(std::fegetround()!=FE_TONEAREST || (_mm_getcsr()&0xe040)) {throw std::runtime_error("ROUNDING_ENVIRONMENT");}
  d_=(w.array()/s.array()).sqrt();
  if(!d_.allFinite() || d_.minCoeff()<=0.) {throw std::runtime_error("SQRT_RATIO");}
  qr_.compute((g.array().colwise()*d_.array()).matrix());
  r_=qr_.matrixQR().topLeftCorner(g.cols(),g.cols()).triangularView<Eigen::Upper>();
  if(!qr_.matrixQR().allFinite() || !qr_.hCoeffs().allFinite() || !r_.allFinite() || (r_.diagonal().array()==0.).any())
  {throw std::runtime_error("QR_FACTOR");}within(deadline);
}
NewtonStep NewtonFactor::solve(const Vector & rp,const Vector & rd,const Vector & rc,Clock::time_point deadline) const
{
  if(std::fegetround()!=FE_TONEAREST || (_mm_getcsr()&0xe040)) {throw std::runtime_error("ROUNDING_ENVIRONMENT");}
  within(deadline);input(rp.size()==g_.rows() && rd.size()==g_.cols() && rc.size()==g_.rows() && rp.allFinite() && rd.allFinite() && rc.allFinite());
  const Vector y=(rc.array()/s_.array()/d_.array()-d_.array()*rp.array()).matrix();
  Vector projected=qr_.householderQ().adjoint()*y;
  const Vector a=r_.transpose().triangularView<Eigen::Lower>().solve(rd);
  NewtonStep step;step.x=r_.triangularView<Eigen::Upper>().solve(projected.head(g_.cols())-a);
  step.s=-rp-g_*step.x;
  // 在反射坐标中重建dual残差，避免把两个巨大的近等项D GΔx和t直接相减。
  projected=-projected;projected.head(g_.cols())=-a;
  step.w=(d_.array()*(qr_.householderQ()*projected).array()).matrix();
  if(!step.x.allFinite() || !step.s.allFinite() || !step.w.allFinite()) {throw std::runtime_error("NEWTON_NONFINITE");}
  within(deadline);return step;
}
}
