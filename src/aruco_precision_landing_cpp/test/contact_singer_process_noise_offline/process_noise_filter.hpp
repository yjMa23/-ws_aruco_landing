// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <Eigen/Eigenvalues>
#include <unsupported/Eigen/MatrixFunctions>
#include "../contact_singer_translation_offline/singer_translation.hpp"

namespace aruco_precision_landing_cpp::singer_process_noise_offline
{
constexpr double kCorrelationTimeS = 0.25;
constexpr std::array<double, 4> kCandidateAmplitudes{0.005, 0.01, 0.02, 0.04};
using Matrices = singer_translation::Matrices;

/** @brief 以固定T和白jerk谱幅精确计算单轴Singer离散转移与过程协方差。 */
inline Matrices matrices(double dt, double amplitude)
{
  if (!std::isfinite(dt) || dt < 0.0 || dt > 2.0 ||
    std::find(kCandidateAmplitudes.begin(), kCandidateAmplitudes.end(), amplitude) == kCandidateAmplitudes.end())
  {throw std::invalid_argument("unregistered Singer process-noise candidate or interval");}
  // Keep the registered baseline on the exact frozen implementation, including Eigen evaluation order.
  if (amplitude == 0.02) {return singer_translation::matrices(dt, kCorrelationTimeS);}
  Eigen::Matrix3d a = Eigen::Matrix3d::Zero();
  a(0, 1) = 1.0; a(1, 2) = 1.0; a(2, 2) = -1.0 / kCorrelationTimeS;
  Eigen::Matrix<double, 6, 6> block = Eigen::Matrix<double, 6, 6>::Zero();
  block.topLeftCorner<3, 3>() = a; block(2, 5) = amplitude * amplitude;
  block.bottomRightCorner<3, 3>() = -a.transpose();
  const auto e = (block * dt).exp();
  Matrices out{e.topLeftCorner<3, 3>(), e.topRightCorner<3, 3>() * e.topLeftCorner<3, 3>().transpose()};
  out.q = (0.5 * (out.q + out.q.transpose())).eval();
  if (!out.f.allFinite() || !out.q.allFinite() ||
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(out.q).eigenvalues().minCoeff() < -1e-10)
  {throw std::runtime_error("invalid Singer process-noise transition");}
  return out;
}

/**
 * @brief 开发集专用的因果单轴平移滤波器。
 * @details 状态为NED位置/速度/加速度，观测仅为绝对NED位置；只复制原接纳状态。
 * @param amplitude 已登记白jerk谱幅，单位m/s^(5/2)。
 * @note 不读取GT，不产生不确定性资格、控制命令或plant推进。
 */
class Filter
{
public:
  explicit Filter(double amplitude) : amplitude_(amplitude)
  {
    if (std::find(kCandidateAmplitudes.begin(), kCandidateAmplitudes.end(), amplitude_) == kCandidateAmplitudes.end())
    {throw std::invalid_argument("unregistered process-noise amplitude");}
  }
  /** @brief 按冻结原门初始化、更新或忽略测量；单位NED米与秒。 */
  void observe(const Eigen::Vector3d & z, int status, double now)
  {
    if (amplitude_ == 0.02) {
      reference_.observe(z, status, now);
      state_ = reference_.state(); covariance_ = reference_.covariance();
      anchor_ = reference_.anchor(); initialized_ = initialized_ || (status >= 0 && status <= 2);
      return;
    }
    if (status < 0 || status > 2) {return;}
    if (!z.allFinite() || !std::isfinite(now) || now <= 0.0) {throw std::invalid_argument("invalid accepted Singer measurement");}
    auto x = state_; auto p = covariance_;
    if (status == 0 || status == 2) {
      for (int axis = 0; axis < 3; ++axis) {
        x[axis] << z[axis], 0.0, 0.0;
        p[axis] = Eigen::Vector3d(.04, 1.0, 1.0).asDiagonal();
      }
    } else {
      if (!initialized_ || now <= anchor_) {throw std::runtime_error("Singer UPDATED clock/init violation");}
      const auto m = matrices(now - anchor_, amplitude_);
      for (int axis = 0; axis < 3; ++axis) {
        x[axis] = m.f * x[axis]; p[axis] = m.f * p[axis] * m.f.transpose() + m.q;
        const double r = axis == 2 ? .015 * .015 : .01 * .01;
        const Eigen::Vector3d k = p[axis].col(0) / (p[axis](0, 0) + r);
        x[axis] += k * (z[axis] - x[axis][0]);
        Eigen::Matrix3d c = Eigen::Matrix3d::Identity(); c.col(0) -= k;
        p[axis] = c * p[axis] * c.transpose() + r * k * k.transpose();
        p[axis] = (0.5 * (p[axis] + p[axis].transpose())).eval();
        if (!x[axis].allFinite() || !p[axis].allFinite() ||
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(p[axis]).eigenvalues().minCoeff() < -1e-10)
        {throw std::runtime_error("invalid Singer posterior");}
      }
    }
    state_ = x; covariance_ = p; anchor_ = now; initialized_ = true;
  }
  /** @brief 无副作用地将所有NED轴外推到绝对时刻now，输出列为p/v/a。 */
  Eigen::Matrix3d predict(double now) const
  {
    if (amplitude_ == 0.02) {return reference_.predict(now);}
    if (!initialized_ || !std::isfinite(now) || now < anchor_) {throw std::runtime_error("Singer prediction clock/init violation");}
    const auto f = matrices(now - anchor_, amplitude_).f;
    Eigen::Matrix3d out;
    for (int axis = 0; axis < 3; ++axis) {out.row(axis) = (f * state_[axis]).transpose();}
    return out;
  }
  const std::array<Eigen::Vector3d, 3> & state() const {return state_;}
  const std::array<Eigen::Matrix3d, 3> & covariance() const {return covariance_;}
  double anchor() const {return anchor_;}
  bool initialized() const {return initialized_;}
private:
  double amplitude_;
  singer_translation::Filter reference_{kCorrelationTimeS};
  double anchor_{0.0}; bool initialized_{false};
  std::array<Eigen::Vector3d, 3> state_{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  std::array<Eigen::Matrix3d, 3> covariance_{Eigen::Matrix3d::Zero(), Eigen::Matrix3d::Zero(), Eigen::Matrix3d::Zero()};
};
}  // namespace aruco_precision_landing_cpp::singer_process_noise_offline
