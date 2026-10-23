// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_singer_source_offline/singer_source.hpp"
#include "calibration_bounds.hpp"

namespace aruco_precision_landing_cpp::process_noise_envelope
{
namespace ss = singer_source;
namespace op = observed_prediction_offline;
inline constexpr double kStep = .005;

/** @brief 条件数学结果：完整201锚、200全cell余量及原拒绝原因；H恒0，无runtime资格。 */
struct Envelope
{
  bool conditional_domain_pass{false};
  double trusted_horizon{0.};
  std::string reason;
  std::vector<op::Point> anchors;
  std::vector<std::array<double, 5>> motion_margins;
};

/**
 * @brief 原50ms均值曲线在第k个5ms cell内部的值，不重基SO(3)。
 * @param coarse 已validate的原完整21锚；k为0..199，s为有限[0,.005]秒。
 * @return 原Singer/SO3曲线值；非法cell、时间或均值抛invalid_argument。
 * @note 无历史/控制副作用；右端流与原右数值锚的偏差由包络显式覆盖。
 */
inline op::Mean cell_flow(const std::vector<op::Mean> & coarse, int k, double s)
{
  if (coarse.size() != 21 || k < 0 || k >= 200 || !std::isfinite(s) || s < 0. || s > kStep) {
    throw std::invalid_argument("invalid five-millisecond cell query");
  }
  auto mean = ss::flow(coarse.at(k / 10), (k % 10) * kStep + s);
  mean.tau = k * kStep + s;
  return mean;
}

/**
 * @brief 两个原5ms锚联合球在原50ms均值流上的条件传播。
 * @param coarse 原21锚；k为0..199，L/R为原两端四球(m,m/s,rad,rad/s)，s单位秒。
 * @return 端点球逐值保持，内部按二阶弦界、运动Lipschitz与SO3路径界扩张。
 * @throws invalid_argument 非法cell/时间/球；runtime_error 传播结果非有限。
 * @note 不返回可信时域或概率，不重设状态或改变球；无外部副作用。
 */
inline op::Bounds conditional_bounds(const std::vector<op::Mean> & coarse, int k,
  const op::Bounds & L, const op::Bounds & R, double s)
{
  const auto left = cell_flow(coarse, k, 0.);
  if (!op::finite(L) || !op::finite(R) || !std::isfinite(s) || s < 0. || s > kStep) {
    throw std::invalid_argument("invalid conditional five-millisecond bounds");
  }
  if (s == 0.) {return L;}
  if (s == kStep) {return R;}
  const auto end = cell_flow(coarse, k, kStep);
  const int next = k + 1;
  const auto right = next % 10 ? ss::flow(coarse[next / 10], (next % 10) * kStep) : coarse[next / 10];
  const op::Bounds A{(end.p - right.p).norm(), (end.v - right.v).norm(),
    op::rotation_distance(end.q, right.q), (end.w - right.w).norm()};
  const auto & c = coarse[k / 10];
  const double d0 = (k % 10) * kStep, e = kStep - s;
  const double B = 5. + left.a.norm(), C = 1. + c.alpha.norm();
  const auto path = [&](double a, double b) {
      return .5 * (b - a) * ((c.w + c.alpha * a).norm() + (c.w + c.alpha * b).norm());
    };
  const op::Bounds out{(e * L.p + s * (R.p + A.p)) / kStep + .5 * B * s * e + 2e-12,
    std::min(L.v + B * s, R.v + A.v + B * e) + 2e-12,
    std::min(L.r + 3. * s + path(d0, d0 + s),
      R.r + A.r + 3. * e + path(d0 + s, d0 + kStep)) + 2e-12,
    std::min(L.w + C * s, R.w + A.w + C * e) + 2e-12};
  if (!op::finite(out)) {throw std::runtime_error("nonfinite conditional envelope");}
  return out;
}

/**
 * @brief 验证冻结模型的完整后缀与200个全cell运动域，保留所有失败余量。
 * @param frame 原Producer帧；status/age/accepted/support不重标，输入无GT/profile。
 * @return 完整条件数学记录，所有结果trusted_horizon恒0；域失败不裁掉坏suffix。
 * @note 数学异常返回拒绝原因和H0；无共享guard登记、命令或plant副作用。
 */
inline Envelope build(const ss::Frame & frame)
{
  Envelope out;
  if (!frame.valid) {out.reason = "INVALID_PREDICTION"; return out;}
  if (!std::isfinite(frame.age) || frame.age != 0.) {out.reason = "STALE_OR_INVALID_AGE"; return out;}
  if (!frame.supported || frame.status != 1 || frame.accepted_count < 20) {
    out.reason = "UNSUPPORTED_ORIGIN"; return out;
  }
  try {
    const auto means = ss::dense(frame.coarse);
    for (int k = 0; k <= 200; ++k) {
      if (!op::finite(kBounds[k])) {throw std::invalid_argument("invalid fixed artifact bound");}
      out.anchors.push_back({means[k], kBounds[k]});
    }
    bool valid = true;
    for (int k = 0; k < 200; ++k) {
      const auto & left = means[k]; const auto & right = means[k + 1];
      const auto end = cell_flow(frame.coarse, k, kStep);
      const auto & L = kBounds[k]; const auto & R = kBounds[k + 1];
      const double B = 5. + left.a.norm(), C = 1. + left.alpha.norm();
      const double V = std::max(left.v.norm(), end.v.norm()), W = std::max(left.w.norm(), end.w.norm());
      const double rv = std::max(L.v, R.v + (end.v - right.v).norm()) + B * kStep / 2. + 2e-12;
      const double rw = std::max(L.w, R.w + (end.w - right.w).norm()) + C * kStep / 2. + 2e-12;
      const double rr = std::max(L.r, R.r + op::rotation_distance(end.q, right.q)) + (3. + W) * kStep / 2. + 2e-12;
      const std::array<double, 5> margins{2. - V - rv, 5. - left.a.norm(),
        1. - left.alpha.norm(), 3.14159265358979323846 - rr,
        3. - W - rw - 2. * std::sin(.5 * rr) * W};
      for (double margin : margins) {valid = valid && std::isfinite(margin) && margin >= 0.;}
      out.motion_margins.push_back(margins);
    }
    out.conditional_domain_pass = valid;
    out.reason = valid ? "CONDITIONAL_MATH_ONLY_H0_UNREGISTERED" : "WHOLE_CELL_MOTION_DOMAIN_REJECTED";
  } catch (const std::exception & error) {
    out.conditional_domain_pass = false;
    out.reason = std::string("INVALID_FULL_SUFFIX:") + error.what();
  }
  return out;
}
}  // namespace aruco_precision_landing_cpp::process_noise_envelope
