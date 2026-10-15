// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#ifndef CONTACT_OBSERVED_PREDICTION_OFFLINE_HPP_
#define CONTACT_OBSERVED_PREDICTION_OFFLINE_HPP_

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace observed_prediction_offline
{
constexpr double kGrid = .05;
constexpr double kDense = .005;
constexpr double kMatchBudget = 1e-12;
constexpr double kRoundoff = 2e-12;
constexpr double kSpeed = 2.;
constexpr double kAcceleration = 5.;
constexpr double kAngularSpeed = 3.;
constexpr double kAngularAcceleration = 1.;
constexpr const char * kArtifactSha =
  "1410b2ac52f2d8411c4e3e3b37f59b8730277c00fabb8df5d5d204df06cdd868";
constexpr const char * kQualificationSha =
  "d7b2edd197cc5a4ed1015583522cbd1ea31ff57af4a0e53032d34fe0142308ad";

/** @brief 原观测估计的惯性NED均值；q为deck-up→NED，不读取GT。 */
struct Mean
{
  double tau{0.};
  Eigen::Vector3d p{Eigen::Vector3d::Zero()}, v{Eigen::Vector3d::Zero()};
  Eigen::Vector3d a{Eigen::Vector3d::Zero()}, w{Eigen::Vector3d::Zero()};
  Eigen::Vector3d alpha{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond q{Eigen::Quaterniond::Identity()};
};

/** @brief 四个原格点误差球；位置m、速度m/s、SO3测地rad、NED角速度rad/s。 */
struct Bounds {double p{0.}, v{0.}, r{0.}, w{0.};};
struct Point {Mean mean; Bounds error;};

/** @brief 无状态输入身份；只有已封存统计仿真域、age0 supported origin可导出。 */
struct Origin
{
  std::uint64_t epoch{0}, sequence{0};
  double observation_time{0.}, origin_time{0.}, publish_time{0.}, receive_time{0.};
  bool valid{false}, supported{false}, tail_or_ood{false};
  std::string clock{"SYNTHETIC"}, frame{"LOCAL_NED"};
  std::string domain{"CANONICAL_SIMULATION_EXACT_ODOMETRY"};
  std::string artifact_sha{kArtifactSha}, qualification_sha{kQualificationSha};
};

/** @brief 全部20个future endpoint均保留；必要空集不等于真实物理机会不存在。 */
struct Endpoint {double tau{0.}, position_radius{0.}; std::string reason;};
/** @brief 未接共享guard的离线DTO；H0拒绝无dense，无命令或plant推进副作用。 */
struct Packet
{
  Origin origin;
  bool accepted{false};
  double trusted_horizon{0.};
  std::string reason;
  std::vector<Point> dense;
  std::array<Endpoint, 20> endpoints{};
};

inline bool finite(const Mean & x)
{
  return std::isfinite(x.tau) && x.p.allFinite() && x.v.allFinite() && x.a.allFinite() &&
         x.q.coeffs().allFinite() && x.w.allFinite() && x.alpha.allFinite() &&
         std::abs(x.q.norm() - 1.) <= 64. * std::numeric_limits<double>::epsilon();
}
inline bool finite(const Bounds & x)
{
  return std::isfinite(x.p) && x.p >= 0. && std::isfinite(x.v) && x.v >= 0. &&
         std::isfinite(x.r) && x.r >= 0. && x.r <= 3.14159265358979323846 &&
         std::isfinite(x.w) && x.w >= 0.;
}

/**
 * @brief 重用原估计器的SO3指数数值分支；无状态，不修改原估计器。
 * @param phi NED旋转向量，rad；调用前须保证有限。
 * @return 单位四元数；极小角使用原一阶分支并normalize。
 */
inline Eigen::Quaterniond rotation_exp(const Eigen::Vector3d & phi)
{
  const double angle = phi.norm();
  if (angle < 1e-10) {
    return Eigen::Quaterniond(1., .5 * phi.x(), .5 * phi.y(), .5 * phi.z()).normalized();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, phi / angle));
}

/**
 * @brief 由同一coarse左端CA/SO3估计重建cell内均值，NED/m/s/rad。
 * @param left 原coarse节点；delta_s须在[0,.05]。
 * @return 分段Exp均值，不调用truth、不推进任何估计/执行状态。
 */
inline Mean advance(const Mean & left, double delta_s)
{
  Mean x = left;
  x.tau += delta_s;
  x.p += left.v * delta_s + .5 * left.a * delta_s * delta_s;
  x.v += left.a * delta_s;
  x.q = (rotation_exp(left.w * delta_s + .5 * left.alpha * delta_s * delta_s) *
    left.q).normalized();
  x.w += left.alpha * delta_s;
  return x;
}

inline double difference(const Mean & x, const Mean & y)
{
  return std::max({std::abs(x.tau - y.tau), (x.p - y.p).cwiseAbs().maxCoeff(),
    (x.v - y.v).cwiseAbs().maxCoeff(), (x.a - y.a).cwiseAbs().maxCoeff(),
    (x.q.coeffs() - y.q.coeffs()).cwiseAbs().maxCoeff(),
    (x.w - y.w).cwiseAbs().maxCoeff(), (x.alpha - y.alpha).cwiseAbs().maxCoeff()});
}

/** @brief SO3测地距离rad，允许q与−q表示同一旋转，不使用易失精度acos。 */
inline double rotation_distance(const Eigen::Quaterniond & x, const Eigen::Quaterniond & y)
{
  const auto relative = x.conjugate() * y;
  return 2. * std::atan2(relative.vec().norm(), std::abs(relative.w()));
}

/** @brief 原right数值锚与cell重建终点间的实际中心偏差；只增内部球。 */
inline Bounds right_anchor_error(const Mean & left, const Mean & right)
{
  const auto end = advance(left, kGrid);
  return Bounds{(end.p - right.p).norm(), (end.v - right.v).norm(),
    rotation_distance(end.q, right.q), (end.w - right.w).norm()};
}

/** @brief 检查完整21节点与实际原分段预测同源；坏suffix不能仅靠合法prefix获证。 */
inline std::string coarse_failure(const std::vector<Mean> & coarse)
{
  if (coarse.size() != 21) {return "COARSE_COUNT";}
  for (std::size_t j = 0; j < coarse.size(); ++j) {
    if (!finite(coarse[j]) || std::abs(coarse[j].tau - j * kGrid) > kMatchBudget) {
      return "NONFINITE_UNIT_OR_GRID";
    }
    if (j && difference(advance(coarse[j - 1], kGrid), coarse[j]) > kMatchBudget) {
      return "COARSE_MEAN_MISMATCH";
    }
  }
  return {};
}

/**
 * @brief 用同一grid联合事件和已声明全时域真实运动界传播cell内四球。
 * @note SO3范数积分用凸函数梯形上界；reported omega不是q的准确导数。
 * @return 包含数值预算的offgrid球；原coarse球由build直接保留，不缩小。
 */
inline Bounds continuous_bounds(
  const Mean & left, const Mean & right, const Bounds & l, const Bounds & r, double dleft)
{
  const double dright = kGrid - dleft;
  const double linear = kAcceleration + left.a.norm();
  const double angular = kAngularAcceleration + left.alpha.norm();
  const auto anchor = right_anchor_error(left, right);
  const auto rotation_path = [&](double a, double b) {
      return .5 * (b - a) * ((left.w + left.alpha * a).norm() +
             (left.w + left.alpha * b).norm());
    };
  return Bounds{
    (dright * l.p + dleft * (r.p + anchor.p)) / kGrid + .5 * linear * dleft * dright + kRoundoff,
    std::min(l.v + linear * dleft, r.v + anchor.v + linear * dright) + kRoundoff,
    std::min(l.r + kAngularSpeed * dleft + rotation_path(0., dleft),
    r.r + anchor.r + kAngularSpeed * dright + rotation_path(dleft, kGrid)) + kRoundoff,
    std::min(l.w + angular * dleft, r.w + anchor.w + angular * dright) + kRoundoff};
}

/**
 * @brief 构建未消费离线packet；任何非法/unsupported/OOD保留20拒绝endpoint且H0。
 * @param input 同epoch synthetic age0身份；coarse为封存21均值，grid为原资格球。
 * @return 仅在全suffix、来源、域与whole-motion一致性门通过时返回201dense/H1。
 * @note 函数纯计算，同input无状态advance；不授权witness/COMMIT/runtime。
 */
inline Packet build(
  const Origin & input, const std::vector<Mean> & coarse, const std::array<Bounds, 21> & grid)
{
  Packet packet; packet.origin = input;
  const auto reject = [&](const std::string & reason) {
      packet.reason = reason; packet.accepted = false; packet.trusted_horizon = 0.;
      packet.dense.clear();
      for (std::size_t j = 0; j < packet.endpoints.size(); ++j) {
        packet.endpoints[j] = Endpoint{(j + 1) * kGrid, grid[j + 1].p, reason};
      }
      return packet;
    };
  if (input.artifact_sha != kArtifactSha || input.qualification_sha != kQualificationSha) {
    return reject("UNKNOWN_ARTIFACT_OR_QUALIFICATION");
  }
  if (input.epoch == 0 || input.sequence == 0 || input.clock != "SYNTHETIC" ||
    input.frame != "LOCAL_NED" || input.domain != "CANONICAL_SIMULATION_EXACT_ODOMETRY" ||
    input.tail_or_ood)
  {
    return reject("OOD_OR_FRAME_CLOCK_IDENTITY");
  }
  if (!std::isfinite(input.observation_time) || !std::isfinite(input.origin_time) ||
    !std::isfinite(input.publish_time) || !std::isfinite(input.receive_time) ||
    input.observation_time <= 0. || input.observation_time > input.origin_time ||
    input.origin_time != input.publish_time || input.publish_time != input.receive_time)
  {
    return reject("INVALID_TIME");
  }
  if (!input.valid) {return reject("INVALID_PREDICTION");}
  const auto failure = coarse_failure(coarse);
  if (!failure.empty()) {return reject(failure);}
  for (const auto & b : grid) {if (!finite(b)) {return reject("INVALID_BOUNDS");}}
  if (input.observation_time != input.origin_time) {return reject("STALE_OBSERVATION");}
  if (!input.supported) {return reject("UNSUPPORTED_ORIGIN");}
  // whole-motion的必要一致性门对完整区间成立，不据test删球或扩界救援。
  for (std::size_t j = 0; j < coarse.size(); ++j) {
    const auto & m = coarse[j]; const auto & b = grid[j];
    if (m.v.norm() + b.v > kSpeed || m.a.norm() > kAcceleration ||
      m.w.norm() + b.w + 2. * std::sin(.5 * b.r) * m.w.norm() > kAngularSpeed ||
      m.alpha.norm() > kAngularAcceleration)
    {
      return reject("MEAN_OR_BALL_OUTSIDE_WHOLE_MOTION");
    }
  }
  packet.dense.reserve(201);
  for (int k = 0; k <= 200; ++k) {
    const int j = k / 10; const int sub = k % 10;
    Point point;
    if (sub == 0) {point = Point{coarse[j], grid[j]};}
    else {
      const double delta = sub * kDense;
      point = Point{advance(coarse[j], delta), continuous_bounds(coarse[j], coarse[j + 1], grid[j], grid[j + 1], delta)};
      point.mean.tau = k * kDense;
    }
    if (!finite(point.mean) || !finite(point.error)) {return reject("INVALID_DENSE_SUFFIX");}
    packet.dense.push_back(point);
  }
  // v/omega及radius在每cell是范数凸/端点扩张；额外解析上界覆盖201点间。
  for (int j = 0; j < 20; ++j) {
    const auto & m = coarse[j]; const auto next = advance(m, kGrid);
    const auto anchor = right_anchor_error(m, coarse[j + 1]);
    const double max_v = std::max(m.v.norm(), next.v.norm());
    const double max_w = std::max(m.w.norm(), next.w.norm());
    const double max_rv = std::max(grid[j].v, grid[j + 1].v + anchor.v) +
      (kAcceleration + m.a.norm()) * kGrid / 2. + kRoundoff;
    const double max_rw = std::max(grid[j].w, grid[j + 1].w + anchor.w) +
      (kAngularAcceleration + m.alpha.norm()) * kGrid / 2. + kRoundoff;
    const double max_rR = std::max(grid[j].r, grid[j + 1].r + anchor.r) +
      (kAngularSpeed + max_w) * kGrid / 2. + kRoundoff;
    if (max_v + max_rv > kSpeed || max_rR > 3.14159265358979323846 ||
      max_w + max_rw + 2. * std::sin(.5 * max_rR) * max_w > kAngularSpeed)
    {
      return reject("CONTINUOUS_BALL_OUTSIDE_WHOLE_MOTION");
    }
  }
  packet.accepted = true; packet.trusted_horizon = 1.; packet.reason = "ACCEPTED_UNCONSUMED";
  for (std::size_t j = 0; j < packet.endpoints.size(); ++j) {
    packet.endpoints[j] = Endpoint{(j + 1) * kGrid, grid[j + 1].p,
      2. * grid[j + 1].p > .010 ? "ROBUST_GAP_NECESSARY_SET_EMPTY" : "GAP_NECESSARY_ONLY_UNCONSUMED"};
  }
  return packet;
}
}  // namespace observed_prediction_offline
#endif  // CONTACT_OBSERVED_PREDICTION_OFFLINE_HPP_
