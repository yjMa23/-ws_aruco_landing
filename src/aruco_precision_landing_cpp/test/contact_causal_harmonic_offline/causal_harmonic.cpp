// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "causal_harmonic.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Cholesky>
#include <Eigen/QR>

namespace aruco_precision_landing_cpp::causal_harmonic_offline
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
const Eigen::Matrix3d kLevel = Eigen::Vector3d(1., -1., -1.).asDiagonal();
Eigen::Matrix3d skew(const Eigen::Vector3d & x)
{
  Eigen::Matrix3d out;
  out << 0., -x.z(), x.y(), x.z(), 0., -x.x(), -x.y(), x.x(), 0.;
  return out;
}
bool rotation_valid(const Eigen::Quaterniond & q)
{
  return q.coeffs().allFinite() && std::abs(q.norm() - 1.) <= 1e-10;
}
bool anchor_valid(const Anchor & a, double tau)
{
  return std::isfinite(a.time_s) && a.position.allFinite() && a.velocity.allFinite() &&
         a.omega.allFinite() && rotation_valid(a.rotation) && std::isfinite(tau) && tau >= 0. && tau <= 1.;
}
Eigen::Matrix3d body_rotation(const Anchor & a, double tau)
{
  const double angle = tau * a.omega.norm();
  Eigen::Matrix3d advance = Eigen::Matrix3d::Identity();
  if (angle != 0.) {advance = Eigen::AngleAxisd(angle, a.omega.normalized()).toRotationMatrix();}
  return advance * a.rotation.normalized().toRotationMatrix();
}
struct Angular
{
  Eigen::Matrix3d rotation, map, first;
};
Angular angular(const Eigen::Vector3d & a, const Eigen::Vector3d & rates)
{
  const Eigen::Matrix3d z = Eigen::AngleAxisd(a[0], Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d x = Eigen::AngleAxisd(a[1], Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Matrix3d y = Eigen::AngleAxisd(a[2], Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d axis_r = z.col(0), axis_p = z * x.col(1);
  Angular out;
  out.rotation = kLevel * z * x * y;
  out.map.col(0) = kLevel.col(2);
  out.map.col(1) = kLevel * axis_r;
  out.map.col(2) = kLevel * axis_p;
  // first的列是对[ψ,r,p]求偏导后的Ω，不能按E的列对应旋转轴次序错移。
  out.first.col(0) = kLevel * (Eigen::Vector3d::UnitZ().cross(axis_r) * rates[1] +
    Eigen::Vector3d::UnitZ().cross(axis_p) * rates[2]);
  out.first.col(1) = kLevel * (z * Eigen::Vector3d::UnitX().cross(x.col(1))) * rates[2];
  out.first.col(2).setZero();
  return out;
}
Eigen::Vector4d row(double s, double w, int order)
{
  if (w == 0.) {return {order == 0 ? 1. : 0., order == 0 ? s : order == 1 ? 1. : 0., 0., 0.};}
  const double sn = std::sin(w * s), cs = std::cos(w * s);
  if (order == 0) {return {1., s, sn, cs};}
  if (order == 1) {return {0., 1., w * cs, -w * sn};}
  return {0., 0., -w * w * sn, -w * w * cs};
}
/**
 * @brief 固定频率的列主元QR投影；同时计算各输出RSS与单位方差系数矩阵。
 * @param times 以历史中点为零的采样秒；values是相同采样行的多轴观测。
 * @param frequency 0表示直线，其它为rad/s的单谐波。
 * @return 有限满秩候选；秩不足或算术非法返回nullopt，不以正规方程掩盖病态。
 */
std::optional<std::vector<ScalarModel>> solve(
  const Eigen::VectorXd & times, const Eigen::MatrixXd & values, double frequency)
{
  const int dimension = frequency == 0. ? 2 : 4;
  Eigen::MatrixXd design(times.size(), dimension);
  for (Eigen::Index i = 0; i < times.size(); ++i) {design.row(i) = row(times[i], frequency, 0).head(dimension).transpose();}
  Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(design);
  if (qr.rank() != dimension) {return std::nullopt;}
  const Eigen::MatrixXd coefficient = qr.solve(values);
  const Eigen::MatrixXd inverse = qr.matrixR().topLeftCorner(dimension, dimension).
    triangularView<Eigen::Upper>().solve(Eigen::MatrixXd::Identity(dimension, dimension));
  const Eigen::MatrixXd covariance = qr.colsPermutation() * inverse * inverse.transpose() * qr.colsPermutation().transpose();
  if (!coefficient.allFinite() || !covariance.allFinite()) {return std::nullopt;}
  std::vector<ScalarModel> models;
  for (Eigen::Index i = 0; i < values.cols(); ++i) {
    ScalarModel model;
    model.frequency = frequency;
    model.coefficient.head(dimension) = coefficient.col(i);
    model.unit_covariance.topLeftCorner(dimension, dimension) = covariance;
    model.rss = (design * coefficient.col(i) - values.col(i)).squaredNorm();
    if (!std::isfinite(model.rss)) {return std::nullopt;}
    models.push_back(model);
  }
  return models;
}
}  // namespace

Point relative_from_chart(
  const State & state, const Eigen::Matrix<double, 6, 1> & second,
  const Anchor & anchor, double tau)
{
  if (!state.allFinite() || !second.allFinite() || !anchor_valid(anchor, tau)) {
    throw std::invalid_argument("invalid relative state or anchor");
  }
  const auto a = angular(state.segment<3>(6), state.tail<3>());
  const Eigen::Matrix3d w = body_rotation(anchor, tau).transpose();
  const Eigen::Vector3d body_omega = w * anchor.omega;
  const Eigen::Vector3d deck_omega = a.map * state.tail<3>();
  const Eigen::Vector3d deck_alpha = a.map * second.tail<3>() + a.first * state.tail<3>();
  Point out;
  out.chart = state;
  out.position = w * (state.head<3>() - anchor.position - tau * anchor.velocity);
  const Eigen::Vector3d linear = w * (state.segment<3>(3) - anchor.velocity);
  out.velocity = linear - body_omega.cross(out.position);
  out.acceleration = w * second.head<3>() - 2. * body_omega.cross(linear) +
    body_omega.cross(body_omega.cross(out.position));
  out.rotation = Eigen::Quaterniond(w * a.rotation);
  out.omega = w * (deck_omega - anchor.omega);
  out.alpha = w * deck_alpha - body_omega.cross(out.omega);
  out.grid_motion_valid = state.segment<3>(3).norm() <= 2. && second.head<3>().norm() <= 5. &&
    deck_omega.norm() <= 3. && deck_alpha.norm() <= 1. &&
    std::abs(state[7]) <= .35 && std::abs(state[8]) <= .35;
  return out;
}

Shape relative_jacobian(const State & state, const Anchor & anchor, double tau)
{
  if (!state.allFinite() || !anchor_valid(anchor, tau)) {throw std::invalid_argument("invalid Jacobian input");}
  const auto a = angular(state.segment<3>(6), state.tail<3>());
  const Eigen::Matrix3d w = body_rotation(anchor, tau).transpose();
  Shape out = Shape::Zero();
  out.block<3, 3>(0, 0) = w;
  out.block<3, 3>(3, 0) = -skew(w * anchor.omega) * w;
  out.block<3, 3>(3, 3) = w;
  out.block<3, 3>(6, 6) = a.rotation.transpose() * a.map;
  out.block<3, 3>(9, 6) = w * a.first;
  out.block<3, 3>(9, 9) = w * a.map;
  return out;
}

UpdateStatus Estimator::update(const Observation & o, double receive_s)
{
  if (!std::isfinite(o.time_s) || !std::isfinite(receive_s) || o.time_s > receive_s ||
    !o.relative_position.allFinite() || !o.body_position.allFinite() || !rotation_valid(o.deck_rotation))
  {return UpdateStatus::kInvalid;}
  if (!times_.empty() && o.time_s <= times_.back()) {return UpdateStatus::kNonMonotonic;}
  const Eigen::Matrix3d m = kLevel * o.deck_rotation.normalized().toRotationMatrix();
  const double roll = std::asin(std::clamp(m(2, 1), -1., 1.));
  const double pitch = std::atan2(-m(2, 0), m(2, 2));
  double yaw = std::atan2(-m(0, 1), m(1, 1));
  if (std::abs(roll) > .36 || std::abs(pitch) > .36) {return UpdateStatus::kChartOutside;}
  bool recapture = false;
  if (!times_.empty()) {
    const double gap = o.time_s - times_.back();
    if (3. * gap / std::cos(.36) + .020 >= kPi) {
      // 长失效的yaw分支不唯一；重建估计历史，不改UAV状态和实际控制命令。
      times_.clear(); values_.clear(); ++generation_; recapture = true;
    } else {
      yaw = values_.back()[3] + std::remainder(yaw - values_.back()[3], 2. * kPi);
    }
  }
  Eigen::Matrix<double, 6, 1> value;
  value << o.relative_position + o.body_position, yaw, roll, pitch;
  times_.push_back(o.time_s); values_.push_back(value);
  while (times_.size() > 601 || times_.back() - times_.front() > 30.) {
    times_.erase(times_.begin()); values_.erase(values_.begin());
  }
  return recapture ? UpdateStatus::kRecaptured : UpdateStatus::kAccepted;
}

std::optional<Fit> Estimator::fit(double now_s) const
{
  if (times_.size() < 20 || !std::isfinite(now_s) || now_s < times_.back() || now_s - times_.back() > 1.) {return std::nullopt;}
  Fit out;
  out.origin_s = now_s; out.reference_s = (times_.front() + times_.back()) / 2.;
  out.age_s = now_s - times_.back(); out.generation = generation_; out.samples = times_.size();
  Eigen::VectorXd times(times_.size()); Eigen::MatrixXd values(times_.size(), 6);
  for (std::size_t i = 0; i < times_.size(); ++i) {times[i] = times_[i] - out.reference_s; values.row(i) = values_[i].transpose();}
  const auto linear = solve(times, values.leftCols(2), 0.);
  if (!linear) {return std::nullopt;}
  for (int i = 0; i < 2; ++i) {out.models[i].push_back((*linear)[i]);}
  for (int k = 0; k <= 128; ++k) {
    const auto models = solve(times, values.rightCols(4), .1 + 2.9 * k / 128.);
    if (!models) {continue;}
    for (int i = 0; i < 4; ++i) {out.models[i + 2].push_back((*models)[i]);}
  }
  for (int axis = 0; axis < 6; ++axis) {
    auto & models = out.models[axis];
    if (models.empty()) {return std::nullopt;}
    const auto minimum = [&]() {return std::min_element(models.begin(), models.end(),
        [](const auto & a, const auto & b) {return a.rss < b.rss;}) - models.begin();};
    if (axis >= 2) {
      const double center = models[minimum()].frequency, step = 2.9 / 128.;
      double lo = std::max(.1, center - step), hi = std::min(3., center + step);
      const Eigen::MatrixXd column = values.col(axis);
      const auto evaluate = [&](double frequency) -> std::optional<ScalarModel> {
          const auto model = solve(times, column, frequency);
          return model ? std::optional<ScalarModel>((*model)[0]) : std::nullopt;
        };
      constexpr double ratio = .6180339887498948482;
      double l = hi - ratio * (hi - lo), r = lo + ratio * (hi - lo);
      auto left = evaluate(l), right = evaluate(r);
      for (int i = 0; i < 32 && left && right; ++i) {
        if (left->rss <= right->rss) {hi = r; r = l; right = left; l = hi - ratio * (hi - lo); left = evaluate(l);}
        else {lo = l; l = r; left = right; r = lo + ratio * (hi - lo); right = evaluate(r);}
      }
      if (left) {models.push_back(*left);}
      if (right) {models.push_back(*right);}
    }
    out.best[axis] = static_cast<std::size_t>(minimum());
    const double sigma = axis < 2 ? .01 : axis == 2 ? .015 : .003 / std::cos(.36);
    const double rss = models[out.best[axis]].rss;
    out.variance[axis] = std::max(sigma * sigma, rss / (times.size() - (axis < 2 ? 2 : 4)));
    double total = 0.;
    for (auto & model : models) {model.weight = std::exp(-(model.rss - rss) / (2. * sigma * sigma)); total += model.weight;}
    for (auto & model : models) {model.weight /= total;}
  }
  return out;
}

std::optional<Point> Estimator::predict(const Fit & fit, double tau, const Anchor & anchor)
{
  if (!anchor_valid(anchor, tau) || !std::isfinite(fit.origin_s) || !std::isfinite(fit.reference_s) ||
    !std::isfinite(fit.age_s) || fit.age_s < 0. || fit.age_s > 1. ||
    std::abs(anchor.time_s - fit.origin_s) > 1e-9 || fit.samples < 20) {return std::nullopt;}
  const double s = fit.origin_s + tau - fit.reference_s;
  State state; Eigen::Matrix<double, 6, 1> second; Shape chart_shape = Shape::Zero();
  for (int axis = 0; axis < 6; ++axis) {
    if (fit.models[axis].empty() || fit.best[axis] >= fit.models[axis].size() ||
      !std::isfinite(fit.variance[axis]) || fit.variance[axis] <= 0.) {return std::nullopt;}
    const auto & best = fit.models[axis][fit.best[axis]];
    Eigen::Matrix<double, 2, 4> g;
    g.row(0) = row(s, best.frequency, 0).transpose(); g.row(1) = row(s, best.frequency, 1).transpose();
    const Eigen::Vector2d mean = g * best.coefficient;
    const int p = axis < 3 ? axis : axis + 3, v = axis < 3 ? axis + 3 : axis + 6;
    state[p] = mean[0]; state[v] = mean[1]; second[axis] = row(s, best.frequency, 2).dot(best.coefficient);
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
    double weight_sum = 0.;
    for (const auto & model : fit.models[axis]) {
      if (!std::isfinite(model.weight) || model.weight < 0. || !std::isfinite(model.frequency) ||
        !model.coefficient.allFinite() || !model.unit_covariance.allFinite() ||
        (axis < 2 ? model.frequency != 0. : model.frequency < .1 || model.frequency > 3.)) {return std::nullopt;}
      weight_sum += model.weight;
      g.row(0) = row(s, model.frequency, 0).transpose(); g.row(1) = row(s, model.frequency, 1).transpose();
      const Eigen::Vector2d delta = g * model.coefficient - mean;
      covariance += model.weight * (fit.variance[axis] * g * model.unit_covariance * g.transpose() + delta * delta.transpose());
    }
    if (std::abs(weight_sum - 1.) > 1e-10) {return std::nullopt;}
    chart_shape(p, p) = covariance(0, 0); chart_shape(p, v) = covariance(0, 1);
    chart_shape(v, p) = covariance(1, 0); chart_shape(v, v) = covariance(1, 1);
  }
  if (!state.allFinite() || !second.allFinite() || !chart_shape.allFinite()) {return std::nullopt;}
  Point out = relative_from_chart(state, second, anchor, tau);
  const Shape j = relative_jacobian(state, anchor, tau);
  out.shape = j * chart_shape * j.transpose();
  out.shape = .5 * (out.shape + out.shape.transpose()).eval();
  Eigen::LDLT<Shape> factor(out.shape);
  if (!out.shape.allFinite() || factor.info() != Eigen::Success || !factor.isPositive() ||
    factor.vectorD().minCoeff() <= 0.) {return std::nullopt;}
  return out;
}
}  // namespace aruco_precision_landing_cpp::causal_harmonic_offline
