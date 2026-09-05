// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_detector/visual_relative_twist.hpp"

#include <cmath>
#include <limits>

namespace aruco_detector
{

std::optional<VisualRelativeTwist> estimate_visual_relative_twist(
  const std::vector<VisualFlowTrack> & tracks,
  const cv::Vec3d & deck_origin_camera_m, double dt_s)
{
  if (tracks.size() < 8 || tracks.size() > static_cast<std::size_t>(std::numeric_limits<int>::max() / 2) ||
    !std::isfinite(dt_s) || dt_s < 0.020 - 1e-12 || dt_s > 0.050 + 1e-12 ||
    !cv::checkRange(cv::Mat(deck_origin_camera_m)))
  {
    return std::nullopt;
  }
  try {
    cv::Mat matrix(static_cast<int>(tracks.size() * 2), 6, CV_64F);
    cv::Mat vector(matrix.rows, 1, CV_64F);
    for (std::size_t i = 0; i < tracks.size(); ++i) {
      const auto & track = tracks[i];
      const auto & p = track.point_camera_m;
      if (!cv::checkRange(cv::Mat(p)) || !cv::checkRange(cv::Mat(track.previous_normalized)) ||
        !cv::checkRange(cv::Mat(track.current_normalized)) || p[2] <= 1e-6)
      {
        return std::nullopt;
      }
      const cv::Matx<double, 2, 3> jacobian(
        1.0 / p[2], 0, -p[0] / (p[2] * p[2]),
        0, 1.0 / p[2], -p[1] / (p[2] * p[2]));
      const cv::Vec3d r = p - deck_origin_camera_m;
      // 使用 deck-center 杆臂，避免把角速度误解释为相机原点处的平移。
      const cv::Matx<double, 3, 6> motion{
        1, 0, 0, 0, r[2], -r[1],
        0, 1, 0, -r[2], 0, r[0],
        0, 0, 1, r[1], -r[0], 0};
      cv::Mat(jacobian * motion).copyTo(matrix.rowRange(static_cast<int>(2 * i), static_cast<int>(2 * i + 2)));
      const auto flow = (track.current_normalized - track.previous_normalized) / dt_s;
      vector.at<double>(static_cast<int>(2 * i)) = flow[0];
      vector.at<double>(static_cast<int>(2 * i + 1)) = flow[1];
    }
    if (!cv::checkRange(matrix) || !cv::checkRange(vector)) {
      return std::nullopt;
    }
    const cv::SVD decomposition(matrix);
    // 与 NumPy matrix_rank/rcond=None 一致：按未缩放矩阵的最大奇异值和行数判秩。
    const double cutoff = decomposition.w.at<double>(0) * matrix.rows * std::numeric_limits<double>::epsilon();
    int rank = 0;
    for (int i = 0; i < 6; ++i) {
      rank += decomposition.w.at<double>(i) > cutoff ? 1 : 0;
    }
    if (rank != 6) {
      return std::nullopt;
    }
    cv::Mat scaled = matrix.clone();
    for (int col = 0; col < 6; ++col) {
      const double norm = cv::norm(matrix.col(col));
      if (!std::isfinite(norm) || norm <= 1e-15) {
        return std::nullopt;
      }
      scaled.col(col) /= norm;
    }
    cv::Mat singular;
    cv::SVD::compute(scaled, singular);
    const double condition = singular.at<double>(0) / singular.at<double>(5);
    if (!std::isfinite(condition) || condition > 1e3) {
      return std::nullopt;
    }
    cv::Mat state;
    decomposition.backSubst(vector, state);
    if (!cv::checkRange(state)) {
      return std::nullopt;
    }
    return VisualRelativeTwist{
      {state.at<double>(0), state.at<double>(1), state.at<double>(2)},
      {state.at<double>(3), state.at<double>(4), state.at<double>(5)}, rank, condition};
  } catch (const cv::Exception &) {
    return std::nullopt;
  }
}

}  // namespace aruco_detector
