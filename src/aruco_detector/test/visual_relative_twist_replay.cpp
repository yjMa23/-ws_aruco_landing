// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_detector/visual_relative_twist.hpp"

#include <iomanip>
#include <iostream>

/** @brief 仅测试使用的标准流回放入口；每条记录为 track 数、dt、中心位置和逐 track 的7个数。 */
int main()
{
  std::cout << std::setprecision(17);
  while (std::cin >> std::ws && !std::cin.eof()) {
    int count;
    double dt;
    cv::Vec3d origin;
    // 测试传输上限，不改变核心算法或未来生产前端的 track 接受规则。
    if (!(std::cin >> count >> dt >> origin[0] >> origin[1] >> origin[2]) || count < 0 || count > 4096) {
      return 2;
    }
    std::vector<aruco_detector::VisualFlowTrack> tracks(static_cast<std::size_t>(count));
    for (auto & track : tracks) {
      if (!(std::cin >> track.point_camera_m[0] >> track.point_camera_m[1] >> track.point_camera_m[2] >>
        track.previous_normalized[0] >> track.previous_normalized[1] >>
        track.current_normalized[0] >> track.current_normalized[1]))
      {
        return 2;
      }
    }
    const auto result = aruco_detector::estimate_visual_relative_twist(tracks, origin, dt);
    if (!result) {
      std::cout << "INVALID\n";
      continue;
    }
    std::cout << "OK";
    for (double value : result->linear_camera_mps.val) {
      std::cout << ' ' << value;
    }
    for (double value : result->angular_camera_radps.val) {
      std::cout << ' ' << value;
    }
    std::cout << ' ' << result->rank << ' ' << result->scaled_condition << '\n';
  }
  return std::cin.bad() ? 2 : 0;
}
