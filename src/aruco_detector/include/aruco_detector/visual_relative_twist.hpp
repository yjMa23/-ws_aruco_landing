// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#ifndef ARUCO_DETECTOR__VISUAL_RELATIVE_TWIST_HPP_
#define ARUCO_DETECTOR__VISUAL_RELATIVE_TWIST_HPP_

#include <optional>
#include <vector>

#include <opencv2/core.hpp>

namespace aruco_detector
{

/** @brief 同一物理角点的当前 camera_optical 米制位置和前后帧去畸变归一化像点。 */
struct VisualFlowTrack
{
  cv::Vec3d point_camera_m;
  cv::Vec2d previous_normalized;
  cv::Vec2d current_normalized;
};

/**
 * @brief camera_optical 旋转坐标系中的 deck-center 相对 twist。
 *
 * linear 是相对位置在旋转相机系中的导数，单位 m/s；angular 是 deck-minus-camera
 * 角速度，单位 rad/s。恢复惯性相对线速度前必须加 omega_camera × deck_origin_camera。
 */
struct VisualRelativeTwist
{
  cv::Vec3d linear_camera_mps;
  cv::Vec3d angular_camera_radps;
  int rank;
  double scaled_condition;
};

/**
 * @brief 用投影 Jacobian 的六维最小二乘估计相机旋转系相对 twist，不使用机体运动或 GT。
 *
 * @param tracks 至少8条同身份角点轨迹，当前深度须大于1e-6 m；调用者保证来自至少2个 Marker。
 * @param deck_origin_camera_m 当前 camera→deck-center 向量，camera_optical 系，单位 m。
 * @param dt_s 当前减前帧图像采样时间，范围 [0.020, 0.050] s。
 * @return 输入非有限、矩阵秩不足6、列归一化条件数超过1e3或求解失败时返回空。
 * 不保留历史、不改变外部状态；OpenCV 数值异常转为空，内存分配异常向上传播。
 */
std::optional<VisualRelativeTwist> estimate_visual_relative_twist(
  const std::vector<VisualFlowTrack> & tracks,
  const cv::Vec3d & deck_origin_camera_m, double dt_s);

}  // namespace aruco_detector

#endif  // ARUCO_DETECTOR__VISUAL_RELATIVE_TWIST_HPP_
