// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#ifndef TERMINAL_NMPC_OFFLINE__FULL_DURATION_HPP_
#define TERMINAL_NMPC_OFFLINE__FULL_DURATION_HPP_

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>
#include "terminal_continuous_plant.hpp"
#include "aruco_precision_landing_cpp/terminal_nmpc_closed_loop.hpp"

namespace aruco_precision_landing_cpp
{
/** @brief 实际连续plant采样；同一时刻的左右控制跳变分别保存，非优化末态。 */
struct TerminalContinuousSample
{
  double time_s{0.0};
  int cycle{0};
  bool command_right_limit{false};
  TerminalNominalState state{};
  TerminalNominalControl control{};
  TerminalNominalControl previous_control{};
  TerminalContinuousEvaluation evaluation{};
  TerminalNominalState finer_replay_state{};
  TerminalNominalState analytic_state{};
  std::array<double, 3> replay_errors_p_v_rotation{};
  std::array<double, 3> analytic_errors_p_v_rotation{};
};

/** @brief 已施加的零阶保持控制与真实执行时长；失败求解不产生此记录。 */
struct TerminalExecutedCommand
{
  double start_time_s{0.0};
  double duration_s{0.0};
  TerminalNominalControl control{};
};

/** @brief 完整1 s名义接触前包络评价；不表示实际触地或安全概率。 */
struct TerminalFullDurationResult
{
  std::string scenario;
  std::string status{"NOT_STARTED"};
  std::string failure_reason;
  bool success{false};
  int completed_cycles{0};
  int backend_calls{0};
  int warm_count{0};
  double executed_duration_s{0.0};
  double fixed_terminal_time_s{0.0};
  double minimum_path_margin{1.0};
  double minimum_raw_gap_m{1.0};
  double minimum_interval_bound_m{1.0};
  double maximum_constraint_violation{0.0};
  double replay_max_position_error_m{0.0};
  double replay_max_velocity_error_mps{0.0};
  double replay_max_rotation_error_rad{0.0};
  double exact_max_position_error_m{0.0};
  double exact_max_velocity_error_mps{0.0};
  double exact_max_rotation_error_rad{0.0};
  double replay_max_margin_error{0.0};
  double exact_max_margin_error{0.0};
  bool actual_terminal_valid{false};
  TerminalContinuousEvaluation actual_terminal{};
  TerminalNominalState actual_final_state{};
  std::vector<double> request_times_s;
  std::vector<int> horizons;
  std::vector<double> whole_solve_times_s;
  std::vector<TerminalSolveStatus> solve_statuses;
  std::vector<TerminalExecutedCommand> commands;
  std::vector<TerminalContinuousSample> samples;
  std::vector<std::array<double, 20>> interval_bounds_m;
};

/** @brief 独立连续plant反馈的固定终端时刻离线演练，无ROS/控制输出接口。 */
class TerminalNmpcFullDuration
{
public:
  /**
   * @brief 固定T=epoch_origin+1，20次有效前缀N20..1；每次只执行validated u0。
   * @param config 原reference场景参数/初态；不使用其short control_cycles。
   * @param evidence_dir 新目录，拒绝覆盖；逐请求输入/结果、实际小步/末态落盘。
   * @param initialization 可显式reset-cold单次策略；默认合法shrinking warm策略。
   * @return 完整实测数值包络或首失败位置；solver失败不推进plant，物理违反保留trace。
   * @throws std::runtime_error 文件I/O失败；不生成替代控制。
   */
  static TerminalFullDurationResult run(
    const TerminalOfflineScenarioConfig & config, const std::filesystem::path & evidence_dir,
    std::optional<TerminalDiagnosticInitialization> initialization = std::nullopt);
};
}  // namespace aruco_precision_landing_cpp
#endif  // TERMINAL_NMPC_OFFLINE__FULL_DURATION_HPP_
