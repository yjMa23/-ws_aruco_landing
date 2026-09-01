# 项目文档

本文档集只保留当前事实、理论、操作、论文结果和未完成计划。已完成开发过程由 Git 历史追溯，不在活跃文档中重复维护。

## 阅读入口

- [当前实现与安全边界](reference/SYSTEM_OVERVIEW.md)
- [移动甲板降落控制理论](reference/LANDING_CONTROL_THEORY.md)
- [坐标系与时间契约](reference/COORDINATE_FRAMES.md)
- [Marine vessel 刚体运动学](reference/MARINE_VESSEL_KINEMATICS.md)
- [VRX WAM-V 集成契约](reference/VRX_WAMV_INTEGRATION.md)
- [Marine 共面 ArUco Board 位姿模型](reference/PLANAR_ARUCO_BOARD.md)
- [Marine Planar Board 法向误差诊断](reference/PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md)
- [Future Twist 因果误差诊断](reference/FUTURE_TWIST_CAUSAL_DIAGNOSIS.md)
- [Future Twist estimator-confidence replay](reference/FUTURE_TWIST_ESTIMATOR_CONFIDENCE.md)
- [Predictive Landing Window](reference/PREDICTIVE_LANDING_WINDOW.md)
- [Prediction-informed Reference](reference/PREDICTION_INFORMED_REFERENCE.md)
- [Prediction-informed Relative MPC](reference/PREDICTION_INFORMED_RELATIVE_MPC.md)
- [Causal Relative-Velocity Innovation Lead 理论](reference/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD.md)
- [Causal Relative-Velocity Innovation Lead 构建与验证](guides/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_BUILD.md)
- [Causal Relative-Velocity Accepted-Innovation History 理论](reference/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY.md)
- [Causal Relative-Velocity Accepted-Innovation History 构建与验证](guides/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_BUILD.md)
- [Causal Fixed-Lag Innovation Reconstruction 理论](reference/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION.md)
- [Causal Fixed-Lag Innovation Reconstruction 构建与验证](guides/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_BUILD.md)
- [Causal Fixed-Lag Innovation MPC Shadow 理论](reference/CAUSAL_FIXED_LAG_INNOVATION_MPC_SHADOW.md)
- [Causal Fixed-Lag Innovation MPC Shadow 构建、实现与验证](guides/CAUSAL_FIXED_LAG_INNOVATION_MPC_SHADOW_BUILD.md)
- [Landing Window Split-Channel Causal Safety Guard 理论](reference/LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD.md)
- [Landing Window Split-Channel Causal Safety Guard 构建与验证](guides/LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD_BUILD.md)
- [Landing Window Marker-Event Position Envelope Guard 理论](reference/LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD.md)
- [Landing Window Marker-Event Position Envelope Guard 构建与验证](guides/LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_BUILD.md)
- [Landing Window Marker-Event Position Envelope qualification 计划](plans/LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_QUALIFICATION.md)
- [Prediction-informed MPC dynamic readiness 结果](results/PREDICTION_INFORMED_MPC_DYNAMIC_READINESS_20260831.md)
- [Causal Relative-Velocity Innovation Lead frozen replay](results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md)
- [Causal Relative-Velocity Accepted-Innovation History frozen replay](results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md)
- [Causal Fixed-Lag Innovation Reconstruction frozen replay](results/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md)
- [Fixed-Lag Innovation MPC Shadow safe-altitude validation](results/FIXED_LAG_INNOVATION_MPC_SHADOW_SAFE_ALTITUDE_VALIDATION.md)
- [Fixed-Lag Innovation MPC Shadow deterministic same-input isolation](results/FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION.md)
- [Landing Window baseline false-open reproducibility diagnosis](results/LANDING_WINDOW_BASELINE_FALSE_OPEN_REPRODUCIBILITY_DIAGNOSIS.md)
- [Fixed-Lag Landing Window relative-speed veto qualification](results/FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_QUALIFICATION.md)
- [Landing Window multi-channel false-safe causal diagnosis](results/LANDING_WINDOW_MULTI_CHANNEL_FALSE_SAFE_CAUSAL_DIAGNOSIS.md)
- [Landing Window split-channel causal safety qualification](results/LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_QUALIFICATION.md)
- [Landing Window marker-event position envelope qualification](results/LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_QUALIFICATION.md)
- [Landing Window combined residual false-open causal diagnosis 计划](plans/LANDING_WINDOW_COMBINED_RESIDUAL_FALSE_OPEN_CAUSAL_DIAGNOSIS.md)
- [Landing Window combined residual false-open causal diagnosis 结果](results/LANDING_WINDOW_COMBINED_RESIDUAL_FALSE_OPEN_CAUSAL_DIAGNOSIS.md)
- [TargetStateEstimator joint fixed-lag innovation state reconstruction 理论](reference/TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION.md)
- [TargetStateEstimator joint fixed-lag innovation state reconstruction 构建与验证](guides/TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_BUILD.md)
- [TargetStateEstimator joint fixed-lag innovation state reconstruction qualification 计划](plans/TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_QUALIFICATION.md)
- [TargetStateEstimator joint fixed-lag innovation state reconstruction qualification 结果](results/TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION.md)
- [Fixed-lag velocity safety-confidence discrimination diagnosis 计划](plans/FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DISCRIMINATION_DIAGNOSIS.md)
- [Fixed-lag velocity safety-confidence discrimination diagnosis 结果](results/FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DISCRIMINATION_DIAGNOSIS.md)
- [Fixed-lag velocity safety-confidence cohort-expansion diagnosis 计划](plans/FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_COHORT_EXPANSION_DIAGNOSIS.md)
- [Fixed-lag velocity safety-confidence cohort-expansion diagnosis 结果](results/FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_COHORT_EXPANSION_DIAGNOSIS.md)
- [Fixed-lag Innovation MPC safe-altitude control-authority 计划](plans/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY.md)
- [Fixed-Lag Innovation MPC safe-altitude control-authority 理论](reference/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY.md)
- [Fixed-Lag Innovation MPC safe-altitude control-authority 构建与验证](guides/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_BUILD.md)
- [Fixed-Lag Innovation MPC safe-altitude control-authority implementation](results/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_IMPLEMENTATION.md)
- [Fixed-Lag Innovation MPC safe-altitude control-authority design A/B](results/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_DESIGN_AB.md)
- [Fixed-Lag control-authority residual readiness diagnosis 计划](plans/FIXED_LAG_CONTROL_AUTHORITY_RESIDUAL_READINESS_DIAGNOSIS.md)
- [Fixed-Lag control-authority residual readiness diagnosis 结果](results/FIXED_LAG_CONTROL_AUTHORITY_RESIDUAL_READINESS_DIAGNOSIS.md)
- [Fixed-Lag control-authority residual speed headroom diagnosis 计划](plans/FIXED_LAG_CONTROL_AUTHORITY_RESIDUAL_SPEED_HEADROOM_DIAGNOSIS.md)
- [Fixed-Lag control-authority residual speed headroom diagnosis 结果](results/FIXED_LAG_CONTROL_AUTHORITY_RESIDUAL_SPEED_HEADROOM_DIAGNOSIS.md)
- [Dynamic readiness constrained oracle feasibility 计划](plans/DYNAMIC_READINESS_CONSTRAINED_ORACLE_FEASIBILITY.md)
- [Fixed-Lag Innovation MPC Shadow dynamic safe-altitude validation](results/FIXED_LAG_INNOVATION_MPC_SHADOW_DYNAMIC_SAFE_ALTITUDE_VALIDATION.md)
- [ArUco 检测公式](reference/aruco_detector_formulas.md)
- [安装、启动、实验和排障](guides/OPERATIONS.md)
- [Marine scene 构建与验证](guides/MARINE_SCENE_BUILD.md)
- [VRX WAM-V 构建与验证](guides/VRX_WAMV_BUILD.md)
- [Marine 共面 ArUco Board 构建与验证](guides/PLANAR_ARUCO_BOARD_BUILD.md)
- [论文结果与置信区间](results/PAPER_RESULTS.md)
- [数据来源与 SHA256](results/DATA_PROVENANCE.md)
- [唯一下一步计划](plans/NEXT_DEVELOPMENT_PLAN.md)

包级使用说明：

- [`aruco_detector`](../src/aruco_detector/README.md)
- [`aruco_precision_landing_cpp`](../src/aruco_precision_landing_cpp/README.md)
- [`moving_deck_sim`](../src/moving_deck_sim/README.md)

## 维护约定

- 当前实现只写已经落地并验证的能力。
- 下一步计划只写尚未完成的工作，完成项必须移出计划。
- 操作命令、参数和公开接口发生变化时，同一变更内同步相关文档。
- 文件和章节按能力命名，不使用项目生命周期阶段代号。
