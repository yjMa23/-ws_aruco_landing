# aruco_precision_landing_cpp

ROS 2 C++17 精准降落控制包，负责 PX4 Offboard、船舶 GNSS 会合、ArUco 视觉接管、甲板估计与预测、水平跟踪、相对下降、触地确认和接触后保持。

## 输入

- PX4 `VehicleStatus`、`VehicleLocalPosition`、`VehicleOdometry`、`VehicleLandDetected`。
- 船舶 `/deck/gps/fix` 和 `/deck/gps/velocity`。
- `/aruco/pose`、`/aruco/visible` 和相机时间戳。
- 相机外参和 YAML 参数。

控制器禁止订阅 `/simulation/deck/ground_truth`。

## 输出

- PX4 OffboardControlMode、TrajectorySetpoint 和 VehicleCommand。
- 甲板估计 odometry、预测 pose、垂直状态和着陆窗口诊断。
- 触地证据、候选持续时间和确认状态。
- MPC 求解状态、耗时、约束和回退诊断。
- 甲板平面、滑橇间隙和终端接触稳定化诊断。
- 独立 6-DoF shadow 状态、轨迹、状态字符串和可信时域：
  `/landing/deck_motion_shadow/{state,trajectory,status,trusted_horizon_s}`。
- 仅用于 Bag/offline replay 的 timing/input provenance：
  `/landing/deck_motion_shadow/replay_provenance/{odometry_timing,update_input}`。

## 控制模式

默认 `PREDICTED_POSITION_VELOCITY_FF` 使用预测位置、甲板速度前馈和相对速度阻尼。

显式选择 `RELATIVE_MPC` 后，四状态水平相对 MPC 输出水平加速度前馈；求解失败或进入接触敏感终端阶段时使用完整规则式输出。

当前还支持两个 safe-altitude prediction-informed 模式：

```text
PREDICTION_INFORMED_REFERENCE_FF
PREDICTION_INFORMED_REFERENCE_MPC
```

两者都使用冻结的 `0.45 s` future horizontal-position reference；future horizontal velocity/acceleration 不进入 production。`PREDICTION_INFORMED_REFERENCE_MPC` 在该 reference 上叠加 Relative MPC acceleration layer，是当前 formal Marine dynamic tracking 最优模式。prediction invalid/stale 时自动回退已验证路径；当前启动安全门禁止这两个模式与 relative/final descent 同时启用。

```bash
export RELATIVE_MPC_PREFIX=/actual/osqp-osqpeigen-prefix
./scripts/start_sitl.sh --tracking-mode RELATIVE_MPC
./scripts/start_sitl.sh --environment marine --scenario combined \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC

# default-off fixed-lag innovation MPC shadow，仅增加独立诊断 solve，不接管 command
./scripts/start_sitl.sh --environment marine --scenario combined \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --enable-fixed-lag-innovation-mpc-shadow

# default-off fixed-lag innovation MPC safe-altitude control authority
./scripts/start_sitl.sh --environment marine --scenario combined \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --rendezvous-altitude 7.0 \
  --velocity-ff-gain 0.25 \
  --prediction-reference-lookahead 0.45 \
  --enable-fixed-lag-innovation-mpc-control-authority
```

## 安全默认值

```text
relative descent: disabled
final descent: disabled
NAV_LAND: disabled
automatic Disarm: disabled
terminal contact stabilization: disabled
fixed-lag innovation MPC shadow: disabled
fixed-lag innovation MPC control authority: disabled
```

负固定倾角、动态 `rollpitch`、`combined` 和 `rigid_body_motion` 不允许下降或真实接触。6-DoF shadow 在控制 setpoint 发布后运行，不修改状态机、窗口、MPC 或下降参考。

6-DoF 参数统一位于 `deck_motion_shadow.*`：jerk/角 jerk、位置/姿态测量噪声、
初始协方差、采样与重初始化时间门、位置/姿态 Mahalanobis 门、向上法向门、
`0.30 s` 局部导数拟合窗，以及冻结的 `0.05 / 0.50 / 1.00 s` 采样/可信/最大输出
时域。完整默认值见 `config/px4_aruco_landing.yaml`。

当前 state 位姿使用 `uav_centered_ned`，trajectory 使用每条消息冻结的
`uav_origin_ned`；两者的 twist 均为甲板自身 NED twist。旧非共面 Board 的约
`5 m` 正式矩阵为安全隔离 `12/12`、冻结全性能硬门 `2/12`。Marine Planar
Board RefineLM 的 `rendezvous-altitude=7.0` 固定 4×3 正式复验为安全门 `12/12`、
Board 门 `12/12`、全性能硬门 `0/12`；static current-normal 已通过冻结的
`1.0° RMSE / 1.5° P95` 门。Shadow 仍仅用于诊断。Future Twist causal diagnosis 已完成；
旧固定 Bag 的 production-math estimator replay 可覆盖全部 origin，但因缺失 odometry callback
ROS receipt-time provenance 未通过冻结 equivalence gate。当前已新增共享 `Px4RosTimeMapper` 与
shadow-only replay provenance topic，并完成 replay-observable Marine 正式 4×3 freeze：
12/12 Safety/Planar Board/timing/event-ordering/strict-equivalence PASS，`7464/7464` origins 配对，
六项 estimator field 的 matrix worst P95 均为 0。随后 replay executable 仅增加 read-only covariance query 与 `REGIME` source query，在 frozen `_07` 上完成 `7384` 个 0.5 s future origin 的 confidence validation/regime extension。Translation 最终为 `DIAGNOSTIC_ONLY`：`7347/7384` 样本已是 `QUADRATIC_FIT`，fit 内 Spearman 仍为 `-0.045`，observation-age Spearman 仅 `-0.0047`，per-axis secondary 也没有 scenario-stable confidence。Rotation 最终为 `ANGULAR_MOTION_TAIL_ALARM_ONLY`：angular-acceleration / future angular-velocity Q5 P90/P95 tail 均在三个 dynamic scenario 稳定增强，但 normal/yaw 不支持 full-rotation confidence。shared confidence law=`NOT_SUPPORTED`。随后已基于 frozen 4×3 prediction-horizon evidence 冻结 production 使用量：future normal/tilt trusted horizon=`0.70 s`，future vertical/angular velocity 继续只保留诊断，不进入第一版窗口。Predictive Landing Window 已实现为 Reactive Window 之后的 shadow-only future veto，并加入由 frozen normal-error 最大 episode P95 上包络导出的 `0.5°→2.0°` 线性 tilt guard margin。2026-08-31 新 Marine 4×3 production-shadow Safety=`12/12`；static 3/3 retention=`100%`，rollpitch 3/3 `false-safe=0`、unsafe-window rejection=`100%`。随后 prediction-informed reference 已完成 shadow 4×3 与 production safe-altitude 接入，并与 Relative MPC 组合。当前 formal strongest tracker 为 `PREDICTION_INFORMED_REFERENCE_MPC`：dynamic combined/rigid six-seed Planar/GT-false-open gate 全部通过，solver fallback/non-solved/deadline miss 均为 0，solve P95=`0.216–0.259 ms`；combined/rigid mean horizontal RMSE 约 `0.179/0.170 m`，relative-speed RMSE 约 `0.290/0.292 m/s`。但 Ground-Truth counterfactual 的最大 true-readiness dwell 仍只有 `0.30–0.65 s < 1.00 s`。针对该瓶颈，two-bin fixed-lag innovation reconstruction 已完成 receipt-time compatibility 和 default-off MPC-only implementation：冻结 `0.40 s` history、`w_recent=1.0841008128249028`、`w_old=-0.24123558180605872`，在线 history 与 estimator replay 共 sequence，shadow 使用独立 Relative-MPC solver/previous-control，只替换 copied MPC input 的 current relative velocity，并发布固定 31-field replay telemetry。默认参数 `fixed_lag_innovation_mpc_shadow.enabled=false`。clean commit `f2fd5f8` 的 static/rollpitch seed1 baseline/shadow smoke 已完成：四轮 Safety/Planar PASS，两份 shadow Bag strict replay 均为 `600/600` exact、shadow first-control error=`0`、runtime GT/future-horizontal-twist usage=`0`；但独立闭环 A/B formal window 没有共同 PX4 timestamp，exact production-command isolation 无法无歧义建立，冻结 `FIXED_LAG_INNOVATION_MPC_SHADOW_CROSS_RUN_COMMAND_ISOLATION_NOT_ESTABLISHED`。随后 deterministic same-input replay 在 static/rollpitch 共 `1200` 个 production input cycle 上证明 production-only 与 production+shadow 的 success/status/active constraints/reset 全部 exact equal，first-control 与 propagated previous-control max error=`0.0`；fixed index=`200` shadow-only failure 注入后 production mismatch 仍为 `0`，冻结 `FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS`。恢复 dynamic baseline prerequisite 后，shadow-off `rigid_body_motion_s1_baseline` 出现 1 次 Ground-Truth false-open（1.00 s dwell 内 relative speed 峰值 `0.20873 m/s > 0.15 m/s`），按冻结计划已停止 dynamic shadow/seed2-3。baseline false-open diagnosis 已冻结为 `ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE`：critical dwell 的 online/GT relative-speed max=`0.13525/0.20873 m/s`，relative-velocity direction cosine median约 `-0.021`，主要误差来自 TargetStateEstimator deck velocity。随后 fixed-lag direct speed-veto offline qualification 冻结为 `FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED`：原 speed false-safe dwell 可被打断，但 augmented replay 后续仍出现 GT horizontal-error false-open，held-out physically-safe false-veto=`47.69%`。multi-channel diagnosis 进一步冻结 `TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR`：velocity false-safe 在 NEW rigid 和四个 held-out dynamic episode 中均由 deck-state estimator 主导；position false-safe 则为 deck/UAV mixed error，且连续区间可超过 `1.00 s` dwell，covariance 也未形成可直接用于 safety margin 的 calibration。split-channel qualification 已得到部分正结果：velocity persistent guard 以 `T_v=0.20 s` 通过 design/held-out qualification，held-out false-open=`0`、true-safe false-veto=`0.1905%`。position direct-raw guard 失败后完成 accepted-marker causal max-envelope qualification：`W_env=0.10 s`，design 五个 `T_p` 全 PASS 并按规则选 diagnostic `T_p=0.30 s`；held-out position availability=`100%`、position true-safe false-veto=`0/1050`，但 position-only hard gate因 static GT speed false-open仍失败。与 frozen velocity guard 组合后六个 held-out false-open=`0`、GT-valid open retention=`100%`、combined true-safe false-veto=`0.1905%`，PRIMARY NEW rigid 后续仍有 GT horizontal-error `0.18557 m` 与 GT relative-speed `0.19437 m/s` 两次 residual false-open，因此冻结 `LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED`。combined residual false-open causal diagnosis 已进一步冻结 `COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR`：position residual 的 deck/UAV position-error median=`0.10396/0.05018 m`、velocity residual 的 deck/UAV velocity-error median=`0.20406/0.03457 m/s`，两次均 20/20 deck error 更大；candidate availability=`100%` 但 unsafe evidence 仅 `30%/10%`，estimator timing/history 正常。TargetStateEstimator joint fixed-lag state reconstruction qualification 进一步得到“state accuracy PASS、safety promotion FAIL”的分离结果：position 只在 `combined_s1+rigid_s1` 上拟合得 `w_p_recent=0.2412413368420786`、`w_p_old=-0.09532652847865214`；四个 held-out position P95 ratio=`0.808–0.847`、aggregate RMSE ratio=`0.8111`，PRIMARY/static/rollpitch candidate GT false-open均为 `0`。但 historical held-out true-safe false-reject=`138/285=48.42%`，其中 velocity channel 参与 `135` 个，因此冻结 `TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED`。fixed-lag velocity safety-confidence discrimination diagnosis 初始 3-Bag cohort 只得到 `INSUFFICIENT_COHORT`；随后按已提交 expansion 计划仅新增 `combined_s2+rigid_s2`，expanded cohort 达到 hazard=`159`（5/5 episode）、true-safe reconstruction false-reject=`24`（4/5 episode）。九个预注册 online-only scalar feature 全部 100% coverage 且 5/5 LOEO evaluable，但无一通过 pooled `AUC_sep>=0.80` 与 worst-LOEO `>=0.75`；最佳 `direction_disagreement` 也仅 `0.7212/0.6934`，因此冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED`。该结论禁止 reconstructed velocity 直接进入 Landing Window hard threshold，也禁止在同一 diagnosis 数据上继续 threshold/dwell/feature-combination 调参；`combined_s3+rigid_s3+static+rollpitch` 未被该 evaluator 读取。safe-altitude fixed-lag Innovation MPC control-authority 已完成 default-off implementation：candidate 只在冻结 interlock 下有水平 acceleration authority，invalid/stale reconstruction 或 solve/contract failure 同周期保持 production MPC；Landing Window/state machine 继续走 production estimator。static/runtime-free contract `19/19 PASS`、全工作区 `491 tests, 0 errors, 0 failures, 0 skipped`，但尚未生成 active-controller SITL Bag。clean-commit `deb7818` 的 `combined_s1 + rigid_body_motion_s1` baseline/control design A/B 已完成：两个 control Bag active contract 都 PASS，rigid formal readiness 改善约 `+0.300 s`，但 `rigid_body_motion_s1_control` 因 1 个未配对 pose-source diagnostic frame 触发 Planar hard gate，Design Gate B REJECTED，held-out seed2/3 不再运行。residual-readiness diagnosis 已冻结 `FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED`：control residual tail=`122` samples，position reconstruction availability=`100%`，但 aggregate one-step horizontal-error reduction 只有 `2.4412e-05 m`。随后 residual speed-headroom oracle decomposition 冻结 `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED`：O3 oracle current velocity+deck acceleration mean one-step speed reduction=`0.0024521 m/s`、material improving=`25.41%`、binding=`63.93%`。随后 1 s constrained-oracle feasibility 在冻结 `1.5 m/s^2` acceleration 与 `0.25 m/s^2/cycle` slew 下得到 combined OUTER/INNER feasible=`52.67%/21.86%`、rigid=`51.46%/19.62%`，冻结 `DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS`。minimum-preview diagnosis 又得到 `H50=H80=0.00 s`，H=0 current-GT-acceleration ZOH 恢复 combined `99.21%`、rigid `100%` 的 full-future INNER model feasibility，冻结 `DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT`。causal-ZOH shared-sequence feasibility 进一步得到 combined `83/127=65.35%`、rigid `75/114=65.79%` 的 actual-vs-ZOH shared feasible coverage，冻结 `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL`。shared-sequence preview robustness 又证明 H=0.20 s 即可把 shared/full-future 提升到 combined `126/127=99.21%`、rigid `114/114=100%`，冻结 `SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT`，`SH80=SH90=0.20 s`。随后 causal online predictor 0.20 s acceleration qualification 虽达到 `100%` availability 与 future-published=`0`，但 production trajectory acceleration 在 preview 内完全常值，combined/rigid pooled RMSE=`0.9861/1.0272 m/s²`，actual-vs-online shared/full-future 仅 `2.36%/0.88%`，冻结 `ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED`。固定 0.20 s backward-jerk causal evolution 又将 pooled RMSE 恶化到 `1.2141/1.3185 m/s²`，shared/full-future 仅 `3.94%/0.88%`，冻结 `CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED`。随后 read-only replay acceleration-source architecture diagnosis 冻结 `QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR`：underlying CA-KF K0 horizontal acceleration RMSE=`0.39717/0.37237 m/s²`，仅为 production quadratic-fit F0 的 `0.41087×/0.36864×`，current-ZOH shared count=`10/15` 对比 F0=`3/1`。K0 causal 0.20 s anchored-jerk forecast 随后冻结 `KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED`：两场景 availability=`100%`，但 pooled RMSE 相对 KZ0 为 `1.0990×/1.0967×`，shared/full-future=`13.39%/9.65%`。fixed lag-grid temporal diagnosis 随后冻结 `KF_ACCELERATION_TEMPORAL_LAG_DOMINANT`：zero-lag RMSE=`0.39717/0.37237 m/s²`，grid 上界 `0.30 s` 对齐后=`0.28414/0.26923 m/s²`，best/zero=`0.71543/0.72303`，只证明至少约 0.30 s 量级 lag。VA0 velocity-assisted acceleration observer design 随后冻结 `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED`：两个 design episode availability=`100%`，但 VA0/K0 current RMSE ratio=`1.04442/1.04167`、best lag=`0.30/0.30 s`、current-ZOH shared/full-future=`8.66%/7.02%`。fitted velocity variance median 约 `0.972 (m/s)^2` 且 NIS 极低。随后 fitted-velocity measurement semantics diagnosis 冻结 `FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED`：current RMSE=`0.24780/0.24053 m/s`、best lag=`0.15/0.10 s`，未达到 `0.10 m/s` source-quality gate；reported covariance 两轴 2σ coverage=`100%`，MSE/reported-variance ratio 仅约 `0.0046–0.0556`，确实 over-conservative，但不足以授权 R-scale rescue。velocity source architecture diagnosis 随后在同一两个 Bag 上精确保持 strict replay=`622/622`、full-future cohort=`127/114`、source availability=`100%`；Kv current RMSE=`0.19697/0.19519 m/s`，Kv/Fv=`0.79489/0.81148`，best lag=`0.15/0.15 s`，两场景均未通过 `<=0.75×Fv` 与 `<=0.15 m/s` dominance gate，因此冻结 `UNDERLYING_KF_VELOCITY_NOT_SUPPORTED`。position-innovation acceleration information diagnosis 随后在相同 cohort 上保持 innovation availability=`100%`、future usage=`0`、median query age约 `0.028 s`，但 directional-improving=`39.37%/47.37%`，GT projection-oracle/K0 RMSE ratio=`0.89088/0.85507`，未通过预注册 `>=70%` 与 `<=0.70` gate，因此冻结 `POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED`。Fv/Kv runtime source switch、现有 velocity-source observer 与 current-position-innovation direct correction 路线均关闭。随后 Singer / first-order Gauss-Markov acceleration model 按固定共享 `tau=0.25/0.50/1.00/2.00/4.00 s` 完成离线 model-class 对照；两个 design episode 上 10 个 best-lag 结果全部仍为 `0.30 s`，combined/rigid 最小 current acceleration RMSE=`0.35150/0.33857 m/s²`（`0.885×/0.909×K0`），current-ZOH shared 上界=`18/127`、`18/114`，未通过预注册 RMSE/lag/shared gate，冻结 `SINGER_ACCELERATION_MODEL_NOT_SUPPORTED`。Singer route 与历史 harmonic oracle-frequency route 均关闭。随后 ideal relative-position upper-bound diagnosis 精确复现 Python CA↔C++ K0，并在 100% GT input coverage 下得到：O1 ideal-position+production-R current RMSE=`0.24767/0.22928 m/s²`、shared=`26/127`、`30/114`，但 best lag 仍 `0.30 s`；O2 ideal-position+offline-near-exact-R best lag=`0.00 s`、shared=`46/127`、`45/114`，却产生 acceleration spike 并使 RMSE=`1.15360/0.48343 m/s²`。因此冻结 `POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT`，表明 measurement value、UAV-origin input consistency 与 CA bandwidth 存在耦合 trade-off。随后 UAV-origin input-consistency upper bound 冻结 `POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT`：recorded UAV horizontal velocity 相对 physical oracle RMSE=`0.08271/0.07920 m/s`，accepted-interval origin-displacement RMSE=`2.760/2.629 mm`，ideal UAV velocity 可降至 `0.215/0.103 mm`；但 U0 lag仍 `0.30 s`。U1 ideal-position+ideal-UAV current RMSE=`0.21603/0.20034 m/s²`、shared=`30/34`，best lag仍 `0.30 s`；U2 near-exact position trust lag=`0.00/0.05 s`、shared=`58/61`，却继续产生 acceleration spike。ideal deck-velocity observation information upper bound 随后冻结 `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`：V0 仅在 production recorded position/UAV-origin 输入上追加同 sample-time ideal deck velocity observation（固定 `σ_v=0.10 m/s`），combined/rigid current acceleration RMSE=`0.08253/0.08587 m/s²`、RMSE/K0=`0.20779/0.23060`、best lag=`0.15/0.15 s`、shared=`63/127`、`54/114`，两场景完整 gate PASS。该正结果仅证明 velocity information architecture 有充分 headroom；Ground Truth、Fv、Kv 与普通 GNSS velocity 均未获 production 授权。随后 raw `/deck/gps/velocity` qualification 证明两份 design Bag 的 `gnss_profile=ideal`，value error=`0`、availability=`100%`，但5 Hz sample-age P95约 `0.176 s`；单条 measurement只更新一次时 combined/rigid acceleration RMSE=`0.15737/0.16745 m/s²`、shared=`51/46`，best lag仍 `0.25/0.30 s`，冻结 `RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT`。随后 causal fixed-lag/OOS CA replay 将已 release 的5 Hz GNSS按 header time插回历史，future release/sample usage、duplicate identity、replay/nonfinite failure均为0，但 OOS0 combined/rigid RMSE=`0.17180/0.16845 m/s²`、RMSE/K0=`0.43256/0.45237`、shared=`48/46`、best lag=`0.30/0.30 s`，冻结 `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED`；当前5 Hz GNSS first-derivative route关闭。visual first-derivative evidence coverage audit 随后冻结 `VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_NOT_YET_COVERED`；随后固定历史 `0.20 s` trailing-quadratic derivative、`sigma_v=0.10 m/s` 做真正的 9-state CA `H_v` observation qualification。combined/rigid visual deck-velocity RMSE=`0.15631/0.16588 m/s`、P95=`0.25401/0.27725 m/s`，source-quality 均 FAIL；D0 acceleration RMSE=`0.75707/0.80470 m/s²`、best lag=`0.30/0.30 s`、shared=`4/1`，冻结 `VISUAL_FIRST_DERIVATIVE_SOURCE_QUALITY_INSUFFICIENT`，simple polynomial visual-derivative route关闭。现有 formal control Bag无 raw image / marker-corner coordinates。项目已有 `--record-camera-debug` raw image/camera_info/debug-image录制路径；新增 capture validator 后纯时间/配对 regression=`12/12 PASS`，旧 Bag被正确判为 contract FAIL。matrix runner 已完成 camera-debug 透传/manifest记录。combined seed1 已从 clean commit `4904237` 正式采集：Safety/Planar/GT false-open、raw image 30.30 Hz、camera_info 100% pairing均PASS，但 debug-image pairing=`86.47%<95%`，冻结 `RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED` 并停止，rigid未运行。随后语义审计冻结 `RAW_VISUAL_SENSOR_INPUT_SUFFICIENT_WITHOUT_DEBUG_OUTPUT`，并已新增独立 raw-sensor-input contract：旧 validator/95% debug gate 保持不变，新 contract 只门控 raw image/camera_info、vehicle odometry、config snapshots、clean manifest、Safety/Planar/GT false-open 与 no descent/contact/NAV_LAND/disarm；同一 combined Bag 在旧 contract 下继续 FAIL，在新 contract 下 PASS，fresh full-workspace regression=`516 tests, 0 errors, 0 failures, 0 skipped`。held-out 已从 clean commit `0c3cad49` 只运行 `rigid_body_motion seed1`：episode Safety/Planar/GT false-open/evaluation 全 PASS，raw image=`982 @26.95 Hz`、camera_info pairing=`100%`、vehicle_odometry=`3207`，新 sensor-input contract PASS；旧 contract 同一 Bag 仍因 debug pairing=`88.09%<95%` FAIL，runner 的单场景 matrix aggregate exit 1 原样保留且未 rerun。design combined + held-out rigid 的 raw-input prerequisite 已闭合；下一步先冻结并离线实现 image-space multi-frame ArUco corner/pose-twist estimator，relative/final descent/contact继续禁止，NMPC仍未授权。

Raw-image multi-frame Planar Board velocity offline qualification 已冻结 `RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED`。design `combined_s1` 通过 raw image 重新检测与 production-style planar PnP 得到 `984` 个合法 pose，四个预注册 trailing window 的 velocity coverage 均 `99.80%`、best lag均 `0 s`，但最优 `W=0.20 s` RMSE/P95=`0.15154/0.24537 m/s`，因此没有 design-qualified window，rigid held-out 未读取。

Joint image-space Planar Board pose/twist offline qualification 随后冻结 `JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED`。`W=0.10/0.15/0.20 s` coverage 均 `99.80%`，solver/nonfinite failure=`0`、best lag=`0 s`、reprojection P95 `<0.72 px`，但最优 horizontal velocity RMSE/P95仍只有 `0.15157/0.24528 m/s`；design 未选出 window，rigid held-out 继续未访问。

Tracked Board optical-flow deck-velocity offline qualification 随后冻结 `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。相邻 raw frame 的同一 far-Board corner 采用固定 forward/backward KLT，current Planar Board PnP 只提供 metric plane/scale，mapped VehicleOdometry previous/current camera pose用于 ego-motion compensation，最终仅做 unregularized 6-state linear twist solve。`combined_s1` candidate=`983/984=99.8984%`，FB error P95=`0.00803 px`、scaled condition P95=`3.779`、pixel residual P95=`0.22319 px`，但 horizontal velocity RMSE/P95=`0.172329/0.299951 m/s`、best lag=`+0.10 s`、worst 5-block RMSE=`0.185425 m/s`，因此 accuracy/timing/stability gate FAIL；rigid held-out 未访问，本包 production node/config未修改。

对应 error-source oracle decomposition 又冻结 `TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_ERROR_DOMINANT`。B0 983 origins 对 committed candidate 逐项 exact replay；M0 physical positive control RMSE/P95=`0.013319/0.021359 m/s`、best lag=`0`，证明 midpoint first-order model有充分 headroom。T0 exact correspondence 和 P0 physical current Board geometry 均未恢复；只有 C0 physical previous/current camera-motion replacement 达到 `0.036964/0.052177 m/s`、B0 ratio=`0.21449`、best lag=`0`、worst-block=`0.052569 m/s` 并通过全部 material gate。camera-motion subchannel oracle 随后进一步冻结 `TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_INTERACTION_DOMINANT`：CT0 translation-displacement-only RMSE/P95=`0.121012/0.195992 m/s`、ratio=`0.702217`、lag=`0`，CR0 relative-rotation-only=`0.128911/0.223509 m/s`、ratio=`0.748050`、lag=`+0.10 s`，两者都未通过 frozen material gate，只有 full C0 继续强 PASS。

Coherent runtime camera SE(3) relative-motion source 随后按 frozen theory/build + implementation plan 实现，但 design `combined_s1` 冻结 `COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_DESIGN_NOT_SUPPORTED`。同一 VehicleOdometry record 的 NED velocity + body-FRD angular rate 在统一 timing/reset/release contract 下得到 `983/983=100%` candidate coverage，future-use/reset/gap/integration/anchor failure均为0；然而 camera-motion RMSE/P95=`0.218933/0.369085 m/s`、B0 ratio=`1.27519`，输入 unchanged tracked solver 后 deck velocity RMSE/P95=`0.217277/0.361743 m/s`。reserved rigid held-out未访问，本包 production node/config未修改。

Instantaneous camera-twist visual deck-velocity 随后取消 historical camera-pose reconstruction，直接在 same-corner KLT image-motion solve 中使用 latest-prior VehicleOdometry 的 NED body velocity + body-FRD angular rate与 frozen camera lever arm。`combined_s1` candidate=`983/983=100%`、motion age P95/max=`13.942/14.597 ms`、future-use/solve failure=`0`，horizontal RMSE/P95=`0.105894/0.190690 m/s`、best lag=`0`；但 RMSE 与 worst-block=`0.121140 m/s` 略超冻结 `0.10/0.12 m/s` gate，因此冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。rigid held-out未访问，production node/config仍未修改。

对应 residual oracle 又冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_MODEL_INCONSISTENT`。B0 `983/983` exact replay；预注册 <=25 ms GT camera-twist bracket 只有 `782/983=79.55%` support。L0 physical linear-only 在支持子集降到 RMSE/P95=`0.070974/0.141744 m/s`，但 coverage gate FAIL；A0 current-time physical angular-only=`0.263134/0.472245 m/s`，I0 all-ideal current-time twist+flow=`0.275372/0.497369 m/s`、sanity FAIL。angular direction consistency median cosine=`0.9986`，不支持简单 frame/sign bug。

Frame-pair interval camera-twist source 随后对与 KLT 完全相同的 `[t_prev,t_cur]` 平均 camera linear/angular twist，start 仅 released bracket interpolation、current 仅 latest-prior hold。`combined_s1` candidate=`983/983=100%`、future-use=`0`、hold/gap max=`14.597/15.962 ms`、support/reset/solve failure=`0`，但 horizontal RMSE/P95=`0.219169/0.364987 m/s`、worst-block=`0.237541 m/s`，冻结 `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。reserved rigid held-out 未访问，production node/config 仍未修改。

Current-vs-interval camera-twist subchannel ablation 随后冻结 `CURRENT_INTERVAL_CAMERA_TWIST_ANGULAR_AVERAGING_DOMINANT`。B0/T0/R1/L1/A1/I1 全部 `983/983`、runtime/branch failure=`0`，RMSE=`0.105894/0.105563/0.105642/0.106951/0.206629/0.219169 m/s`；timestamp、rotation anchor、linear averaging 均不满足 material degradation，只有 angular averaging A1/R1=`1.95593×,+0.100987 m/s` PASS。production node/config仍未修改，rigid held-out继续锁止。

Causal current-image camera linear-velocity source audit 随后冻结 `CURRENT_CAMERA_LINEAR_VELOCITY_PHYSICAL_ORACLE_INSUFFICIENT`。`combined_s1` 的 UAV GT Odometry 有 `2362` 条约 `50 Hz` pose、visual-origin pose coverage=`100%`，但 message linear/angular twist均 `2362/2362` 全零；central pose finite-difference 对应 linear/angular validation RMSE=`0.913642 m/s` / `0.402708 rad/s`，因此 formal evaluator 明确 `runtime_source_accuracy_scored=false`，VehicleOdometry/VLP score均为 `null`。VLP `vx/vy/vz` 消息契约确认是 local NED，但 existing causal mapper coverage=`98.4235%<99%`。随后固定5-pose quadratic physical camera-position derivative达到 oracle=`983/983=100%`、fit residual P95/max=`0.0359/3.264 mm`、quad-vs-strict-chord RMSE/P95=`0.028317/0.014561 m/s`，但 <=25 ms chord common coverage只有 `79.5524%<95%`，因此冻结 `POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED`。随后完成 default-off explicit simulator GT velocity capture implementation：project-owned `x500_mono_cam_down` overlay 仅增加 native Gazebo 3D/100 Hz/noise=0 OdometryPublisher；`start_sitl.sh --record-uav-gt-velocity` 仅在 opt-in 时启用 overlay、one-way bridge与 recorder topic，runner只透传 flag/manifest。production node/config无新 GT subscription；contract/recorder targeted=`8/8 + 8/8 PASS`、fresh workspace=`552 tests, 0 failures`。首次 `/home` formal capture 因 ENOSPC 不评分；按 storage plan `f3f3c18` 的唯一 `/tmp` retry 为 clean commit，Safety/Planar/GT false-open/raw-input 全 PASS，但 `/simulation/uav/ground_truth_odometry` Bag Count=`0`，frozen validator 在数值评分前因 zero samples 停止，冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED`。publisher-chain diagnosis 随后冻结 `SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_ROOT_CAUSE_IDENTIFIED`：PX4 standalone 顶层模型由 `PX4_GZ_MODELS` explicit `file://` URI加载，旧 opt-in 只 prepend `GZ_SIM_RESOURCE_PATH`，project overlay从未实例化。按 plan `e60b3ed` 完成最小 top-level model-resolution repair 后，default仍使用 upstream root，仅 `--record-uav-gt-velocity` 时把 `PX4_GZ_MODELS` 指向 installed project overlay，同时保留 nested upstream `x500` 与 project `mono_cam` lookup；targeted=`9/9 + 8/8 + 55/55 PASS`、fresh workspace=`552 tests`，未生成新 Bag。随后按 plan `5bc2d89` 从 clean commit 完成唯一新 `/tmp` safe-altitude `combined_s1` re-qualification：native GT Count=`3959`，source rate=`83.33 Hz`、period P95=`12 ms`、latest/bracket coverage=`99.9306%`，body-frame linear RMSE/P95=`0.03234/0.05469 m/s`、angular RMSE/P95=`0.04151/0.07865 rad/s`、worst-block linear RMSE=`0.03765 m/s`，全部 frozen gate PASS，正式冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING`。随后按 plan `1328fbc` 使用 qualified native GT 正式评分 VehicleOdometry/VLP：两者 causal coverage均=`100%`、best lag均=`0`，但 camera-horizontal RMSE/P95分别=`0.13044/0.20163` 与 `0.13059/0.20305 m/s`、worst-block=`0.14057/0.14078 m/s`，均未通过冻结 `0.10/0.20/0.12 m/s` gate；VLP mapper=`100%` 仍无 material rescue，冻结 `CURRENT_CAMERA_LINEAR_VELOCITY_RECORDED_SOURCES_LIMITED`。随后按 plan `0728475` 完成 full-coverage native-GT current-image linear-motion oracle：B0 exact replay=`982/982`、time/velocity mismatch=`0/0`，B0 RMSE/P95=`0.10572/0.20998 m/s`；GTL0 native-GT support=`100%`、bracket max=`12 ms`，但 RMSE/P95恶化到 `0.13217/0.21416 m/s`、worst-block=`0.14980 m/s`、GTL0/B0=`1.2502`，冻结 `INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_NOT_DOMINANT`。随后按 plan `3ed40f7` 完成 sample-time-coherent native-GT body-linear oracle：ST0 使用 B0 同一 latest-prior VehicleOdometry sample time 查询 GT，support=`100%`、bracket max=`12 ms`，但 RMSE/P95=`0.13608/0.22552 m/s`、worst-block=`0.15443 m/s`、ST0/B0=`1.2873`，相对 current-image GTL0 ratio=`1.0296`，冻结 `INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENCE_NOT_MATERIAL`。随后按 plan `51f8063` 完成 native-GT camera-twist interaction decomposition：L0/A0/LA0/C0 RMSE=`0.13217/0.10447/0.12795/0.12824 m/s`，所有 material-recovery 均 FAIL；A0 仅改善 `0.00124 m/s`，完整 physical C0 反而为 B0 的 `1.2131×`，冻结 `INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_NOT_SUFFICIENT_VISUAL_INTERACTION_REMAINS`。随后按 plan `6c1b11e` 完成 coherent physical camera twist 下的 visual-flow/current-geometry interaction decomposition：F0 只替换 physical same-corner flow、runtime geometry不变即恢复到 RMSE/P95/worst=`0.07322/0.12083/0.08787 m/s`，F0/C0=`0.5710`、absolute decrease=`0.05502 m/s`，absolute/material gates全 PASS；G0只换 physical geometry反而恶化，FG0 full-physical positive control=`0.05943/0.10541/0.06817 m/s` 全 PASS，冻结 `INSTANTANEOUS_MEASURED_VISUAL_FLOW_ERROR_DOMINANT`。随后按 plan `f4b9ae3` 完成 previous/current endpoint decomposition：P0 只换 physical previous 后 RMSE/P95=`1.00468/1.67159 m/s`、P0/C0=`7.8343`，Q0 只换 physical current 后=`0.91768/1.53180 m/s`、Q0/C0=`7.1559`，两者均强 FAIL；F0 两端同时 physical 仍为 `0.07322/0.12083 m/s` 并 PASS，因此冻结 `INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_INTERACTION_SUPPORTED`。随后按 plan `4ae3c8f` 完成 endpoint semantics+differential diagnosis：15536 对 runtime previous/current endpoint 已确认与同一 KLT pair 的 measured endpoint 一致（previous diff=`0`，current max diff=`1.14e-16`）；Acur/Aprev 保留任一 measured absolute anchor、只注入 physical `dq` 时与 F0 的 max velocity mismatch 仅 `1.03e-14/5.04e-15 m/s`。absolute endpoint error RMS≈`7.52/7.50 px`、cosine mean=`0.99364`，但真正 differential error 仅 `0.500 px RMS / 0.773 px P95`，冻结 `INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED`。随后按 plan `4da68cb` 完成 detector-vs-KLT differential-flow diagnosis：982/982 origins、15536/15536 tracks exact identity match，support/failure gate全 PASS；KLT differential error=`0.49995/0.77310 px RMS/P95`，detector-to-detector反而恶化为 `0.56038/0.92302 px`，D0 deck-velocity RMSE/P95=`0.13250/0.20755 m/s` 也差于 C0 `0.12824/0.20231 m/s`，冻结 `INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_NOT_MATERIAL`。下一步仅允许先提交 current-anchor relative-motion physical differential re-anchoring diagnosis plan；仍不访问 rigid held-out、不改 production、不解锁动态下降/contact。

GT-offline joint visual-twist error-source decomposition 随后冻结 `JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT`。B0=`0.15157/0.24528`、O1 real-corners+GT-camera=`0.03959/0.06006`、O2 ideal-corners+PX4-camera=`0.22198/0.25446`、O3 ideal+GT=`0.03904/0.05723 m/s`；O1/O3 best lag均=`0.10 s=W/2`。由于 O3 numerical-sanity gate 失败，sensor-layer 四分类未正式生效。
Constant-twist endpoint-time diagnosis 随后冻结 `CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED`：O3 对 current/midpoint/exact trailing-average 的 RMSE=`0.03904/0.01401/0.001832 m/s`；同 causal cohort 的 GT quadratic endpoint fit RMSE/P95=`0.01322/0.02114 m/s`、coverage=`99.80%`。

Constant-acceleration joint image-space endpoint-velocity qualification 随后冻结 `CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED`：design `combined_s1` 的 `W=0.15/0.20 s` coverage均=`99.59%`、solver/nonfinite failure=`0`、best lag均=`0 s`、reprojection P95=`0.611/0.620 px`，但 endpoint velocity RMSE/P95=`0.17588/0.28717` 与 `0.18045/0.29543 m/s`，均未通过冻结 `0.10/0.20 m/s` gate。design 失败后 rigid held-out 未访问。

Runtime camera-motion consistency diagnosis 随后冻结 `TIMING_NOT_DOMINANT`：`H=0.20 s` 下 zero-offset camera motion-equivalent RMSE=`0.11596 m/s`，九点 timing grid 最佳 `-25 ms` 仅=`0.11220 m/s`、ratio=`0.96755`；zero-offset body/camera RMSE=`0.11588/0.11596 m/s`，relative-rotation RMSE均=`0.00438 rad`。

VehicleOdometry translational-motion source consistency diagnosis 随后冻结 `VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION`：P0 在 `984/984` image cohort 精确复现 RMSE/P95=`0.11588/0.19831 m/s`，V0 对 mapped NED velocity 做固定 `0.20 s` 梯形积分后 coverage=`100%`、RMSE/P95=`0.08044/0.12829 m/s`、V0/P0 ratio=`0.69413`，全部通过预注册 gate。

Velocity-assisted camera-motion qualification 随后冻结 `VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED`：design motion layer 将 camera motion-equivalent RMSE/P95 从 `0.11596/0.19731` 改善到 `0.08142/0.13049 m/s`、ratio=`0.70213`，但同一 assisted history 输入 frozen CA solver 后，`W=0.15/0.20 s` endpoint velocity RMSE/P95仍=`0.16784/0.28322`、`0.17254/0.29100 m/s`，两窗都未过 accuracy gate。`selected_window_s=null`，rigid held-out未读取；这些 evaluator 不修改本包 production node/config，也不授权 velocity source switch。

Velocity-assisted CA endpoint residual oracle decomposition 随后冻结 `VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT`：B0 精确复现 `0.16784/0.28322 m/s`；A1 只替换 physical GT camera attitude/history 后达到 `0.08670/0.14729 m/s` 并通过 frozen gate，I1 ideal corners 与 P1 GT initialization 均未恢复，S0 full physical sanity=`0.01318/0.02110 m/s`、PASS。该结论只定位 runtime camera-attitude/history channel 为下一诊断方向；rigid held-out未读取，本包 production node/config仍未修改。

VehicleOdometry angular-rate-assisted camera-attitude-history qualification 随后冻结 `VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED`。固定 `W=0.15 s`，R0 以 production current attitude 为 endpoint anchor并仅用 causal body-FRD angular rate反向积分；`980/980` origins 有效、support/nonfinite failure=`0`、anchor mismatch=`0`。但 pooled/oldest relative-rotation RMSE 从 production P0 `0.0020593/0.0029826 rad` 恶化到 R0 `0.0025310/0.0036602 rad`（ratio=`1.2291/1.2272`），P95 同样恶化，因此 source gate失败并按规则停止在 R0 CA/held-out之前。本包 production node/config仍未修改；禁止基于同一 design Bag继续调 rate gain/bias、timing、history horizon或直接切 attitude source。

Velocity-assisted CA attitude anchor/history oracle decomposition 随后冻结 `VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT`。H1 保持 production current camera-attitude anchor、只导入 GT historical relative rotation 后 RMSE/P95=`0.087603/0.146596 m/s`、完整 gate PASS；C1 只把 current absolute attitude 对齐 GT、保持 production relative history 后仍=`0.167769/0.285369 m/s`、FAIL；A1 full GT 正对照=`0.086700/0.147286 m/s`、PASS。共同 cohort=`980` 且 branch invariant全 PASS，因此 remaining camera-attitude mechanism 已定位到 trailing-window historical relative rotation，而不是 current absolute anchor。本包 production node/config仍未修改，rigid held-out未读取。

Runtime historical-relative-attitude source inventory audit 随后冻结 `RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED`。当前 rosbag recorder 与 frozen `combined_s1` 都只保存 `/fmu/out/vehicle_odometry` 这一 rotational family，未保存 `VehicleAttitude`、`VehicleAngularVelocity` 或 `SensorCombined`。VehicleOdometry `4679` records 的 sample timestamp coverage=`100%`、约 `125 Hz`、quaternion/rate finite contract PASS，但它已被前序 source qualification使用，不算独立候选。

Recorder-only runtime attitude-source contract 已实现并完成 clean design capture：`start_sitl.sh` 额外录制 `/fmu/out/vehicle_attitude` 与 `/fmu/out/sensor_combined`，本包 production node 没有新增这两个 topic 的 subscription。当前 PX4 DDS config 中 `VehicleAngularVelocity` 未启用 export，因此不作为 mandatory source。contract regression=`8/8 PASS`、implementation full workspace=`529 tests, 0 failures`；随后 clean commit `b4925f1` 生成唯一 `results/runtime_attitude_source_capture_20260902/combined_s1`，episode Safety/Planar/GT-false-open/raw sensor-input 全 PASS，VehicleAttitude=`2346 @50 Hz`、timestamp/quaternion coverage=`100%`，SensorCombined=`11731 @250 Hz`、gyro clipping=`0`，inventory=`RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION`。

VehicleAttitude historical-relative-attitude design qualification 随后冻结 `VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`。P0/V1 windows=`981/981`、coverage=`100%`，VehicleAttitude causal mapped=`2310`、reset/support failure=`0`、current-anchor/non-attitude invariant全 PASS；但 pooled relative-rotation RMSE ratio=`0.999207`、oldest ratio=`0.999433`，远未达到冻结 `<=0.75×` material gate，因此 V1 CA未运行、rigid held-out未访问。本包 production node/config仍未修改。

SensorCombined gyro historical-relative-attitude source qualification 随后冻结 `SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH`。raw gyro=`11731 @约250 Hz`、timestamp/finite=`100%`、clipping=`0`、calibration稳定、`gyro_integral_dt=4 ms`，但 current odometry-timing mapping 后 `981/981` P0 windows 全出现 interval support gap，G1 coverage=`0%`，因此 GT source scoring、CA 和 held-out 均未运行。本包 production node/config仍未修改。

SensorCombined gyro PX4-native-time / image-time consistency diagnosis 随后冻结 `SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED`。native interval pairs=`11730` 仅 1 个真实 `4 ms` gap；mapped domain positive gaps=`2245`，其中 `99.9555%` 由 timing-anchor jump产生。P0 query mapping=`4904/4904=100%`，native continuous windows=`977/981=99.5923%`，通过结构门；诊断不读 GT、不积分 attitude、不运行 CA。本包 production node/config仍未修改。

SensorCombined native-time gyro physical relative-attitude qualification 随后冻结 `SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`。G2 coverage=`977/981=99.5923%`，pooled/oldest RMSE ratio=`0.85737/0.85529`、P95均改善，但冻结 `<=0.75×` material gate失败；CA与rigid held-out未运行/访问。本包 production node/config仍未修改。

PX4 `VehicleAngularVelocity` upstream provenance / information-independence audit 随后冻结 `VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN`。PX4 commit `6f5be87b4c` 的源码确认该 topic 直接订阅 `sensor_gyro/sensor_gyro_fifo`，经独立 notch/low-pass filter state、Gyroscope calibration、runtime `estimator_sensor_bias` subtraction 后发布 direct gyro `timestamp_sample`；因此与已评估的 `SensorCombined.gyro_rad` interval-average 路径及 `VehicleOdometry.angular_velocity` EKF accumulator 路径具有独立信息。

`VehicleAngularVelocity` acquisition checkpoint 已实施：PX4 commit `2ba5840a19` 仅启用已有 uXRCE-DDS output；baseline static recorder 新增 `/fmu/out/vehicle_angular_velocity`，原 VehicleOdometry/VehicleAttitude/SensorCombined 保留。recorder regression=`8/8 PASS`，safe-altitude combined dry-run仍无 fixed-lag authority/relative/final descent/contact，且本包 production node没有新 VehicleAngularVelocity subscription。

clean capture/source qualification 随后冻结 `VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED`。首次 attempt 因 `/home` ENOSPC 未完成；按预注册 storage recovery 在 `/tmp` 完成唯一 retry，episode Safety/Planar/GT-false-open/raw-input均 PASS。VehicleAngularVelocity=`11426 @250 Hz`、timestamp/xyz/derivative coverage=`100%`、P95 period=`4 ms`，但 max period=`1.016 s`、`>20 ms` gaps=`3`，违反 frozen source contract；尽管 runtime window coverage=`938/939=99.8935%`，物理 GT score仍按 precedence未运行。本包 production node/config未切 source，CA与rigid held-out未访问；下一步停止 PX4 rotational-topic枚举，转向 higher-level historical attitude / visual-inertial relative-rotation architecture。

## 主要状态

```text
WAIT_DECK_GNSS
RENDEZVOUS_GNSS
ACQUIRE_ARUCO
VISUAL_HANDOVER
TRACK_TARGET
WAIT_LANDING_WINDOW
DESCEND
FINAL_DESCENT
TOUCHDOWN_CANDIDATE_HOLD
TOUCHDOWN_HOLD
RECOVER_TO_GNSS
RECOVER_CLIMB
ABORT
```

## 构建与测试

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install --packages-select aruco_precision_landing_cpp
colcon test --packages-select aruco_precision_landing_cpp
colcon test-result --verbose
```

## 评测

```bash
python3 scripts/evaluate_horizontal_tracking.py bags/<bag>
python3 scripts/evaluate_relative_descent.py bags/<bag>
python3 scripts/evaluate_final_descent_touchdown.py bags/<bag>
python3 scripts/evaluate_tilted_deck.py bags/<bag> --scenario tilt_roll_pos_2deg
python3 scripts/evaluate_deck_motion_shadow.py bags/<bag>
python3 scripts/replay_deck_motion_estimator.py \
  --matrix-dir results/deck_motion_shadow_replay_provenance_smoke_<date> \
  --require-provenance
```

完整架构、参数语义和安全边界见：

- [`docs/reference/SYSTEM_OVERVIEW.md`](../../docs/reference/SYSTEM_OVERVIEW.md)
- [`docs/reference/LANDING_CONTROL_THEORY.md`](../../docs/reference/LANDING_CONTROL_THEORY.md)
- [`docs/guides/OPERATIONS.md`](../../docs/guides/OPERATIONS.md)
