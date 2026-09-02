# ws_aruco_landing

基于 ROS 2 Humble、PX4 SITL 和 Gazebo Harmonic 的移动船舶无人机自主降落传统基线。

系统已经实现船舶 GNSS 会合、ArUco 视觉接管、甲板状态估计与预测、移动目标跟踪、着陆窗口、相对高度下降、多源触地确认和接触后保持。水平控制默认使用加速度感知的规则式跟踪，也可显式启用四状态相对 MPC。

另有独立的甲板 6-DoF shadow 估计与 `0–1.0 s` 预测链路。当前位姿是
`uav_centered_ned` 中的 `deck-uav`，预测轨迹相对发布时冻结的无人机原点；
输入为时间对齐 ArUco 相对位姿和 PX4 NED 速度，不使用甲板 Ground Truth。旧非共面
Board 的约 `5 m` 正式 SITL 为安全隔离 `12/12`、全性能硬门 `2/12`。Marine
Planar Board 在 IPPE 双解消歧后加入同帧全角点 `solvePnPRefineLM`，固定
`rendezvous-altitude=7.0` 的 4×3 正式复验为安全门 `12/12`、Board 门 `12/12`、
全性能硬门 `0/12`；Board static 法向阻塞已解决。Future Twist causal diagnosis 已定位 acceleration confidence failure mechanism。Replay-observable Marine 正式 4×3 数据集已冻结在 `results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07`，generation commit 为 `a0399b965addcdab7d1e709c20f5cca95ac8a2a9`、generation dirty state=false。12/12 Safety、Planar Board、timing provenance、estimator event ordering 与 strict equivalence 全部 PASS；`7464/7464` trajectory origins 配对。frozen confidence validation 与随后唯一允许的 regime/channel extension 均已完成，仍保留 `7384` 个 0.5 s future 可评分 origin，仅 `80` 个 future GT boundary exclusion，covariance/regime/pairing failure 均为 0。Translation covariance 最终冻结为 `DIAGNOSTIC_ONLY`：`99.50%` 样本已经是 `QUADRATIC_FIT`，Q5 更是 `100% QUADRATIC_FIT`，但 fit 内 direct acceleration Spearman 仍为 `-0.045`，observation-age Spearman 仅 `-0.0047`，三个 per-axis secondary 也都未形成 scenario-stable confidence。Rotation 则冻结为 `ANGULAR_MOTION_TAIL_ALARM_ONLY`：Q5 对 angular-acceleration P90/P95 lift=`1.752/2.392`、future angular-velocity=`1.624/2.135`，且三个 dynamic scenario 均通过 tail gate；normal 不稳定、yaw lift=`0.582/0.622`，因此不支持 yaw/full-rotation confidence。translation/rotation 不共享 confidence law。随后已完成 quantity-specific trusted-horizon freeze 与 Predictive Landing Window shadow：future normal/tilt 使用 `0.70 s` trusted horizon，并采用由 frozen normal-error evidence 上包络导出的 `0.5°→2.0°` 线性 guard margin。2026-08-31 新 Marine 4×3 production-shadow 为 Safety `12/12 PASS`；static 3/3 safe-window retention=`100%`，rollpitch 3/3 `false-safe=0` 且 unsafe-window rejection=`100%`。`combined/rigid_body_motion` 6/6 的 Reactive Window 本身未形成开窗，瓶颈已定位到 horizontal error / relative horizontal speed。Prediction-informed reference 已进一步完成 shadow→production safe-altitude 验证，并与 Relative MPC 组成当前 strongest traditional tracker `PREDICTION_INFORMED_REFERENCE_MPC`。最新 formal Marine 4×3 Safety=`12/12 PASS`；dynamic `combined/rigid_body_motion` Planar Gate=`6/6 PASS`、GT false-open=`0`，MPC fallback/non-solved/deadline miss 均为 0，solve-time P95=`0.216–0.259 ms`。相比先前同模式，combined/rigid mean horizontal RMSE 已分别降到约 `0.179/0.170 m`，relative-speed RMSE 约 `0.290/0.292 m/s`；但即使用 Ground Truth 离线判定，dynamic true-safe 连续时长仍只有 `0.40–0.60 s < 1.00 s`，因此当前授权任务已收敛为 dynamic landing readiness closure；dynamic touchdown、NMPC 与 RL 仍未授权。

```text
船舶 GNSS 会合
→ ArUco 捕获与视觉接管
→ 状态估计和短时预测
→ 水平相对跟踪
→ 着陆窗口
→ 相对下降与最终下降
→ 触地确认和接触保持
```

## ROS 2 包

| 包 | 职责 |
| --- | --- |
| [`aruco_detector`](src/aruco_detector/README.md) | 多尺度 ArUco 检测、完整 PnP 位姿和调试图像。 |
| [`aruco_precision_landing_cpp`](src/aruco_precision_landing_cpp/README.md) | PX4 Offboard、GNSS—视觉接管、估计、跟踪、下降和触地确认。 |
| [`moving_deck_sim`](src/moving_deck_sim/README.md) | legacy 移动甲板、marine 船体/固定着陆甲板、船舶 GNSS 传感器模型和离线评测 Ground Truth。 |

控制器禁止订阅 `/simulation/deck/ground_truth`；该话题只允许用于仿真传感器和离线评测。

## 构建

需要 Ubuntu 22.04、ROS 2 Humble、Gazebo Harmonic、PX4 SITL、MicroXRCEAgent、匹配的 `px4_msgs`，以及 OSQP `v1.0.0` 和 OsqpEigen `v0.11.2`。

```bash
git clone https://github.com/yjMa23/-ws_aruco_landing.git ws_aruco_landing
cd ws_aruco_landing

source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

export RELATIVE_MPC_PREFIX="$HOME/.local/relative-mpc/osqp-1.0.0-osqpeigen-0.11.2"
export CMAKE_PREFIX_PATH="$RELATIVE_MPC_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$RELATIVE_MPC_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
```

完整依赖安装和排障见[操作指南](docs/guides/OPERATIONS.md)。已有求解器安装可通过 `RELATIVE_MPC_PREFIX` 指向实际目录，不要求移动外部文件。

## 启动

```bash
./scripts/start_sitl.sh
```

默认环境仍为 `legacy`，保持历史 `aruco_moving_deck.sdf`、`moving_deck` 和 UAV spawn 行为不变。Marine 环境需要显式选择：

```bash
./scripts/start_sitl.sh --environment marine --scenario static
./scripts/start_sitl.sh --environment marine --scenario rigid_body_motion --rendezvous-altitude 7.0
```

marine 已切换到官方 VRX WAM-V base mesh/PBR 资产，并启用 `waterlow.dae + WaveVisual + Gerstner shader` 的动态 visual-only ocean；海面顶点与 bump-map UV 随 Gazebo simulation time 变化，但不产生 collision、浮力或波浪力。WAM-V 上增加 `2.4×2.4 m` UAV landing platform。Marine 远距视觉目标独立改为平贴甲板的 ID4/5/6/7 四 Marker Planar Board（均 `0.50 m`，中心 `(±0.78,±0.78,0.002) m`），使用 IPPE multi-marker 双解消歧后 `solvePnPRefineLM` 精化、单远距 Marker deck-center fallback，并继续保留 ID0/1/2/3 近距 MarkerSelector；legacy 历史非共面几何不变。`MotionProfile` 仍是 `vessel_body` 唯一运动源，固定 `T_vessel_deck`（`r_VD=[0,0,1.8] m`）将 WAM-V canonical vessel state 转换成 landing deck center Ground Truth；neutral vessel z≈0.2 m 时 deck center 仍为 world z≈2.0 m。marine 仍只保持安全高度，会在启动前拒绝相对下降、最终下降和全部 terminal-contact 模式，`NAV_LAND` 与自动 Disarm 仍未启用。

常用安全检查：

```bash
./scripts/start_sitl.sh --scenario static --dry-run
./scripts/start_sitl.sh --scenario rollpitch --dry-run
./scripts/start_sitl.sh --scenario combined --dry-run
./scripts/start_sitl.sh --scenario rigid_body_motion --dry-run
```

## 当前边界

- 静止、水平运动、升沉以及固定正 `+2° roll/pitch` 已完成真实 PX4 SITL 接触验证。
- 固定正倾角接触稳定化使用 Offboard position setpoint 内的法向整形、接触锚点顺应、切向阻尼和受限预压，不发送 PX4 attitude setpoint。
- 负固定倾角、动态 `rollpitch`、`combined` 和 `rigid_body_motion` 仍只允许安全高度观察，下降和真实接触关闭。
- 统一评测记录为 smoke `20/27`、正式基线 `40/40`、正式消融 `60/60`，另有 `30` 个 `NOT_APPLICABLE` 槽位。有限样本全成功不代表真实成功概率为 100%。
- 旧非共面 Board 的 6-DoF 相对 shadow 约 `5 m` 正式矩阵为安全 `12/12`、全性能硬门 `2/12`。
- Marine Planar Board RefineLM 正式 4×3 已完成：安全 `12/12`、Board `12/12`、全性能硬门 `0/12`。static seed1/2/3 current-normal `RMSE/P95` 为 `0.151°/0.291°`、`0.134°/0.252°`、`0.145°/0.288°`；Board static 法向任务已冻结。新的 replay-observable Marine 正式 4×3 已在 `_07` 冻结，12/12 strict production replay PASS，`7464/7464` origins=100%。covariance confidence 与 source/age/channel extension 最终保留 `7384` 个 origin；Translation=`DIAGNOSTIC_ONLY`，Rotation=`ANGULAR_MOTION_TAIL_ALARM_ONLY`，shared confidence law=`NOT_SUPPORTED`。后续 quantity-specific horizon 已冻结为 horizontal position=`0.55 s`、vertical position=`0.90 s`、normal/tilt=`0.70 s`，future vertical/angular velocity 继续仅作诊断。Predictive Window 使用 `0.70 s` future-normal trusted horizon 和 frozen evidence guard margin；新 Marine 4×3 production-shadow Safety `12/12`，static 3/3 retention=`100%`，rollpitch 3/3 `false-safe=0`、unsafe-window rejection=`100%`。Prediction-informed Reference/MPC 已继续完成 formal safe-altitude 4×3；当前 strongest tracker 动态六轮无 solver/fallback safety failure，但 Ground-Truth true readiness 最大仍只有 `0.30–0.65 s`。two-bin fixed-lag innovation reconstruction 已完成 receipt-time compatibility 与 default-off MPC-only implementation。clean commit `f2fd5f8` 的 static/rollpitch seed1 shadow strict replay 均 `600/600` exact 且 Safety/Planar 4/4 PASS，但独立闭环 baseline/shadow formal window 没有共同 PX4 timestamp，exact production-command isolation 无法无歧义建立，已停止 dynamic seed 扩展；随后 deterministic same-input replay 在 static/rollpitch 共 `1200` 个 production input cycle 上实现 production-only 与 production+shadow 全链零差异，shadow-only index=`200` failure 注入后 production mismatch 仍为 `0`，冻结 `FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS`；恢复 dynamic baseline prerequisite 后，shadow-off `rigid_body_motion_s1_baseline` 出现 1 次 Ground-Truth false-open（1.00 s 内最大 relative speed `0.20873 m/s > 0.15 m/s`），按冻结计划已停止所有 dynamic shadow/seed2-3；baseline false-open diagnosis 已冻结为 `ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE`：false-open dwell online speed max=`0.13525 m/s` 而 GT=`0.20873 m/s`，relative-velocity direction cosine median约 `-0.021`，主要误差来自 TargetStateEstimator deck velocity。随后 frozen fixed-lag direct speed-veto qualification 失败：虽能打断原 speed false-open，但 augmented replay 又出现 GT horizontal-error false-open，held-out physically-safe false-veto=`134/281=47.69%`，冻结 `FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED`。multi-channel causal diagnosis 随后冻结 `TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR`：NEW rigid velocity false-safe 的 deck/UAV velocity-error median=`0.18695/0.04473 m/s` 且 deck dominance=`100%`，四个 held-out dynamic episode 也全部为 `DECK`；position false-safe 则统一为 `MIXED`，NEW rigid 最长连续 `3.20 s`、held-out dynamic `1.20–1.45 s`，position covariance 1/2/3σ coverage仅 `3.6%/18.8%/45.2%`。split-channel qualification 已得到部分正结果：velocity persistent guard 以 design-only 最大 passing dwell 冻结 `T_v=0.20 s`，held-out true-safe false-veto=`2/1050=0.1905%` 且 false-open=`0`。position direct-raw guard 失败后又完成 accepted-marker causal max-envelope qualification：固定 `W_env=0.10 s` 后 design 五个 `T_p` 全 PASS，按规则选 diagnostic `T_p=0.30 s`，held-out position availability=`100%`、position true-safe false-veto=`0/1050`；但 position-only hard gate仍因 static GT speed false-open失败。与 frozen velocity guard 组合后 held-out false-open=`0`、GT-valid open retention=`100%`、combined true-safe false-veto=`0.1905%`，PRIMARY NEW rigid 后续仍出现 GT horizontal-error `0.18557 m` 与 GT relative-speed `0.19437 m/s` 两次 residual false-open，因此冻结 `LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED`。combined residual false-open causal diagnosis 已进一步冻结 `COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR`：position residual 的 deck/UAV position-error median=`0.10396/0.05018 m`、velocity residual 的 deck/UAV velocity-error median=`0.20406/0.03457 m/s`，两次均 20/20 deck error 更大；candidate availability=`100%` 但 unsafe evidence 仅 `30%/10%`，estimator timing/history 正常。TargetStateEstimator joint fixed-lag state reconstruction qualification 进一步得到“state accuracy PASS、safety promotion FAIL”的分离结果：position 只在 `combined_s1+rigid_s1` 上拟合得 `w_p_recent=0.2412413368420786`、`w_p_old=-0.09532652847865214`；四个 held-out position P95 ratio=`0.808–0.847`、aggregate RMSE ratio=`0.8111`，PRIMARY/static/rollpitch candidate GT false-open均为 `0`。但 historical held-out true-safe false-reject=`138/285=48.42%`，其中 velocity channel 参与 `135` 个，因此冻结 `TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED`。fixed-lag velocity safety-confidence discrimination diagnosis 初始只读 `combined_s1+rigid_s1+PRIMARY` 后触发 `INSUFFICIENT_COHORT`；随后按已提交 cohort-expansion 计划仅新增 `combined_s2+rigid_s2`，得到 hazard=`159`（5/5 episode）、true-safe reconstruction false-reject=`24`（4/5 episode），cohort gate 已通过。九个预注册 online-only scalar feature 均为 100% coverage、5/5 LOEO evaluable，但没有任何一个通过 pooled `AUC_sep>=0.80` 与 worst-LOEO `>=0.75`；最佳 `direction_disagreement` 仅 `0.7212/0.6934`，因此冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED`。reconstructed velocity 继续禁止直接进入 Landing Window hard threshold，也不允许在同一 diagnosis 数据上继续选 threshold/dwell；`combined_s3+rigid_s3+static+rollpitch` 未被该 evaluator 读取。safe-altitude fixed-lag Innovation MPC control-authority 已完成 default-off implementation，并在 clean commit `deb7818` 上完成 `combined_s1 + rigid_body_motion_s1 × baseline/control` design A/B。velocity-only candidate 在 rigid formal GT readiness 上改善约 `+0.300 s`，但 `rigid_body_motion_s1_control` 因 1 个未配对 pose-source diagnostic frame 触发 Planar hard gate，Design Gate B 整体 REJECTED，held-out seed2/3 未运行。后续只读诊断依次冻结 `FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED` 与 `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED`，关闭 fixed-lag current-input control-authority 分支。1 s constrained-oracle feasibility 随后在冻结 `1.5 m/s^2` acceleration、`0.25 m/s^2/cycle` slew 下证明结构性可达 headroom：combined OUTER/INNER feasible=`52.67%/21.86%`，rigid=`51.46%/19.62%`，冻结 `DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS`。minimum-preview diagnosis 进一步得到 `H50=H80=0.00 s`：仅 start-time current GT deck acceleration 的 1 s ZOH forecast 已恢复 combined `126/127=99.21%`、rigid `114/114=100%` 的 full-future INNER model feasibility，冻结 `DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT`。causal-ZOH shared-sequence feasibility 随后要求 actual-future 与 current-ZOH 共享同一 legal `u[0..19]`，得到 combined `83/127=65.35%`、rigid `75/114=65.79%`，冻结 `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL`。shared-sequence preview robustness 继续严格复用预注册 H 集合，H=0.20 s 已将 actual-vs-forecast shared/full-future 恢复到 combined `126/127=99.21%`、rigid `114/114=100%`，冻结 `SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT`，`SH80=SH90=0.20 s`。随后 causal online predictor 0.20 s acceleration qualification 虽达到 `100%` availability、future-published=`0`，但 production trajectory acceleration 在 0–150 ms 内完全常值，combined/rigid pooled error RMSE=`0.9861/1.0272 m/s²`，actual-vs-online shared/full-future 仅 `2.36%/0.88%`，冻结 `ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED`。固定 0.20 s backward-jerk evolution 进一步失败：availability=`99.21%/100%`，但 pooled RMSE 恶化到 `1.2141/1.3185 m/s²`，shared/full-future 仅 `3.94%/0.88%`，冻结 `CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED`。acceleration-source architecture diagnosis 随后在同一 `127/114` cohort 上冻结 `QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR`：underlying CA-KF K0 RMSE=`0.39717/0.37237 m/s²`，仅为 production quadratic-fit F0 的 `0.41087×/0.36864×`，current-ZOH shared count=`10/15` 对比 F0=`3/1`。K0 causal 0.20 s anchored-jerk forecast 随后冻结 `KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED`：availability=`100%`、future usage=`0`，但 pooled RMSE 相对 KZ0 恶化到 `1.0990×/1.0967×`，shared/full-future 仅 `13.39%/9.65%`。fixed lag-grid temporal diagnosis 又在两个场景一致冻结 `KF_ACCELERATION_TEMPORAL_LAG_DOMINANT`：zero-lag RMSE=`0.39717/0.37237 m/s²`，grid 上界 `0.30 s` 对齐后降到 `0.28414/0.26923 m/s²`，ratio=`0.71543/0.72303`、direction cosine median=`0.92434/0.94207`；由于 minimum 在 grid 上界，仅解释为至少约 0.30 s 量级 lag。VA0 velocity-assisted acceleration observer design 随后冻结 `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED`：availability=`100%`，但 VA0/K0 current RMSE ratio=`1.04442/1.04167`、best lag 仍为 `0.30 s`，current-ZOH shared/full-future=`8.66%/7.02%`。fitted velocity variance median 约 `0.972 (m/s)^2` 且 observer NIS 极低。随后 measurement-semantics diagnosis 冻结 `FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED`：current fitted-velocity RMSE=`0.24780/0.24053 m/s`、best lag=`0.15/0.10 s`，未达到 `0.10 m/s` source-quality gate；reported covariance 又表现为明显 over-conservative（两轴 2σ coverage=`100%`，MSE/reported-variance ratio 仅约 `0.0046–0.0556`）。velocity source architecture diagnosis 随后保持 strict replay=`622/622`、full-future cohort=`127/114` 与 source availability=`100%`，但 underlying CA-KF velocity Kv current RMSE 仍为 `0.19697/0.19519 m/s`，Kv/Fv=`0.79489/0.81148`，两场景都未通过 `<=0.75×Fv` 与 `<=0.15 m/s` dominance gate，因此冻结 `UNDERLYING_KF_VELOCITY_NOT_SUPPORTED`。position-innovation acceleration information diagnosis 随后在相同两个 Bag 上精确保持 strict replay=`622/622`、full-future cohort=`127/114`、innovation availability=`100%`、future usage=`0`；median query age 仅约 `0.028 s`，但 directional-improving 只有 `39.37%/47.37%`，即使每样本使用 GT projection oracle，RMSE/K0 也只有 `0.89088/0.85507`，远未通过 `>=70%` 与 `<=0.70` 信息门，因此冻结 `POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED`。现有 velocity-source reuse 和 current-position-innovation direct correction 两条路线均关闭。随后 Singer / first-order Gauss-Markov acceleration model 使用固定 `tau=0.25/0.50/1.00/2.00/4.00 s` 做同输入离线对照；10 个 episode×tau 的 best lag 全部仍为 `0.30 s`，combined/rigid 最小 current acceleration RMSE 仅到 `0.35150/0.33857 m/s²`（`0.885×/0.909×K0`），current-ZOH shared 最多也只有 `18/127`、`18/114`，因此冻结 `SINGER_ACCELERATION_MODEL_NOT_SUPPORTED`。harmonic oracle-frequency family 也已有历史负上界，Singer route 不再加密参数。随后 ideal relative-position information upper-bound 在相同两个 Bag 上完成：Python recorded-input CA 对 C++ K0 `622/622` source-level 精确复现，ideal GT horizontal input coverage=`100%`。O1（ideal position + production R）将 combined/rigid current acceleration RMSE 降到 `0.24767/0.22928 m/s²`、shared 提到 `26/127`、`30/114`，但 best lag 仍为 `0.30 s`；O2（ideal position + offline `1e-6 m` horizontal std）把 best lag 拉到 `0.00 s`、shared 提到 `46/127`、`45/114`，却产生 acceleration spike，RMSE 恶化到 `1.15360/0.48343 m/s²`。因此冻结 `POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT`：当前存在 measurement-value、origin-input consistency 与 filter bandwidth 的耦合 trade-off，不能靠更小 R 或另一种局部 acceleration model 单独闭合。随后 UAV-origin input-consistency upper bound 冻结 `POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT`：recorded UAV horizontal velocity 相对 physical oracle RMSE=`0.08271/0.07920 m/s`，accepted-interval origin-displacement RMSE=`2.760/2.629 mm`；ideal UAV velocity 将 displacement mismatch 降到 `0.215/0.103 mm`，但 U0 best lag 仍 `0.30 s`。U1 ideal-position+ideal-UAV 将 current acceleration RMSE 降到 `0.21603/0.20034 m/s²`、shared=`30/34`，best lag仍 `0.30 s`；U2 near-exact position trust 将 lag降到 `0.00/0.05 s`、shared=`58/61`，却继续产生 acceleration spike。ideal deck-velocity observation information upper bound 随后得到首个强正结果并冻结 `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`：仅在 production recorded position/UAV-origin input 上追加同 sample-time 的 ideal deck horizontal velocity observation、固定 `σ_v=0.10 m/s`，combined/rigid current acceleration RMSE=`0.08253/0.08587 m/s²`（`0.20779×/0.23060×K0`）、best lag=`0.15/0.15 s`、current-ZOH shared=`63/127`、`54/114`，两场景均通过预注册 material-recovery gate。该结果只证明 velocity information architecture 有充分 headroom，不授权 Ground Truth 或现有 Fv/Kv/GNSS source 进入 production。随后 raw `/deck/gps/velocity` qualification 确认两份 design Bag 均为 `gnss_profile=ideal`，raw velocity value相对 GT误差为 `0`、causal availability=`100%`，但5 Hz source在 visual INPUT处 sample-age P95约 `0.176 s`；每条 GNSS measurement只更新一次时，combined/rigid acceleration RMSE虽降到 `0.15737/0.16745 m/s²`、shared=`51/46`，best lag仍为 `0.25/0.30 s`，冻结 `RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT`。随后 DeckMotion CA causal fixed-lag/OOS replay 将已 release 的5 Hz GNSS按 header time插回历史，provenance/future-use/replay-failure 全 PASS，但 OOS0 combined/rigid acceleration RMSE=`0.17180/0.16845 m/s²`、shared=`48/46`、best lag仍=`0.30/0.30 s`，冻结 `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED`；当前5 Hz GNSS first-derivative route关闭。visual first-derivative evidence coverage audit 随后冻结 `VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_NOT_YET_COVERED`；进一步固定历史 `0.20 s` trailing-quadratic visual derivative并按 V0 的 `sigma_v=0.10 m/s` 注入原 9-state CA 后，combined/rigid visual deck-velocity RMSE=`0.15631/0.16588 m/s`、P95=`0.25401/0.27725 m/s`，source-quality 两场景均 FAIL；D0 acceleration RMSE=`0.75707/0.80470 m/s²`（`1.906×/2.161×K0`）、best lag=`0.30/0.30 s`、shared=`4/1`，冻结 `VISUAL_FIRST_DERIVATIVE_SOURCE_QUALITY_INSUFFICIENT` 并关闭 simple polynomial visual-derivative rescue。现有 formal control Bag 又确认没有 raw camera image / marker-corner coordinates。项目已有 `--record-camera-debug` 可录制 raw image/camera_info/debug image；新增 machine-readable validator 后，纯时间/配对 regression=`12/12 PASS`，旧 Bag被正确判为 `RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL`。matrix runner 已完成 camera-debug 透传；正式 combined seed1 capture 从 clean commit `4904237` 运行，Safety/Planar/GT false-open与raw image 30.30 Hz、camera_info 100% pairing均PASS，但 debug-image pairing仅 `86.47%<95%`，冻结 `RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED` 并按计划停止，rigid未运行。随后语义审计冻结 `RAW_VISUAL_SENSOR_INPUT_SUFFICIENT_WITHOUT_DEBUG_OUTPUT`，并新增独立 raw-sensor-input contract：旧 validator 与 95% debug gate 保持不变，新 contract 只门控 raw image/camera_info、vehicle odometry、config snapshots、clean manifest、Safety/Planar/GT false-open 与 no descent/contact/NAV_LAND/disarm。同一 combined Bag 在旧 contract 下继续 FAIL、在新 contract 下 PASS；fresh workspace regression=`516 tests, 0 errors, 0 failures, 0 skipped`。held-out 已从 clean commit `0c3cad49` 只运行 `rigid_body_motion seed1`：episode Safety/Planar/GT false-open/evaluation 全 PASS，raw image=`982 @26.95 Hz`、camera_info pairing=`100%`、vehicle_odometry=`3207`，新 sensor-input contract PASS；旧 contract 同一 Bag 仍因 debug pairing=`88.09%<95%` FAIL，runner 的单场景 matrix aggregate exit 1 也原样保留且未 rerun。design combined + held-out rigid 的 raw-input prerequisite 已闭合；下一步先冻结并离线实现 image-space multi-frame ArUco corner/pose-twist estimator，relative/final descent 与 contact继续禁止。
- Raw-image multi-frame Planar Board velocity qualification 已冻结 `RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED`：design `combined_s1` 四个预注册 trailing window coverage 均 `99.80%`、best lag均 `0 s`，但最优 `W=0.20 s` 的 horizontal velocity RMSE/P95=`0.15154/0.24537 m/s`，未通过 `0.10/0.20 m/s` gate；design 失败后 rigid held-out 未读取。
- Joint image-space Planar Board pose/twist qualification 也已冻结 `JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED`：`W=0.10/0.15/0.20 s` coverage 均 `99.80%`、solver/nonfinite failure=`0`、best lag=`0 s`、reprojection P95 `<0.72 px`，但最优 velocity RMSE/P95仍为 `0.15157/0.24528 m/s`；design 失败后 rigid held-out 仍未访问。
- GT-offline joint visual-twist oracle decomposition 冻结 `JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT`：B0=`0.15157/0.24528`、O1 real-corners+GT-camera=`0.03959/0.06006`、O2 ideal-corners+PX4-camera=`0.22198/0.25446`、O3 ideal+GT=`0.03904/0.05723 m/s`。O1/O3 best lag均=`0.10 s=W/2`，O3 未通过预注册 numerical-sanity gate，因此没有越过 gate 直接宣称 camera-motion dominant。
- Constant-twist endpoint-time diagnosis 已冻结 `CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED`：O3 对 current/midpoint/exact trailing-average 的 RMSE 分别=`0.03904/0.01401/0.001832 m/s`；同一 causal cohort 的 GT quadratic endpoint fit RMSE/P95=`0.01322/0.02114 m/s`、coverage=`99.80%`。这证明 `W/2=0.10 s` 主要是 trailing constant-twist 的平均/中点时间语义。
- Constant-acceleration joint image-space endpoint-velocity qualification 随后冻结 `CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED`：design `combined_s1` 的 `W=0.15/0.20 s` coverage 均=`99.59%`、best lag均=`0 s`、reprojection P95=`0.611/0.620 px`，但 endpoint velocity RMSE/P95=`0.17588/0.28717` 与 `0.18045/0.29543 m/s`，均未通过 `0.10/0.20 m/s` gate；design 失败后 rigid held-out 未访问。
- Runtime camera-motion compensation consistency diagnosis 随后冻结 `TIMING_NOT_DOMINANT`：固定 `H=0.20 s` 时 camera motion-equivalent RMSE 在 zero offset 为 `0.11596 m/s`，预注册九点 offset grid 的最好值仅 `-25 ms -> 0.11220 m/s`，ratio=`0.96755`，远未达到 `<=0.70` material gate。zero-offset body/camera RMSE 几乎相同（`0.11588/0.11596 m/s`），relative-rotation RMSE 仅 `0.00438 rad`。
- PX4 VehicleOdometry translational-motion source consistency diagnosis 已冻结 `VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION`：P0 position-difference 在 `984/984` cohort 精确复现 RMSE/P95=`0.11588/0.19831 m/s`；同一 `H=0.20 s` 上直接积分已记录的 NED velocity 得到 V0=`0.08044/0.12829 m/s`、coverage=`100%`、V0/P0 RMSE ratio=`0.69413`，全部通过预注册 gate。
- Velocity-assisted camera-motion qualification 随后冻结 `VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED`：design motion layer 在 `984/984` origins 上将 camera motion-equivalent RMSE/P95 从 `0.11596/0.19731` 降到 `0.08142/0.13049 m/s`、ratio=`0.70213`，全部通过 motion gate；但 frozen CA `W=0.15/0.20 s` endpoint-velocity RMSE/P95 仍为 `0.16784/0.28322` 与 `0.17254/0.29100 m/s`，两窗均 accuracy FAIL，因此 `selected_window_s=null`、rigid held-out 未访问。该结果只证明 velocity-assisted translation 有价值，不授权 production source switch；下一步转向同一 CA 架构的 image/camera-attitude/pose-init 剩余误差 oracle decomposition。
- marine 已完成 WAM-V 视觉资产、固定 UAV landing platform、visual-only `WaveVisual` 动态 Gerstner 海面和可实船平贴部署的 Planar ArUco Board 实现；仍没有 wave-driven vessel dynamics、JONSWAP/PM 船体响应、RAO、浮力、水动力、洋流或风载。
- 所有正式实验保持 `NAV_LAND / Disarm = 0 / 0`。

## 文档

- [文档索引](docs/README.md)
- [当前实现](docs/reference/SYSTEM_OVERVIEW.md)
- [控制理论](docs/reference/LANDING_CONTROL_THEORY.md)
- [坐标与时间契约](docs/reference/COORDINATE_FRAMES.md)
- [Marine vessel 刚体运动学](docs/reference/MARINE_VESSEL_KINEMATICS.md)
- [操作指南](docs/guides/OPERATIONS.md)
- [Marine scene 构建与验证](docs/guides/MARINE_SCENE_BUILD.md)
- [VRX WAM-V 集成契约](docs/reference/VRX_WAMV_INTEGRATION.md)
- [VRX WAM-V 构建说明](docs/guides/VRX_WAMV_BUILD.md)
- [Marine Planar ArUco Board 理论](docs/reference/PLANAR_ARUCO_BOARD.md)
- [Marine Planar ArUco Board 构建与验证](docs/guides/PLANAR_ARUCO_BOARD_BUILD.md)
- [Marine Planar Board 法向误差诊断](docs/reference/PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md)
- [Future Twist estimator-confidence replay](docs/reference/FUTURE_TWIST_ESTIMATOR_CONFIDENCE.md)
- [Predictive Landing Window](docs/reference/PREDICTIVE_LANDING_WINDOW.md)
- [Predictive Landing Window Marine 4×3 结果](docs/results/PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md)
- [Prediction-informed Reference](docs/reference/PREDICTION_INFORMED_REFERENCE.md)
- [Prediction-informed Relative MPC](docs/reference/PREDICTION_INFORMED_RELATIVE_MPC.md)
- [Prediction-informed Reference shadow 4×3](docs/results/PREDICTION_INFORMED_REFERENCE_SHADOW_MARINE_4X3_20260831.md)
- [Prediction-informed MPC dynamic readiness](docs/results/PREDICTION_INFORMED_MPC_DYNAMIC_READINESS_20260831.md)
- [论文结果](docs/results/PAPER_RESULTS.md)
- [数据来源与哈希](docs/results/DATA_PROVENANCE.md)
- [下一步计划](docs/plans/NEXT_DEVELOPMENT_PLAN.md)
