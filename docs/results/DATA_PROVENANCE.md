# 数据来源与可复现证据

## 冻结输入

论文统计只读取三个显式目录：

```text
results/paper_evaluation_smoke_20260803
results/paper_baseline_20x20_20260804_71af1cc
results/paper_ablation_20260804_71af1cc
```

正式仿真提交为 `71af1cc897136265a999c83dd6034bf156a32a50`，离线聚合修复提交为 `fc979fafc37f05fe4ae690e884153482a14d3c07`。三个输入均保持原 commit、样本、成败分类和数值；本次只迁移名称与文本路径。

| 输入 | planned / completed | success / failure | Bag 目录 | 文件数 | 字节数 |
| --- | ---: | ---: | ---: | ---: | ---: |
| paper evaluation smoke | 27 / 27 | 20 / 7 | 28 | 563 | 290477322 |
| paper baseline | 40 / 40 | 40 / 0 | 40 | 494 | 382302689 |
| paper ablation | 60 / 60 | 60 / 0 | 60 | 734 | 282379077 |

smoke 包含失败、被替代和重试审计目录，所以递归评测文件数可能大于 27。统计分母只由根目录 `episodes.csv` 中的 active episode 决定。

## 结构化证据哈希

| 输入 | batch manifest | summary.json | episodes.csv | experiment matrix | 全部 evaluation.json 聚合 |
| --- | --- | --- | --- | --- | --- |
| smoke | `9f8eeaefaa0ceb71ddbcf145171be3a78b62bcd9721efde3fccff224aa88b02c` | `fe6236be0aa16f29a94d2bbe7eb09277af50ac788624e357559312eab2e500e1` | `a51f2ab132dd514837a55bb18e41f476026499b89893ba8b3fc3e8106b2a3e7e` | `df85258d25e09d10c292bc0a3be9225695b6356f06dda57bdf147c10bdc5f277` | `a43954c1273c110a7204af228401f58b5bd0bba8f2797752572ef0085f763a7c` |
| baseline | `fc95cfa767b684042a9c8cb9d355cc6b4c3fcaec0358c135352af745c5903659` | `3a05c5cf954078f49011bfb8db5e46933cba6c552d358f4c87385437b61e727c` | `fd05aa777d2a2daf72e36f4a030bda0f3fdf2803a65656e42a99d1f16b94656a` | `fd3dc6cf9539147ae8e9b0ec2cf7ce2cef9806c41248462a4b293144deda7717` | `79399e9db1e06b77a7607a87f600d5b884a6ea093c54123b80c05d5789af6dd0` |
| ablation | `e69d7af5432909409e43f3e4c2917d29ce6122d35f9d2ac4229c9280e8cc4630` | `b90a94d81b59627a9bf0a8aedeb5f6d771980e7a4c1495004e5667edd57f5ff9` | `aa68e7f9092e2a4e890240345b74e2a426895f23183cf4de26d41a7cb3ba6675` | `d7d39c70067737e39d6c1605cadbb7296954c659f10877d619f6b7ea27c952ac` | `60a166ccd4824df14ff77dafa56c037c4e16cd5e2e4505314c363794114b042b` |

`results/paper_results_v0.1/DATA_MANIFEST.sha256` 包含 782 条小型结构化文件记录，其 SHA256 为：

```text
0d4af75b4286dddca2e98f6289fc540f49f7089b72390364f98180d7aa4893d0
```

清单覆盖批次 manifest、汇总表、实验矩阵，以及每轮 manifest、evaluation、方法参数、控制器配置和场景配置。它不把大体积 Bag 数据库纳入论文清单。

本次本地路径迁移前后分别对全部 373 个 `.db3` / `.mcap` 文件逐一计算 SHA256；排序后的哈希集合完全一致，证明 rosbag 数据库字节未改变。

## Replay provenance closure smoke

2026-08-30 新增最小 replay-observable Marine safe-altitude 证据：

```text
results/deck_motion_shadow_replay_order_smoke_20260830
```

它只包含 `static_s1` 与 `combined_s1`，不是正式 Marine 4×3。两轮 Safety/Planar Board gate 均 PASS；strict `--require-provenance` 结果为 `1243/1243` trajectory origins 配对，timing provenance 为 `4654/4654 + 4709/4709`，mapped sample time、filtered offset 与全部 estimator origin state error 均为 0，estimator sequence gap/duplicate 为 0。两轮各观察到 2 个 production sequence rank 与 rosbag cross-topic write rank 不同的 event，证明 bag timestamp 不能作为 callback tie-break。

| 文件 | SHA256 |
| --- | --- |
| root `manifest.json` | `463a8bd1adf80b952f152dc85144998a99f079b15d4228e9f04d4570af73ef26` |
| `static_s1/manifest.json` | `f0fb450f302b1ec229be50f5109372c02f2dc5d4e06dda729dba0684cb48d4c4` |
| `static_s1/evaluation.json` | `63663646ee7ace49fd03a78666f3ff834521a0ff880879d2fe0097611e12bcd6` |
| `combined_s1/manifest.json` | `645457a7fb676893b63c8a1c31a3dcdf9263c2108c290a956dd4193aa874cc9b` |
| `combined_s1/evaluation.json` | `24934cbfb68d63bad0a4f5b23583e023e883f6234f0492ec0abe7ea26dd46daf` |
| `future_twist_estimator_replay.json` | `ba7c9747bed262089bdbbfab04e816c2bb5177b736a162eb8f04abb514e480dd` |

原始 Bag 仍留在 `results/` 本地证据目录，不进入 Git。本次 Git 只记录代码、测试与文档，不提交 Bag、`build/`、`install/` 或 `log/`。

## Replay-observable Marine 正式 4×3 freeze

2026-08-30 正式冻结目录：

```text
results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07
```

固定 `environment=marine`、`static/rollpitch/combined/rigid_body_motion × seed 1/2/3`，episode count=12。generation commit 为 `a0399b965addcdab7d1e709c20f5cca95ac8a2a9`，generation dirty state=false，generation started from clean tree=true。重新读取 12 个 Bag 后：Safety `12/12`、Planar Board `12/12`、timing provenance `12/12`、estimator event ordering `12/12`、strict equivalence `12/12`。

Planar diagnostic `/aruco/pose_source`、`/aruco/board_marker_count`、`/aruco/board_reprojection_rmse_px`、`/aruco/visible` 在每轮严格等计数：

| episode | count |
| --- | ---: |
| static_s1 / s2 / s3 | 1360 / 1365 / 1323 |
| rollpitch_s1 / s2 / s3 | 1377 / 1364 / 1344 |
| combined_s1 / s2 / s3 | 1385 / 1409 / 1389 |
| rigid_body_motion_s1 / s2 / s3 | 1382 / 1374 / 1385 |

Strict replay 为 `7464/7464` origins=100%；matrix worst mapped sample time、filtered offset 与 sample-time error 均为 0。六项 estimator field 的 matrix worst P95 均为 0；matrix worst max 为 relative position `1.1831170202396055e-14 m`、orientation `0`、linear velocity `1.647749061773549e-14 m/s`、linear acceleration `0`、angular velocity `5.416401477237875e-16 rad/s`、angular acceleration `0`。非零 worst max 均位于 `rigid_body_motion_s1`。bag-order disagreement 为 `static_s2=2`、`combined_s3=2`、其余 0，total=4；production sequence gap/duplicate 均为 0。

本地 formal evidence：

| 文件 | SHA256 |
| --- | --- |
| `future_twist_estimator_replay.json` | `d7d1282f8f0a2474b8db4bc2936c2fb04adfaa692cf62d1977f368864eabacd5` |
| `formal_manifest.json` | `4a2fe7b53169ce93e89b7f5dcbfeb3b803d563affe1e66673896297cdf3ff880` |
| `formal_replay_summary.json` | `90c560655e2af11c5775207c4935cbce2ba0f6c23a7dca400ba54815b321ce3d` |

完整 12×`manifest.json`、12×`evaluation.json`、replay、formal manifest 与 formal replay summary 的逐文件 SHA256 位于本地 `formal_evidence.sha256`，Git 可跟踪镜像位于 [`REPLAY_OBSERVABLE_MARINE_4X3_FREEZE.sha256`](REPLAY_OBSERVABLE_MARINE_4X3_FREEZE.sha256)；可跟踪聚合摘要见 [`REPLAY_OBSERVABLE_MARINE_4X3_FREEZE.json`](REPLAY_OBSERVABLE_MARINE_4X3_FREEZE.json)。原始 Bag 不进入 Git。

## Frozen Marine 4×3 estimator confidence evidence

2026-08-30 只读分析同一 frozen `_07`，没有重新运行 SITL，也没有写回 frozen dataset。正式 confidence 目录：

```text
results/deck_motion_estimator_confidence_marine_4x3_20260830_07_02
```

`deck_motion_estimator_replay` 只增加 read-only covariance query，分析器保持 production event sequence，并再次得到 `7464/7464` strict origins、12/12 timing provenance、12/12 estimator event ordering、12/12 strict equivalence PASS。固定 `0.5 s` future 最终可评分 `7384` origins；仅 `80` 个因 future GT 超出 Bag 末端排除，covariance invalid / strict pairing missing / GT interpolation unavailable 均为 0。

| 文件 | SHA256 |
| --- | --- |
| `confidence_validation.json` | `f20268407d831e67efb367f4ac18762a781380371a652c5b46c6a7f0b00d0815` |
| `confidence_samples.csv` | `d53b8a45ecd7150d181e0f81eec441b898cf1c7045bf34580c8dde4e81d36fc8` |
| `confidence_evidence.sha256` | `2ef9fba2de9ee50af84a22b44ce9b88090e46b370b8a5801fa6626cb29ce5538` |

Translation / Rotation 首轮均为 `Diagnostic-Extension-Required`，不是 confidence hypothesis PASS。Git 可跟踪的首轮统计摘要见 [`ESTIMATOR_CONFIDENCE_MARINE_4X3_20260830.md`](ESTIMATOR_CONFIDENCE_MARINE_4X3_20260830.md)；本地 CSV/JSON 继续受 `results/*` ignore，不提交 Bag 或大型结果。

## Frozen Marine 4×3 estimator confidence regime/channel evidence

同日继续只读分析同一 frozen `_07`，没有重新运行 SITL、没有修改 estimator noise/parameter，也没有写回 frozen dataset。正式 regime/channel 目录：

```text
results/deck_motion_estimator_confidence_regime_marine_4x3_20260830_07
```

`REGIME <trajectory_index>` 只读取 `translation_fit_valid()` 与当前 estimate sample time；formal replay 再次保持 `7464/7464` origins、12/12 timing provenance、12/12 event ordering、12/12 strict equivalence PASS。最终仍为 `7384` 个合法 0.5 s future-scored origins，仅 `80` 个 future GT boundary exclusion；covariance invalid / strict pairing missing / regime pairing missing / GT interpolation unavailable 均为 0。

| 文件 | SHA256 |
| --- | --- |
| `confidence_regime_validation.json` | `62e9bbc4a6f2db63a8687752ca4977f41a960a5d5bebd6ba0290df5fad613541` |
| `confidence_regime_samples.csv` | `d02baddf6264df722a789b0270b56d589cc98bc26caff955dfc17d6b9a8918d5` |
| `confidence_regime_evidence.sha256` | `a15dca63e3bbed46764f4dbd30537de3eeb6c9c091d429fbb13656731b17f636` |

最终 confidence semantics 已闭合：Translation=`DIAGNOSTIC_ONLY`；Rotation=`ANGULAR_MOTION_TAIL_ALARM_ONLY`；shared confidence law=`NOT_SUPPORTED`；在该 confidence-regime 阶段结束时 translation/rotation trusted horizon 仍为 `NOT_FROZEN`。Git 可跟踪的正式统计摘要见 [`ESTIMATOR_CONFIDENCE_REGIME_MARINE_4X3_20260830.md`](ESTIMATOR_CONFIDENCE_REGIME_MARINE_4X3_20260830.md)，hash mirror 见 [`ESTIMATOR_CONFIDENCE_REGIME_MARINE_4X3_20260830.sha256`](ESTIMATOR_CONFIDENCE_REGIME_MARINE_4X3_20260830.sha256)。后续独立 horizon analysis 已冻结 production 使用边界：horizontal position=`0.55 s`、vertical position=`0.90 s`、normal/tilt=`0.70 s`；vertical/angular velocity 继续仅作诊断。

## 2026-08-31 Predictive Window / Prediction-informed control 开发证据

后续 safe-altitude 开发证据包括：

```text
results/predictive_window_guard_marine_4x3_20260831_*
results/prediction_informed_reference_shadow_marine_4x3_20260831_*
results/pirmpc_vff025_truth_gated_marine_20260831_*
```

对应 Git 可跟踪摘要为：

- [`PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md`](PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md)
- [`PREDICTION_INFORMED_REFERENCE_SHADOW_MARINE_4X3_20260831.md`](PREDICTION_INFORMED_REFERENCE_SHADOW_MARINE_4X3_20260831.md)
- [`PREDICTION_INFORMED_REFERENCE_CONTROL_SMOKE_20260831.md`](PREDICTION_INFORMED_REFERENCE_CONTROL_SMOKE_20260831.md)
- [`PREDICTION_INFORMED_MPC_DYNAMIC_READINESS_20260831.md`](PREDICTION_INFORMED_MPC_DYNAMIC_READINESS_20260831.md)
- [`READINESS_BREAK_CAUSAL_DIAGNOSIS.md`](READINESS_BREAK_CAUSAL_DIAGNOSIS.md)
- [`READINESS_SEQUENTIAL_ORACLE_COMMAND_HISTORY.md`](READINESS_SEQUENTIAL_ORACLE_COMMAND_HISTORY.md)
- [`CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md`](CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md)
- [`CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md`](CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md)
- [`CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md`](CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md)
- [`FIXED_LAG_INNOVATION_MPC_SHADOW_SAFE_ALTITUDE_VALIDATION.md`](FIXED_LAG_INNOVATION_MPC_SHADOW_SAFE_ALTITUDE_VALIDATION.md)
- [`FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION.md`](FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION.md)
- [`FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DISCRIMINATION_DIAGNOSIS.md`](FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DISCRIMINATION_DIAGNOSIS.md)
- [`FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_COHORT_EXPANSION_DIAGNOSIS.md`](FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_COHORT_EXPANSION_DIAGNOSIS.md)

这些结果用于开发阶段方法选择和安全门证据，但它们是在 `968f43d` 之后的未提交工作树逐步生成，不能在后续整理提交后倒写为“由新 clean commit 生成”。因此当前结论可以进入 `SYSTEM_OVERVIEW` 作为已验证开发事实，但**最终论文 proposed-controller 正式统计矩阵必须在本轮代码/文档提交后的 clean commit 上重新生成并记录 commit/dirty/hash**，不得直接把这些 dirty-generation Bag 作为最终 reproducibility freeze。

当前 strongest safe-altitude controller 是 `PREDICTION_INFORMED_REFERENCE_MPC`；开发矩阵 Safety=`12/12 PASS`，dynamic GT false-open=`0`。统一按“只用 GT 替换 horizontal-error / relative-speed reject bit，保留其余 online safety gate”的正式 counterfactual 语义重新核算后，六轮最长 readiness 为 `0.30–0.65 s`，最大仅 `0.650 s < 1.00 s`。后续 frozen-bag diagnosis 进一步表明：sequential oracle current-relative-velocity 在固定 `0.40 s` history 下具有足够 causal leverage；固定 C1 one-innovation lead 太弱，而固定 unit-weight `0.40 s` accepted-innovation history 又出现 current relative-velocity P95 material regression。预注册 two-bin fixed-lag reconstruction 则只用 `combined_s1 + rigid_body_motion_s1` 做 design identification，在四个 held-out seed2-3 episode 上通过全部 promotion gate：candidate availability=`100%`、worst relative-velocity P95 ratio=`0.7398`、8/8 qualifying events available、`76.47%` improving、`0%` worsening、mean one-step reduction=`0.01027 m/s`、4/4 episode mean effect 为正，冻结为 `FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN`。implementation 前置 receipt-time compatibility replay 仍使用同一 6 个冻结 Bag；receipt-time diagnostic refit 为 `w_recent=1.05965`、`w_old=-0.23684`、`rank=2`、`κ2=3.157`，但 online applied coefficients 不变，仍为原冻结 `1.0841008128249028/-0.24123558180605872`。在该固定系数下 held-out worst-P95 ratio=`0.7424`、`76.47%` improving、`0%` worsening、mean one-step reduction=`0.01027 m/s`、4/4 episode mean effect 为正，solve/command-contract failure=`0/0`，因此 receipt-time compatibility PASS。随后完成 default-off MPC-only production-shadow implementation：ROS-free history/reconstruction、与 estimator replay 共 sequence 的 receipt-time update、独立 Relative-MPC shadow solver/previous-control、固定 31-field replay telemetry、status topic 和 `scripts/evaluate_fixed_lag_innovation_mpc_shadow.py` strict replay evaluator。safe-altitude validation smoke 随后从 clean commit `f2fd5f82ba4032096642c0db63b1997dd66f87da` 生成 `static/rollpitch seed1 × baseline/shadow` 四个 Bag，runner 均记录 `git_dirty=false`；四轮 Safety/Planar PASS 且无下降/接触。两份 shadow Bag 各有 `600` 个 replay record，strict evaluator 均达到 candidate `600/600` exact、shadow first-control max error=`0`、solve/nonfinite/contract failure=`0`，runtime Ground Truth/future-horizontal-twist usage=`0`。但独立闭环 A/B 的 exact production-command isolation 没有形成无歧义同输入配对：formal window 起始 PX4 sim timestamp static 相差 `1.060 s`、rollpitch 相差 `0.332 s`，两组 400-cycle 窗内共同 timestamp 均为 0，按预注册规则冻结 `FIXED_LAG_INNOVATION_MPC_SHADOW_CROSS_RUN_COMMAND_ISOLATION_NOT_ESTABLISHED` 并停止 dynamic seed 扩展。随后在不生成新 Bag 的独立 same-input stage 中，复用 static/rollpitch 两份 shadow Bag 的 `600+600` production input cycle：production-only 与 production+shadow 双链 success/status/active constraints/reset mismatch 全为 0，production first-control 和 propagated previous-control max error 均为 `0.0`；static fixed index=`200` 的 shadow-only NaN 注入产生恰好 1 次 shadow reset 并在下一周期恢复，production normal-vs-injected mismatch=`0`。因此冻结 `FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS`。随后从 clean commit `9539a7b9ef384ff2f116337f53e73202f2922443` 按冻结 dynamic validation 计划运行 seed1 baseline prerequisite：`combined_s1_baseline` Safety/Planar/GT-false-open PASS；`rigid_body_motion_s1_baseline` 在 shadow=false 下出现 1 次 Ground-Truth false-open，1.00 s dwell 内最大 horizontal error=`0.14925 m`、最大 relative speed=`0.20873 m/s > 0.15 m/s`，runner 立即停止且未生成 dynamic shadow/seed2-3。新 rigid seed1 tracking 本身为 horizontal RMSE=`0.14066 m`、relative-velocity RMSE=`0.16871 m/s`、MPC fallback/deadline miss=`0/0`，所以冻结 `DYNAMIC_SAFE_ALTITUDE_SHADOW_VALIDATION_BLOCKED_BY_BASELINE_FALSE_OPEN_REPRODUCIBILITY`。frozen-Bag baseline false-open reproducibility diagnosis 随后只使用新旧 rigid seed1 Bag 完成。NEW false-open dwell 的 online/GT horizontal-error max=`0.12598/0.14851 m` 均安全，但 online relative-speed max=`0.13525 m/s`、GT max=`0.20873 m/s`；relative-velocity direction cosine mean/median=`0.133/-0.021`，TargetStateEstimator deck-velocity vector error mean=`0.205 m/s`、PX4 UAV-velocity error mean=`0.0676 m/s`。两轮 estimator 无 reject/reset，NEW receipt-sample age约 `12 ms` 反而小于 OLD `24 ms`。因此冻结 `ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE`；first WAIT sim phase `-1.12 s` 和后续物理闭环轨迹差异属于触发条件。随后完成 frozen fixed-lag Landing Window relative-speed veto qualification：NEW first false-open dwell `20/20` candidate available、7 个周期可打断原 speed false-safe，但 augmented replay 后续仍出现 1 次 GT horizontal-error false-open；四个 held-out dynamic episode availability=`100%`、speed P95 error worst ratio=`0.8037`，physically-safe cohort direct-veto false-reject=`134/281=47.69%`，因此冻结 `FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED`。该 candidate 继续只保留在 default-off MPC shadow，不进入 production Landing Window。multi-channel HorizontalError/RelativeSpeed false-safe causal diagnosis 随后冻结为 `TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR`：NEW rigid velocity false-safe 中 deck/UAV velocity-error median=`0.18695/0.04473 m/s`、deck dominance=`100%`，四个 held-out dynamic episode 同样全部为 `DECK`；position false-safe 在 NEW rigid 与四个 held-out dynamic episode 均为 `MIXED`，最长连续 interval 分别达到 `3.20 s` 与 `1.20–1.45 s`。position covariance false-safe cohort 1/2/3σ coverage=`3.6%/18.8%/45.2%`、Spearman(error,sigma)=`0.0525`，不支持直接 covariance safety margin。split-channel causal safety qualification 随后完成：velocity persistent guard 按 design-only 最大 passing dwell 冻结 `T_v=0.20 s`，六个 held-out episode availability=`100%`、augmented false-open=`0`、true-safe false-veto=`2/1050=0.1905%`、rollpitch GT-valid open retention=`100%`，冻结 `LANDING_WINDOW_VELOCITY_PERSISTENT_CAUSAL_GUARD_SUPPORTED_FOR_LATER_SHADOW_DESIGN`。position direct-raw control-cycle guard 未通过 design mandatory gate后，accepted-marker causal max-envelope 又按独立计划完成 qualification：固定 `W_env=0.10 s`，design 五个 `T_p` 全 PASS 并按规则选 diagnostic `T_p=0.30 s`；六个 held-out position availability=`100%`、position true-safe false-veto=`0/1050`，但 position-only hard gate因 static 仍有 1 次 GT speed false-open失败。与 frozen `T_v=0.20 s` 组合后 held-out augmented false-open=`0`、GT-valid open retention=`100%`、combined true-safe false-veto=`2/1050=0.1905%`，PRIMARY NEW rigid 却仍有 2 次 residual false-open（GT horizontal error `0.18557 m`；GT relative speed `0.19437 m/s`），因此冻结 `LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED`。combined residual false-open causal diagnosis 随后只使用同一 PRIMARY frozen Bag 完成并冻结 `COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR`：position residual 的 deck/UAV position-error median=`0.10396/0.05018 m`、velocity residual 的 deck/UAV velocity-error median=`0.20406/0.03457 m/s`，两次均为 20/20 deck error 更大；candidate availability 均 `100%`，但 unsafe evidence 仅 `30%/10%`，estimator status/age/history availability 均正常，relative-state reconstruction error median仅 `0.00510 m/0.00309 m/s`。随后 TargetStateEstimator joint fixed-lag innovation state reconstruction qualification 继续只使用既有 frozen Bag：9 个 Bag production CV-KF exact replay 全 PASS；position fit 只用 `combined_s1 + rigid_body_motion_s1`，得到 `w_p_recent=0.2412413368420786`、`w_p_old=-0.09532652847865214`、`rank=2`、`condition=3.1613`。四个 held-out episode candidate availability=`100%`、position P95 ratio=`0.808–0.847`、aggregate position RMSE ratio=`0.8111`、velocity P95 ratio=`0.820–0.886`，PRIMARY/static/rollpitch candidate replay均 GT false-open=`0` 且 rollpitch production GT-valid open retention=`100%`。但 held-out true-safe false-reject=`138/285=48.42%`，其中 velocity channel 参与 `135` 个、position channel仅 `10` 个，因此冻结 `TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED`。该结果保留 position reconstruction 的 state-accuracy 正证据，但禁止 reconstructed velocity 直接进入 Landing Window hard threshold。fixed-lag velocity safety-confidence discrimination diagnosis 初始阶段严格只读取 `combined_s1 + rigid_body_motion_s1 + PRIMARY`，得到 `HAZARD_FALSE_SAFE=101`、`TRUE_SAFE_RECON_FALSE_REJECT=12<20`，冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DIAGNOSIS_INSUFFICIENT_COHORT` 并停止 feature scoring。cohort-expansion 计划随后已先单独保存和提交，再仅新增 `combined_s2 + rigid_body_motion_s2`；`combined_s3 + rigid_s3 + static_s1_shadow + rollpitch_s1_shadow` 未被 expanded evaluator 读取。expanded cohort 达到 hazard=`159`/5 episodes、true-safe reconstruction false-reject=`24`/4 episodes，sufficiency PASS；九个预注册 online-only scalar feature 均 100% coverage 且 5/5 LOEO evaluable，但没有任何 feature 达到 pooled `AUC_sep>=0.80` 与 worst-LOEO `>=0.75`，最佳 `direction_disagreement` 仅 pooled=`0.7212`、worst-LOEO=`0.6934`。因此冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED`：不得在同一 diagnosis 数据上继续选择 runtime threshold/dwell/feature combination，也禁止 reconstructed velocity 直接进入 Landing Window hard threshold。fixed-lag reconstruction 的 state-accuracy、receipt-time compatibility、same-input shadow isolation 与 sequential command-leverage 证据继续保留。safe-altitude Relative-MPC control-authority implementation 随后已在文档先冻结后完成：新增 default-off `fixed_lag_innovation_mpc_control_authority.enabled=false`、Marine/PIRMPC/`rendezvous_altitude>=7.0` 启动互锁、同周期 production fallback、27-field active-control provenance 与 `scripts/evaluate_fixed_lag_innovation_mpc_control_authority.py`。implementation static/runtime-free contract=`19/19 PASS`，全工作区回归=`491 tests, 0 errors, 0 failures, 0 skipped`。该实现阶段之后已从 clean commit `deb7818fb2e28cbb4ae34efa86003bd3b033679f` 生成 `results/fixed_lag_innovation_mpc_control_authority_design_20260901/` 四个 design Bag：`combined_s1/rigid_body_motion_s1 × baseline/control`，manifest 均记录 `git_dirty=false`。两个 control Bag 的 27-field active contract 均 `600/600` candidate active、contract/selection mismatch=`0`、runtime Ground Truth/future-horizontal-twist usage=`0`。closed-loop tracking 中 combined/rigid horizontal-position RMSE 分别 `0.12890→0.11188 m / 0.13252→0.11453 m`，relative-velocity RMSE `0.18154→0.17787 m/s / 0.19077→0.18172 m/s`；formal GT readiness `0.69989→0.70031 s / 0.50018→0.80029 s`。但 `rigid_body_motion_s1_control` Planar gate 因 `1/1425` pose-source diagnostic frame 未配对而 FAIL，因此 Design Gate B overall FAIL，held-out seed2/3 未生成。该失败不得通过 rerun seed1 或放宽 pairing gate 删除。随后 residual-readiness diagnosis 继续只读取这 4 个 design Bag：两个 control residual tail 共 `122` samples，frozen position reconstruction availability=`122/122`，V0/P0 helper provenance、solve 与 command contract 均 PASS；但 position-control increment 的 aggregate mean one-step horizontal-error reduction 仅 `2.4412e-05 m`、material improving fraction=`0%`，冻结 `FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED`。后续 residual speed-headroom oracle decomposition 继续只读取这两个 control Bag：O1 oracle current relative velocity、O2 oracle deck acceleration、O3 两者同时 oracle 的 aggregate mean one-step true-speed reduction=`0.0024265/0.0014776/0.0024521 m/s`，material improving=`20.49%/15.57%/25.41%`，O3 binding=`63.93%`，冻结 `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED`。随后 constrained-oracle feasibility 仍只读取同一两个 control Bag，Ground Truth 仅作为 offline initial relative state 与 future 1 s deck-acceleration disturbance oracle；冻结 `1.5 m/s^2` acceleration、`0.25 m/s^2/cycle` slew、`dt=0.05 s`。combined OUTER/INNER feasible starts=`306/581=52.67% / 127/581=21.86%`，rigid=`299/581=51.46% / 114/581=19.62%`；INNER 是真实 `0.15 m / 0.15 m/s` 圆 readiness 的严格充分条件，因此冻结 `DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS`。minimum-preview recovery diagnosis 继续只读取这两个 control Bag：full-future INNER cohort 精确为 combined `127`、rigid `114`；`H=1.00 s` 两场景均 `100%` recovery，provenance PASS。`H=0` current-GT-acceleration ZOH 已恢复 combined `126/127=99.21%`、rigid `114/114=100%`，因此 `H50=H80=0.00 s`，冻结 `DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT`。随后 causal-ZOH shared-sequence feasibility 仍使用同一 `127/114` cohort，并要求 actual-future 与 current-ZOH 两套 trajectory 共享同一 legal `u[0..19]`；shared feasible 为 combined `83/127=65.35%`、rigid `75/114=65.79%`，冻结 `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL`。shared-sequence preview robustness 又在同一 cohort 上严格复用冻结 H 集合，H=0.20 s 已将 actual-vs-forecast shared/full-future 提升到 combined `126/127=99.21%`、rigid `114/114=100%`，冻结 `SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT`，`SH80=SH90=0.20 s`。随后只读取这两个 control Bag 中当时 causal 发布的 `/landing/deck_motion_shadow/trajectory` 做 online predictor 0.20 s acceleration qualification：full-future cohort=`127/114`、availability=`100%`、future-published usage=`0`、nonfinite=`0`，但 qualifying preview 内 acceleration 始终常值，combined/rigid pooled acceleration-vector RMSE=`0.9861/1.0272 m/s²`，actual-vs-online shared/full-future 仅 `2.36%/0.88%`，冻结 `ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED`。固定 `0.20 s` backward acceleration history 的无调参 jerk forecast 随后继续只读取这两个 Bag：full-future cohort 与 E0 baseline 精确复现 `127/114`、`3/1`，E1 availability=`99.21%/100%`，但 pooled acceleration RMSE 从 `0.9861/1.0272` 恶化到 `1.2141/1.3185 m/s²`，shared/full-future 仅 `3.94%/0.88%`，冻结 `CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED`。随后 acceleration-source architecture diagnosis 仍只读取相同两个 Bag，并通过 formal exact DeckMotionEstimator replay 暴露 read-only internal source：combined/rigid 均 `622/622` production trajectory origins strict-equivalent，full-future cohort 精确 `127/114`、F0 shared 精确 `3/1`、K0 availability/fit-valid=`100%/100%`。underlying CA-KF K0 current horizontal acceleration RMSE=`0.39717/0.37237 m/s²`，相对 production quadratic-fit F0 `0.96665/1.01012 m/s²` 的 ratio=`0.41087/0.36864`，current-ZOH shared count 从 `3→10`、`1→15`，冻结 `QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR`。随后 K0 causal 0.20 s anchored-jerk forecast diagnosis 继续只读取相同两个 Bag，KJ1 availability=`100%`、future usage/nonfinite/anchor mismatch=`0`，但 pooled RMSE ratio=`1.09904/1.09669`，shared/full-future=`17/127=13.39% / 11/114=9.65%`，冻结 `KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED`。fixed lag-grid temporal diagnosis 随后仍只读取相同 Bag 与 exact K0 replay：combined/rigid zero-lag RMSE=`0.39717/0.37237 m/s²`，到 grid 上界 `0.30 s` 为 `0.28414/0.26923 m/s²`，ratio=`0.71543/0.72303`、direction cosine median=`0.92434/0.94207`，冻结 `KF_ACCELERATION_TEMPORAL_LAG_DOMINANT`；由于 minimum 位于 grid 上界，不声明精确 delay。以上阶段均未生成新 SITL、未读取 seed2/3、未修改 production source selection。VA0 velocity-assisted acceleration observer design 随后仍只读取相同两个 design Bag，strict replay/cohort/source provenance 全 PASS，VA0 availability=`100%/100%`；但 current acceleration RMSE 相对 K0=`1.04442×/1.04167×`、best lag=`0.30/0.30 s`、current-ZOH shared/full-future=`8.66%/7.02%`，冻结 `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED`。reported fitted-velocity variance median 约 `0.972 (m/s)^2` 且 observer NIS 极低。随后 fitted-velocity measurement semantics diagnosis 仍只读取相同两个 Bag，source availability=`100%/100%`、future usage/invalid variance=`0`，current velocity RMSE=`0.24780/0.24053 m/s`、best lag=`0.15/0.10 s`，冻结 `FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED`；reported covariance 同时表现为明显 over-conservative，两场景两轴 2σ coverage=`100%`，MSE/reported-variance ratio N=`0.0556/0.0482`、E=`0.00465/0.00830`。velocity source architecture diagnosis 随后继续只读取相同两个 Bag，并通过新增的 const read-only Kv getter 与独立 `VELOCITY_SOURCE` replay record 完成 formal pairing：strict replay=`622/622` exact、full-future INNER=`127/114` exact、source availability=`100%`、future usage/invalid variance=`0`；Fv baseline 精确复现。Kv current RMSE=`0.19697/0.19519 m/s`、Kv/Fv ratio=`0.79489/0.81148`、best lag=`0.15/0.15 s`，两个 episode 都未同时达到预注册 `<=0.75×Fv` 与 `<=0.15 m/s` dominance gate，因此冻结 `UNDERLYING_KF_VELOCITY_NOT_SUPPORTED`。手工缩放 R、Fv/Kv runtime source switch 与基于现有 DeckMotionEstimator velocity source 的 observer route 均关闭。随后 position-innovation acceleration information diagnosis 继续只读取相同两个 design Bag；通过 replay-only `FILTER_STATE` query 按 production UAV 梯形位移补偿语义重建 accepted position innovation，strict replay=`622/622` exact、full-future INNER=`127/114` exact、innovation availability=`100%`、future usage=`0`、median query age约 `0.028 s`。但 q-vs-K0-error directional-improving 仅=`39.37%/47.37%`，per-sample Ground-Truth nonnegative projection oracle 也只能把 RMSE 降到 K0 的 `0.89088/0.85507`，未通过预注册 `>=70%` 与 `<=0.70` gate，因此冻结 `POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED`。Ground Truth 仍只用于 source 生成后的 offline scoring；current-innovation direct correction 路线关闭。随后 Singer / first-order Gauss-Markov acceleration model diagnosis 继续只读取同一 `combined_s1_control + rigid_body_motion_s1_control` 两个 frozen design Bag，保持 production accepted measurement sequence、同一 white-jerk driving intensity、measurement covariance、initial covariance 与 UAV-origin compensation；预注册共享 `tau=0.25/0.50/1.00/2.00/4.00 s` 均达到 source availability=`100%`、future/GT candidate input=`0`、nonfinite=`0`。但所有 10 个 episode×tau 的 best lag 均仍为 `0.30 s`；combined 最小 current acceleration RMSE=`0.35150 m/s²=0.885×K0`，rigid 最小=`0.33857 m/s²=0.909×K0`，current-ZOH shared 最多仅 `18/127`、`18/114`，未通过预注册 `RMSE/K0<=0.80`、`best lag<=0.15 s`、shared coverage 门，冻结 `SINGER_ACCELERATION_MODEL_NOT_SUPPORTED`。held-out seed2/3 未读取，Singer route 不再加密 tau 或调整 jerk/measurement noise。随后 ideal relative-position information upper-bound diagnosis 继续只读相同两个 Bag：Python recorded-input CA replay 对 C++ K0 的 622 个 source 最大 acceleration 差仅 `1.55e-14/7.23e-15 m/s²`，GT header-time ideal-input coverage=`100%/100%`。O1 只替换 horizontal position value 并保留 production R/UAV velocity input，combined/rigid current RMSE=`0.24767/0.22928 m/s²`、RMSE/K0=`0.62360/0.61573`、shared=`26/127`、`30/114`，但 best lag 仍为 `0.30/0.30 s`。O2 再把 offline horizontal std 固定为 `1e-6 m` 后 best lag=`0.00/0.00 s`、shared=`46/127`、`45/114`，但 acceleration spike 使 RMSE=`1.15360/0.48343 m/s²`。两者均未通过预注册 material-recovery gate，因此冻结 `POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT`。Ground Truth 仍只用于 offline same-sample oracle/scoring。随后 UAV-origin input-consistency upper bound 继续只读取相同两个 design Bag，strict replay、Python CA↔C++ K0 与 O1/O2 cross-stage provenance 全 PASS。recorded UAV horizontal velocity 相对 physical oracle RMSE=`0.08271/0.07920 m/s`，accepted-interval origin-displacement RMSE=`2.760/2.629 mm`，ideal UAV velocity 将 displacement mismatch 降到 `0.215/0.103 mm`；但 U0 best lag仍 `0.30 s`。U1 ideal-position+ideal-UAV current RMSE=`0.21603/0.20034 m/s²`、shared=`30/34`，best lag仍 `0.30 s`；U2 near-exact position trust lag=`0.00/0.05 s`、shared=`58/61`，却继续产生 acceleration spike，RMSE=`1.12990/0.41098 m/s²`。因此冻结 `POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT`。随后 ideal deck-velocity observation information upper bound 继续只读取相同两个 clean design Bag，GT deck horizontal velocity 仅作为 offline same-sample observation oracle；V0 使用 production recorded position/UAV-origin input 与固定 `σ_v=0.10 m/s`，combined/rigid acceleration RMSE=`0.08253/0.08587 m/s²`、RMSE/K0=`0.20779/0.23060`、best lag=`0.15/0.15 s`、shared=`63/127`、`54/114`，两场景均通过完整 gate，冻结 `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`。Ground Truth 仍未进入 runtime。随后 raw deck-GNSS velocity qualification 继续只读相同两个 clean design Bag，manifest 均记录 `gnss_profile=ideal`；raw `/deck/gps/velocity` 对 physical deck velocity 的 value error=`0`，formal accepted INPUT causal availability=`100%`、future receipt usage=`0`，但5 Hz sample-age P95=`0.176 s`。每条 GNSS record最多执行一次 velocity update后，combined/rigid acceleration RMSE=`0.15737/0.16745 m/s²`、shared=`51/127`、`46/114`，best lag仍=`0.25/0.30 s`，冻结 `RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT`。随后 fixed-lag/OOS DeckMotion CA scorer只用截至最近 production-accepted visual event 已 release 的5 Hz GNSS，按 header/sample time插回历史并重放同一 position/UAV-origin event sequence；future release/sample usage、duplicate identity、replay/nonfinite failure均为0。OOS0 combined/rigid acceleration RMSE=`0.17180/0.16845 m/s²`、RMSE/K0=`0.43256/0.45237`、shared=`48/127`、`46/114`，best lag仍=`0.30/0.30 s`，冻结 `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED`并关闭当前5 Hz GNSS route。visual first-derivative evidence coverage audit 随后冻结 `VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_NOT_YET_COVERED`；之后只读取相同两个 clean design Bag，固定历史 `0.20 s` trailing-quadratic derivative、minimum samples=`6`、fit span=`>=0.15 s`、`sigma_v=0.10 m/s` 完成 9-state CA `H_v` observation qualification。visual deck-velocity combined/rigid coverage=`99.46%/99.47%`、best lag=`0.00/0.00 s`，但 RMSE=`0.15631/0.16588 m/s`、P95=`0.25401/0.27725 m/s`；D0 acceleration RMSE=`0.75707/0.80470 m/s²`、RMSE/K0=`1.90617/2.16103`、best lag=`0.30/0.30 s`、shared=`4/1`，因此冻结 `VISUAL_FIRST_DERIVATIVE_SOURCE_QUALITY_INSUFFICIENT`。Ground Truth仅用于offline scoring；simple polynomial visual-derivative route关闭。formal control Bag topic audit同时确认没有 raw camera image或marker-corner coordinates，只有pose/marker-count/reprojection/corner-area/border-margin等聚合量。项目已有 `--record-camera-debug` 可直接录制 raw image/camera_info/debug image；新增 validator 后纯时间/配对 regression=`12/12 PASS`，旧 formal Bag被机器可读地判为 `RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL`。随后 combined seed1 从 clean commit `4904237a2d6fc91a4ed8532cb268ae8230d81ba0` 生成 raw-visual Bag，SHA256=`305dfc69196ca391a72537b2801f0db044a1c85ce9d29e0b1306dccd4913f2d2`；Safety/Planar/GT false-open、raw image 30.3037 Hz、camera_info pairing 100%均PASS，但 debug pairing=`86.4656%<95%`，因此冻结 `RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED`并停止，rigid未运行。随后 raw visual evidence semantics audit 仅使用 repo code/config/docs 与该 failed combined capture，冻结 `RAW_VISUAL_SENSOR_INPUT_SUFFICIENT_WITHOUT_DEBUG_OUTPUT`：raw image、camera_info、detector/Planar Board config、camera-to-body extrinsic 与 PX4 vehicle odometry 已足以重建 image-space/local-NED estimator 输入，`/aruco/debug_image` 与 `/aruco/pose` 等属于 derived diagnostics；Bag 中对应记录数为 raw image=`1426`、camera_info=`1426`、vehicle_odometry=`4679`，saved detector/controller config 与 repo 一致。旧 capture contract 仍保持 FAIL，不允许倒写。独立 raw-sensor-input contract 随后已实现并完成 design validation：同一 combined Bag 的旧 validator 继续返回 `RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL`，新 validator 返回 `RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS`；新 contract 只要求 raw image/camera_info、vehicle odometry、config snapshots、clean manifest、Safety/Planar/GT false-open 与 no descent/contact/NAV_LAND/disarm，debug/pose 仅报告。实现后的 fresh 全工作区回归为 `516 tests, 0 errors, 0 failures, 0 skipped`。held-out 随后从 clean commit `0c3cad49b38b318d3f434a2c8c1a839f96198a81` 只生成 `results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1`：episode success/evaluation/Safety/Planar/GT false-open 全 PASS，raw image=`982 @26.9505 Hz`、camera_info=`979 @26.8947 Hz`、image↔camera_info=`100%`、vehicle_odometry=`3207`，new contract PASS；Bag DB SHA256=`b5b4520d0659da26bb6aa9f4e83360f086b65195bab9d4d1661f6ae508ee9320`。旧 contract 同一 Bag 仍因 debug pairing=`88.0855%<95%` FAIL；runner 顶层因单 episode 未观察 `{2,3,4}` 全部 marker-count 而 exit 1，该 matrix aggregate 结果保留且未 rerun。raw sensor-input design+held-out prerequisite 已闭合；下一数据工作只允许在现有两份 raw-image Bag 上做预注册 offline image-space multi-frame estimator qualification，dynamic descent/contact与最终论文 clean-commit 正式矩阵仍未授权。

Raw-image multi-frame Planar Board velocity qualification 使用 plan-only commit `346c1ea` 后的代码，只读取既有 design `results/raw_visual_safe_altitude_capture_20260901/combined_s1`。候选生成阶段不读取 Ground Truth；Ground Truth 仅在完整 source 生成后单独重开 Bag 做评分。design raw image=`1426`、accepted multi-board pose=`984`，`W=0.08/0.12/0.16/0.20 s` coverage 均=`99.80%`、best lag均=`0.00 s`，但 RMSE/P95 最优仅 `0.15154/0.24537 m/s`，因此冻结 `RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED`。由于 design gate 失败，`results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1` 未被 evaluator 打开用于 promotion；没有 held-out retuning、追加 seed 或重跑。

Joint image-space Planar Board pose/twist qualification 使用 plan-only commit `f3f61dd` 后的实现，仍只在相同 `combined_s1` design Bag 上做候选生成与评分。raw-corner source generation 无 Ground Truth 参数，GT 仅在 separate scoring pass 中读取。`W=0.10/0.15/0.20 s` 分别得到 velocity RMSE/P95=`0.15861/0.25509`、`0.15581/0.25121`、`0.15157/0.24528 m/s`，三者 coverage 均=`99.80%`、best lag均=`0.00 s`、solver/nonfinite failure=`0`，reprojection P95 均 `<0.72 px`。因 absolute velocity gate 全部失败，冻结 `JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED`；machine-readable `selected_window_s=null`、`held_out=null`、`held_out_accessed_for_promotion=false`，rigid held-out 仍未被用于 promotion。

Joint visual-twist error-source oracle decomposition 使用 plan-only commit `26a6c05` 后的代码，只读取 `combined_s1`。common cohort=`984`，GT pose missing=`0`，ideal projection failure=`0`。B0 精确复现 `0.15157/0.24528 m/s`；O1(real corners+GT camera)=`0.03959/0.06006 m/s`，O2(ideal corners+PX4 camera)=`0.22198/0.25446 m/s`，O3(ideal corners+GT camera)=`0.03904/0.05723 m/s`。O1/O3 best lag均=`0.10 s`。由于 O3 未通过预注册 `RMSE<=0.02/P95<=0.04/best-lag<=0.05` numerical-sanity gate，冻结 `JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT`；planned O1/O2 sensor-layer classification 未正式生效。rigid held-out 未访问，GT 仅用于 offline oracle decomposition。
Constant-twist endpoint-time semantics diagnosis 使用 plan-only commit `59c6680` 后的代码，仍只读取 `combined_s1`，不读取 rigid held-out。O3 current score 精确复现 `982/984`、RMSE/P95=`0.0390366/0.0572264 m/s`、best lag=`0.10 s`；同一 candidate 对 midpoint GT 的 RMSE/P95=`0.0140144/0.0221831 m/s`，对 exact trailing average velocity=`0.0018319/0.0015406 m/s`。同一 causal raw-image timestamp cohort 上的 GT quadratic endpoint fit coverage=`99.7967%`、fit failure=`0`、current-velocity RMSE/P95=`0.0132196/0.0211403 m/s`。因此冻结 `CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED`；GT 只用于 offline time-semantics/model-class diagnosis。

Constant-acceleration joint image-space endpoint-velocity qualification 使用 plan/reference/build checkpoint `21e212e` 后的实现，只在既有 `combined_s1` design Bag 上生成候选并事后读取 GT 评分。`W=0.15/0.20 s` 均得到 `980/984=99.5935%` coverage、solver/nonfinite failure=`0`、best lag=`0.00 s`；reprojection P95=`0.61081/0.61964 px`，但 horizontal endpoint-velocity RMSE/P95=`0.1758805/0.2871670` 与 `0.1804476/0.2954274 m/s`，两者均未通过冻结 `0.10/0.20 m/s` accuracy gate。因此冻结 `CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED`，machine-readable `selected_window_s=null`、`held_out_accessed_for_promotion=false`；`results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1` 未被用于 promotion，没有 hidden window、held-out retuning、追加 seed 或新 SITL。GT 从未进入 candidate generation。同步文档后的 fresh 全工作区回归=`521 tests, 0 errors, 0 failures, 0 skipped`，`git diff --check=PASS`。

Runtime camera-motion compensation consistency diagnosis 使用 plan/reference/build checkpoint `66b165c` 后的实现，仅读取相同 `combined_s1`。runtime offset trajectory 只由 recorded VehicleOdometry + odometry timing provenance + frozen camera extrinsic 生成，GT UAV/camera pose仅用于 offline scoring。固定 `H=0.20 s` 与 offset grid `{-0.100,-0.075,-0.050,-0.025,0,+0.025,+0.050,+0.075,+0.100}s`；zero-offset camera horizontal motion-equivalent RMSE=`0.1159612 m/s`，最佳 `-0.025 s` 为 `0.1121987 m/s`，ratio=`0.967554`，未达到预注册 `<=0.70` material gate，因此冻结 `TIMING_NOT_DOMINANT`。zero-offset body/camera RMSE=`0.1158798/0.1159612 m/s`、relative-rotation RMSE均约 `0.0043846 rad`；camera lever-arm/extrinsic propagation几乎未增加 horizontal short-window error，主要误差已存在于 recorded body translation-motion path。绝对 body/camera position约 `12 m` 为 local-origin/frame offset，只作诊断，不进入 relative-motion classification。rigid held-out 未读取，没有新 SITL 或 production 修改。同步文档后的 fresh 全工作区回归=`522 tests, 0 errors, 0 failures, 0 skipped`，`git diff --check=PASS`。

## 排除的历史批次

以下目录保留为失败或缺陷证据，但生成器会拒绝把它们作为论文输入：

| 目录 | 原因 |
| --- | --- |
| `results/paper_baseline_20x20_20260803` | 冻结前中断，仅完成 4/40 |
| `results/paper_baseline_20x20_20260803_a9d011d` | 批量编排污染证据 |
| `results/paper_baseline_20x20_20260803_a9d011d_clean1` | 时钟修复前、旧仿真提交上的完整基线 |
| `results/paper_ablation_20260804_a9d011d` | SYSTEM_TIME / ROS_TIME 混用缺陷证据 |

## 重建

```bash
python3 scripts/finalize_paper_results.py \
  --smoke results/paper_evaluation_smoke_20260803 \
  --baseline results/paper_baseline_20x20_20260804_71af1cc \
  --ablation results/paper_ablation_20260804_71af1cc \
  --output results/paper_results_v0.1
```

生成器会核对成败计数、30 个 `NOT_APPLICABLE` 槽位、commit、dirty 状态、安全门、`NAV_LAND / Disarm = 0 / 0` 和排除批次。`results/` 不进入 Git；原始 Bag 外部归档和远端同步仍需单独授权。
