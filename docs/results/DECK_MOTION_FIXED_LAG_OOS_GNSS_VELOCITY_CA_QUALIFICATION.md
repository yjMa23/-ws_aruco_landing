# DeckMotion Fixed-Lag/OOS GNSS Velocity CA Qualification 结果

## 1. 结论

冻结：

```text
DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED
```

当前 5 Hz deck GNSS velocity route 在 DeckMotion 9-state CA 上即使采用 causal fixed-lag/out-of-sequence historical replay，也没有通过预注册 acceleration phase gate，因此停止该 route；不得继续在相同 design Bag 上调整 `sigma_v`、延迟、history、event ordering 或 fusion 权重。

## 2. 数据与边界

只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

两轮 manifest 均为：

```text
gnss_profile = ideal
```

未生成新 SITL，未读取 seed2/3，未修改 production estimator/controller/Landing Window/state machine。Ground Truth 只用于 raw-source 与 acceleration offline scoring。

## 3. Provenance

全部 PASS：

- production DeckMotion strict replay：`622/622` exact / episode；
- Python recorded-input CA ↔ C++ K0：最大 acceleration 差约 `1e-14 m/s²`；
- full-future INNER cohort：combined=`127`、rigid=`114`；
- K0 RMSE/shared：`0.3971665641/10`、`0.3723672141/15`；
- ideal same-sample V0：`0.082527282/0.15/63`、`0.085869357/0.15/54`；
- latest-arrival G0：`0.1573692953/0.25/51`、`0.1674547979/0.30/46`；
- raw GNSS velocity value RMSE：两个 episode 均 `0`；
- future release/sample usage=`0`；
- duplicate GNSS identity=`0`；
- replay failure/nonfinite=`0`。

因此本阶段失败不能归因于 provenance 漂移、GNSS value noise 或 Ground-Truth leakage。

## 4. OOS0 结果

固定：

```text
sigma_v = 0.10 m/s
```

每个 source query 只使用截至最近 production-accepted visual INPUT 已经 release 的 GNSS measurement；measurement 到达后按 header/sample time 插回历史，重放同一 CA position/UAV-origin event sequence，并在当前 accepted visual sample time输出 source。

| 指标 | combined | rigid |
|---|---:|---:|
| availability | `100%` | `100%` |
| current acceleration RMSE | `0.1717973 m/s²` | `0.1684486 m/s²` |
| RMSE/K0 | `0.43256` | `0.45237` |
| best lag | **`0.30 s`** | **`0.30 s`** |
| current-ZOH shared | `48/127` | `46/114` |
| required shared | `>=20` | `>=30` |
| future release/sample use | `0/0` | `0/0` |
| replay/nonfinite failure | `0/0` | `0/0` |
| material-recovery gate | **FAIL** | **FAIL** |

RMSE 与 shared gate均通过，但两个 episode 都稳定失败于：

```text
best lag <= 0.15 s
```

## 5. Timing / rate 证据

OOS replay中最近可用 GNSS sample age P95：

```text
combined = 0.192 s
rigid    = 0.176 s
```

每个 query 使用的历史 GNSS update中位数约：

```text
combined = 78
rigid    = 77.5
```

完整 correctness-first replay P95 计算量约：

```text
combined = 76.5 ms
rigid    = 78.6 ms
```

该计算量只是离线 full-history replay成本，不代表 ring-buffer runtime实现成本；但由于 scientific gate 已失败，不再进入 runtime优化。

## 6. 与 G0/V0 的关系

三个结果形成清晰分层：

```text
K0 position-only:
  lag >= about 0.30 s

G0 5 Hz ideal GNSS latest-arrival:
  RMSE显著改善，但 lag = 0.25/0.30 s

OOS0 5 Hz ideal GNSS historical update:
  RMSE显著改善，但 lag = 0.30/0.30 s

V0 same-sample ideal deck velocity at visual events:
  lag = 0.15/0.15 s，完整 gate PASS
```

因此：

1. deck velocity **value quality**不是当前 5 Hz GNSS失败原因；
2. 将已经到达的 5 Hz measurement插回历史 sample time也不足以恢复 V0；
3. V0 的主要优势来自更及时/更密集的 first-derivative information，而不是单纯 OOS算法；
4. 当前普通 5 Hz GNSS velocity route关闭。

这也与项目安全边界一致：普通 GNSS 保持粗引导/视觉捕获/下降前恢复用途，不进入最终视觉精降 production path。

## 7. 下一步

下一阶段不再研究当前 5 Hz GNSS fusion。应先审计已经存在的 direct visual relative-velocity / fitted-velocity 负结果，判断是否已经覆盖“高频视觉 first derivative → deck velocity observation”这一信息路径。

若现有负证据只覆盖旧 TargetStateEstimator/control objective，而未覆盖 DeckMotion CA velocity-observation architecture，则下一阶段应先保存独立 plan/reference/build，并做 frozen-data visual first-derivative information qualification；若已有等价 architecture-level 负证据，则应停止 estimator-local rescue，转向新的可运行非-GNSS first-derivative sensing/measurement architecture。

Dynamic relative/final descent、touchdown/contact、Landing Window hard source change、future horizontal twist、`NAV_LAND` 与 automatic Disarm继续禁止。

## 8. Regression

OOS event/origin/causality/classification unit regression：`12/12 PASS`。

完整 workspace regression：`513 tests, 0 errors, 0 failures, 0 skipped`。
