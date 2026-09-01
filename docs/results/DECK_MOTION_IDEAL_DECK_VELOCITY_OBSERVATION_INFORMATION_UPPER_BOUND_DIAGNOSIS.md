# DeckMotion Ideal Deck-Velocity Observation Information Upper-Bound Diagnosis Result

## 1. 冻结结论

本阶段严格只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

未运行新 SITL、未读取 seed2/3、未修改 production estimator/controller/YAML/ROS topic。

冻结结论：

```text
IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED
```

即在 production accepted visual sample clock 上，给 CA state 的 horizontal `v_deck` 增加同 sample-time 的 ideal deck-velocity observation，即使 measurement covariance 只按固定 `σ_v=0.10 m/s` 信任，也能在两个 design episode 同时通过预注册 acceleration RMSE / lag / shared-control gate。

这是 information-architecture 正结果，不是 runtime sensor/source 授权。velocity measurement value 仍来自 offline Ground Truth。

## 2. Provenance

两个 episode 均：

```text
strict C++ production replay = 622/622 exact
Python recorded-input CA vs C++ K0 = exact
full-future INNER = 127 / 114 exact
K0 RMSE = 0.3971665641 / 0.3723672141 m/s²
K0 current-ZOH shared = 10 / 15
ideal position coverage = 100%
ideal UAV velocity coverage = 100%
ideal deck velocity coverage = 100%
future source usage = 0
```

上一阶段 U1/U2 frozen metrics也在本 scorer 中精确复现，因此不存在 cross-stage scorer drift。

## 3. Fixed candidates

### V0

```text
recorded relative position
recorded UAV origin velocity
production position R/F/Q
ideal deck horizontal velocity observation
σ_v = 0.10 m/s
```

### V1

```text
ideal relative position
ideal UAV horizontal origin velocity
production position R/F/Q
ideal deck horizontal velocity observation
σ_v = 0.10 m/s
```

### V2

```text
V1 input semantics
production position R
ideal deck horizontal velocity observation
σ_v = 1e-6 m/s
```

没有运行其它 velocity std。

## 4. Formal result

预注册 material gate：

```text
availability >= 95%
future usage = 0
current acceleration RMSE/K0 <= 0.60
best lag <= 0.15 s
current-ZOH shared >= 20 / 30
```

所有 V0/V1/V2 availability=`100%`、future usage=`0`、missing velocity observation=`0`、nonfinite=`0`。

### combined_s1_control

| candidate | RMSE / m/s² | RMSE/K0 | best lag | shared | pass |
| --- | ---: | ---: | ---: | ---: | --- |
| V0 | `0.082527` | `0.20779` | `0.15 s` | `63/127` | PASS |
| V1 | `0.086816` | `0.21859` | `0.20 s` | `64/127` | FAIL: lag |
| V2 | `0.020775` | `0.05231` | `0.05 s` | `77/127` | PASS |

V0 velocity updates=`934`，missing=`0`。

### rigid_body_motion_s1_control

| candidate | RMSE / m/s² | RMSE/K0 | best lag | shared | pass |
| --- | ---: | ---: | ---: | ---: | --- |
| V0 | `0.085869` | `0.23060` | `0.15 s` | `54/114` | PASS |
| V1 | `0.084935` | `0.22809` | `0.20 s` | `62/114` | FAIL: lag |
| V2 | `0.018433` | `0.04950` | `0.05 s` | `71/114` | PASS |

V0 velocity updates=`936`，missing=`0`。

## 5. Interpretation

### 5.1 First-derivative information breaks the position-only trade-off

V0 在两个场景同时通过完整 gate，而 production K0 的 shared 只有 `10/15`。这说明 current acceleration bottleneck 不是 CA `[p,v,a]` model 本身缺乏足够状态自由度，而是 `v_deck` 缺少直接、及时的 first-derivative information。

V0 并没有使用 ideal relative position 或 ideal UAV-origin input，仍保留 recorded visual/UAV inputs；仅新增 deck velocity observation就把 RMSE降低约 77–79%，并把 best lag从至少约 `0.30 s` 降到 gate边界 `0.15 s`。

### 5.2 V1 lag略差不否定 V0 正结论

V1 使用 ideal position/origin 后 current RMSE仍非常低、shared更高，但 best lag=`0.20 s`，因此按预注册完整 gate失败。分类规则按 V0→V1→V2 优先；V0两个场景已同时通过，所以正式分类仍为 `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`。

这也说明各 channel 的 covariance/consistency 会改变 posterior phase，不应根据单一 RMSE结果事后组合 ideal inputs或调权重。

### 5.3 `σ_v=0.10 m/s` 是 trust scale，不是实际 source quality

V0 的 measurement value来自无噪声 Ground Truth，只是 measurement covariance固定为 `0.10 m/s`。因此本结果只证明：

```text
同 sample-time、足够准确的 deck velocity value
+ 0.10 m/s 量级 measurement trust
```

在该 observer architecture 中具有足够 information leverage。

它不证明现有 GNSS、Fv、Kv 或任何 runtime velocity source满足这一条件。

## 6. 与既有负结果的关系

既有结果仍有效：

- fitted deck velocity Fv current RMSE约 `0.248/0.241 m/s`，冻结 `FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED`；
- underlying CA-KF velocity Kv current RMSE约 `0.197/0.195 m/s`，未通过 source-dominance gate，冻结 `UNDERLYING_KF_VELOCITY_NOT_SUPPORTED`；
- noisy GNSS current/fixed-lag fusion 在既有 estimator architecture 中也未通过各自 gate。

因此不能把 V0 正结果解释为“直接把任一现有 velocity source接进去即可”。下一步必须先做独立 runtime-observable source qualification，严格比较 value accuracy、sample/release timing、causal availability及其作为 DeckMotion velocity observation后的 acceleration-level效果。

## 7. 安全边界

继续禁止：

- Ground Truth runtime usage；
- production deck velocity source switch；
- GNSS直接进入最终精确下降；
- Fv/Kv runtime source switch；
- position/velocity R/Q事后调参；
- Landing Window threshold修改；
- dynamic relative/final descent、touchdown/contact；
- future horizontal twist production authority；
- `NAV_LAND` / automatic Disarm。

## 8. Regression

velocity-observation interpolation/update/Joseph/status/classification regression=`12/12 PASS`。

完整 workspace regression=`511 tests, 0 errors, 0 failures, 0 skipped`。
