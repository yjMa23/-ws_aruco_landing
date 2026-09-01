# DeckMotion Singer Acceleration Model Diagnosis Result

## 1. 冻结结论

本阶段严格按预注册计划，只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

未运行新 SITL、未读取 seed2/3、未修改 production `DeckMotionEstimator`、controller、Landing Window、ROS topic 或 YAML。

冻结结论：

```text
SINGER_ACCELERATION_MODEL_NOT_SUPPORTED
```

即把 production white-jerk CA 的 acceleration random walk：

```text
a_dot = w_j
```

改为同一 white-jerk driving intensity 下的 first-order Gauss-Markov / Singer prior：

```text
a_dot = -a/tau + w_j
```

不能在两个 design episode 上同时显著降低 current acceleration RMSE、消除约 `0.30 s` phase lag并提高 frozen current-ZOH shared-control overlap。

## 2. Provenance

两个 episode 均：

```text
strict production replay = 622/622 exact
full-future INNER cohort  = 127 / 114 exact
candidate availability    = 100%
future/GT candidate input = 0
nonfinite candidate       = 0
```

K0 baseline 精确复现：

```text
combined K0 RMSE = 0.3971665641 m/s²
rigid K0 RMSE    = 0.3723672141 m/s²
K0 current-ZOH shared = 10 / 127, 15 / 114
```

因此结论不是 replay/cohort drift。

## 3. Candidate implementation

候选完全离线，使用 exact Singer transition 与 Van Loan process covariance。保持：

- 同一 `[p,v,a]` state；
- production `linear_jerk_std_mps3`；
- 同一 position measurement covariance；
- 同一 initial covariance；
- 同一 UAV trapezoidal origin compensation；
- 同一 maximum-dt substep；
- production replay status 冻结的 accepted/reinitialize measurement sequence。

Candidate NIS 只做诊断，不允许自行拒绝 production 已接受 measurement。

预注册共享 tau grid：

```text
0.25, 0.50, 1.00, 2.00, 4.00 s
```

没有插值、外扩或 scenario-specific tau。

## 4. Formal results

### combined_s1_control

| tau / s | RMSE / m/s² | RMSE/K0 | best lag / s | current-ZOH shared | local pass |
| ---: | ---: | ---: | ---: | ---: | --- |
| 0.25 | 0.428283 | 1.078345 | 0.30 | 10/127 | FAIL |
| 0.50 | 0.373966 | 0.941585 | 0.30 | 18/127 | FAIL |
| 1.00 | 0.351496 | 0.885008 | 0.30 | 14/127 | FAIL |
| 2.00 | 0.359552 | 0.905293 | 0.30 | 18/127 | FAIL |
| 4.00 | 0.373769 | 0.941088 | 0.30 | 13/127 | FAIL |

预注册门要求：

```text
RMSE/K0 <= 0.80
best lag <= 0.15 s
shared >= 15/127
```

虽然 tau=`0.50/2.00 s` shared 达到 18，但 RMSE ratio 与 lag 均失败；最小 RMSE 的 tau=`1.00 s` 也只有 `0.885×K0`，且 best lag 仍 `0.30 s`。

### rigid_body_motion_s1_control

| tau / s | RMSE / m/s² | RMSE/K0 | best lag / s | current-ZOH shared | local pass |
| ---: | ---: | ---: | ---: | ---: | --- |
| 0.25 | 0.436711 | 1.172797 | 0.30 | 8/114 | FAIL |
| 0.50 | 0.372215 | 0.999590 | 0.30 | 12/114 | FAIL |
| 1.00 | 0.338573 | 0.909246 | 0.30 | 18/114 | FAIL |
| 2.00 | 0.339918 | 0.912857 | 0.30 | 15/114 | FAIL |
| 4.00 | 0.351204 | 0.943167 | 0.30 | 17/114 | FAIL |

预注册门要求：

```text
RMSE/K0 <= 0.80
best lag <= 0.15 s
shared >= 23/114
```

五个 tau 均未接近完整 gate。最好 current RMSE 约为 tau=`1.00 s` 的 `0.33857 m/s²`，但仍是 `0.909×K0`，best lag 仍 `0.30 s`，shared 只有 `18/114`。

## 5. 解释

关键负结果是：

```text
all 10 episode×tau best-lag results = 0.30 s
```

Singer prior 可以轻微改变 acceleration amplitude/current RMSE，但没有把已冻结的 lag-dominant 结构移向 `<=0.15 s`。因此当前约 `0.30 s` phase lag 不能合理归因于“CA acceleration persistence 太强、只需一阶 correlation decay”这一单一结构错误。

同时，shared-control overlap 没有出现足以授权 held-out replay 的提升：combined 最多 `18/127`，rigid 最多 `18/114`；rigid 预注册最低要求为 `23/114`。

因此：

```text
Singer route = CLOSED
held-out seed2/3 Singer replay = NOT AUTHORIZED
production source switch = NOT AUTHORIZED
```

不得继续加密 tau grid、调 `linear_jerk_std_mps3`、measurement noise 或按 scenario 选择 tau。

## 6. 历史结构路线边界

本阶段开始前已重新审计历史证据：harmonic/spectral family 在 commit `8992dff` 已有更强的 oracle-frequency upper bound。即使 offline fit 直接获得仿真真实 NED 周期 `[6,10] s`，best tested velocity worst-P95 仍约 `0.266 m/s`，因此 online frequency identification 已冻结为不推进。Singer 失败后也不得回退重复 harmonic/spectral route。

## 7. 安全边界

继续禁止：

- Ground Truth 进入 runtime；
- Fv/Kv/Singer acceleration runtime source switch；
- future horizontal velocity/acceleration production authority；
- 修改 Landing Window `0.15 m / 0.15 m/s / 1.00 s`；
- dynamic relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm。

## 8. 回归

Singer exact discretization、CA limit、UAV-origin compensation、production-status measurement semantics 和 classification regression 已 `9/9 PASS`。提交前 fresh 全工作区回归为 `508 tests, 0 errors, 0 failures, 0 skipped`，`git diff --check=PASS`。
