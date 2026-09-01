# DeckMotion Singer Acceleration Model Diagnosis Plan

## 1. 目的

当前 acceleration 诊断已连续排除：

```text
quadratic-fit acceleration override
causal K0 jerk forecast
velocity-assisted observer
fitted/KF velocity source reuse
current position-innovation direct correction
harmonic oracle-frequency family
```

已冻结的关键正证据仍是：

```text
K0 current horizontal acceleration RMSE = 0.39717 / 0.37237 m/s²
K0 error is lag-dominant to at least about 0.30 s
GT current acceleration ZOH restores almost all structural shared-control feasibility
```

本阶段只回答一个未验证的最小结构问题：

```text
在不改变 measurement、white-jerk driving intensity、accepted input sequence
和 controller 的前提下，把 CA acceleration random walk 改成
first-order Gauss-Markov / Singer acceleration correlation prior，
是否能同时降低 current acceleration error 与 phase lag？
```

本阶段只做 offline replay model diagnosis，不修改 production `DeckMotionEstimator`。

## 2. 数据边界

只读取：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

禁止：

- 新 SITL；
- seed2/3；
- PRIMARY/其他 Bag；
- scenario-specific tau；
- 修改 `linear_jerk_std_mps3`；
- 修改 measurement covariance / innovation gate；
- 修改 initial covariance；
- 修改 kinematic fit；
- 修改 Landing Window/controller/PX4 参数。

## 3. Candidate family

每个轴使用同一 3-state：

```text
x = [p, v, a]^T
p_dot = v
v_dot = a
a_dot = -a / tau + w_j
```

其中 `w_j` 使用与 production CA-KF 相同的 continuous white-jerk driving intensity：

```text
q_j = linear_jerk_std_mps3²
```

position measurement、initial state/covariance、UAV-origin trapezoidal displacement compensation 全部匹配 production semantics。

### 3.1 预注册 tau grid

只允许：

```text
tau = 0.25, 0.50, 1.00, 2.00, 4.00 s
```

该固定 log-like grid 围绕已冻结“至少约 0.30 s lag”覆盖 fast-decay 到 near-CA correlation scale；不得看到结果后插值、外扩或按场景选 tau。

Production CA-KF (`tau = infinity`) 只作为 baseline，不参与 candidate grid。

## 4. Replay isolation

候选 replay 必须：

1. 使用 formal replay 中完全相同的 INPUT sample time、relative position measurement 和 UAV velocity；
2. 初始化语义与 production 一致：`p=z`, `v=v_uav`, `a=0`，initial covariance 相同；
3. 使用 production `maximum_sample_dt_s` 分步 propagation；
4. 每个完整 observation interval 后按 production 语义扣除：

```text
0.5 * (v_uav_prev + v_uav_now) * dt
```

5. measurement update 使用同一 horizontal/vertical covariance；
6. **accepted measurement set 由 production replay status 冻结**：候选不因自身 NIS 重新选择样本；candidate NIS 只做 secondary diagnostic；
7. reinitialize/reset 事件严格跟随 production status；
8. Ground Truth 只在 candidate state 已生成后用于 scoring。

## 5. Formal cohort 与 baseline provenance

必须精确复现：

```text
strict production replay = 622/622 per episode
full-future INNER cohort  = 127 / 114
K0 RMSE                   = 0.3971665641 / 0.3723672141 m/s²
K0 current-ZOH shared     = 10 / 127, 15 / 114
```

任一不满足则 classification 直接为 provenance failure，不允许评价 Singer candidate。

## 6. Scoring

对每个共享 tau、每个 episode 报告：

- candidate availability；
- nonfinite count；
- candidate NIS distribution；
- current horizontal acceleration RMSE/P95/max；
- candidate/K0 current RMSE ratio；
- fixed lag-grid `{0,0.05,...,0.30}s` best lag；
- best-lag RMSE；
- current-ZOH shared-control feasible count；
- shared-count/K0 ratio。

### 6.1 Shared tau selection rule

对五个 tau 计算：

```text
worst_rmse_ratio(tau) = max(ratio_combined, ratio_rigid)
worst_best_lag(tau)   = max(best_lag_combined, best_lag_rigid)
```

先按第 7 节完整 episode gate 判断每个 tau 是否在**两个场景同时 PASS**。若 shared-passing tau 集合非空，只在该集合内按以下固定顺序选择唯一 design candidate：

1. 最小 `worst_rmse_ratio`；
2. 若差值 `<=1e-6`，选更小 `worst_best_lag`；
3. 若仍相同，选更小 tau。

shared-control count 只作为预注册 eligibility gate，不作为通过后的 ranking 指标；不得看到结果后改阈值或从 failing tau 中挑另一个。若无 shared-passing tau，则不选择 production candidate。

## 7. 预注册 promotion gate

### `SINGER_ACCELERATION_MODEL_SUPPORTED_FOR_HELD_OUT_REPLAY`

选中的**同一个共享 tau**必须在两个 episode 同时满足：

```text
availability >= 95%
future/GT candidate input usage = 0
current acceleration RMSE <= 0.80 * K0 RMSE
best lag <= 0.15 s
current-ZOH shared count >= 1.50 * K0 shared count
```

即至少：

```text
combined shared >= 15 / 127
rigid shared    >= 23 / 114
```

并且 candidate NIS 必须 finite；不得靠删除 high-NIS measurement 达标。

PASS 只授权下一阶段读取 held-out seed2/3 做固定 tau replay qualification；仍不授权 production source switch。

### `SINGER_ACCELERATION_MODEL_NOT_SUPPORTED`

若 provenance PASS 但没有任何一个共享 tau 通过完整 promotion gate，则关闭 Singer route；禁止继续加密 tau grid、调 jerk noise、measurement noise 或按场景选择 tau。

### `SINGER_ACCELERATION_MODEL_MIXED`

若存在 scenario-specific tau 能通过，但没有单个共享 tau 两场景同时通过，则冻结 mixed；不允许 scenario-aware runtime switch。

### `SINGER_ACCELERATION_MODEL_PROVENANCE_FAILURE`

formal replay、cohort、K0 RMSE/shared baseline 任一不能精确复现时，先修诊断链。

## 8. Correctness gates

- 新实现优先放在 Python offline scorer，不修改 production C++ estimator；
- exact Singer discretization 使用 matrix exponential / Van Loan covariance，不用 Euler approximation；
- `tau -> very large` 的 transition/process covariance 必须数值逼近 production CA model；
- production status-driven accepted/reinitialize semantics 有单元测试；
- tau selection/classification 有单元测试；
- `git diff --check` PASS；
- full workspace build/test PASS；
- 完成后同步 result、SYSTEM_OVERVIEW、OPERATIONS、DATA_PROVENANCE、README、package README、docs index、NEXT_DEVELOPMENT_PLAN，并提交 clean checkpoint。

## 9. 安全边界

- Ground Truth 只用于 offline scoring/control-feasibility calculation；
- candidate 不进入 ROS/runtime；
- 不修改 production DeckMotionEstimator velocity/acceleration source；
- 不修改 Landing Window `0.15 m / 0.15 m/s / 1.00 s`；
- future horizontal twist、sequence-controller shadow、relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm 继续禁止。
