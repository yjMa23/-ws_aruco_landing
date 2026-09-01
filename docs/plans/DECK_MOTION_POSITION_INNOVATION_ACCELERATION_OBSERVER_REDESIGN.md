# DeckMotion Position-Innovation Acceleration Observer Redesign Plan

## 1. 目的

上一阶段冻结：

```text
UNDERLYING_KF_VELOCITY_NOT_SUPPORTED
```

现有 fitted velocity `Fv` 与 underlying CA-KF velocity `Kv` 都不足以作为新的 acceleration observer measurement source。下一阶段不再围绕 velocity source 做参数修补，而是回到 DeckMotionEstimator 已经直接接收的 position measurement / innovation，先回答：

```text
在真实 replay event timing 下，accepted horizontal position innovation
是否包含足够强、足够因果的 current acceleration-error 信息？
```

只有该信息门通过，才允许设计新的 dedicated acceleration-state observer；本阶段本身不修改 production estimator 输出。

## 2. 数据边界

第一阶段严格只读取：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

禁止：

- 新 SITL；
- seed2/3；
- PRIMARY/其他 Bag；
- 修改 `linear_jerk_std_mps3`、measurement noise、fit window；
- Fv/Kv runtime source switch；
- Landing Window/controller 参数变化。

## 3. Replay-only 观测量

只允许在 `deck_motion_estimator_replay` 增加 read-only `FILTER_STATE` query，输出 update 前一时刻的：

```text
sample_time
relative position p_rel
underlying Kv
underlying K0 acceleration
```

不得增加 production ROS topic/parameter，不得改变 estimator update/predict/source selection。

正式 replay 输入中 `INPUT` 已包含当前 relative position measurement `z_rel,k` 与 UAV velocity `v_uav,k`。利用前一 update 的 `v_uav,k-1`，按 production mean propagation 语义重建：

```text
dt = t_k - t_{k-1}
p_rel^- = p_rel,k-1 + Kv_{k-1} dt + 0.5 K0_{k-1} dt^2
          - 0.5 (v_uav,k-1 + v_uav,k) dt
r_k = z_rel,k - p_rel^-
```

只保留正式 replay 中被 estimator 接受的 monotonic update；初始化、reinitialize、reject 不进入 innovation source。

## 4. 零调参 causal information test

定义 dimensionally normalized innovation acceleration direction：

```text
q_k = 2 r_k / dt^2
```

`q_k` 不是 production acceleration estimate，只用于判断 position residual 是否指向 K0 acceleration error。

在既有 full-future INNER cohort `127/114` 上，以每个 query 可用的最新 causal accepted innovation 为 source，并令：

```text
e_a = a_GT - K0
```

Ground Truth 只在 source 生成之后用于 offline scoring。

报告：

- strict replay provenance；
- full-future cohort exact count；
- innovation source availability；
- future source usage；
- innovation age；
- `q` 与 `e_a` 的 direction cosine distribution；
- `dot(q,e_a)>0` directional-improving fraction；
- 仅用于 information upper bound 的 nonnegative scalar projection oracle：

```text
g* = max(0, dot(e_a,q) / dot(q,q))
a_oracle = K0 + g* q
```

并报告 oracle/K0 current RMSE ratio。`g*` 每样本使用 GT，只是 offline information-content upper bound，绝不进入 runtime。

## 5. 预注册分类门

### `POSITION_INNOVATION_ACCELERATION_INFORMATION_SUPPORTED`

两个 episode 必须同时：

```text
strict replay provenance PASS
full-future cohort exact = 127 / 114
innovation availability >= 95%
future innovation usage = 0
median innovation age <= 0.10 s
directional-improving fraction >= 70%
projection-oracle RMSE <= 0.70 * K0 current RMSE
```

该结论只允许进入下一阶段的 fixed-architecture dedicated observer design；不授权 production estimator 修改。

### `POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED`

若 provenance PASS 且两个 episode 都未通过完整 information gate，则关闭“仅依赖当前 position innovation 修正 acceleration”的路线，转向结构性模型选择（例如显式周期/频域或外部 motion model），不得继续在同一数据上调 gain/window。

### `POSITION_INNOVATION_ACCELERATION_INFORMATION_MIXED`

一场景通过、一场景失败时冻结 mixed，不通过 scenario-specific 参数统一结果。

### `POSITION_INNOVATION_ACCELERATION_PROVENANCE_FAILURE`

若 replay、cohort、causal source pairing 不能精确复现，先修诊断链。

## 6. Correctness gates

- 不修改 `DeckMotionEstimator` production state/output；
- replay query 只读且 query insertion 不改变既有 P/C/G/A/K/V record；
- K0 baseline 必须复现上一阶段 `0.39717/0.37237 m/s²`；
- full-future cohort exact `127/114`；
- strict replay exact `622/622`；
- parser/formula/classification regression PASS；
- full workspace build/test PASS；
- 完成后同步 result/overview/operations/data provenance/README/next plan，并提交 clean checkpoint。

## 7. 安全边界

- Ground Truth 只用于 offline scoring/oracle upper bound；
- 不运行 held-out seed2/3，除非本阶段 information gate 先 PASS；
- 不修改 production estimator/controller；
- future horizontal twist、sequence-controller shadow 未授权；
- dynamic relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm 继续禁止。
