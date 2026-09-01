# DeckMotion Position-Innovation Acceleration Information Diagnosis

## 1. 冻结结论

本阶段严格按预注册计划，只读取既有两个 active-control seed1 design Bag；未运行新 SITL、未读取 seed2/3、未修改 production `DeckMotionEstimator`、controller、Landing Window、ROS topic 或 YAML。

冻结结论：

```text
POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED
```

即在真实 production replay timing 下，最新 accepted horizontal position innovation 虽然 causal、低时延且 100% 可用，但其单步方向不能稳定指向 underlying K0 horizontal acceleration error；因此关闭“仅依赖当前 position innovation 修正 acceleration”的路线，不允许在同一数据上继续调 gain/window。

## 2. 数据与 provenance

唯一输入：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

两个 episode 均达到：

```text
production/replay trajectory origins = 622 / 622 exact
strict replay equivalence            = PASS
full-future INNER cohort             = 127 / 114 exact
innovation availability              = 100% / 100%
future innovation usage              = 0 / 0
missing filter-state query           = 0 / 0
rejected estimator update            = 0 / 0
```

K0 current RMSE 也精确复现上一冻结阶段：

```text
combined = 0.3971665641 m/s²
rigid    = 0.3723672141 m/s²
```

因此本结果不是 cohort、source pairing 或 replay drift 造成。

## 3. Innovation reconstruction

replay 只新增 read-only `FILTER_STATE` query，读取 update 前一时刻的 translation state 与 UAV velocity。离线 scorer 使用 production mean propagation 语义重建：

```text
dt = t_k - t_{k-1}
p_rel^- = p_rel,k-1 + Kv_{k-1} dt + 0.5 K0_{k-1} dt²
          - 0.5 (v_uav,k-1 + v_uav,k) dt
r_k = z_rel,k - p_rel^-
q_k = 2 r_k / dt²
```

Ground Truth 只在 causal innovation 已生成后用于 offline scoring。

## 4. 正式结果

| 指标 | combined_s1_control | rigid_body_motion_s1_control | 预注册门 |
| --- | ---: | ---: | ---: |
| innovation availability | 100% | 100% | >=95% |
| median query age | 0.028 s | 0.028 s | <=0.10 s |
| innovation norm RMSE | 0.02161 m | 0.02324 m | diagnostic |
| directional-improving fraction | 39.37% | 47.37% | >=70% |
| projection-oracle/K0 RMSE | 0.89088 | 0.85507 | <=0.70 |

`q` 与 `e_a = a_GT - K0` 的 direction cosine median 分别为：

```text
combined = -0.4463
rigid    = -0.2245
```

两场景均表现为单步 innovation 方向不稳定。即使使用每样本 Ground-Truth oracle：

```text
g* = max(0, dot(e_a,q) / dot(q,q))
a_oracle = K0 + g* q
```

也只能将 current RMSE 从：

```text
0.39717 -> 0.35383 m/s²
0.37237 -> 0.31840 m/s²
```

对应 K0 ratio=`0.89088/0.85507`，明显未通过 `<=0.70` information-content upper-bound gate。

## 5. 解释

该结果说明：

1. 当前瓶颈不是 position innovation availability 或 observation age；
2. 单个 accepted position innovation 同时包含 measurement noise、position/velocity state error 及 acceleration-model mismatch，不能作为稳定的 acceleration-error direction；
3. 因为连 Ground-Truth projection oracle 都不能达到预注册收益，继续在同一数据上调单步 gain/window 没有合理证据基础；
4. 下一阶段应转向结构性 motion-model selection，优先先判断 dynamic deck horizontal motion 是否存在可跨场景复现的窄带/周期结构，再决定是否值得设计显式 harmonic/oscillator state model。

## 6. 安全边界

继续禁止：

- 将 current position innovation 直接接入 production acceleration；
- 在相同两个 Bag 上搜索 gain/window/clipping；
- 修改 Fv/Kv source selection、Kalman noise 或 kinematic-fit window；
- Ground Truth 进入 runtime；
- future horizontal twist / sequence-controller production authority；
- dynamic relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm。

## 7. 回归

阶段代码只增加 replay-only read-only filter-state query、offline scorer 与 regression test。

```text
git diff --check = PASS
full workspace build = PASS
full workspace test = 507 tests, 0 errors, 0 failures, 0 skipped
```
