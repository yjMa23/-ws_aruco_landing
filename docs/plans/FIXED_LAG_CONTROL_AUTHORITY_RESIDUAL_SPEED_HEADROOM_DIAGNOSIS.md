# Fixed-Lag Control-Authority Residual Speed Headroom Diagnosis Plan

## 1. 目的

velocity-only fixed-lag active candidate 在 seed1 design A/B 中改善了 tracking，但没有把 formal GT readiness 推过冻结 `1.00 s` dwell；后续 position-control increment 又以约 `2.44e-05 m` 的 aggregate one-step position effect 失败。control Bag residual events 中 `SPEED_ONLY=21/26`，因此下一最高价值问题不再是 position state，而是：

```text
为什么已经使用 fixed-lag reconstructed relative velocity 后，relative-speed break 仍占主导？
```

本阶段只做离线 upper-bound decomposition，不运行新 SITL，不改 production controller，不读取 held-out seed2/3。

## 2. 冻结输入

只读取：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

禁止读取：

```text
combined_s2 / combined_s3
rigid_body_motion_s2 / rigid_body_motion_s3
static / rollpitch challenge Bags
```

## 3. cohort

复用上一阶段已冻结定义：

- formal GT-safe streak `>=0.20 s`；
- 在 `1.00 s` required dwell 前被打断；
- 每个 residual event 只取最后 `0.20 s` tail；
- Ground Truth 只用于 offline classification/scoring。

预期已有：

```text
combined control tail = 60 samples
rigid control tail    = 62 samples
aggregate             = 122 samples
```

若重新严格配对后有效 cohort `<20 samples` 或只覆盖 `<2 episodes`，冻结 `INSUFFICIENT_RESIDUAL_SPEED_COHORT` 并停止。

## 4. 保持不变的 production 契约

每个 counterfactual solve 都必须保持：

- current horizontal relative position = production estimated position；
- previous control = telemetry 中上一周期真实发送 acceleration；
- MPC horizon/cost/limits = frozen production config；
- maximum acceleration=`1.5 m/s^2`；
- maximum per-cycle increment=`0.25 m/s^2`；
- no future horizontal velocity/acceleration；
- no Landing Window change；
- no descent/contact。

## 5. 预注册 variants

### V0 — runtime fixed-lag velocity candidate replay

使用 control-authority telemetry：

```text
candidate_vrel_n/e
previous_actual_control_n/e
selected_control_n/e
```

ROS-free helper 必须复现 selected control。V0 是 provenance baseline。

### O1 — oracle current relative velocity only

只替换：

```text
candidate_vrel -> Ground-Truth current relative velocity
```

position、production deck acceleration、previous actual control、constraints 全部保持 V0。

用途：测量 active fixed-lag reconstruction 尚未消除的 current-relative-velocity control headroom。

### O2 — oracle deck acceleration only

保持 runtime candidate relative velocity，只替换：

```text
production deck acceleration disturbance -> Ground-Truth deck acceleration
```

用途：判断 residual speed 是否主要由 disturbance estimate 错误造成。

### O3 — oracle relative velocity + oracle deck acceleration

同时替换 O1/O2 两项，作为当前 Relative-MPC 结构在“current velocity + disturbance”信息层面的离线上界；position 仍保持 production estimated value。

## 6. primary metrics

每个样本计算：

1. candidate velocity state error：

```text
||v_rel,V0 - v_rel,GT||
```

2. helper replay selected-control error；
3. O1/O2/O3 command 是否 solve、finite、满足 acceleration/slew contract；
4. command delta 相对 V0 的范数；
5. 单步真实 relative-speed：

```text
v_rel[k+1] = v_rel,GT[k] + dt * (a_deck,GT[k] - u[k])
```

6. V0 minus Oi one-step true-speed reduction；
7. acceleration-bound / increment-bound fraction。

## 7. 固定判据

provenance gate：

```text
V0 selected-control replay P95 <= 0.03 m/s^2
```

material speed headroom：

```text
improving if V0 - Oi > 0.005 m/s
worsening if V0 - Oi < -0.005 m/s
```

某 variant 视为有 material headroom，要求：

```text
aggregate improving fraction >= 70%
aggregate worsening fraction <= 15%
aggregate mean reduction >= 0.005 m/s
both episodes mean reduction > 0
solve/contract failure = 0
```

## 8. 分类规则

按以下固定顺序分类，不做阈值搜索：

### `RESIDUAL_SPEED_RECONSTRUCTION_LIMITED`

O1 material PASS，且 O1 已解释 O3 aggregate mean reduction 的 `>=80%`。

### `RESIDUAL_SPEED_DISTURBANCE_MODEL_LIMITED`

O2 material PASS，且 O2 已解释 O3 aggregate mean reduction 的 `>=80%`。

### `RESIDUAL_SPEED_MIXED_STATE_DISTURBANCE_LIMITED`

O3 material PASS，但 O1/O2 均不能单独解释 `>=80%` O3 effect。

### `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED`

O3 仍不满足 material gate，同时 residual-tail 中 O3 acceleration 或 increment binding fraction `>=50%`。

### `RESIDUAL_SPEED_NO_ACTIONABLE_CURRENT_INPUT_HEADROOM`

O3 不满足 material gate且 binding `<50%`；说明 current velocity/disturbance 这两个输入即使 oracle 化也没有足够 command-level leverage。

若上述分类因 provenance 或 cohort gate 失败，冻结相应 `INSUFFICIENT/PROVENANCE_FAILED`，不继续解释。

## 9. 禁止事项

本阶段禁止：

- 新 SITL；
- 读取 seed2/3；
- 重拟合 fixed-lag velocity/position coefficients；
- 调 Landing Window `0.15/0.15/1.00`；
- 调 MPC weights、horizon、acceleration/slew limits；
- 引入 future horizontal twist；
- 修改 production estimator；
- 动态下降、接触、`NAV_LAND`、automatic Disarm。

## 10. 退出门

本阶段只允许输出一个冻结 bottleneck classification 和对应证据。只有当 O1/O2/O3 中某个结构显示清晰 material headroom，才允许另开后续 plan 讨论最小 runtime candidate；否则关闭当前 fixed-lag current-input control-authority 分支，返回更上游的动态 readiness 结构问题。
