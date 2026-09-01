# Dynamic Readiness Constrained Oracle Feasibility

## 1. 冻结结论

本阶段只读取两个既有 active-control seed1 design Bag，不运行新 SITL，不读取 seed2/3，不修改 scenario、Landing Window、MPC 参数或 acceleration/slew limits。

冻结结论：

```text
DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS
```

在 production frozen：

```text
maximum acceleration = 1.5 m/s^2
maximum increment    = 0.25 m/s^2 per 0.05 s cycle
horizon              = 1.00 s
```

下，两个 dynamic design episode 都存在大量 **INNER_CONSERVATIVE** 1 s feasible starts。由于 INNER component-wise box 是真实二维圆 readiness constraint 的严格内包络，这构成“真实圆约束存在 admissible control sequence”的充分证据。

因此当前 dynamic readiness 未达到 1 s 不是由上述 acceleration/slew limits 在物理上必然造成；仍存在结构性 control headroom。但该结果使用 future Ground Truth deck acceleration 作为 offline oracle，只证明可达性，不授权任何 future Ground Truth/runtime preview，也不授权下降。

## 2. 数据与 Ground Truth 边界

唯一输入：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

Ground Truth 仅用于 offline：

- start-time horizontal relative position/velocity；
- future 1 s deck horizontal acceleration disturbance；
- feasibility upper/lower-bound calculation。

上一周期 control 使用 runtime telemetry 中真实发送 acceleration。

## 3. 动力学

两轴独立：

```text
p[k+1] = p[k] + dt*v[k] + 0.5*dt^2*(a_deck[k] - u[k])
v[k+1] = v[k] + dt*(a_deck[k] - u[k])
```

冻结：

```text
dt = 0.05 s
steps = 20
|u_axis| <= 1.5 m/s^2
|u_axis[k]-u_axis[k-1]| <= 0.25 m/s^2
```

LP 使用 `scipy.optimize.linprog(method="highs")`，objective 为零，仅求 feasibility。

## 4. 双包络语义

真实条件：

```text
||p_xy||_2 <= 0.15 m
||v_rel_xy||_2 <= 0.15 m/s
```

### OUTER_RELAXED

```text
|p_x|,|p_y| <= 0.15
|v_x|,|v_y| <= 0.15
```

为真实圆约束外包络。OUTER 不可行 => 真实圆必不可行。

### INNER_CONSERVATIVE

```text
component limit = 0.15/sqrt(2) = 0.106066...
```

为真实圆约束内包络。INNER 可行 => 真实圆一定可行。

## 5. solver correctness

合成测试：

1. zero state + zero disturbance => OUTER/INNER feasible；
2. initial state 超 OUTER => infeasible；
3. constant disturbance 可被 legal constant control 抵消 => INNER feasible；
4. previous-control slew 导致第一步越界 => infeasible；
5. INNER feasible => OUTER feasible；
6. 双 episode INNER 均有 solution => structural headroom classification。

结果：

```text
6/6 PASS
```

## 6. combined_s1_control

```text
WAIT samples                        = 598
evaluable starts                    = 581
record pairing failures             = 0
future disturbance coverage failures= 17
actual formal GT max dwell          = 0.700325 s
initial OUTER-safe                  = 340
initial INNER-safe                  = 155
OUTER feasible starts               = 306 / 581 = 52.67%
INNER feasible starts               = 127 / 581 = 21.86%
```

first feasible receipt times：

```text
OUTER = 1788247436.9801512
INNER = 1788247437.0300612
```

## 7. rigid_body_motion_s1_control

```text
WAIT samples                        = 598
evaluable starts                    = 581
record pairing failures             = 0
future disturbance coverage failures= 17
actual formal GT max dwell          = 0.800238 s
initial OUTER-safe                  = 330
initial INNER-safe                  = 146
OUTER feasible starts               = 299 / 581 = 51.46%
INNER feasible starts               = 114 / 581 = 19.62%
```

first feasible receipt times：

```text
OUTER = 1788247618.3894916
INNER = 1788247623.7898498
```

## 8. 解释

两个 episode 都满足：

```text
INNER feasible start count > 0
```

按预注册规则直接冻结：

```text
DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS
```

这个结果与上一阶段 `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED` 不矛盾：

- current-cycle oracle state/disturbance 在上一周期真实 command 与冻结 slew 下，单步改进很小；
- 但 full 1 s future disturbance oracle 可以提前安排一整段 admissible acceleration sequence，使 INNER readiness 连续保持 1 s。

因此瓶颈不是“瞬时更准的 current state”或“绝对 control limits 太小”，而是**序列前瞻与控制时序结构**：需要在 disturbance 造成 speed break 之前提前分配有限的 acceleration/slew budget。

## 9. 禁止错误外推

本结果不表示：

- future deck acceleration 已可用于 runtime；
- DeckMotionEstimator future velocity/acceleration 已通过可信度验证；
- 之前失败的 trajectory-MPC/soft-envelope 参数版本可以直接复活；
- 可以提高 acceleration/slew limits；
- dynamic descent 已安全。

只允许下一步继续做“需要多少 future disturbance preview 才能恢复 full-future INNER feasibility”的离线诊断，以确定结构性 anticipation 的最小时间尺度。

## 10. 回归与复现门

本阶段新增 LP correctness regression 后执行完整工作区验证：

```text
colcon build = PASS
colcon test  = PASS
494 tests, 0 errors, 0 failures, 0 skipped
git diff --check = PASS
```

该回归只验证离线 feasibility evaluator；没有新增 runtime Ground Truth、future twist 或下降授权。
