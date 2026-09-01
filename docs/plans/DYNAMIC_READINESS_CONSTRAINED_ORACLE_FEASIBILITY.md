# Dynamic Readiness Constrained Oracle Feasibility Plan

## 1. 目的

fixed-lag current-input control-authority 分支已经收敛：

```text
FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED
RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED
```

即使 current relative velocity + deck acceleration 同时使用 offline oracle，单步 speed effect 仍未达到 material gate，且 O3 residual-tail binding=`63.93%`。因此下一步不再改 estimator/current-input，而要回答一个更上游的可达性问题：

```text
在冻结的 UAV horizontal acceleration/slew contract 下，
动态甲板是否存在连续 1.00 s 同时满足
||e_xy|| <= 0.15 m
||v_rel_xy|| <= 0.15 m/s
的 admissible control sequence？
```

本阶段只做离线 feasibility upper/lower bound，不运行新 SITL，不改 production controller，不读取 held-out seed2/3。

## 2. 冻结输入

只读取两个 existing active-control design Bag：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

Ground Truth 只用于 offline：

- initial relative position/velocity；
- future deck horizontal acceleration disturbance；
- feasibility scoring。

## 3. 冻结动力学与控制限制

水平两轴独立使用相同离散相对动力学：

```text
p[k+1] = p[k] + dt*v[k] + 0.5*dt^2*(a_deck[k] - u[k])
v[k+1] = v[k] + dt*(a_deck[k] - u[k])
```

冻结：

```text
dt = 0.05 s
horizon = 20 steps = 1.00 s
|u_x|, |u_y| <= 1.5 m/s^2
|u_x[k]-u_x[k-1]| <= 0.25 m/s^2
|u_y[k]-u_y[k-1]| <= 0.25 m/s^2
```

`u[-1]` 使用对应 control Bag telemetry 中上一周期真实发送 acceleration。

禁止修改 acceleration/slew limits。

## 4. 为什么采用双包络 feasibility

真实 Landing Window 约束为二维圆：

```text
||p||_2 <= 0.15 m
||v||_2 <= 0.15 m/s
```

为避免一开始引入新的非线性 solver，本阶段先用两组严格可解释的 component-wise 线性包络。

### OUTER_RELAXED — 必要条件

```text
|p_x|, |p_y| <= 0.15 m
|v_x|, |v_y| <= 0.15 m/s
```

这是圆约束的外包络，比真实条件更宽松。若该 LP 都不可行，则真实圆约束必不可行。

### INNER_CONSERVATIVE — 充分条件

```text
|p_x|, |p_y| <= 0.15/sqrt(2) m
|v_x|, |v_y| <= 0.15/sqrt(2) m/s
```

这是圆约束的内包络。若该 LP 可行，则真实圆约束一定可行。

## 5. candidate start times

只在 `WAIT_LANDING_WINDOW` control samples 中评估，并要求未来完整覆盖 1.00 s Ground Truth disturbance。

为避免通过选择某一幸运 sample 得到结论，必须报告：

- 全部 evaluable start count；
- OUTER feasible start count/fraction；
- INNER feasible start count/fraction；
- 每个 episode 是否至少存在一个 feasible 1.00 s interval；
- actual recorded GT formal readiness 最大 dwell 作为背景，不进入 LP。

不做 start-time threshold 搜索，不删除失败时相。

## 6. solver

优先使用系统已有 `/usr/bin/python3` 的 `scipy.optimize.linprog(method="highs")`；若 scipy 不可用，允许使用项目已有 OSQP 构建一个纯离线线性/二次 feasibility helper，但不得新增 runtime 依赖。

LP 变量可包括：

```text
p_x/y[k], v_x/y[k], u_x/y[k], k=0..20
```

约束包括：

- initial state equality；
- dynamics equality；
- acceleration box；
- slew box，包括 k=0 相对 recorded previous actual control；
- OUTER 或 INNER readiness box 对未来连续 20 steps 全部成立。

objective 固定为零或最小化 `sum |u|` 的辅助线性目标；feasibility 结论不得依赖调权重。

## 7. LP correctness gates

必须先用合成 case 单测：

1. zero disturbance + zero state => OUTER/INNER 均 feasible；
2. initial state 已超 outer 且要求从 k=0 满足 => infeasible；
3. known constant disturbance 可由合法 constant control 完全抵消 => feasible；
4. previous-control slew 使第一步必无法满足 => infeasible；
5. INNER feasible 必须推出同 sample OUTER feasible。

## 8. 冻结分类规则

### `DYNAMIC_READINESS_CONTROL_LIMITS_INFEASIBLE`

若两个 episode 均：

```text
OUTER feasible start count = 0
```

则说明即使使用宽松 component-wise outer box + full-future GT disturbance oracle，1 s readiness 仍不可达。停止 controller/estimator 微调路线，下一步转向 benchmark/control-limit design review。

### `DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS`

若两个 episode 均至少存在一个：

```text
INNER feasible 1.00 s interval
```

则真实圆约束存在明确 admissible-control headroom；允许下一阶段研究 anticipation / trajectory optimization 结构，但仍不能授权下降。

### `DYNAMIC_READINESS_FEASIBILITY_MIXED_BY_SCENARIO`

若一个 episode OUTER infeasible、另一个存在 INNER feasible，则说明 scenario-dependent feasibility；后续必须分别处理，不能用一个 controller conclusion 覆盖全部 dynamic benchmark。

### `DYNAMIC_READINESS_FEASIBILITY_INCONCLUSIVE_BETWEEN_BOUNDS`

若 OUTER 有 feasible interval，但 INNER 均无 feasible interval，线性双包络不足以冻结真实圆约束结论；下一阶段才允许做 exact second-order-cone / nonlinear circular feasibility，不允许直接改 production controller。

## 9. 禁止事项

本阶段禁止：

- 新 SITL；
- held-out seed2/3；
- 修改 scenario motion；
- 放宽 `0.15/0.15/1.00`；
- 修改 `1.5/0.25` acceleration/slew limits；
- 调 MPC weights/horizon；
- future Ground Truth 进入 runtime；
- relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm。

## 10. 退出门

必须输出：

- solver correctness tests；
- 两个 episode OUTER/INNER feasible fractions；
- frozen classification；
- 下一步是否仍有 control-structure headroom。

未完成该可达性分类前，不再提出新的 estimator/current-state correction candidate。
