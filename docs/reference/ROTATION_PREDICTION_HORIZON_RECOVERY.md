# 动态姿态预测时域恢复：Constant-Angular-Velocity 只读反事实说明

## 1. 目的

Predictive Landing Window 的第一轮 frozen Marine 4×3 horizon validation 已证明：

```text
future normal trusted horizon = 0.70 s
required safe duration         = 1.00 s
```

因此当前动态姿态预测不足以支撑 1 s 连续 future-safe interval。该阻塞集中在 `rollpitch / combined / rigid_body_motion`，不是 static、Planar Board、replay provenance 或 landing-window core 本身。

本说明只预注册一个最小反事实：把现有旋转 Constant-Angular-Acceleration（CAA）外推与 Constant-Angular-Velocity（CAV）外推进行 frozen-data A/B。此阶段只做离线候选筛选，不修改 production estimator，不授权 dynamic touchdown。

## 2. 已知证据与假设

现有 `DeckMotionEstimator::predict()` 对旋转使用：

```text
omega(t + dt) = omega(t) + alpha(t) * dt
R(t + dt)     = Exp((omega(t) + 0.5 * alpha(t) * dt) * dt) R(t)
```

此前 causal diagnosis 已证明：

- angular-acceleration estimation error 会被未来外推放大；
- static 下 CAV 对 future angular velocity 明显优于 CAA；
- dynamic roll/pitch 下 acceleration 有时仍包含有效信息；
- 因此不能未经 orientation-level evidence 就全局删除 angular acceleration。

本轮只检验一个更具体的问题：

> 对 Predictive Landing Window 真正需要的 future deck normal/tilt，CAV 是否能在不放宽 `2 deg P95` 预测预算的前提下把 trusted horizon 从 0.70 s 恢复到 1.00 s？

## 3. 坐标、时间、单位

- 姿态：`deck_landing_up -> local_ned` 单位四元数。
- 角速度：`local_ned`，单位 `rad/s`。
- horizon `tau`：相对 production trajectory publish time，单位 `s`。
- deck normal：由预测姿态将 deck `+Z` 轴旋转到 local NED 后得到。
- Ground Truth：只用于离线评分，不进入在线估计、控制、窗口或状态机。

## 4. 严格 A/B 定义

### C0：Production CAA

直接使用 frozen Bag 中已经发布的 production prediction trajectory，不重算。

### C1：Constant Angular Velocity

对每条 production trajectory，只读取 `tau=0` 点的：

```text
R0
omega0
```

并构造：

```text
R_CAV(tau) = Exp(omega0 * tau) R0
omega_CAV(tau) = omega0
```

translation、publish time、UAV frozen origin、trajectory sampling、GT interpolation 和所有数据筛选规则保持不变。

C1 不读取未来 GT 来生成候选；GT 只在候选生成后评分。

## 5. Frozen 数据集

固定使用：

```text
results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07
```

12 个 episode：

```text
static / rollpitch / combined / rigid_body_motion
× seed 1 / 2 / 3
```

必须保持：

```text
generation commit = a0399b965addcdab7d1e709c20f5cca95ac8a2a9
freeze commit     = c87af87d57ddb0784ac27aeda9c3b2ba3864522a
formal_evidence.sha256 unchanged
strict replay equivalence unchanged
```

## 6. 预注册评分门

沿用 `PREDICTIVE_LANDING_WINDOW.md` 已冻结的 normal prediction budget：

```text
normal P95 <= 2.0 deg
valid coverage >= 0.95
```

某 horizon 被认为通过，仍要求：

1. 12/12 episode 各自 P95 `<= 2.0 deg`；
2. 4/4 scenario pooled P95 `<= 2.0 deg`；
3. matrix pooled P95 `<= 2.0 deg`；
4. 每个 episode valid coverage `>= 0.95`；
5. 无 provenance / GT interpolation / nonfinite failure。

trusted horizon 定义仍是从 `0` 起连续通过上述门的最大 production sampled horizon。

### C1 进入 production 修改候选的必要条件

只有同时满足以下条件，才允许后续实现最小 production CAV rotation predictor：

```text
C1 normal trusted horizon >= 1.00 s
C1 在 0.50 s 的 12 个 episode normal P95 全部 <= 2.0 deg
C1 不改变 translation prediction
C1 不改变 estimator update math / covariance / measurement noise
```

若 C1 不能把 normal horizon 恢复到 1.00 s，本轮结论为 `CAV_NOT_SUFFICIENT`，不得根据结果临时调 blend 系数、放宽 2 deg budget 或缩短 1 s required-safe-duration。需要另开新的理论说明后才允许测试下一候选。

## 7. 实现与验证方式

只允许扩展离线 `scripts/analyze_prediction_horizons.py`，增加明确的 rotation prediction model 选项：

```text
production_caa
constant_angular_velocity
```

输出必须记录所用模型，并保持原有 quantity/horizon/scenario/episode 统计格式。

离线验证至少执行：

```bash
python3 scripts/analyze_prediction_horizons.py ... --rotation-model production_caa
python3 scripts/analyze_prediction_horizons.py ... --rotation-model constant_angular_velocity
```

同时执行：

```bash
python3 -m py_compile scripts/analyze_prediction_horizons.py
git diff --check
```

只有 C1 满足第 6 节全部门槛，才允许下一步：

1. 在 `DeckMotionEstimator::predict()` 中实现最小 CAV rotation prediction；
2. 新增普通 C++ regression，覆盖姿态积分、angular velocity 常值、reset/nonfinite；
3. fresh 全仓构建与测试；
4. 新 Marine safe-altitude 4×3 shadow 验证；
5. Safety Gate 必须继续保持 descent/contact/penetration/NAV_LAND/Disarm/terminal stabilization 全为 0。

## 8. 安全边界

本轮禁止：

- 修改 landing safety threshold；
- 修改 `landing_window.required_duration_s=1.00`；
- 用 GT 选择在线时刻的 CAA/CAV；
- 修改 estimator covariance 语义；
- 把 rotation tail alarm 解释为 normal calibrated confidence；
- 开放 dynamic `rollpitch/combined/rigid_body_motion` 下降或接触；
- NMPC、RL、`NAV_LAND`、自动 Disarm。

## 9. 实际冻结结果

在第 5 节固定 12 Bag 上完成 CAA/CAV 同数据 A/B 后，结果为：

```text
Production CAA normal trusted horizon = 0.70 s
CAV normal trusted horizon            = 0.70 s
Production CAA angular-velocity horizon = 0.20 s
CAV angular-velocity horizon            = 0.25 s
```

`1.00 s` normal P95：

| 场景/矩阵 | Production CAA | CAV |
| --- | ---: | ---: |
| matrix | 3.097° | 2.941° |
| static | 1.719° | 1.090° |
| rollpitch | 3.168° | 2.984° |
| combined | 3.253° | 3.000° |
| rigid_body_motion | 3.156° | 3.017° |

因此结论严格冻结为：

```text
CAV_NOT_SUFFICIENT
```

CAV 虽改善 static 和部分 angular-velocity 指标，但没有把 dynamic future-normal trusted horizon 从 `0.70 s` 恢复到 `1.00 s`，所以 production estimator rotation model 未修改，也没有放宽 `2° P95` budget。

该反事实之后还发现，本说明最初把 Reactive Window 的 `required_duration_s=1.00 s` 与 future prediction trusted horizon 绑定得过紧。最终 Predictive Landing Window 设计已修正为：Reactive Window 先独立完成现有 `1.00 s` current-state dwell；Predictive Window 只在各 quantity 自己的 evidence-derived trusted horizon 内做 receding-horizon future veto，不要求 future prediction 覆盖完整 `1.00 s`。因此 `0.70 s` future-normal horizon 可以合法用于 shadow safety veto，而不改变 Reactive Window 的 `1.00 s` 迟滞语义。最终设计见 [`PREDICTIVE_LANDING_WINDOW.md`](PREDICTIVE_LANDING_WINDOW.md)。
