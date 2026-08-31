# Predictive Landing Window 理论与构建说明

## 1. 目标与边界

本阶段只建立 `Reactive LandingWindow` 与 `PredictiveLandingWindow` 的严格 A/B，并保持 Predictive 路径为 **shadow-only**。它不授权动态甲板下降、真实接触、prediction-informed reference/feedforward、NMPC、RL、`NAV_LAND` 或自动 Disarm。

现有 `LandingWindow` 继续作为生产 Reactive baseline；它的行为、阈值、迟滞和连续满足时间不得改变。Predictive Window 只读取 production `DeckMotionEstimator::predict()`、当前 PX4/UAV 状态、既有视觉 freshness/estimate validity 和本文件冻结后的 quantity-specific horizon，不读取仿真 Ground Truth。

Ground Truth 只允许进入本阶段的离线 horizon validator 与 A/B evaluator。

## 2. 问题定义

令当前 production publish time 为 `t0`，`DeckMotionEstimator::predict(t0)` 返回：

```text
x_d(t0 + tau),  tau in [0, H_max]
```

其中 prediction trajectory 以 `0.05 s` 采样，位置/速度在 local NED 表达，姿态为 `deck_landing_up -> local_ned`，角速度在 local NED 表达。

Predictive Landing Window 的第一版定义为 **Reactive Window 的前视安全 veto**：

> 只有现有 Reactive Window 已经完成 `1.00 s` 当前条件连续满足并打开后，Predictive Window 才有资格打开；随后对每个已冻结 future quantity 在其各自 trusted horizon 内检查未来安全约束。任一可信 future point 预计违反约束时，Predictive Window 提前关闭。

这一区分非常重要：`landing_window.required_duration_s=1.00 s` 是当前状态的抗抖/迟滞时间，不等于“预测器必须可靠预测未来 1 s”。第一版 Predictive Window 不提前打开 Reactive Window，只允许更早地 veto，因此不会因为较短 trusted horizon 放宽 production safety。

若全部启用 quantity 在各自 trusted horizon 内均安全，输出 `window_open=true`；若不可行，保持窗口关闭并记录最早 future unsafe time 与 reject reasons。

## 3. 坐标、时间与单位

- 位置/线速度：`local_ned`，单位 `m` / `m/s`。
- 姿态：`deck_landing_up -> local_ned` 的单位四元数。
- 角速度：`local_ned`，单位 `rad/s`。
- prediction relative time：相对 production trajectory publish time `t0`。
- prediction age：`t0 - last accepted visual sample time`，单位秒。
- Ground Truth 不参与 online decision，只用于离线评分。

trajectory 中的位置仍采用现有 frozen-origin 语义：在 publish time 冻结 `uav_origin_ned`，未来点位置表示 deck 相对该固定原点的位置。Predictive Window 第一版不建立 UAV future dynamics predictor，因此水平 tracking readiness 继续使用当前 production relative state，而不会把 future horizontal position 直接变成未来水平误差。

## 4. Reactive 与 Predictive 定义

### 4.1 Reactive Window

现有 `LandingWindow` 只根据当前 observation/estimate 判断：

- visual freshness / age；
- estimate validity；
- current prediction validity；
- current horizontal error；
- current horizontal relative speed；
- current deck tilt；
- current relative height；
- 连续满足时间与进入/退出迟滞。

默认 production 配置：

```text
enter horizontal error <= 0.15 m
exit  horizontal error <= 0.25 m
enter relative horizontal speed <= 0.15 m/s
exit  relative horizontal speed <= 0.25 m/s
enter deck tilt <= 5 deg
exit  deck tilt <= 8 deg
visual age <= 0.20 s
relative height in [0.50, 6.00] m
required continuous duration = 1.00 s
```

### 4.2 Predictive Window

Predictive Window 必须先要求现有 Reactive Window 已经打开，即 current thresholds、迟滞和 `1.00 s` 连续满足时间全部完成。第一版不改变 Reactive 阈值，也不给 Predictive 路径更宽松的 current-state 条件；因此 Predictive Window 永远不会比 Reactive Window 更早授权。

随后只在**已冻结 trusted horizon 的 quantity**上扫描 future trajectory。候选 quantity：

```text
future horizontal position      -> horizon analysis only; first version does not form UAV future tracking error
future vertical position        -> horizon analysis / diagnostic; no standalone production safety threshold yet
future deck normal / tilt       -> production candidate
future horizontal velocity      -> diagnostic unless later explicitly used
future vertical velocity        -> production candidate if horizon freezes
future angular velocity         -> production candidate only as magnitude/alarm quantity if horizon freezes
```

Yaw 没有独立 landing safety requirement，第一版不进入 Predictive Window。

## 5. Confidence semantics 不得改变

本阶段继承已经冻结的 confidence 结论：

```text
Translation covariance = DIAGNOSTIC_ONLY
Rotation covariance = ANGULAR_MOTION_TAIL_ALARM_ONLY
shared confidence law = NOT_SUPPORTED
translation trusted horizon = NOT_FROZEN  (进入本阶段时)
rotation trusted horizon = NOT_FROZEN     (进入本阶段时)
```

因此：

- translation covariance 不得变成 calibrated production confidence；
- rotation covariance 只能作为 angular-motion tail alarm 的资格信息，不能生成连续 probability/confidence；
- 不修改 measurement/process noise、estimator model、kinematic fit 或 covariance scalar；
- quantity-specific trusted horizon 由 frozen prediction error evidence 单独决定，不要求 translation/rotation 共享 horizon。

## 6. Horizon validation 预注册规则

本节在运行新的 horizon analysis **之前**固定，禁止根据结果回改阈值。

### 6.1 Frozen dataset

```text
results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07
```

provenance：

```text
generation commit = a0399b965addcdab7d1e709c20f5cca95ac8a2a9
freeze commit     = c87af87d57ddb0784ac27aeda9c3b2ba3864522a
scenarios         = static / rollpitch / combined / rigid_body_motion
seeds             = 1 / 2 / 3
```

必须先通过 `formal_evidence.sha256` 与 strict replay regression，且 `_07` 保持只读。

### 6.2 Candidate horizons

只允许使用 frozen production trajectory 实际包含的 `time_from_start`。当前 estimator sampling contract 为 `0.05 s`，最大 prediction horizon 为 `1.0 s`；validator 必须从 Bag 中发现实际 horizon，不得插入 arbitrary time。

### 6.3 Existing prediction-error budgets

误差 budget 直接复用已经存在于正式 shadow evaluator 的 hard gates：

```text
horizontal position P95 <= 0.15 m
vertical position   P95 <= 0.10 m
normal / tilt       P95 <= 2.0 deg
horizontal velocity P95 <= 0.15 m/s
vertical velocity   P95 <= 0.10 m/s
angular velocity    P95 <= 2.0 deg/s
```

这些是 prediction accuracy budgets，不是 landing safety thresholds。

### 6.4 Trusted-horizon acceptance

对每个 quantity、每个实际 horizon `h`，统计：

```text
per episode: RMSE / P90 / P95 / P100 / valid coverage
per scenario: pooled RMSE / P90 / P95 / P100 / valid coverage
matrix pooled: RMSE / P90 / P95 / P100 / valid coverage
```

quantity 在 `h` 上可被标记 `TRUSTED` 的预注册条件为：

```text
1. 12 个 episode 在该 h 上均有 valid coverage >= 0.95；
2. 12 个 episode 各自 P95 都不超过该 quantity 的既有 hard-gate budget；
3. 四个 scenario 的 pooled P95 都不超过同一 budget；
4. matrix pooled P95 不超过同一 budget；
5. 没有 provenance / strict replay / GT interpolation / nonfinite failure。
```

`P100` 必须报告但不作为冻结门，因为现有正式 shadow 只预注册过 P95 prediction budget；不得在看到结果后新增或放宽 P100 门。

quantity-specific trusted horizon 定义为从 `0` 起连续通过上述门的最大实际 sampled horizon。若某 quantity 没有可解释的既有 error budget，则保持 `NOT_FROZEN`；本阶段不得发明新阈值。

Horizon validation 的正式结果为：

```text
horizontal position  = 0.55 s
vertical position    = 0.90 s
normal / tilt        = 0.70 s
horizontal velocity  = NOT_FROZEN
vertical velocity    = 0.25 s
angular velocity     = 0.20 s
```

这些 trusted horizon 与 Reactive `required_duration_s=1.00 s` 保持不同语义，不再强制相等。Predictive Window 只在每个 quantity 自己的 trusted horizon 内使用它；超出 horizon 的点既不能被当作安全，也不能用于扩大未来判断。

第一版 production candidate 只启用 **future normal/tilt = 0.70 s**。原因是它直接对应已有 `5 deg` landing safety threshold，且 horizon 足以形成前视 veto。vertical/angular velocity 暂不进入 production window：它们的可信时域只有 `0.25/0.20 s`，且当前没有证据证明把如此短的 derivative lookahead 加入窗口会带来额外安全收益。它们继续作为诊断量，不允许事后放宽 prediction budget。

## 7. 第一版 future safety constraints

只有 horizon validator 通过后才能启用对应 quantity。

### 7.1 Future tilt

Reactive Window 的物理进入阈值继续保持：

```text
physical deck tilt safety threshold = 5 deg
```

Predictive Window 不能把带有预测误差的 future tilt 直接与同一个 `5 deg` 比较，否则 prediction error 会把接近边界的样本变成 false-safe。固定使用完整 `2 deg` prediction budget 会得到 `3 deg` 阈值；它可作为保守 counterfactual，但会在动态 roll/pitch 中显著压缩 safe-window retention，因此不直接作为 production 设计。

冻结 horizon evidence 已在任何新 Predictive A/B 之前给出每个 sampled horizon 的 12-episode 最大 normal P95：从 `tau=0` 的 `0.441 deg` 单调增长到 `tau=0.70 s` 的 `1.935 deg`。第一版 production candidate 使用一个简单、单调、覆盖该冻结 P95 envelope 的线性 guard，而不增加 scenario/seed 特例或查表调参：

```text
normal_guard_margin_deg(tau)
  = min(2.0,
        0.5 + 1.5 * tau / 0.70)

predicted_future_tilt_deg(tau)
  + normal_guard_margin_deg(tau)
  <= 5.0 deg
```

其中 `0.5 deg` 是对 frozen `tau=0` 最大 episode P95=`0.441 deg` 的向上取整，`2.0 deg` 是本阶段开始前已经冻结的 normal prediction hard-gate budget；线性插值在所有 `0.05 s` frozen sample 上均不低于对应最大 episode P95。该 margin 只依赖 prediction relative time，不读取 covariance、scenario、seed、MotionProfile phase 或 Ground Truth。

Offline Ground Truth true-safe 标签始终使用真实物理门 `GT future tilt <= 5 deg`。该 guard 仍不宣称构成严格 worst-case bound，因为 horizon freeze 采用 P95；因此正式 4×3 仍必须额外满足 `false-safe = 0`，否则继续 fail-closed，不能启用 production window。

使用 deck up normal 与 local-NED upward direction 的夹角计算，不使用 yaw。

### 7.2 Future vertical motion

若后续独立证据授权 `future vertical velocity` 进入窗口，其 safety limit 使用现有生产 vertical feedforward capability：

```text
abs(future deck vertical velocity) <= 0.60 m/s
```

该阈值来自 `vertical_velocity_feedforward.max_abs_mps`，不是本轮结果调出的数值。它只表示现有控制器可前馈跟随的甲板垂向速度范围，不替代 touchdown 的 relative-vertical-speed gate。

当前 frozen horizon 只有 `0.25 s`，第一版保持该 quantity `disabled`；该决定不是把 0.25 s 判为“无效”，而是避免在没有额外收益证据时增加一个极短 derivative veto。

### 7.3 Future angular motion

现有 terminal attitude safety monitor 的角速度触发阈值为：

```text
45 deg/s
```

只有后续独立证据授权 angular-velocity 进入窗口时，才允许把预测 angular-speed magnitude 与该阈值比较。Rotation covariance 仍只允许产生 `angular-motion tail alarm` 布尔量；不能把 covariance 转换为 continuous confidence。

当前 frozen angular-velocity horizon 只有 `0.20 s`，第一版 direct future angular-speed constraint 保持 disabled；若后续接入已经冻结语义的外部 tail alarm 且 alarm=true，Predictive Window 必须 fail-closed。

### 7.4 Future vertical position

虽然必须分析 vertical-position horizon，但仓库目前没有一个独立、可解释且专门用于“未来甲板 z prediction error -> landing decision”的 safety threshold；第一版不根据结果发明一个。它可以证明 prediction quality，但除非与既有 relative-height feasibility 形成严格几何定义，否则不单独进入 production gate。

## 8. Receding-horizon future veto

future points 必须按 `relative_time_s` 严格递增；duplicate、time regression、非有限 point 或非法 quaternion 均 fail-closed。

对每个启用 quantity `q`，只在：

```text
0 <= tau <= H_q_trusted
```

范围内计算对应 future constraint。不同 quantity 不要求共享 horizon。trajectory 必须至少覆盖所有启用 quantity 中最大的 trusted horizon，否则关闭窗口并标记 trajectory coverage insufficient。

第一版只启用：

```text
future normal / tilt trusted horizon = 0.70 s
future total deck tilt <= 5 deg
```

因此每个控制周期都回答：

> Reactive 已经打开的前提下，未来 0.70 s 内是否预计始终保持 tilt-safe？

若任一可信 future point unsafe，则立即关闭 shadow Predictive Window，并输出最早 `earliest_unsafe_time_s`；若全部安全，则打开并把 `safe_duration_s` 记录为当前联合可信 lookahead。由于窗口在每个周期重算，这是一种 receding-horizon veto，而不是一次性承诺整个下降过程未来 1 s 都安全。

输出：

- `safe_duration_s`：所有启用约束共同有证据支持的安全 lookahead；
- `evaluated_horizon_s`：本周期实际检查到的最大 quantity-specific horizon；
- `earliest_unsafe_time_s`（若存在）；
- max future tilt / vertical motion / angular motion metric；
- reject reasons。

## 9. Fail-closed 规则

任一情况均关闭 Predictive Window，不允许 fallback 成“默认安全”：

```text
current readiness invalid
prediction missing
prediction stale
prediction age nonfinite / negative / too old
required quantity horizon unavailable
trajectory does not cover enabled trusted horizon
trajectory empty
nonfinite point
invalid quaternion
relative time duplicate / regression
prediction point beyond required quantity trusted horizon
future tilt unsafe
future vertical motion unsafe
angular-motion alarm
future constraint unsafe within trusted horizon
```

Reactive production path继续独立运行；“Predictive fail-closed”只表示 shadow decision closed，不修改 production state machine。

## 10. Pure C++ core interface

优先新增不依赖 ROS 的最小 `PredictiveLandingWindow`：

```text
include/aruco_precision_landing_cpp/predictive_landing_window.hpp
src/predictive_landing_window.cpp
test/predictive_landing_window_test.cpp
```

输入只包含：

- `reactive_window_open`；
- `prediction_valid` / `prediction_age_s`；
- future prediction points；
- 各 quantity enable + trusted horizon；
- future safety limits；
- optional angular-motion tail alarm。

输出至少包含：

```text
window_open
future_conditions_satisfied
safe_duration_s
evaluated_horizon_s
earliest_unsafe_time_s
reject_reasons
max_future_tilt_rad
max_abs_future_vertical_velocity_mps
max_future_angular_speed_radps
```

core 不保存 Ground Truth，不调用 ROS，不产生控制 setpoint。

## 11. ROS shadow-only dataflow

只有 theory、horizon evidence 与 pure C++ tests 通过后才接：

```text
production DeckMotionEstimator::predict(now)
+ current Reactive readiness / visual state / PX4 state
+ frozen predictive-window config
        ↓
PredictiveLandingWindow::evaluate(...)
        ↓
/landing/predictive_window/* diagnostics
```

现有：

```text
/landing/window_open
/landing/window_reject_reasons
/landing/window_satisfied_duration
```

必须保持原名和原语义，并继续由 `landing_window_result_` 驱动 DESCEND/FINAL_DESCENT/TOUCHDOWN/RECOVER。

Predictive result **不得**用于状态转移或 setpoint。

使用标准 ROS messages，建议：

```text
/landing/predictive_window/open                       std_msgs/Bool
/landing/predictive_window/reject_reasons             std_msgs/UInt32
/landing/predictive_window/earliest_unsafe_time_s      std_msgs/Float64
/landing/predictive_window/future_safe_duration_s      std_msgs/Float64
/landing/predictive_window/evaluated_horizon_s         std_msgs/Float64
/landing/predictive_window/prediction_age_s            std_msgs/Float64
/landing/predictive_window/future_max_tilt_deg         std_msgs/Float64
/landing/predictive_window/future_max_vertical_mps     std_msgs/Float64
/landing/predictive_window/future_max_angular_degps    std_msgs/Float64
/landing/predictive_window/reactive_disagreement       std_msgs/Bool
/landing/predictive_window/decision                    std_msgs/Float64MultiArray
```

`decision` 是同周期、可离线严格配对的只读摘要：

```text
[0] decision sequence
[1] evaluation ROS time [s]
[2] prediction age [s]
[3] reactive window open {0,1}
[4] predictive window open {0,1}
[5] reject-reason bitmask
[6] joint safe lookahead [s]
[7] evaluated maximum trusted horizon [s]
[8] earliest unsafe time [s], -1 if none
[9] max future tilt [deg]
[10] max future vertical speed [m/s]
[11] max future angular speed [deg/s]
```

该摘要不包含 Ground Truth，也不进入状态机或 setpoint；`evaluation ROS time` 只用于离线与 GT 插值对齐。

## 12. Offline A/B Ground Truth label

Ground Truth 只在 evaluator 中定义 future true-safe / true-unsafe，并使用与 online Predictive Window 相同的 physical thresholds：

```text
GT future tilt <= 5 deg
GT abs deck vertical velocity <= 0.60 m/s   (仅当 vertical velocity production-enabled)
GT angular speed <= 45 deg/s                (仅当 angular velocity production-enabled)
GT 评分 horizon 与 online 各 quantity frozen trusted horizon 完全相同
```

Reactive gate 仍来自 production `/landing/window_open`，不用 Ground Truth 替代。false-safe 定义为：Predictive 在 Reactive 已打开时宣称 future safe，但 Ground Truth 在相同 quantity-specific trusted horizon 内违反同一物理门。

必须报告：

```text
reactive / predictive open count
agreement / disagreement
false-open / false-safe
missed-safe-window
unsafe-window rejection rate
predictive-veto lead time / earliest unsafe time error
WAIT duration
future tilt / vertical / angular motion at decision
```

核心 safety completion gate：

```text
false-safe safety violation = 0
```

如果某 quantity 没有合法 production threshold，就不得在 GT label 中单独造门。

## 13. 单元测试与构建

必须保留所有旧 `LandingWindow` regression，并新增：

```text
all-safe future trajectory
future tilt unsafe
vertical motion unsafe
angular tail alarm
prediction missing / stale
nonfinite point
invalid quaternion
zero/invalid trusted horizon
trajectory coverage shorter / exactly equal trusted horizon
earliest-unsafe-time calculation
time ordering invalid / duplicate time / empty trajectory
quantity disabled / no enabled future quantity
reset / deterministic repeatability
```

构建与 regression：

```bash
bash -n scripts/start_sitl.sh
python3 -m unittest src.aruco_precision_landing_cpp.test.test_deck_motion_shadow

source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

进入本阶段 baseline 为 `>=401 tests, 0 errors, 0 failures`，测试数不得下降。

## 14. Safe-altitude shadow A/B 许可门

只有同时满足：

```text
theory complete
frozen hash unchanged
strict replay regression PASS
quantity-specific horizon evidence complete
pure C++ tests PASS
no Ground Truth leakage
shadow-only ROS wiring PASS
```

才允许对：

```text
static / rollpitch / combined / rigid_body_motion
seed 1 / 2 / 3
```

运行新的 Marine safe-altitude shadow。优先在同一 Bag 同时记录 Reactive/Predictive decision 做 paired A/B。

每轮必须保持：

```text
descent = 0
contact = 0
penetration = 0
NAV_LAND = 0
Disarm = 0
terminal stabilization = 0
```

任一 Safety Gate failure 立即停止扩大实验。

## 15. 2026-08-31 Production-shadow 验证结论

实现完成后 fresh regression 为：

```text
426 tests, 0 errors, 0 failures, 0 skipped
```

新 Marine `static/rollpitch/combined/rigid_body_motion × seed 1/2/3` 共 12 轮保持 Safety Gate `12/12 PASS`。static 3/3 中 Predictive 与 Reactive 完全一致，safe-window retention=`100%`、false-safe=`0`。rollpitch 3/3 中 false-safe 均为 `0`，unsafe-window rejection 均为 `100%`，safe-window retention 分别约为 `11.9% / 18.3% / 14.5%`；三轮 true-veto 合计 `528`，Ground Truth unsafe-phase lead P95 为 `0.65 s`。

`combined/rigid_body_motion` 共 6 轮没有 Reactive-open sample，因此不能把它们计作 Predictive Window 成败样本。离线 reject-reason 诊断证明它们主要受 current horizontal error 与 relative horizontal speed 阻塞，而 visual/estimate/prediction/time validity 正常。因此 Predictive Landing Window shadow 阶段到此冻结，不继续通过调窗口阈值解决 tracking-readiness 问题；下一任务转为 prediction-informed reference/feedforward。

完整逐轮结果与证据边界见 [`PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md`](../results/PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md)。Predictive Window 仍保持 shadow-only，不能据此授权 dynamic touchdown。
