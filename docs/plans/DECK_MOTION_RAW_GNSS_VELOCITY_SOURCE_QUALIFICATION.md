# DeckMotion Raw GNSS Velocity Source Qualification Plan

## 1. 目的

上一阶段冻结：

```text
IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED
```

在 `combined_s1_control + rigid_body_motion_s1_control` 上，仅向 production CA replay 追加同 sample-time ideal deck horizontal velocity observation、固定 `sigma_v=0.10 m/s`，即可把 current acceleration RMSE 从 K0 的 `0.39717/0.37237 m/s²` 降到 `0.08253/0.08587 m/s²`，best lag 从至少约 `0.30 s` 降到 `0.15/0.15 s`，current-ZOH shared 从 `10/15` 提高到 `63/54`。

该结果只证明 first-derivative information architecture 有充分 headroom，不证明任何 runtime source 合格。

本阶段只回答：

> frozen control Bag 中真实发布的 `/deck/gps/velocity`，在其真实 5 Hz + latency + noise 条件下，是否已经足以作为同一 CA observer 的 causal deck-velocity observation？

不做 fusion weight search，不修改 production estimator/controller。

## 2. 数据边界

只读取：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

禁止：

- 新 SITL；
- seed2/3；
- rerun seed1；
- production estimator/controller/YAML/topic 修改；
- alpha/fusion weight grid；
- smoothing、extrapolation、delay compensation；
- process-noise或position-noise tuning；
- Ground Truth runtime usage。

## 3. 必须精确复现的 provenance

必须继续满足：

```text
strict C++ replay                = 622/622 exact each episode
Python recorded-input CA vs C++ = 622/622 source exact
full-future INNER               = 127 / 114
K0 RMSE                         = 0.3971665641 / 0.3723672141 m/s²
K0 shared                       = 10 / 15
```

并复现 ideal-V0 baseline：

```text
combined V0 RMSE = 0.082527282 m/s²
combined V0 lag  = 0.15 s
combined V0 shared = 63

rigid V0 RMSE = 0.085869357 m/s²
rigid V0 lag  = 0.15 s
rigid V0 shared = 54
```

任何 provenance 漂移直接分类 `RAW_GNSS_VELOCITY_SOURCE_PROVENANCE_FAILURE`。

## 4. Raw GNSS measurement semantics

Topic：

```text
/deck/gps/velocity
```

消息：`geometry_msgs/msg/TwistStamped`。

Simulator 语义：

- header stamp = sensor sample time（ROS/sim time）；
- rosbag `bag_time` = measurement publication/release event in wall/system epoch；
- formal estimator provenance同时记录 `bag_time` 与 `callback_receipt_time`，用于恢复 wall→ROS time offset；
- frame = world ENU；
- local NED horizontal conversion：

```text
v_N = twist.linear.y
v_E = twist.linear.x
```

必须同时保留 header/sample time 与 bag receipt time，不允许用 header time伪装成“已及时收到”。由于两个时间域不同，先从同 Bag formal estimator inputs冻结：`offset_i = bag_time_i - callback_receipt_time_i`，要求 offset span `<=0.01 s`，并使用 median offset 把 GNSS `bag_time` 映射为 `release_ros_time = gnss_bag_time - median_offset`。当前审计已得到 combined/rigid offset span约 `3.72/3.99 ms`。

## 5. 固定 source diagnostics

在 full Bag 与 formal accepted INPUT 上报告：

### 5.1 Value accuracy

以 GNSS header/sample time 对 physical deck Ground Truth 做插值：

```text
error = v_gnss(sample_time) - v_deck_GT(sample_time)
```

报告：

- vector RMSE/P50/P95/max；
- N/E signed bias；
- sample count。

### 5.2 Release latency

```text
release_latency = release_ros_time - header_sample_time
```

报告：mean/P50/P95/max。

### 5.3 Causal availability at accepted visual INPUT

对每个 accepted visual INPUT，使用该 INPUT 的 causal receipt-time语义，选择：

```text
latest GNSS record with gnss_bag_time <= visual_input_bag_time
```

禁止 future receipt。

报告：

- availability；
- source age = visual sample time - GNSS header sample time；
- release age = visual callback_receipt_time - GNSS release_ros_time；
- future-use count；
- duplicate reuse count（5 Hz source被多个 visual update重复使用是预期现象，必须显式统计）。

## 6. 固定候选 G0

只允许一个主候选：

```text
G0 = production recorded position/UAV-origin CA
     + latest causally received raw GNSS horizontal velocity observation
     + fixed sigma_v = 0.10 m/s
```

约束：

- position accepted status sequence完全不变；
- 只在 production accepted INPUT 后追加 velocity Joseph update；
- 若当前没有 causally available GNSS，则不做 velocity update；
- 不对 GNSS value做 smoothing/extrapolation/lag compensation；
- 不重复改变 covariance；固定 `0.10 m/s`；
- vertical state不更新。

注意：5 Hz GNSS 被多个 visual INPUT重复使用时，**同一 GNSS sample不得重复作为独立新 measurement多次更新**。只有当 selected GNSS record identity相对上一已使用记录发生变化时才执行一次 velocity update；其余 visual INPUT只保持现有 posterior。这防止通过重复计入同一 measurement人为增加信息量。

## 7. 固定 gate

### 7.1 Source-quality context gate

只用于解释，不单独决定支持：

```text
raw GNSS value RMSE <= 0.15 m/s
P95 <= 0.25 m/s
availability at formal cohort >= 95%
future receipt usage = 0
```

### 7.2 Acceleration-level material-recovery gate

沿用 ideal-V0阶段：

```text
candidate availability >= 95%
future source usage = 0
current acceleration RMSE <= 0.60 * K0 RMSE
best lag <= 0.15 s
current-ZOH shared >= 2.0 * K0 shared
```

即 minimum shared：

```text
combined >= 20
rigid >= 30
```

两个 episode 必须同时通过。

## 8. 预注册分类

### `RAW_GNSS_VELOCITY_OBSERVATION_SUPPORTED_FOR_RUNTIME_SHADOW_DESIGN`

两个 episode G0 均通过完整 acceleration-level gate，且 causal availability/future-use契约 PASS。

只允许下一阶段做 default-off runtime shadow design；仍不授权 final descent或 Landing Window hard threshold。

### `RAW_GNSS_VELOCITY_VALUE_QUALITY_INSUFFICIENT`

两个 episode raw GNSS source-quality context gate均明显失败，且 G0不通过 acceleration gate。

后续停止 raw GNSS route，转向新的 first-derivative sensor/source architecture。

### `RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT`

raw value accuracy达到 context gate，但 G0因 age/5 Hz availability/lag导致两个 episode不能通过 acceleration gate。

后续只允许研究明确的 timing/rate architecture，不允许调 fusion weight救结果。

### `RAW_GNSS_VELOCITY_SOURCE_MIXED`

两个 episode attribution不一致。

### `RAW_GNSS_VELOCITY_SOURCE_PROVENANCE_FAILURE`

formal replay、K0、ideal-V0或 GT/source pairing不能精确复现。

## 9. 正确性门

- ENU->NED horizontal mapping unit test PASS；
- header/sample time与bag receipt time严格区分；
- causal selector禁止 future receipt；
- 同一 GNSS record最多 update一次；
- rejected visual INPUT不触发 velocity update；
- Joseph covariance update PASS；
- classification regression PASS；
- full workspace regression PASS。

## 10. 阶段退出

本阶段只冻结 raw GNSS source qualification。

完成后同步：

```text
README.md
docs/README.md
docs/guides/OPERATIONS.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
src/aruco_precision_landing_cpp/README.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
```

然后提交 clean checkpoint。