# Position-derived Preview Velocity Feedforward 理论与构建说明

## 1. 背景与问题定义

第一版 production `PREDICTION_INFORMED_REFERENCE_FF` 已完成 static/combined/rigid seed1 safe-altitude smoke。它把 6-DoF future-position trajectory 的 `τ_ref=0.45 s` 点真实接入 horizontal position reference，并保持旧 current deck-velocity feedforward 与 relative-speed damping 不变。

结果见 [`../results/PREDICTION_INFORMED_REFERENCE_CONTROL_SMOKE_20260831.md`](../results/PREDICTION_INFORMED_REFERENCE_CONTROL_SMOKE_20260831.md)：

```text
Safety / Planar = 3/3 / 3/3 PASS
combined/rigid best tracking lag: ~0.45 s -> ~0.25 s
combined Reactive Window open = 0
rigid Reactive Window open = 0
```

position target 已基本等于 B1 candidate，因此 position slew/step limiter 不是主要阻塞。剩余问题是：

> 如何在不使用未通过 trusted-horizon gate 的 future horizontal twist 的前提下，为提前 `0.45 s` 的 position reference 提供与其运动趋势一致的 horizontal velocity feedforward？

本阶段禁止事后把 `τ_ref` 从 `0.45 s` 改为 smoke 中新的闭环 lag；`τ_ref=0.45 s` 继续冻结。

## 2. 禁止直接使用 future horizontal velocity

现有 quantity-specific horizon analysis 已冻结：

```text
horizontal_position trusted horizon = 0.55 s
horizontal_velocity trusted horizon = NOT_FROZEN
```

因此以下输入继续禁止进入 production：

```text
DeckMotionPredictionPoint.velocity_ned_mps at future τ
DeckMotionPredictionPoint.acceleration_ned_mps2 as direct feedforward
```

不能因为 position-only B1 不足，就绕过已冻结的 Future Twist 失败证据。

## 3. 候选：Position-derived preview average velocity

同一条 6-DoF prediction trajectory 的所有 translation point 都相对同一个冻结 `uav_origin_ned`。因此两点之差会消除 UAV origin：

```text
Δp_D^pred(τ)
= r_D/U0^pred(τ) - r_D/U0^pred(0)
```

第一版候选固定使用已经冻结的 `τ_ref=0.45 s`：

```text
v_preview^pred(t)
= Δp_D,xy^pred(0.45) / 0.45
```

它的物理含义是：从当前时刻到 `0.45 s` future reference 的**预测平均甲板水平位移率**，不是 `t+0.45 s` 的瞬时 future velocity。

在 constant-acceleration 轨迹下：

```text
v_preview = v0 + 0.5 * a * τ_ref
```

相比直接 future velocity：

```text
v_future = v0 + a * τ_ref
```

preview average 只使用一半 acceleration extrapolation，因此有可能保留 future-position trend，同时降低旧 Future Twist 中 acceleration-error 全幅外推造成的风险。

## 4. Offline Ground Truth 定义

Ground Truth 只用于离线评分。对 prediction publish time `t`：

```text
v_preview^GT(t)
= [p_D^GT(t+τ_ref) - p_D^GT(t)]_xy / τ_ref
```

误差：

```text
e_v_preview
= ||v_preview^pred - v_preview^GT||_2
```

注意：这里评分的是未来区间平均位移率，因此不能拿 instantaneous future velocity GT 替代。

## 5. Frozen 数据与预注册门

只允许先使用已经冻结、未由 production B1 结果挑选的 2026-08-31 shadow 4×3 Bag：

```text
static / rollpitch / combined / rigid_body_motion
× seeds 1 / 2 / 3
```

对应 Prediction-informed Reference shadow 正式结果目录见：

```text
results/prediction_informed_reference_shadow_marine_4x3_20260831_static
results/prediction_informed_reference_shadow_marine_4x3_20260831_rollpitch
results/prediction_informed_reference_shadow_marine_4x3_20260831_combined
results/prediction_informed_reference_shadow_marine_4x3_20260831_rigid_02
```

候选在任何 production 代码实现前必须同时满足：

```text
τ_ref = 0.45 s exactly
valid coverage >= 0.95 per episode
preview velocity vector P95 <= 0.15 m/s per episode
4/4 scenario pooled P95 <= 0.15 m/s
matrix pooled P95 <= 0.15 m/s
nonfinite / GT interpolation / provenance failure = 0 except end-of-bag future boundary exclusions
```

`0.15 m/s` 沿用项目原有 horizontal velocity prediction budget 和 Landing Window enter relative-speed threshold，不根据本轮结果重新选择。

若任一 episode 不通过，则本候选结论固定为：

```text
POSITION_DERIVED_PREVIEW_FF_NOT_SUPPORTED
```

不得为了通过而缩短 `τ_ref`、放宽 `0.15 m/s`、换 seed 或逐 scenario 配不同 feedforward horizon。

## 6. 若 offline gate 通过后的 production B2 定义

只有第 5 节 gate 通过，才允许扩展 production tracking mode。Position reference 仍保持当前 B1：

```text
p_ref,xy = p_U,xy + r_D/U0,xy^pred(0.45)
```

Velocity feedforward 改为：

```text
v_cmd_ff
= k_ff * v_preview^pred
+ k_rel * (v_D,current^B0 - v_U)
```

其中：

- `v_preview^pred`：本说明定义的位置派生 preview average velocity；
- `v_D,current^B0`：原 `TargetStateEstimator` 当前 deck velocity，只用于既有 relative-speed damping；
- `v_U`：PX4 current horizontal velocity；
- `k_ff`、`k_rel`：保持现有 production 参数，不新增为通过实验而调的 gain；
- velocity magnitude / feedforward acceleration limits：保持现有 production limits。

该结构明确区分：

```text
future position evidence -> preview feedforward base term
current-state estimate    -> relative-speed damping term
```

不会把未冻结的 future twist 偷渡进 production。

## 7. Fallback

若任一条件不满足：

```text
prediction missing/stale
trajectory invalid
τ=0 or τ=0.45 point missing
position point nonfinite
preview velocity nonfinite
```

则本周期 preview feedforward invalid，必须回退当前 position-only B1/B0 velocity feedforward；不能保持陈旧 preview velocity。

## 8. Production 验收顺序

若 offline gate 通过：

1. pure C++ derivation/helper tests；
2. full workspace regression；
3. static seed1 safe-altitude smoke；
4. combined seed1 safe-altitude smoke；
5. rigid_body_motion seed1 safe-altitude smoke；
6. 要求 Safety/Planar 不回退；
7. 与 position-only B1 和 frozen B0 对比：
   - horizontal RMSE/P95；
   - relative-speed RMSE/P95；
   - error<=0.15 fraction；
   - speed<=0.15 fraction；
   - Landing Window maximum continuous satisfied duration；
   - Reactive Window open count/duration。

只有 combined 或 rigid 至少一个场景出现明确 readiness 改善，并且 static 无明显回退，才允许扩大到 4×3。

## 9. 安全边界

本阶段继续禁止：

- Ground Truth 在线使用；
- future `velocity_ned_mps` / `acceleration_ned_mps2` 直接进入 controller；
- 修改 Landing Window threshold；
- 修改 Predictive Landing Window guard；
- 事后修改 `τ_ref=0.45 s`；
- dynamic descent/contact；
- `NAV_LAND` / automatic Disarm；
- NMPC 或 RL。
