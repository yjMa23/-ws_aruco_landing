# DeckMotion Ideal Deck-Velocity Observation Information Upper-Bound Diagnosis Plan

## 1. 目的

上一阶段冻结：

```text
POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT
```

关键证据：

- U1（ideal relative position + ideal UAV origin velocity + production position R）已经把 combined/rigid current acceleration RMSE降到 `0.21603/0.20034 m/s²`（约 `0.54×K0`），shared=`30/34`，但 best lag仍为 `0.30 s`；
- U2（U1 + near-exact position R）可把 lag降到 `0.00/0.05 s`、shared=`58/61`，但 acceleration spike 使 RMSE恶化到 `1.12990/0.41098 m/s²`。

这说明 sampled position-only CA 路径存在明确 bandwidth/noise trade-off。下一步不再调 position R/Q，而是回答最小信息架构问题：

```text
如果在同一 accepted sample time 提供 deck horizontal velocity observation，
是否能在 production-level position bandwidth 下解除 acceleration phase lag？
```

本阶段只做 offline ideal-information upper bound，不实现 runtime velocity source。

## 2. 数据边界

仅允许读取：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

禁止：

- 新 SITL；
- seed2/3；
- production estimator/controller/YAML/topic 修改；
- position R/Q grid search；
- velocity std grid search；
- Ground Truth runtime usage。

## 3. Baseline / cross-stage provenance

必须继续复现：

```text
strict production replay = 622/622 each episode
Python CA vs C++ K0 = exact source pairing
full-future INNER = 127 / 114
K0 RMSE = 0.3971665641 / 0.3723672141 m/s²
K0 shared = 10 / 15
```

并精确复现上一阶段 U1/U2：

```text
U1 RMSE = 0.216027550 / 0.200338692 m/s²
U1 lag = 0.30 / 0.30 s
U1 shared = 30 / 34

U2 RMSE = 1.129901255 / 0.410982303 m/s²
U2 lag = 0.00 / 0.05 s
U2 shared = 58 / 61
```

任何 drift => provenance failure。

## 4. Ideal deck velocity oracle

使用 `/simulation/deck/ground_truth`：

```text
v_deck,N^GT(t)
v_deck,E^GT(t)
```

按 simulation header time在 formal `INPUT.sample_time_s` 上线性插值；禁止 extrapolation。

只替换/新增 horizontal velocity observation，vertical 不参与本阶段。

Ground Truth只构造 offline same-sample oracle measurement。

## 5. Velocity measurement semantics

CA state：

```text
x = [p_rel, v_deck, a_deck]
```

在每个 production-accepted INPUT sample完成 position update后，追加同 sample time horizontal velocity update：

```text
z_v = [v_deck,N^GT, v_deck,E^GT]
H_v x = [v_deck,N, v_deck,E]
```

使用标准 Joseph-form covariance update。

velocity observation不允许改变 production accepted/rejected position status sequence；只在 `INITIALIZED / UPDATED / REINITIALIZED` sample上应用，不在 production rejected sample上新增 measurement event。

## 6. 固定三个 candidate

### V0 — Production inputs + ideal deck velocity, σv=0.10 m/s

保持 recorded relative position、recorded UAV origin velocity、production position R/F/Q，只追加 ideal deck horizontal velocity observation：

```text
σ_v = 0.10 m/s
```

该数值对应现有 deck GNSS velocity sensor配置量级，仅作为固定 information-weight upper bound；measurement value本身仍是 ideal GT，不代表 noisy GNSS已经可用。

目的：判断 first-derivative information是否单独足以在现有 production input质量下闭合。

### V1 — U1-consistent inputs + ideal deck velocity, σv=0.10 m/s

使用：

```text
ideal relative position
ideal UAV horizontal origin velocity
production position R
ideal deck velocity observation, σ_v=0.10 m/s
```

目的：移除已知 position/origin value error后，判断 realistic-noise-scale velocity observation是否足以解除 lag。

### V2 — U1-consistent inputs + near-exact ideal deck velocity

在 V1 基础上固定：

```text
σ_v = 1e-6 m/s
```

position R仍保持 production 值，不允许同时 near-exact position R。

目的：给 velocity-observation architecture 一个强理论上界，并检查“velocity high bandwidth”是否比“position high bandwidth”更少产生 acceleration spike。

## 7. 固定 material-recovery gate

沿用前两阶段：

```text
availability >= 95%
future source usage = 0
current acceleration RMSE <= 0.60 * K0 RMSE
best lag <= 0.15 s
current-ZOH shared >= 2.0 * K0 shared
```

即：

```text
combined shared >= 20
rigid shared >= 30
```

## 8. 预注册分类

### `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`

V0 两场景同时 PASS。

解释：只需一个足够准确、同 sample time 的 deck velocity observation path，就能在现有 production position/origin input下闭合；后续研究 runtime velocity source quality。

### `JOINT_POSITION_ORIGIN_VELOCITY_OBSERVATION_SUPPORTED`

V0 未同时 PASS，但 V1 两场景同时 PASS。

解释：first-derivative information有足够结构价值，但需要同时改善 relative-position / UAV-origin input consistency。

### `HIGH_QUALITY_DECK_VELOCITY_OBSERVATION_REQUIRED`

V0/V1 未同时 PASS，但 V2 两场景同时 PASS。

解释：velocity observation architecture理论上可行，但 `0.10 m/s` trust不足；后续必须先证明 runtime velocity source质量能达到更严格标准。

### `DECK_VELOCITY_OBSERVATION_INFORMATION_PATH_NOT_SUFFICIENT`

V2 两场景均未通过完整 gate。

解释：即使 near-exact velocity observation也无法同时闭合 RMSE/lag/shared；停止在 `[p,v,a]` low-order position/velocity observer上继续局部 rescue。

### `DECK_VELOCITY_OBSERVATION_INFORMATION_MIXED`

两个场景 attribution不一致。

### `DECK_VELOCITY_OBSERVATION_INFORMATION_PROVENANCE_FAILURE`

formal replay、U1/U2 cross-stage baseline或 GT velocity coverage失败。

## 9. 正确性门

- deck GT header-time velocity interpolation PASS；
- no extrapolation；
- horizontal velocity update H矩阵正确；
- Joseph covariance update正确；
- position update后同 sample velocity update，不重复 propagation；
- rejected position sample不新增 velocity update；
- V0不修改 recorded position/UAV origin；
- V1/V2精确复用 U1 ideal position+ideal UAV inputs；
- U1/U2 cross-stage provenance exact；
- classification regression PASS；
- full workspace build/test PASS。

## 10. 阶段退出

本阶段只冻结 first-derivative information architecture attribution。任何 PASS 都不授权直接使用 Ground Truth、GNSS velocity或其它 runtime velocity source。

完成后同步 README、docs index、OPERATIONS、SYSTEM_OVERVIEW、DATA_PROVENANCE、包 README、NEXT_DEVELOPMENT_PLAN，并提交 clean checkpoint。
