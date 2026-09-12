# 传统控制 Baseline 冻结与正式场景注册

## 1. 目的与边界

本文冻结后续论文中传统方法的 baseline 身份、参数来源、可直接复用的既有证据、场景/seed 规则以及允许修改范围。

本文不改变任何 controller、Landing Window、下降或接触实现，不授权新的 dynamic descent/contact。本文中的 `BL0–BL3` 是本轮研究主线的新 baseline ID；历史 `PAPER_RESULTS.md` 中的 `B0–B5` 保留原定义，二者不得混用。

Phase A 冻结锚点：

```text
repository commit = 1f201aee56a04cad15bafaa816835e23fa970eaf
PX4 commit       = 2ba5840a19ab
```

本轮开始时存在的以下工作区修改不属于本 baseline freeze，不得作为 baseline snapshot 的一部分：

```text
docs/plans/HIGH_SPEED_CONSTANT_VELOCITY_RELATIVE_MPC_BENCHMARK_PLAN.md
scripts/plot_typical_moving_deck_landing_trajectory.py
docs/reference/PROCHAZKA_2024_MPC_FAA_BENCHMARK.md
```

## 2. 冻结源文件

Phase A 锚点下，与 baseline 行为直接相关的 Git blob 为：

| 文件 | blob |
| --- | --- |
| `src/aruco_precision_landing_cpp/config/px4_aruco_landing.yaml` | `eab34daee307854c0c2caeedde036f5c366ef405` |
| `src/aruco_precision_landing_cpp/src/px4_aruco_landing_node.cpp` | `6fd521351a6dbe4b90eff627c1b8096dbe37e65d` |
| `src/aruco_precision_landing_cpp/src/relative_mpc_controller.cpp` | `ea665bf19ea673be42f591d9cc0c2e9f24a45ba0` |
| `src/aruco_precision_landing_cpp/src/landing_window.cpp` | `806a31fd6a50ee8308a5d4aeb2a816820cd2e58a` |
| `src/aruco_precision_landing_cpp/src/predictive_landing_window.cpp` | `fcd11350cd57ca331d95f74c47bd7db381a03d97` |
| `scripts/experiment_utils.py` | `7f394a7a73058d07ceede6685b185eb855f96ba0` |
| `config/experiments/paper_baseline_20x20.yaml` | `b66ba782029c0b7a65a527703bfdee6ebedba621` |
| `config/experiments/paper_ablation.yaml` | `bd436d3e0d0edeb1ab95a643c0e38b281f82fc9c` |

若以后因 regression fix 改动上述文件，必须记录新 commit/blob，并重新运行所有受影响 baseline；不得静默沿用旧结果。

## 3. 新研究主线的 baseline 定义

### 3.1 BL0 — Rule-based tracking + Reactive Landing Window

冻结定义：

```text
tracking.mode = PREDICTED_POSITION_VELOCITY_FF
Reactive Landing Window = production
Predictive Landing Window = 不参与 production decision
terminal control = existing position-mode terminal path
```

默认关键参数来自 `px4_aruco_landing.yaml`：

```text
tracking.max_position_target_speed_mps = 2.0
tracking.max_position_target_step_m    = 0.20
tracking.velocity_feedforward_gain     = 1.0
tracking.relative_velocity_gain        = 0.25
tracking.max_velocity_feedforward_mps  = 1.5
landing_window enter error/speed       = 0.15 m / 0.15 m/s
landing_window enter deck tilt         = 5 deg
landing_window required duration       = 1.00 s
```

BL0 是最低复杂度工程 baseline；后续只允许 regression fix，不允许因 proposed 方法结果重新调权重、门限或 seed。

### 3.2 BL1 — 4-state XY Relative MPC + Reactive Landing Window

冻结定义：

```text
state = [e_x, e_y, v_rel_x, v_rel_y]
input = UAV horizontal acceleration feedforward
PX4 interface = TrajectorySetpoint position/velocity/acceleration
Landing Window = Reactive
```

关键 frozen 参数：

```text
relative_mpc.sample_period_s                         = 0.05
relative_mpc.horizon_steps                           = 20
relative_mpc.state_weights                           = [8, 8, 2, 2]
relative_mpc.terminal_state_weights                  = [16, 16, 4, 4]
relative_mpc.maximum_uav_speed_mps                   = 2.0
relative_mpc.maximum_acceleration_mps2               = 1.5
relative_mpc.maximum_acceleration_increment_mps2     = 0.25
relative_mpc.acceleration_feedforward_scale          = 1.0
relative_mpc.use_deck_acceleration_disturbance       = true
relative_mpc.time_limit_s                            = 0.02
```

历史论文实验里的 `B3` 对应当时的 `RELATIVE_MPC` 方法族；历史编号不得在新文档中直接改名为 BL1，只能通过显式映射引用。

### 3.3 BL2 — PIRMPC + Reactive Landing Window

冻结定义：

```text
tracking.mode = PREDICTION_INFORMED_REFERENCE_MPC
future horizontal position lookahead = 0.45 s
velocity_feedforward_gain = 0.25
Relative MPC = BL1 frozen QP
Landing Window = Reactive
future horizontal velocity/acceleration = 不进入 production control
```

冻结参数来自 `docs/results/PREDICTION_INFORMED_MPC_DYNAMIC_READINESS_20260831.md`。该文档明确说明其 4×3 Marine 数据属于 development/safety evidence，不得重标为 clean-commit thesis provenance。

BL2 当前可直接支持的结论仅限 safe-altitude tracking：

```text
Marine 4×3 Safety Gate = 12/12 PASS
combined/rigid dynamic 6 episodes MPC fallback = 0
non-solved status = 0
deadline miss = 0
solve P95 approximately 0.216–0.259 ms
combined mean horizontal RMSE approximately 0.179 m
rigid mean horizontal RMSE approximately 0.170 m
true 1.00 s Landing Window readiness = NOT_REACHED
```

因此 BL2 不能被描述为已经完成动态 touchdown 的 baseline。

### 3.4 BL3 — PIRMPC + existing Predictive Landing Window

冻结定义：

```text
tracking = BL2
landing decision benchmark = existing Predictive Landing Window
existing Predictive Window semantics = Reactive-open first + future-tilt veto
```

现有 Predictive Window 仍是 shadow-only：

```text
future normal/tilt trusted horizon = 0.70 s
future vertical velocity horizon   = 0.25 s, disabled for decision
future angular velocity horizon    = 0.20 s, disabled for decision
physical deck tilt gate            = 5 deg
```

`docs/results/PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md` 可直接作为“existing Predictive tilt-veto”的独立 decision baseline 证据：12/12 Safety Gate PASS、可评分样本 false-safe=0，但 combined/rigid 中 Reactive Window 本身没有 open opportunity。

该结果并非“BL2+Predictive Window 已经作为 production controller 完成 touchdown”的证据。BL3 在最终论文主 touchdown 表中的资格必须由后续独立 promotion 决定；否则只进入 Landing Window 专项表。

## 4. 历史 B0–B5 与新 BL0–BL3 的关系

历史 `scripts/experiment_utils.py` 定义：

| 历史 ID | 历史语义 | 新主线用途 |
| --- | --- | --- |
| `B0` | default predicted-position + velocity-FF rule path | BL0 的直接历史证据来源 |
| `B1` | prediction horizon = 0 | 历史消融；不等同新 BL1 |
| `B2` | velocity feedforward = 0 | 历史消融；不等同新 BL2 |
| `B3` | `RELATIVE_MPC` | BL1 的直接历史证据来源 |
| `B4` | Relative MPC + validated vertical FF | 历史 heave 能力子项 |
| `B5` | fixed positive-tilt terminal stabilization | 历史固定倾角接触子项，不等同新 BL3 |

任何论文表格必须使用一套编号；若复用旧表，必须在表注给出上述映射，禁止让 `B3` 同时表示 Relative MPC 和 Predictive Window。

## 5. 可直接复用的论文 baseline 结果

`docs/results/PAPER_RESULTS.md` 是已冻结的 clean structured evidence，正式仿真提交为：

```text
71af1cc897136265a999c83dd6034bf156a32a50
```

可直接复用的事实包括：

```text
B0 static touchdown          = 20/20
B0 constant02 touchdown      = 20/20
B0 static horizontal RMSE    = mean 0.0285 m, P95 0.0336 m
B0 constant02 horizontal RMSE= mean 0.0285 m, P95 0.0357 m
historical B3 sinusoidal safe-altitude horizontal RMSE
                             = mean 0.1770 m, P95 0.1848 m
historical B3 constant02 MPC solve mean
                             = 0.1879 ms, P95 0.1994 ms
B5 tilt_roll_pos_2deg touchdown = 10/10
B5 touchdown slip mean/P95      = 0.0529 / 0.0698 m
```

限制：

- `constant02` 是 0.2 m/s，不得在新文档中改写成 0.4/2/4/6 m/s；
- B5 只证明固定 `+2 deg roll`，不得外推动态 roll/pitch；
- historical B3 只证明当时 Relative MPC；
- PIRMPC 4×3 与 Predictive Window 4×3 是后续 development evidence，最终论文统计需要 clean-commit 重跑；
- 被 Safety Gate 拦截的历史槽位保留 `NOT_APPLICABLE`，不得改记为成功或删除。

## 6. Baseline 参数冻结规则

从本文件提交起：

1. BL0–BL3 的 controller 数学、Landing Window 阈值、estimator 配置与 PX4 baseline interface 不因 proposed 结果调参。
2. regression fix 仅限修复可证明的软件错误、接口错误、数值错误或 provenance 错误；不得以“提升 baseline/美化结果”为理由调整控制律。
3. regression fix 后必须：
   - 保存 old/new commit；
   - 说明 bug 影响范围；
   - 对所有受影响 baseline 重跑相同场景/seed；
   - 同时保留修复前结果，不得覆盖原始 evidence。
4. high-speed `constant2/4/6` 使用独立 profile；不得改写 default config 或 `constant02/constant` 历史语义。
5. proposed NMPC 不要求复用 BL1/BL2 state、horizon、QP 或 `TrajectorySetpoint.acceleration`。

## 7. 正式场景 family

后续新方法与 baseline 采用同一场景语义：

| ID | 场景 | Phase A 状态 |
| --- | --- | --- |
| `S0` | static | 冻结 |
| `S1` | constant 0.4 m/s regression | 冻结；与 `constant02=0.2 m/s` 分开 |
| `S2` | qualified constant 2/4 m/s | 仅在 high-speed qualification 后进入正式矩阵 |
| `S3` | sinusoidal XY | 冻结 |
| `S4` | heave | 冻结 |
| `S5` | dynamic rollpitch | 核心场景；当前 contact 未授权 |
| `S6` | combined | 核心场景；当前 contact 未授权 |
| `S7` | rigid_body_motion | 核心场景；当前 contact 未授权 |
| `S8-L/M/H` | realistic marine proxy low/medium/high | motion spectrum 由后续 benchmark qualification 冻结 |

S5–S8 在 Phase A 后仍不得因本文档自动开放 descent/contact。

## 8. Seed policy

### 8.1 历史 frozen seed 不改写

历史正式 baseline 保留原 seed，例如：

```text
B0 static touchdown      = 1001..1020
B0 constant02 touchdown  = 2001..2020
paper ablation           = 4101..4910，按现有 YAML 分组
Marine development 4×3   = scenario × seeds 1/2/3
```

Marine `1/2/3` 已被大量设计与诊断使用，因此只能视为 development evidence，不能再宣称是新方法的 pristine held-out final test。

### 8.2 后续新采集的 deterministic namespace

为防止方法之间换 seed，冻结以下生成规则；`scenario_index` 按 `S0=0, S1=1, ..., S8-L=8, S8-M=9, S8-H=10`：

```text
Phase-B calibration design:
seed = 30000 + 100 * scenario_index + replicate, replicate=1..20

Phase-B held-out calibration/test:
seed = 40000 + 100 * scenario_index + replicate, replicate=1..20

final paired controller evaluation:
seed = 50000 + 100 * scenario_index + replicate, replicate=1..20
```

规则：

- 同一 final cell 内所有方法使用同一 seed；
- seed 只由 scenario + replicate 决定，与 method 无关；
- final seed 不用于模型选择、uncertainty calibration、threshold tuning 或 solver tuning；
- 某轮失败不得换 seed；
- 若 simulator 对 seed 范围存在技术限制，必须在生成任何新正式数据前整体映射一次并提交 registry，不能看结果后调整。

## 9. Baseline failure semantics

统一分类：

```text
SUCCESS
CONTROL_FAILURE
ESTIMATION_FAILURE
PREDICTION_INVALID
WINDOW_REJECTED
RECOVERED
SAFETY_GATED
NOT_APPLICABLE
INFRASTRUCTURE_FAILURE
```

其中：

- `SAFETY_GATED`：方法按自身 frozen safety logic 不允许进入该接触工况；
- `NOT_APPLICABLE`：实验设计本身不授权该 method/scenario/profile；
- 二者都不得强制绕过安全门后再统计为 touchdown failure；
- infrastructure failure 必须重跑相同 seed，并保留失败 provenance；
- controller/estimator/prediction failure 不得按 infrastructure failure 删除。

## 10. Ground Truth contract

Baseline 与 proposed 使用同一强制边界：

```text
online controller input:
  /aruco/*
  deck GNSS coarse rendezvous inputs
  /fmu/out/* production state
  production estimator/prediction

forbidden online input:
  /simulation/deck/ground_truth
  /simulation/uav/ground_truth*
  future MotionProfile phase
  evaluator-only labels
```

Ground Truth 只用于 simulator、offline evaluator、false-safe 标签和误差统计。

Phase A 源码审计在 `src/aruco_precision_landing_cpp/src|include|config` 中未发现 `ground_truth`、`/simulation/deck` 或 `/simulation/uav` 依赖。

## 11. Phase A 验收结论

Baseline freeze 完成后，后续工作只允许：

```text
BL0/BL1/BL2: regression fix only
BL3: shadow/decision benchmark；production promotion 必须单独过 gate
```

任何为了扩大 proposed 相对收益而修改 baseline threshold、seed、scene 或参数的行为均违反本 freeze。
