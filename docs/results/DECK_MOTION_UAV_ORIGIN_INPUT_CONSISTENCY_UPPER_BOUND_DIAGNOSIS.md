# DeckMotion UAV-Origin Input-Consistency Upper-Bound Diagnosis Result

## 1. 冻结结论

本阶段严格只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

未运行新 SITL、未读取 seed2/3、未修改 production estimator/controller/YAML/ROS topic。

冻结结论：

```text
POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT
```

即 UAV-origin velocity input 确实存在可测误差，而且 ideal UAV velocity 能显著改善 interval-level origin consistency；但只替换 origin velocity不能消除 K0 的约 `0.30 s` lag。即使同时使用 ideal relative position + ideal UAV velocity，production-bandwidth CA 仍保留 `0.30 s` lag；near-exact position trust 虽可消除/显著缩短 lag，却继续产生 acceleration spike。因此当前 sampled position-only CA path 存在 bandwidth/noise trade-off，不能通过单独修正 UAV-origin input、继续压 R 或局部 model tuning闭合。

## 2. Formal provenance

两个 episode 均通过：

```text
strict C++ production replay = 622/622 exact
Python recorded-input CA vs C++ K0 = 622/622 paired
source sample-time max error = 0
Python/C++ acceleration max error = 1.55e-14 / 7.23e-15 m/s²
full-future INNER = 127 / 114
K0 RMSE = 0.3971665641 / 0.3723672141 m/s²
K0 current-ZOH shared = 10 / 15
ideal position coverage = 100%
ideal UAV velocity coverage = 100%
```

上一阶段 O1/O2 也在本 scorer 中精确复现，因此不存在 cross-stage scorer drift。

## 3. UAV-origin input quality

### 3.1 Recorded UAV velocity vs physical UAV velocity

| episode | horizontal velocity RMSE | P95 | max | N bias | E bias |
| --- | ---: | ---: | ---: | ---: | ---: |
| combined | `0.08271 m/s` | `0.12790` | `0.23883` | `+0.00857` | `-0.01102` |
| rigid | `0.07920 m/s` | `0.11899` | `0.22060` | `+0.00919` | `-0.01152` |

因此 production UAV-origin velocity 并不是 ideal input。

### 3.2 Accepted-interval UAV displacement consistency

相邻 accepted interval 数：

```text
combined = 933
rigid = 935
invalid = 0 / 0
```

Recorded trapezoid UAV displacement vs physical UAV displacement：

| episode | RMSE | P95 | max |
| --- | ---: | ---: | ---: |
| combined | `0.002760 m` | `0.004708` | `0.008555` |
| rigid | `0.002629 m` | `0.004035` | `0.007912` |

Ideal-UAV-velocity trapezoid vs physical UAV displacement：

| episode | RMSE | P95 | max |
| --- | ---: | ---: | ---: |
| combined | `0.000215 m` | `0.0000775` | `0.003009` |
| rigid | `0.000103 m` | `0.0000796` | `0.001228` |

因此 ideal UAV velocity oracle 的确把 origin displacement consistency 提升了约一个数量级。

## 4. Cross-stage O1/O2 reproduction

| candidate | combined RMSE | lag | shared | rigid RMSE | lag | shared |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| O1 ideal position + recorded UAV + production R | `0.247673` | `0.30 s` | `26/127` | `0.229278` | `0.30 s` | `30/114` |
| O2 O1 + near-exact R | `1.153598` | `0.00 s` | `46/127` | `0.483433` | `0.00 s` | `45/114` |

与上一阶段 frozen result 精确一致。

## 5. U0/U1/U2 formal result

Material gate：

```text
availability >= 95%
future usage = 0
RMSE/K0 <= 0.60
best lag <= 0.15 s
shared >= 20 / 30
```

所有 candidate availability=`100%`、future usage=`0`、nonfinite=`0`。

### combined_s1_control

| candidate | RMSE / m/s² | RMSE/K0 | best lag | shared | pass |
| --- | ---: | ---: | ---: | ---: | --- |
| U0 recorded position + ideal UAV + production R | `0.372324` | `0.93745` | `0.30 s` | `14/127` | FAIL |
| U1 ideal position + ideal UAV + production R | `0.216028` | `0.54392` | `0.30 s` | `30/127` | FAIL |
| U2 U1 + near-exact R | `1.129901` | `2.84491` | `0.00 s` | `58/127` | FAIL |

### rigid_body_motion_s1_control

| candidate | RMSE / m/s² | RMSE/K0 | best lag | shared | pass |
| --- | ---: | ---: | ---: | ---: | --- |
| U0 recorded position + ideal UAV + production R | `0.351107` | `0.94291` | `0.30 s` | `16/114` | FAIL |
| U1 ideal position + ideal UAV + production R | `0.200339` | `0.53801` | `0.30 s` | `34/114` | FAIL |
| U2 U1 + near-exact R | `0.410982` | `1.10370` | `0.05 s` | `61/114` | FAIL |

## 6. 解释

### 6.1 UAV-origin input error存在，但不是 lag 主因

U0 相对 K0 的 current RMSE只改善约 `6%`，并且两个场景 best lag 都仍是 `0.30 s`。因此 recorded UAV-origin velocity error不能解释主要 phase lag。

### 6.2 Ideal position + ideal origin 有明显 current-RMSE headroom

U1 两场景 current RMSE均达到约 `0.54×K0`，shared达到 `30/127`、`34/114`，说明 visual relative-position value 和 UAV-origin input 的联合误差确实占据相当一部分 current acceleration error。

但 U1 两场景 best lag仍然都是 `0.30 s`，所以 production-bandwidth position-only CA dynamics仍是关键限制。

### 6.3 High bandwidth 去 lag，但继续放大微小离散误差

U2 将 combined lag降到 `0 s`、rigid降到 `0.05 s`，shared提升到 `58/61`，证明当前 CA model并非数学上无法即时响应 position information。

然而 near-exact position trust 继续产生 acceleration spike：combined RMSE=`1.1299 m/s²`，rigid=`0.4110 m/s²`，明显不能作为 production候选。即使 ideal UAV-origin input 已把 interval displacement mismatch压到亚毫米量级，spike仍存在，因此上一阶段 O2 spike 不能主要归因于 recorded UAV-origin inconsistency。

## 7. 冻结边界

本阶段关闭：

```text
UAV-origin-only rescue
near-zero R rescue
position-only CA local R/Q tuning rescue
```

保留的正证据是：

```text
better relative-position value + better UAV-origin input materially improves current RMSE
```

但不能据此把 Ground Truth、ideal UAV velocity 或 near-exact R 接入 runtime。

下一步若继续 estimator/readiness closure，应停止在 position-only CA path 上做局部参数/model变体，优先诊断是否存在额外的可运行 first-derivative information path（例如与 sample time严格对齐的 UAV/deck velocity observation）能够在不过度放大 position noise的情况下解除 `0.30 s` lag。任何新 observer仍需先独立 plan/reference/build，再做 frozen-data information upper bound。

## 8. 安全边界

继续禁止：

- Ground Truth runtime usage；
- production UAV source / R / Q switch；
- future horizontal velocity/acceleration production authority；
- Landing Window `0.15 m / 0.15 m/s / 1.00 s` threshold修改；
- dynamic relative/final descent、touchdown/contact；
- `NAV_LAND` / automatic Disarm。

## 9. 回归

UAV-origin interpolation/replacement/displacement/classification regression=`12/12 PASS`。

fresh 全工作区回归：`510 tests, 0 errors, 0 failures, 0 skipped`。
