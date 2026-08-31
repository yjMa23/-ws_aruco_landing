# 论文完成长期路线图与当前下一任务

> 本文件只描述尚未完成的工作、验收指标和当前下一任务。已经实现并验证的事实以 `docs/reference/SYSTEM_OVERVIEW.md` 为唯一事实源；冻结论文数据见 `docs/results/PAPER_RESULTS.md`。

## 1. 最终论文目标

论文最终不要求机械复现开题报告中某一种指定算法，而要求完成以下闭环研究问题：

```text
船舶 GNSS 粗引导
→ 视觉捕获与高精度相对位姿
→ 时间对齐的甲板状态估计
→ 短时甲板运动预测与可信度评估
→ 预测驱动的安全着陆窗口决策
→ 随未来甲板运动变化的下降参考轨迹
→ 相对跟踪 / 前馈控制
→ 最终下降、触地确认和接触后安全保持
→ 复杂运动、噪声、时延、丢帧下的系统评测
→ HIL 或真实移动平台验证
```

最终论文至少需要回答三个核心问题：

1. **Q1：视觉与状态估计是否足够准确、稳定，能够支撑动态甲板降落？**
2. **Q2：短时甲板运动预测是否能够提供可靠的未来信息，并改善着陆时机决策？**
3. **Q3：预测信息进入参考轨迹和控制后，是否能在复杂甲板运动下提升成功率、精度或安全裕度？**

论文后续工作必须围绕这三个问题收敛，不再以“增加更多算法模块”为目标。

---

## 2. 毕业级最低闭环指标

以下 11 项全部形成可复现证据后，传统方法硕士论文主线视为完整：

1. 能从 GNSS 会合自动进入视觉捕获和视觉接管。
2. 能持续输出动态甲板相对位置、姿态及必要导数状态，且无 Ground Truth 泄漏到控制器。
3. 能给出短时未来甲板运动预测，并同时给出可解释的可信度/有效时域。
4. 能根据当前状态、未来预测和可信度自动输出 `WAIT / DESCEND / ABORT/RECOVER` 决策。
5. 能生成随未来甲板运动变化的 time-varying landing reference，而不是只追踪当前甲板点。
6. 能由当前规则式控制或 relative MPC 稳定跟踪该参考；不要求为了论文强制实现 NMPC。
7. 至少在一种具有水平运动、升沉和姿态变化的 realistic combined 6-DoF 条件下完成自主 touchdown。
8. 与无预测/仅当前状态 baseline 相比，预测方法在至少一个预注册主要指标上有明确量化改善，且不能以明显破坏安全性为代价。
9. 完成视觉噪声、时延、丢帧和预测误差的系统鲁棒性实验。
10. 至少完成 HIL + 实际计算平台/相机链路验证；更推荐完成室内真实无人机 + 移动甲板验证。
11. 完成 baseline、ablation、正式统计、失败案例、数据来源和复现实验包，能够直接支撑论文表格与图。

### 2.1 最终必须报告的主要指标

#### 感知与状态估计

- ArUco / Planar Board 有效覆盖率。
- 甲板中心位置 RMSE / P95。
- 甲板法向或姿态误差 RMSE / P95。
- 观测年龄 median / P95 / max。
- Marker fallback/source 占比。
- 非有限输出、时间倒退、无效 frame、Ground Truth 泄漏事件数：必须为 `0`。

#### 短时预测

至少在固定预测时域（当前以 `0.5 s` 为主要论文时域）报告：

- future horizontal position error P95。
- future vertical position error P95。
- future normal error P95。
- future yaw error P95。
- future horizontal/vertical velocity error P95（若最终决策或控制实际使用）。
- future angular velocity error P95（若最终决策或控制实际使用）。
- prediction valid/trusted coverage。
- uncertainty 与真实预测误差的 correlation / calibration / tail capture。

**原则：**论文不要求所有 Future Twist 旧 hard gate 必须 `12/12`。最终只对实际进入着陆窗口或控制律的预测量设生产门；不被使用的导数量保留为诊断指标。

#### 着陆决策

- landing-window precision / false-safe rate。
- unsafe-window rejection rate。
- WAIT→DESCEND 决策延迟。
- aborted/recovered approach count。
- time-to-land / mission completion time。
- touchdown 时甲板 roll / pitch / vertical velocity / angular velocity。

其中 **false-safe 导致的安全违规必须为 `0`**；阈值必须来自安全几何、控制能力或实验预注册，不允许按结果事后挑选。

#### 轨迹与控制

- horizontal tracking RMSE / P95。
- relative-height tracking RMSE / P95。
- relative horizontal velocity P95。
- relative vertical velocity P95。
- control saturation ratio。
- MPC solve mean / P95 / max（启用 MPC 时）。
- solver failure / timeout / fallback count。

#### 触地与任务级指标

- touchdown success rate + Wilson 95% CI。
- touchdown horizontal error / slip。
- touchdown relative vertical velocity。
- touchdown deck attitude / angular rate。
- penetration / unsafe-contact event count。
- `NAV_LAND` / automatic Disarm 非授权触发数：必须为 `0`。
- recovery 成功率与首次终端失败分类。

#### 工程实时性

- camera → detection latency。
- detection → state estimate latency。
- estimate/prediction → control output latency。
- end-to-end latency。
- estimator/controller frequency。
- CPU/GPU/内存占用。
- Jetson/PX4/HIL 下的丢包、超时和 deadline miss。

---

## 3. 总体阶段划分

后续按以下命名阶段顺序推进。除非当前阶段的验收门通过，否则不要提前实现后续高风险功能。

### 短时预测与可信度闭环

**目标：**把当前 Future Twist 诊断收口为“哪些未来量可信、可信到什么时域、如何判断可信”，为着陆窗口和前馈控制提供稳定接口。

必须完成：

1. Replay-observable Marine 正式 4×3 数据冻结，并逐轮通过 production-math strict replay equivalence。
2. covariance / confidence 与真实预测误差的相关性、分位数和 tail capture 分析。
3. 明确 translation 与 rotation 是否可共用 confidence 逻辑；没有证据不得强行统一。
4. 明确最终生产接口：
   - 必用预测量；
   - 仅诊断预测量；
   - trusted horizon；
   - invalid / stale / low-confidence 行为。
5. 若旧 CA full-twist 外推不适合全部场景，允许采用最小的 confidence-gated blend / model selection，但必须先由固定数据证明，再修改 production estimator。

本阶段退出条件：

```text
replay coverage >= 99%
sample time max error <= 1e-6 s
state vector P95 error <= 1e-6
state vector max error <= 1e-5
```

并且：

- Future position / normal / yaw 的现有通过结果不得回退。
- 对真正进入后续 landing-window/control 的预测量必须定义 trusted/invalid 判据。
- 不要求无关 Future Twist 指标为了形式上的 `12/12` 被过度调参。

### 预测驱动的 Landing Window

**目标：**把“根据当前状态是否安全”升级为“根据未来短时甲板运动是否存在足够长的安全窗口”来决定最终下降时机。

建议状态逻辑：

```text
TRACK_TARGET
→ WAIT_LANDING_WINDOW
    ├─ future window safe + confidence sufficient → DESCEND
    ├─ window temporarily unavailable           → WAIT/TRACK
    └─ confidence lost / hard safety violation  → RECOVER/ABORT
```

窗口至少评估：

- future roll / pitch 或 deck normal。
- future vertical motion / relative-height feasibility。
- 必要时 future angular rate。
- horizontal tracking readiness。
- visual freshness / prediction confidence。
- 连续安全窗口持续时间。
- 最终下降预计所需时间或安全终端段时间。

必须实现两个可比较基线：

```text
Reactive Window:
只根据当前状态判断。

Predictive Window:
使用未来轨迹 + trusted horizon 判断。
```

本阶段主要验收指标：

- false-safe safety violation = `0`。
- `WAIT / DESCEND / RECOVER` 转换全量记录原因、阈值和时间戳。
- 同一固定场景/seed 下，Predictive Window 相比 Reactive Window 在 touchdown deck motion、abort count、成功率或完成时间中至少一个主要指标有明确改善或风险降低。
- 禁止通过扩大危险阈值换成功率。

### Prediction-informed Reference 与控制

**目标：**让预测信息真正进入下降参考和前馈控制，而不是只作为 shadow 诊断。

优先使用最小实现：

```text
predicted deck pose trajectory
+ landing offset profile
→ time-varying landing reference

可信 deck velocity / motion term
→ feed-forward

relative position/velocity error
→ existing rule-based / relative MPC feedback
```

不默认实现 NMPC。只有现有控制结构无法满足预注册指标时，才允许论证更复杂控制器。

必须比较：

```text
B0  Reactive/current-state baseline
B1  + state estimation
B2  + future pose/reference
B3  + predictive landing window
B4  + prediction-informed feedforward / relative MPC
```

实际 ablation 名称可沿用现有 B0～B5 体系，但必须保证论文中定义唯一且稳定。

本阶段退出条件：

- prediction invalid/stale 时安全回退到已验证路径。
- solver failure/timeout/nonfinite 不得产生危险 setpoint。
- 在至少一个动态场景中，B4 相比无预测 baseline 对 tracking error、touchdown error、touchdown deck motion 或成功率有明确收益。
- 静态场景不得因预测功能出现明显回退。

### Realistic Marine 6-DoF Benchmark

**目标：**使论文能够从“人工 MotionProfile”升级为“具有海洋统计意义的 6-DoF 甲板运动基准”，但不把论文扩展为船舶水动力研究。

推荐最小路线：

```text
wave spectrum / configured motion spectrum
→ 简化 RAO 或可解释 response model
→ deterministic-seed 6-DoF vessel trajectory
→ WAM-V rigid-body replay
```

允许先离线生成轨迹再 replay；不要求 CFD、实时完整水动力、真实 wave-body coupling。

至少建立：

- calm / low / medium / high 四档运动强度，或等价的四组可解释 benchmark。
- 每档固定 seed，可完全复现。
- 明确 roll/pitch/heave/yaw 的 RMS、P95、主要频率/PSD 特征。
- 只有当运动谱与标准海况建立了可验证映射时，论文才使用“Sea State 2/3/4/5”这类命名；否则使用“低/中/高动态海况代理场景”。

本阶段安全边界：

- Ground Truth 只能驱动仿真与离线评价，不得进入控制器。
- 海浪 visual 不能伪装成真实 hydrodynamics。
- 不以增加物理复杂度为目标，只要求能产生论文可解释、可复现、覆盖代表性运动强度的 deck motion。

### 正式鲁棒性、消融与统计实验

**目标：**系统回答“预测在什么误差、时延和视觉退化范围内仍然有价值”。

至少覆盖：

#### 视觉测量退化

- nominal。
- 小/中/大 measurement noise。

#### 时延

建议至少：

```text
0 ms
50 ms
100 ms
150 ms
```

若系统真实链路测得的延迟范围明显不同，则按实测范围重新预注册。

#### 丢帧/丢包

建议至少：

```text
0%
5%
10%
20%
```

#### 预测退化

- nominal。
- biased prediction。
- delayed prediction。
- low-confidence / invalid prediction。

正式实验规则：

- smoke：每组合先 `>=3 seeds`。
- 正式主要比较：每组合至少 `10 seeds`；最核心 baseline/proposed 对比优先 `20 seeds`。
- 固定 seed 集合，不因结果更好而换 seed。
- 成功率必须报告 Wilson 95% CI。
- 连续指标报告 mean / P95 / bootstrap 95% CI。
- 失败轮次保留并分类，不允许删除异常结果以改善统计。
- `NOT_APPLICABLE` 必须保留原因，不伪装成成功或从记录中消失。

本阶段最终需要至少形成：

1. baseline 主结果表。
2. predictive-window 对比表。
3. prediction-informed control 消融表。
4. robustness 表。
5. success-rate 图。
6. tracking/touchdown error 图。
7. prediction-error / confidence calibration 图。
8. 典型成功案例与失败案例。

### HIL / 物理验证

**最低毕业级目标：**完成实际硬件链路验证，不要求必须上真实海船。

最低配置：

```text
实际 PX4 / Pixhawk
+ Jetson Orin NX 或最终机载计算平台
+ 实际相机
+ 实际 Planar ArUco Board
+ SITL/HIL 或受控移动甲板输入
```

必须报告：

- 端到端 latency。
- estimator / controller 频率。
- CPU/GPU/内存。
- MPC solve time（若使用）。
- 丢帧/超时。
- 长时间运行稳定性。

更推荐的物理验证：

```text
室内真实无人机
+ 小车/滑轨/简化 2~3 DoF 或 6DoF 移动甲板
```

至少重复：

- static。
- constant velocity。
- sinusoidal / heave / small tilt 中至少两类。

真实船舶/海上试验属于强加分项，不作为当前传统基线论文的阻塞前置条件。

### 论文结果冻结与可复现实验包

最终必须形成：

- 清晰的 method definition。
- 完整参数快照。
- 固定 seeds。
- 每轮原始 Bag/日志或哈希来源。
- 统一 evaluator。
- 统一聚合脚本。
- 表格、SVG/PDF 图和统计脚本可一键重建。
- 成功/失败/NOT_APPLICABLE 分类规则。
- README / SYSTEM_OVERVIEW / OPERATIONS / DATA_PROVENANCE 同步。
- 论文中明确本人贡献，不把 VRX、PX4、OpenCV、OSQP 等第三方能力写成自研。

最终论文建议形成三个贡献点：

1. **面向移动海洋甲板的鲁棒视觉相对状态估计与共面多 Marker 位姿处理。**
2. **基于短时甲板运动预测和可信度的安全着陆窗口决策与动态下降参考生成。**
3. **预测前馈的相对轨迹跟踪、终端安全降落及复杂动态/退化条件下的系统验证。**

---

## 4. 明确不作为毕业阻塞项的工作

除非后续实验证明现有方法无法满足指标，否则以下工作不进入默认路线：

- 不为了形式要求把 KF/error-state estimator 重写成某个指定 ESKF。
- 不默认实现 full nonlinear MPC / NMPC。
- 不做 CFD。
- 不做完整实时船舶水动力求解。
- 不要求任意 roll/pitch 相位下强行接触；优先通过预测 Landing Window 避开危险相位。
- 不继续优化已经通过正式验收的 Planar Board / RefineLM / SUBPIX，只允许 regression fix。
- 不把视觉海浪当成真实海况动力学证据。
- 不在传统基线论文闭环前引入强化学习。
- 不把真实海船试验设为唯一毕业前置条件。

---

## 5. 当前阶段：Dynamic Landing Readiness Closure

Prediction-informed reference / feedforward 已完成从 shadow geometry 到 production safe-altitude 控制的分级验证；当前 strongest traditional tracker 已冻结为 `PREDICTION_INFORMED_REFERENCE_MPC`。正式 Marine `static/rollpitch/combined/rigid_body_motion × seed1/2/3` 证据显示 Safety Gate=`12/12 PASS`，动态 `combined/rigid_body_motion` 的 Planar Gate=`6/6 PASS`、Ground-Truth false-open gate=`6/6 PASS`，MPC `fallback/non-solved/deadline miss=0`，solve-time P95=`0.216–0.259 ms`。

当前 best dynamic tracking 已把 combined mean horizontal RMSE 从约 `0.273 m` 降到 `0.179 m`、relative-speed RMSE 从约 `0.399 m/s` 降到 `0.290 m/s`；rigid-body 分别从约 `0.267 m` 降到 `0.170 m`、`0.395 m/s` 降到 `0.292 m/s`。但是 6 个 dynamic episode 的 online Landing Window 仍全部 `0 open`；按统一冻结脚本仅用 Ground Truth 替换 horizontal error / relative-speed reject bit 后，六轮 formal counterfactual readiness 为 `0.30–0.65 s`，仍全部小于冻结的 `1.00 s` dwell。readiness-local 诊断已经进一步收敛：21 个 `>=0.20 s` speed-break 事件中，六个 episode 的 estimated-`v_rel`/GT-`v_rel` endpoint 中位方向余弦均为负，真实 relative acceleration 沿 GT-`v_rel` 的中位数均为正，且 absolute MPC acceleration saturation=`0/21`。因此当前瓶颈定义为 local relative-velocity phase/direction error 与 MPC/PX4 闭环耦合，而不是 prediction/reference 是否有效或单纯 acceleration authority 不足。

当前继续冻结：

```text
tracking mode = PREDICTION_INFORMED_REFERENCE_MPC
prediction-informed lookahead = 0.45 s
velocity_feedforward_gain = 0.25
relative_mpc.velocity_state_weight_scale = 1.0
relative_mpc.maximum_acceleration_mps2 = 1.5
relative_mpc.maximum_acceleration_increment_mps2 = 0.25
relative_mpc.acceleration_feedforward_scale = 1.0
relative_mpc.use_deck_acceleration_disturbance = true
future horizontal position trusted horizon = 0.55 s
future vertical position trusted horizon   = 0.90 s
future normal/tilt trusted horizon         = 0.70 s
future horizontal velocity/acceleration    = NOT AUTHORIZED FOR PRODUCTION
Predictive Landing Window                  = shadow-only
Landing Window enter error/speed           = 0.15 m / 0.15 m/s
Landing Window required duration           = 1.00 s
```

### 5.1 已排除的重复路线

下一任务不得重复以“换一个参数再试”为主线。现有正式/冻结实验已经不支持：

- 单纯增大 relative-MPC velocity weight 或 acceleration increment；
- 将 prediction lookahead 从 `0.45 s` 改为 `0.55 s`，或按 seed/scenario 事后选择 horizon；
- 关闭 deck-acceleration disturbance；
- 直接 velocity-command MPC；
- 额外 capture-phase relative-speed damping / cost inversion；
- Landing-Window-aware soft speed envelope 的既有 polygon QP 版本；
- trusted future-position trajectory MPC objective；
- PX4 `MPC_XY_VEL_P_ACC` 单参数调节或 40 Hz MPC；
- GNSS velocity-only control、noisy/fixed-lag GNSS velocity fusion；
- TargetKF process-noise-only、position-fit/CA、direct visual relative-velocity 等 estimator-only 修复；
- 静态 closed-loop linear correction、fixed-lag ARX、online-input ARX 等未通过 held-out rollout 的模型修正。

这些结论必须保留为负结果，不能为了获得成功窗口换 seed、放宽 `0.15 m / 0.15 m/s / 1.00 s` 门或删除失败 episode。

### 5.2 下一最高价值任务：causal relative-velocity innovation-lead 理论与构建设计冻结

sequential oracle command-history upper bound 已完成。S0 在 `0.20/0.40/0.60 s` 三个窗口均保持 strict solve、command contract 和 endpoint replay provenance，P95 仅约 `1e-5 m/s²`。S1 relative-velocity-only 在全局 `0.40 s` 窗口达到 `91.3%` improving、`2.2%` worsening、mean one-step true-speed reduction=`0.02373 m/s`，5/5 有 qualifying event 的 episode effect direction 为正，相比 one-cycle O1 的 `45.7%` improving coverage 提升 `45.7` percentage points。因此冻结 `RELATIVE_VELOCITY_NEEDS_MULTI_CYCLE_HISTORY_CORRECTION`。这仍是 frozen-state oracle command-history upper bound，不是闭环成功证据；完整结果见 `docs/results/READINESS_SEQUENTIAL_ORACLE_COMMAND_HISTORY.md`。

下一阶段**只完成理论与构建设计，不实现 production 代码**。根据根 `AGENTS.md`，任何新 estimator/alignment 算法都必须先把问题定义、公式、数据流、安全边界和验收门写清楚并提交后，才允许编码。

#### 5.2.1 理论候选：TargetStateEstimator innovation-lead velocity shadow

优先研究一个最小、无 Ground Truth、无 future horizontal twist、无外部 GNSS velocity 的 causal candidate。现有 `TargetStateEstimator` 是 position-only constant-velocity KF；每次 accepted ArUco position update 都已经计算 innovation 与 Kalman velocity correction。理论阶段要明确记录：

```text
x^-_k = F x^+_{k-1}
y_k   = z_k - H x^-_k
x^+_k = x^-_k + K_k y_k
Δv_k  = K_{v,k} y_k
```

第一版唯一允许进入 frozen counterfactual 的候选固定为：

```text
v_deck,lead,k = v^+_k + Δv_k
v_rel,lead,k  = v_deck,lead,k - v_uav,k
```

也就是只对 Relative-MPC **current relative-velocity shadow input**额外应用一次当前 accepted measurement 已经给出的 velocity innovation correction。`lead multiplier=1.0` 固定，不做 gain sweep。position state、deck acceleration、B1 reference、velocity feedforward、Landing Window 和其他 estimator consumer 均保持 baseline。

这样做的研究假设必须明确：CV KF 在周期运动中 current velocity 存在 phase lag；同一 accepted measurement 的 `Δv_k` 是完全因果的当前 velocity correction direction，额外保留一次 correction 作为 MPC-only shadow lead，可能比修改 KF process noise 更快地把多周期 slew history推向正确方向。

#### 5.2.2 必须先形成并提交的文档

在任何实现前必须新增：

```text
docs/reference/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD.md
docs/guides/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_BUILD.md
```

理论文档至少写清：

- CV KF prediction/update 推导与 `Δv_k` 的物理含义；
- 坐标系 NED、单位、sample-time/receipt-time 语义；
- candidate 只使用 accepted current ArUco update 与 PX4 current UAV velocity；
- update reject、reinitialize、time reversal、stale observation 时的 fail-closed 行为；
- 为什么它不是 future velocity prediction、不是 GT、不是 direct visual finite-difference velocity；
- 与已经拒绝的 process-noise sweep、position quadratic fit、direct visual relative velocity、GNSS fusion 的区别；
- 失效条件：innovation 噪声、outlier gate 边缘、低视觉频率、measurement burst 等。

构建说明至少写清：

- 首先只在离线 replay 中重放 `TargetStateEstimator`，提取 `v^+` 与 `Δv_k`；
- 不先修改 production public estimate；
- candidate 只替换 ROS-free Relative-MPC helper 的 current `v_rel`；
- baseline/candidate 使用同一 previous-control sequential history；
- 需要的测试、脚本、结果文件和后续 default-off production 落点；
- 所有参数固定来源，不允许根据 seed/scenario 事后选择。

#### 5.2.3 后续 frozen replay 的预注册门

理论/构建文档提交后，下一阶段才允许实现 offline evaluator。第一版 candidate 不调 gain，只比较：

```text
B0 estimated relative velocity
C1 innovation-lead relative velocity (multiplier = 1.0)
O1 oracle relative velocity upper bound
```

必须先证明 estimator replay provenance，然后至少报告：

```text
candidate finite/coverage
current deck-velocity / relative-velocity error RMSE/P95
long speed-break tail direction cosine vs physical v_rel
sequential Relative-MPC strict solve / command contract
last-0.20s one-step true-speed improving/worsening fraction
per-episode effect direction
```

C1 promotion 到 production-shadow 之前至少要求：

```text
6/6 replay finite = PASS
Ground Truth/controller leakage = 0
no solver/command-contract violation
long-break-tail improving fraction >= 70%
worsening fraction <= 15%
mean one-step reduction >= 0.005 m/s
至少 4/5 qualifying episode effect direction 为正
相对 B0 的 current relative-velocity P95 不得出现 >10% material regression
```

若 C1 不通过，冻结 `INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED`，不得通过 gain sweep 追结果；下一步回到更一般的 causal estimator-history model，而不是直接改 production。若通过，才允许先实现 default-off MPC-only shadow channel，并按 `static_s1 -> combined_s1 -> rigid_s1 -> dynamic 6-seed -> full 4×3` 分级验证。

### 5.3 本阶段退出门

Dynamic descent 只在以下条件全部满足后才允许进入下一阶段：

```text
Safety Gate = PASS
Ground Truth leakage = 0
MPC fallback / nonfinite / deadline safety regression = 0
combined/rigid dynamic 6-seed true readiness >= 1.00 s in a reproducible subset
online Landing Window has GT-valid opens
false-open transition count = 0
static / rollpitch no material regression
all thresholds/seeds remain pre-registered and unchanged
```

若新结构只能改善 RMSE、但 Ground-Truth true readiness 仍 `<1.00 s`，则该结构不能授权下降。

---

## 6. 当前阶段之后的解锁顺序

Dynamic Landing Readiness Closure 通过后，按以下顺序继续，不跨级：

1. 将已经验证的 Predictive Landing Window 与最优 tracking controller 组合，先做 safe-altitude production-decision A/B，要求 false-safe=`0`。
2. 只在动态 `rollpitch` 中分级解锁 `WAIT_LANDING_WINDOW -> DESCEND` timing；先限制最低下降高度，不立即开放接触。
3. 完成 realistic marine 6-DoF benchmark，并在至少一种 combined 6-DoF 场景完成 autonomous touchdown 候选验证。
4. 完成正式 baseline / ablation / noise / delay / dropout / prediction-degradation 统计实验。
5. 完成 HIL / actual compute platform + camera chain 的 latency、频率、资源和稳定性验证。
6. 最后冻结论文结果、失败案例、数据 provenance 和一键复现实验包。

任何阶段出现 Safety Gate regression、Ground Truth leakage、nonfinite setpoint、false-open 或未解释的控制失稳，都回退到上一已冻结边界，不通过放宽危险阈值继续推进。
