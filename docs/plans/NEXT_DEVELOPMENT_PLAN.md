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

### 强传统 MPC 基线与难度递增对照

**目标：**先把传统方案在“可预测、水平、匀速移动甲板”上的能力做强并量化，再逐级增加速度变化、升沉和姿态运动，形成能够公平支撑后续预测/RL方法的传统强基线。该工作流参考已有移动平台 MPC 文献的实验组织方式，但不机械复现其绝对状态 MPC、roll/pitch 直接控制或单一水平降落逻辑；当前项目继续保留相对状态 MPC、PX4 内环、独立 Landing Window、恢复状态机和 Ground-Truth 隔离边界。

#### 基线方法冻结原则

传统 MPC 主体继续采用当前 relative MPC：

```text
state = [e_x, e_y, v_rel_x, v_rel_y]
e     = p_deck - p_uav
v_rel = v_deck - v_uav
input = UAV horizontal acceleration
```

不为了“对齐论文”退回 UAV 绝对位置/速度 MPC，也不把 MPC 直接改成 roll/pitch 输出。当前结构更符合“移动甲板相对跟踪 + PX4 低层复用”的论文主线。

第一版只允许做可解释的 horizon/能力边界实验，不默认引入 NMPC、额外积分器或复杂 disturbance observer。持续风扰若确实形成稳态偏差，再单独论证 offset-free MPC / disturbance-state 是否必要；不得在未观察到 steady-state bias 前叠加第二个积分环节。

#### 高速水平匀速 benchmark

保留已有回归工况：

```text
constant02 = 0.2 m/s
constant   = 0.4 m/s
```

不得覆盖、改名或重新解释已有冻结结果。另行新增高速 benchmark 候选：

```text
constant2 = 2.0 m/s
constant4 = 4.0 m/s
constant6 = 6.0 m/s
```

`2/4/6 m/s` 当前只是待资格化的论文实验速度，不是已经证明可安全运行的能力。正式运行前必须先完成控制能力包络审计，因为当前默认配置至少存在以下硬限制：

```text
max_rendezvous_speed_mps                = 2.0
tracking.max_position_target_speed_mps = 2.0
tracking.max_velocity_feedforward_mps  = 1.5
relative_mpc.maximum_uav_speed_mps     = 2.0
relative_mpc.maximum_acceleration_mps2 = 1.5
relative_mpc.maximum_acceleration_increment_mps2 = 0.25
```

因此严禁只把 deck profile 改成 `4/6 m/s` 后直接将失败解释成“MPC 不适合高速移动甲板”。必须同时审计 PX4 自身的水平速度、加速度、jerk/tilt 限制、Offboard setpoint 语义、GNSS rendezvous 捕获能力、视觉接管时的相对速度包络和 Landing Window 阈值。

高速 benchmark 应使用**独立 profile/参数快照**，默认参数保持不变。待验证的第一版能力范围可以围绕以下量级预注册，但不得直接当作最终参数：

```text
rendezvous / target-reference speed envelope : 7~8 m/s candidate
velocity feedforward ceiling                 : 6.5~7 m/s candidate
relative-MPC UAV speed envelope              : 7~8 m/s candidate
relative-MPC horizontal acceleration         : about 3 m/s^2 candidate
velocity-FF acceleration slew                : about 2~3 m/s^2 candidate
relative-MPC delta-acceleration               : about 0.4~0.5 m/s^2/cycle candidate
```

任何上限必须由 PX4/SITL 实际可达能力和安全 smoke 资格化后冻结，不能为了跑通 `6 m/s` 事后无限放宽。

#### MPC horizon 消融

在高速匀速 qualification 通过后，允许对同一固定工况/seed 比较：

```text
0.30 s  # 对齐经典短时移动平台 MPC 的量级
0.50 s
1.00 s  # 当前 0.05 s × 20 steps
```

比较时固定其余控制权重和安全门，只评价 horizon 本身的影响。至少报告：horizontal tracking RMSE/P95、relative horizontal velocity RMSE/P95、control saturation ratio、MPC solve mean/P95/max、solver fallback/deadline miss，以及 rendezvous/capture/landing-window 状态停留时间。

#### 难度递增实验梯度

传统方案最终论文工况按“速度能力”和“运动不可预测/姿态复杂度”两个维度拆开：

```text
Static
→ Constant 0.2 / 0.4 m/s regression
→ Constant 2 / 4 / 6 m/s high-speed translation
→ Sinusoidal XY
→ Heave
→ Roll/Pitch
→ Combined / rigid-body 6-DoF
```

论文解释必须区分：

- 高速匀速失败：优先归因于控制能力/速度包络/捕获能力，不得直接归因于“甲板不可预测”。
- sinusoidal/combined 退化：重点分析速度反转、加速度、heave、deck normal/tilt、Landing Window 可用时间和状态估计/预测误差。
- `NOT_APPLICABLE`：仍表示安全门未授权，不能统计成 touchdown failure。
- 只有真正获得 dynamic descent/contact 授权并执行过的 episode，才可进入“动态甲板 touchdown success rate”统计。

期望形成的论文叙事是：传统 relative MPC 在可预测匀速移动甲板上建立强基线；随着速度变化、升沉和姿态运动叠加，tracking readiness 与安全 Landing Window 明显变差；随后再用预测方法或后续 RL 方法证明在相同固定 benchmark 下的增益，而不是故意把传统基线参数设弱。

#### 噪声与风扰鲁棒性

参考移动平台 MPC 文献的实验组织，传统基线至少应额外包含：

- nominal measurement noise；
- 增强位置/速度测量噪声；
- 持续水平风扰或等价外部扰动；
- 必要时的组合 noise + wind。

先测是否存在可重复 steady-state horizontal bias。只有 bias 被固定数据证明后，才允许另行计划 offset-free MPC / disturbance-state / integral augmentation；必须检查与 PX4 内环积分是否重复，并加入 anti-windup/饱和诊断。

#### 强传统基线退出条件

该工作流至少满足以下条件后，才可把“高速匀速传统 MPC”作为论文正式强基线：

```text
默认 0.2/0.4 m/s 回归无 material regression
2/4/6 m/s 每档先完成 >=3 seeds smoke
所有实际运行速度均处于已资格化 PX4 + outer-loop control envelope 内
Ground Truth leakage = 0
solver nonfinite / unsafe fallback = 0
速度/加速度/tilt saturation 全量记录
固定 seed / 参数快照 / evaluator / provenance
成功率报告 Wilson 95% CI
连续指标报告 mean / P95 / bootstrap 95% CI
```

若 `6 m/s` 超出平台可解释控制能力，则允许依据资格化结果将正式最高速度下调，并在论文中明确写成“系统能力边界”，而不是通过隐藏失败或继续放宽限制获得漂亮结果。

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

本阶段目标是让动态甲板在安全高度形成可重复的真实着陆准备窗口，再分级开放预测决策、下降和触地。当前能力、已完成诊断及负结果统一见 `docs/reference/SYSTEM_OVERVIEW.md` 第 7、8、12 节；不得把离线估计改善直接解释为动态下降能力。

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
- TargetKF process-noise-only、position-fit/CA、基于位姿历史二次拟合的 direct visual relative-velocity 等 estimator-only 修复（不包括新通过资格化的瞬时KLT相对twist）；
- 静态 closed-loop linear correction、fixed-lag ARX、online-input ARX 等未通过 held-out rollout 的模型修正。

这些结论必须保留为负结果，不能为了获得成功窗口换 seed、放宽 `0.15 m / 0.15 m/s / 1.00 s` 门或删除失败 episode。

### 5.2 下一最高价值主线：在线视觉相对速度shadow与真实时序

先冻结完整的在线理论、接口、构建和分级验收计划，再实现默认关闭的Marine安全高度shadow。复用detector已有灰度图、角点、PnP及C++相对twist核心，移植原KLT前端并保留阈值与previous-frame/reset语义；landing端复用Px4RosTimeMapper，补齐latest-prior姿态/角速度的sample与release记录。不得复制PX4时间映射到detector，也不得改写现有生产位姿历史。

计划必须明确标准ROS消息及同一image stamp下的原子性/配对契约、真实image callback/publish/consumer/control时间、steady处理耗时、回调乱序、reset、缺失和stale行为。端到端延迟仍为NOT_MEASURED，不能用rosbag storage与simulation时间相减，也不能把VehiclePoseHistory插值当成已具备角速度查询。

先证明完整视觉前端与冻结Python的一致性和同输入隔离，再验证在线覆盖、source精度、时序和资源；static/rollpitch回归通过后才计划dynamic safe-altitude控制A/B与连续true readiness>=1 s。分母必须同时包含全部图像、可处理frame-pair及最终有效source，避免用accepted-origin覆盖率替代任务级可用率。

shadow输出不得进入estimator/MPC/setpoint/Landing Window/state machine。绝对甲板预测、动态下降参考与combined触地仍是最终主线要求；本步不授予dynamic descent/contact、NAV_LAND或自动Disarm权限。

同时新增一个**论文传统基线强化子线**，近期第一任务为 **High-Speed Constant-Velocity Relative-MPC Benchmark Design & Control-Envelope Qualification**。该任务不修改 Dynamic Landing Readiness 已冻结结论，也不授权 dynamic descent/contact；目标只是先建立 `2/4/6 m/s` 高速匀速工况能否被当前 PX4 + outer-loop 控制结构公平测试的能力边界。必须先输出理论/构建/验收计划并提交，再允许新增 scenario/profile 或调整独立高速 benchmark 参数快照。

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
