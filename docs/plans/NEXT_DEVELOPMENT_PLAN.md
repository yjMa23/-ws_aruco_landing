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

Prediction-informed reference / feedforward 已完成从 shadow geometry 到 production safe-altitude 控制的分级验证；当前 strongest traditional tracker 已冻结为 `PREDICTION_INFORMED_REFERENCE_MPC`。正式 Marine `static/rollpitch/combined/rigid_body_motion × seed1/2/3` 证据显示 Safety Gate=`12/12 PASS`，动态 `combined/rigid_body_motion` 的 Planar Gate=`6/6 PASS`、Ground-Truth false-open gate=`6/6 PASS`，MPC `fallback/non-solved/deadline miss=0`，solve-time P95=`0.216–0.259 ms`。

当前 best dynamic tracking 已把 combined mean horizontal RMSE 从约 `0.273 m` 降到 `0.179 m`、relative-speed RMSE 从约 `0.399 m/s` 降到 `0.290 m/s`；rigid-body 分别从约 `0.267 m` 降到 `0.170 m`、`0.395 m/s` 降到 `0.292 m/s`。但是 6 个 dynamic episode 的 online Landing Window 仍全部 `0 open`；按统一冻结脚本仅用 Ground Truth 替换 horizontal error / relative-speed reject bit 后，六轮 formal counterfactual readiness 为 `0.30–0.65 s`，仍全部小于冻结的 `1.00 s` dwell。readiness-local 诊断已经进一步收敛到 relative-velocity timing/history；预注册 two-bin causal fixed-lag reconstruction 已在 design=`combined_s1 + rigid_body_motion_s1`、held-out=`combined/rigid seed2-3` 的固定隔离下通过 offline promotion gate：`rank(X)=2`、`κ2=3.153`、`w_recent=1.08410`、`w_old=-0.24124`，held-out worst relative-velocity P95 ratio=`0.7398`，8/8 qualifying events 全部可用，`76.47%` improving、`0%` worsening、mean one-step reduction=`0.01027 m/s`、4/4 episode mean effect 为正。当前只冻结 `FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN`；尚未证明 online production shadow、闭环 readiness 或 SITL 收益，因此仍不授权 dynamic descent/contact。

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

### 5.2 下一最高价值任务：runtime-observable camera-attitude/history source diagnosis

Raw visual evidence semantics audit 已完成并冻结 `RAW_VISUAL_SENSOR_INPUT_SUFFICIENT_WITHOUT_DEBUG_OUTPUT`。代码/数据流审计确认：raw image 与 camera_info 是 image-space reconstruction 的底层 sensor evidence；detector config/Planar Board 几何和 camera-to-body extrinsic 是 static config；PX4 vehicle odometry 是 local-NED/sample-time runtime state；`/aruco/debug_image`、`/aruco/pose`、marker count/reprojection 等均为可由底层输入重算的 derived diagnostics。combined capture同时保存了 1426 raw images、1426 camera_info、4679 vehicle-odometry records，episode detector/controller config与repo完全一致，因此 lower-level reconstruction inputs齐全。原 `RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED` 继续保留，不能改写为旧 contract PASS。

独立 raw-sensor-input contract 的 plan/reference/build 与 implementation 已完成。旧 `validate_raw_visual_evidence_capture.py` 保持不变，新脚本 `validate_raw_visual_sensor_input_contract.py` 冻结为：raw image>=20 Hz且header monotonic；image↔camera_info coverage>=99% within 0.05 s；saved detector/controller config存在；vehicle_odometry存在；manifest `git_dirty=false`；existing Safety/Planar/GT false-open PASS；no descent/contact/NAV_LAND/Disarm。debug/pose diagnostics只报告、不作为mandatory gate。targeted regression=`13/13 PASS`，旧validator regression=`12/12 PASS`，fresh full-workspace regression=`516 tests, 0 errors, 0 failures, 0 skipped`。

同一 combined Bag 的 design validation 已形成预期双结论：旧 contract 继续 `RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL`（debug pairing=`86.4656%<95%`），新 contract 为 `RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS`。随后从 clean commit `0c3cad49b38b318d3f434a2c8c1a839f96198a81` 只运行了预注册的 `rigid_body_motion seed1` held-out capture：episode `success/evaluation/Safety/Planar/GT false-open` 全 PASS，raw image=`982 @26.9505 Hz`、camera_info=`979 @26.8947 Hz`、image↔camera_info=`100%`、vehicle_odometry=`3207`，new contract=`RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS`；旧 contract 同一 Bag 仍因 debug pairing=`88.0855%<95%` FAIL。runner 顶层因单 episode 未覆盖 matrix aggregate marker-count `{2,3,4}` 而 exit 1，该事实保留且未 rerun，但不属于新 sensor-input contract gate。design combined + held-out rigid 因而均已满足冻结的新 contract。

第一版 raw-image multi-frame Planar Board velocity qualification 已按独立 plan/reference/build 完成并冻结 `RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED`。它从 raw image 重新检测 Board、逐帧执行 production-style IPPE/LM PnP、再对 local-NED deck origin 做 causal trailing linear derivative；design `combined_s1` 的四个预注册 `W=0.08/0.12/0.16/0.20 s` coverage 均=`99.80%`、best lag均=`0.00 s`，但最好 `W=0.20 s` 的 horizontal velocity RMSE/P95 仍为 `0.15154/0.24537 m/s`，未通过冻结 `0.10/0.20 m/s` 精度门。因为 design gate 失败，held-out `rigid_body_motion_s1` 没有被读取或评分；禁止继续密化/延长 W、调 smoothing/gain/clipping 或把该 source 注入 CA。

Joint image-space multi-frame corner-reprojection pose/twist qualification 也已按独立 plan/reference/build 完成并冻结 `JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED`。design `combined_s1` 的 `W=0.10/0.15/0.20 s` coverage 均=`99.80%`、solver/nonfinite failure=`0`、best lag均=`0.00 s`、reprojection P95=`0.622/0.640/0.712 px`；但 horizontal velocity RMSE/P95 最优 `W=0.20 s` 仍仅=`0.15157/0.24528 m/s`，几乎与前一 framewise route 的 `0.15154/0.24537 m/s` 相同。design gate 失败后 held-out 仍未访问；禁止继续改 W、loss、optimizer tolerance、regularization、gain 或把 joint source 注入 CA。

Joint visual-twist error-source oracle decomposition 已按 plan-only commit `26a6c05` 完成，但预注册 O3 numerical sanity gate失败，因此正式冻结 `JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT`，没有越过规则直接宣称 sensor-layer dominant。B0 精确复现 `0.15157/0.24528 m/s`；O1 real-corners+GT-camera 降到 RMSE/P95=`0.03959/0.06006 m/s`，O2 ideal-corners+PX4-camera 为 `0.22198/0.25446 m/s`，O3 ideal-corners+GT-camera 为 `0.03904/0.05723 m/s`。O1/O3 均 best lag=`0.10 s`，恰好等于 frozen `W=0.20 s` 的一半；O3 因未达到预注册 `<=0.02/0.04 m/s` 且 lag `<=0.05 s` sanity gate，使 planned O1/O2 四分类不得生效。rigid held-out 未访问。

Constant-twist endpoint-time semantics diagnosis 已按 plan-only commit `59c6680` 完成并冻结 `CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED`。在固定 O3 ideal corners + GT camera、`W=0.20 s` 下，当前 joint 输出对 current GT velocity 的 RMSE/P95=`0.03904/0.05723 m/s`，对 midpoint `t-0.10 s` 降到 `0.01401/0.02218 m/s`，对精确 trailing-window average velocity 仅 `0.001832/0.001541 m/s`；同一 causal timestamp cohort 的 GT quadratic/constant-acceleration endpoint fit coverage=`99.80%`、current-velocity RMSE/P95=`0.01322/0.02114 m/s`。因此此前 O3 `best lag=0.10 s=W/2` 已定位为 trailing constant-twist 输出平均/中点速度却按 endpoint velocity 评分的模型时间语义，而非单纯 transport delay。rigid held-out 未访问。

Constant-acceleration joint image-space endpoint-velocity candidate 已按独立 plan/reference/build checkpoint `21e212e` 实现并完成 design qualification，正式冻结 `CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED`。`W=0.15/0.20 s` 均为 `980/984=99.59%` coverage、solver/nonfinite failure=`0`、best lag=`0.00 s`、reprojection P95=`0.61081/0.61964 px`，但 endpoint velocity RMSE/P95=`0.17588/0.28717` 与 `0.18045/0.29543 m/s`，均未通过冻结 `0.10/0.20 m/s` gate。design 失败后 `held_out_accessed_for_promotion=false`，rigid held-out 未访问；不得继续密化/延长 window、改 robust loss、regularization、gain、clipping 或根据相同 design 数据增加新的自由度。

Runtime camera-motion compensation consistency diagnosis 已按 plan-only checkpoint `66b165c` 完成并冻结 `TIMING_NOT_DOMINANT`。固定 `H=0.20 s` 下 zero-offset camera motion-equivalent RMSE=`0.115961 m/s`，九点预注册 offset grid 的最佳 `-0.025 s` 仅降到 `0.112199 m/s`，ratio=`0.967554`，远未达到 `<=0.70` material gate。zero-offset body/camera RMSE 几乎相同（`0.115880/0.115961 m/s`），relative-rotation RMSE均=`0.004385 rad`；因此 fixed timing offset 与 camera lever-arm/extrinsic propagation 都不是主要 short-window horizontal error source。绝对 position 约 `12 m` 主要是 local-origin/frame offset，已明确不用于 motion classification。rigid held-out 未访问。

PX4 VehicleOdometry translational-motion source consistency diagnosis 已按 plan-only checkpoint `0c9ec8a` 完成并冻结 `VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION`。P0 在 `984/984` cohort 精确复现 previous body motion RMSE/P95=`0.1158798/0.1983115 m/s`；V0 仅使用同一 mapped `VELOCITY_FRAME_NED` records 在固定 `H=0.20 s` 做 piecewise-linear trapezoidal integration，coverage=`100%`、RMSE/P95=`0.0804354/0.1282892 m/s`、V0/P0 RMSE ratio=`0.694128`，全部通过预注册 `>=99% / <=0.10 / <=0.20 / <=0.75×` gate。raw velocity frame、finite、timing provenance 全有效；GT 仅在候选生成后评分，rigid held-out 未访问。

VehicleOdometry velocity-assisted camera-motion qualification 已按 plan/reference/build checkpoint `038f45b` 进入 design，并冻结 `VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED`。motion layer 在 `984/984` origins 上精确复现 production camera-motion RMSE=`0.1159612 m/s`，velocity-assisted historical translation 将 RMSE/P95 降到 `0.0814194/0.1304948 m/s`、ratio=`0.702126`、coverage=`100%`，全部通过预注册 motion gate；但同一 runtime-observable assisted camera history 输入 frozen CA joint image-space solver 后，`W=0.15/0.20 s` endpoint velocity RMSE/P95 仍为 `0.167836/0.283222` 与 `0.172543/0.291003 m/s`，两窗均只通过 coverage/nonfinite/best-lag/reprojection，未通过 `0.10/0.20 m/s` accuracy gate。`selected_window_s=null`，因此 rigid held-out 按结构门没有被读取；不得据此切 production velocity source，也不得再调 H/W/gain/bias/smoothing。

Velocity-assisted CA endpoint residual oracle decomposition 已按 plan/reference/build checkpoint `b14dc3e` 完成并冻结 `VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT`。B0 在 `980/984` candidates 上精确复现 endpoint RMSE/P95=`0.167836/0.283222 m/s`；共同 oracle cohort=`980/980`，support missing=`0`。A1 仅替换 physical GT camera attitude/history 即降到 `0.086700/0.147286 m/s`、best lag=`0`、reprojection P95=`0.613 px`，全部 source-quality gate PASS；I1 ideal corners 仍为 `0.166608/0.281383 m/s`、FAIL；P1 GT pose initialization 仅 `512/980` solve、RMSE=`2.694 m/s`、FAIL；S0 full physical sanity 为 `0.013176/0.021097 m/s`、PASS。因此剩余 endpoint error 由 camera-attitude/history channel 单独即可解释，raw-corner-only、PnP-init-only 与 CA model/solver-limited 分类均被排除。rigid held-out 未访问，production 未改。

Velocity-assisted CA attitude anchor/history oracle decomposition 已按 plan/reference/build checkpoint `3a2ff98` 完成并冻结 `VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT`。H1 保持 production current camera-attitude endpoint，仅导入 physical GT historical relative rotation 后 endpoint RMSE/P95=`0.087603/0.146596 m/s`、全部 frozen source-quality gate PASS；C1 只纠正 current absolute attitude、完整保留 production relative history 后仍=`0.167769/0.285369 m/s`、FAIL；A1 full GT positive control=`0.086700/0.147286 m/s`、PASS。共同 cohort=`980`、GT support missing=`0`、所有 branch rotation/non-attitude/PnP-init invariant均 PASS。该结果把 material camera-attitude mechanism 收敛到 trailing-window historical relative rotation，而不是 current absolute anchor；rigid held-out未访问、production未改。

Runtime historical-relative-attitude source inventory audit 已按 plan/reference/build checkpoint `95d33bf` 完成并冻结 `RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED`。当前 `start_sitl.sh` static recorder rotational contract 只有 `/fmu/out/vehicle_odometry`；frozen `combined_s1` Bag 共 `115` topics，rotational discovery同样只找到该 topic，`VehicleAttitude`、`VehicleAngularVelocity`、`SensorCombined` 均未录制。VehicleOdometry `4679` records 的 sample timestamp coverage=`100%`、monotonic violation=`0`、P50/P95 period=`8/16 ms`、约 `125 Hz`、nonfinite quaternion/rate=`0/0`，但它属于已评估 source family，不算 alternate candidate。GT/rigid held-out均未访问。

Runtime attitude-source recording contract + clean design capture 已按 plan/reference/build checkpoint `8feb877` 完成。recorder implementation 从 clean commit `b4925f15bad82f5a3b5e2c5e2316deaeff08339c` 生成唯一 `results/runtime_attitude_source_capture_20260902/combined_s1`：manifest `git_dirty=false`，episode success/evaluation/Safety/Planar/GT false-open/new raw-sensor-input 全 PASS，raw image=`1430 @30.3037 Hz`、camera_info pairing=`100%`、no descent/contact/NAV_LAND/Disarm。`VehicleAttitude`=`2346 @50 Hz`、sample timestamp/quaternion coverage=`100%`、monotonic violation=`0`、reset counter=`{1:2346}`；`SensorCombined`=`11731 @250 Hz`、gyro clipping=`0/11731`。inventory evaluator 返回 `RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION`。runner 顶层 exit 1 只来自单 episode marker-count `{2,4}` 未覆盖 matrix aggregate `{2,3,4}`，该事实保留且未重跑。

VehicleAttitude historical-relative-attitude + frozen CA design qualification 已按 plan/reference/build checkpoint `da306c3` 完成并冻结 `VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`。新 capture 上 P0/V1 runtime windows=`981/981`、V1 coverage=`100%`，VehicleAttitude `2346` raw records中 `2310` 条在 causal timing support内，timestamp/quaternion validity=`100%`、reset crossing=`0`、current anchor/non-attitude invariant全 PASS。physical relative-attitude metric 的 pooled RMSE 仅从 P0 `0.00208260 rad` 变为 V1 `0.00208095 rad`，ratio=`0.999207`；oldest RMSE `0.00301347 -> 0.00301176 rad`，ratio=`0.999433`，远未通过冻结 `<=0.75×` material gate，虽然 P95微弱非劣。因此按预注册规则 V1 CA 未运行、rigid held-out未访问、SensorCombined未作为 rescue branch。

SensorCombined gyro historical-relative-attitude source-quality qualification 已按 plan/reference/build checkpoint `31ef83f` 执行并冻结 `SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH`。raw gyro stream=`11731 @约250 Hz`、timestamp/finite coverage=`100%`、clipping=`0`、calibration count恒定、`gyro_integral_dt=4 ms`，但当前 latest-prior odometry-timing mapping 后 endpoint period P95=`4.110 ms`、max=`8 ms`；`981` 个 P0 runtime window 的 G1 accepted=`0`、support-gap rejected=`981`。因此 provenance gate 在 GT source score 与 CA 前早停。该结果不等价于 gyro value accuracy FAIL；只说明当前 PX4-native gyro interval 到 ROS/image-time interval 的构造契约不成立。

SensorCombined PX4-native gyro time ↔ image-query time consistency diagnosis 已按 plan/reference/build checkpoint `00d5fc7` 完成并冻结 `SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED`。native `11730` interval pairs 中 `11729` 连续，仅 `1` 个真实 `4 ms` gap；而独立映射到 ROS/image time 后出现 `2245` 个正 gap，其中 `2244/2245=99.9555%` 由 timing-anchor offset jump 产生。4600 anchors 的 local offset delta RMSE=`0.10697 ms`、P95=`0.11481 ms`、max abs=`0.30514 ms`。将 `4904` 个 P0 frame query 因果映射回 PX4 native time 后 mapping=`100%`，native continuous windows=`977/981=99.5923%`、support-gap windows=`4`、calibration change=`0`，通过冻结 `>=99%` structural gate。该阶段不读 GT、不积分姿态、不运行 CA。

SensorCombined native-time gyro historical-relative-attitude physical source qualification 已按 plan/reference/build checkpoint `6f8ad03` 完成并冻结 `SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`。G2 common windows=`977/981=99.5923%`、frame-query mapping=`100%`，4 个 window 跨唯一真实 native gap而 fail closed，其余 runtime/invariant gate全 PASS。physical pooled RMSE从 P0 `0.00208063` 降到 `0.00178387 rad`（ratio=`0.85737`），oldest从 `0.00301092` 降到 `0.00257522 rad`（`0.85529`），P95也改善，但两个冻结 `<=0.75×` material gate均 FAIL。因此 CA未运行、rigid held-out未访问，SensorCombined route在当前 capture 上关闭。

`VehicleAngularVelocity` upstream provenance / information-independence audit 已按 plan/reference/build checkpoint `4a90cea` 完成并冻结 `VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN`。本机 `/home/j/PX4-Autopilot` commit `6f5be87b4cb764d7d2d7956ac4d052e4e4e94fa2` 的只读源码证据确认：该 topic 直接使用 `sensor_gyro/sensor_gyro_fifo`，经过独立 notch/low-pass filter state、Gyroscope calibration 与 runtime `estimator_sensor_bias` subtraction，并使用 direct gyro `timestamp_sample`；这与 `SensorCombined.gyro_rad` 的 `vehicle_imu.delta_angle/dt` 路径、以及 `VehicleOdometry.angular_velocity` 的 EKF bias-corrected delta-angle accumulator 路径均不同。uXRCE-DDS 配置中已有被注释的 `/fmu/out/vehicle_angular_velocity` entry，因此存在最小 export 路径。PX4 checkout 的 pre-existing 四个 dirty submodule 与 HEAD 在审计前后完全不变；GT/rigid held-out/SITL/new Bag均未访问或运行。

`VehicleAngularVelocity` minimal DDS export + recorder acquisition checkpoint 已按 plan/reference/build `76d1d7a` 完成：PX4 commit `2ba5840a19ab00f92ce66ee5c09060745d3c6725` 只启用既有 uXRCE-DDS `/fmu/out/vehicle_angular_velocity` output，`modules__uxrce_dds_client` 与 `px4` build PASS；baseline recorder 已新增该 topic，targeted recorder regression=`8/8 PASS`，safe-altitude `combined seed1` dry-run仍禁用 fixed-lag authority、relative/final descent 与 contact，production node无新 subscription。该 checkpoint 只解决采集通路，不产生 source accuracy 结论。

`VehicleAngularVelocity` clean capture/source qualification 已执行并冻结 `VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED`。首次 clean attempt 因 `/home` ENOSPC 导致 rosbag SQLite error，仅作为 infrastructure failure 证据，未评分；随后按 storage-recovery plan `41c36bb`/`63e43a8` 保持所有实验参数和门槛不变，在 `/tmp` 完成唯一 retry。episode success/evaluation/Safety/Planar/GT false-open/raw-input 全 PASS，raw image=`1387 @30.217 Hz`、camera_info pairing=`100%`、no descent/contact/NAV_LAND/Disarm。VehicleAngularVelocity=`11426 @250 Hz`、timestamp/xyz/derivative coverage=`100%`、monotonic violation=`0`、P50/P95=`4/4 ms`，但 max sample period=`1.016 s`，`>20 ms` gap=`3`，故 capture-level source contract FAIL。runtime candidate coverage=`938/939=99.8935%`、query mapping=`100%`，仅 1 个 origin因 gap reject，但按预注册 precedence 不允许绕过 max-gap gate；physical GT relative-attitude score、CA与rigid held-out均未访问。

Visual-inertial historical camera relative-rotation design qualification 已按 plan/reference/build checkpoint `74fb514` 完成并冻结 `VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SOURCE_NOT_SUPPORTED`。VI0 在 `977/981=99.5923%` runtime origins 上完成构造，query mapping=`100%`，construction/optimizer/nonfinite/anchor rejection均=`0`；但 physical pooled relative-rotation RMSE 从 P0 `0.00208063 rad` 恶化到 `0.00423212 rad`（VI0/P0=`2.03406`），oldest-frame RMSE 从 `0.00301092` 恶化到 `0.00406114 rad`（`1.34880`），P95也退化，因此 source gate 失败，CA endpoint 未运行、rigid held-out 未访问、production source 未切换。该结果关闭当前 exact VI0 结构及 window/weight/loss/gyro gain-bias/timing/threshold rescue。

Visual-inertial relative-rotation error-source oracle decomposition 已按 plan-only checkpoint `f49de2a` 完成并冻结 `VISUAL_INERTIAL_RAW_BOARD_ORIENTATION_ERROR_DOMINANT`。B0 精确复现 VI0 pooled/oldest RMSE=`0.00423212/0.00406114 rad`；S0 exact trajectory=`0 rad`、M0 ideal-input constant-rate model=`6.8449e-05/8.0229e-05 rad`，因此 geometry/model headroom均 PASS。G0 只替换 G2 为 GT camera relative motion 后 ratio=`0.90808/0.76747`，未通过 `0.75×B0` material gate；V0 只替换 raw Board orientation 后降到 `0.00177374/0.00258874 rad`，ratio=`0.41911/0.63744`、material PASS。全部 `977` origins 构造/GT support PASS，anchor/non-attitude mutation=`0`，CA/held-out均未访问。该结果把 VI0 失败收敛到 raw Board-orientation channel。

Source-complete rigid held-out acquisition + frozen causal multi-frame Board-orientation qualification 已完成并正式冻结 `CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_NOT_SUPPORTED`。唯一 usable capture 位于 `/var/tmp/ws_aruco_landing_capture/causal_multiframe_board_orientation_heldout_capture_20260902/rigid_body_motion_s1`，manifest clean，episode success/Safety/Planar/GT-false-open/new raw-sensor-input contract 全 PASS，raw image=`959 @29.8071 Hz`、camera_info pairing=`100%`、VehicleOdometry=`3148`、descent/contact/NAV_LAND/Disarm=`0/0/0/0`。SensorCombined blocker 已闭合：`7867 @250 Hz`、timestamp/finite gyro coverage=`100%`、clipping=`0`，G2 runtime coverage=`501/504=99.4048%`、query mapping=`100%`。但 frozen Board candidate 只有 `508/514=98.8327%<99%`，solver failure=`0`，因此按预注册 precedence 在 source gate 早停，held-out Board/VI0/5-block promotion 不得用于 rescue；不重采、不换 seed、不调 `W/loss/weights/threshold`，causal multi-frame Board-orientation route 关闭。targeted regression=`17/17 PASS`，同步文档后的 fresh 全工作区回归=`541 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_QUALIFICATION.md`。

Dynamic Landing Readiness remaining-route audit 已按独立 plan `37c8259` 完成，并冻结 `NO_ADMISSIBLE_EXISTING_RUNTIME_ROUTE_FOUND`。现有 fixed-lag hard-guard/control、position-only CA、Singer、quadratic/K0 causal forecast、5 Hz GNSS/OOS、simple visual derivative、framewise/joint image-space twist、现有 attitude-history/VI0/causal multi-frame Board routes均已有足够负证据或 source-contract blocker；VehicleAngularVelocity 仍只是 `BLOCKED_BY_CONTRACT` 的 attitude-history source，并不直接解决当前 deck first-derivative 主瓶颈。最强正证据仍是 `DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS` + `SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT` 与 `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`：控制侧有 headroom，约 `0.20 s` 准确 preview 足够，而 timely deck velocity 是最缺失的信息。完整 open/closed matrix 见 `docs/results/DYNAMIC_LANDING_READINESS_REMAINING_ROUTE_AUDIT.md`。

Temporally persistent visual deck-velocity measurement architecture theory/build 已按 plan `7661666` 完成，冻结 `TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新 source 明确区别于已失败路线：不做逐帧完整 Board PnP pose 差分，也不在 0.10–0.20 s 历史窗口联合优化 pose/twist；唯一新 temporal primitive 是相邻 raw frame 的同一物理 Board corner KLT correspondence。当前 PnP 只提供 metric Board plane/scale，previous/current mapped VehicleOdometry camera pose 负责 ego-motion compensation，最后仅做一次 unregularized 6-state linear LS。measurement sample time 冻结为相邻帧 midpoint、release time 为 current image；KLT/`dt`/rank/condition 与 `0.10/0.20 m/s` source gate、5-block stability 均已预注册。完整 theory/build/result 见 `docs/reference/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT.md`、`docs/reference/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_BUILD.md`、`docs/results/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE.md`。

Tracked Board optical-flow deck-velocity offline implementation + frozen design qualification 已按 plan `0cb75f4` 完成，并冻结 `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。新 evaluator 在 `combined_s1` 上 runtime-only candidate=`983/984=99.8984%`、future image/odometry=`0/0`、KLT/plane/rank/condition/solve failure=`0/0/0/0/0`，FB error P95=`0.00803 px`、scaled condition P95=`3.779`、exact previous-pixel residual P95=`0.22319 px`；但 physical horizontal velocity RMSE/P95=`0.172329/0.299951 m/s`、best lag=`+0.10 s`、worst 5-block RMSE=`0.185425 m/s`，因此 accuracy/timing/stability mandatory gates FAIL。首个 design scoring invocation 只暴露 evaluator percentile API 使用 `95.0` 而项目约定为 `0.95` 的实现 bug；修复仅补回归并更正 probability scale，没有改变 Bag/candidate/KLT/model/gate。design FAIL 后 `held_out_accessed_for_promotion=false`，rigid held-out 未物理评分，不允许调 KLT、dt、FB、track/rank/condition、gain/bias/smoothing。targeted regression=`12/12 PASS`；同步后的 fresh 全工作区回归=`542 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_QUALIFICATION.md`。

Tracked Board optical-flow deck-velocity error-source oracle decomposition 已按独立 plan `69a4626` 完成并冻结 `TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_ERROR_DOMINANT`。B0 `983` origins 对 committed evaluator 做逐 origin exact replay，measurement-time/velocity max mismatch=`0/0`；M0 physical positive control RMSE/P95=`0.013319/0.021359 m/s`、best lag=`0`，证明 first-order midpoint model/time semantics 有充分 headroom。T0 ideal same-corner correspondence 与 P0 physical current Board geometry 均未恢复（RMSE=`0.265412/0.282341 m/s`），只有 C0 physical camera-motion oracle 将 RMSE/P95 降到 `0.036964/0.052177 m/s`、B0 ratio=`0.21449`、best lag=`0`、worst block=`0.052569 m/s` 并通过全部 frozen material gate。首次 P0 因误混 Gazebo/PX4 local-NED absolute origin 被拒绝，不参与结论；先加回归后改为 camera-relative physical Board geometry re-anchor，再得到上述正式 P0。reserved rigid held-out 未访问。targeted regression=`6/6 PASS`，tracked-velocity predecessor=`12/12 PASS`；fresh 全工作区回归=`543 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_ERROR_SOURCE_ORACLE_DECOMPOSITION.md`。

Tracked Board optical-flow camera-motion subchannel oracle decomposition 已按 plan `683a8c4` 完成并冻结 `TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_INTERACTION_DOMINANT`。CT0 仅替换 physical camera translation displacement，RMSE/P95=`0.121012/0.195992 m/s`、B0 ratio=`0.702217`、best lag=`0`、worst block=`0.132997 m/s`，未过 material gate；CR0 仅替换 physical camera relative rotation，RMSE/P95=`0.128911/0.223509 m/s`、ratio=`0.748050`、best lag=`+0.10 s`、worst block=`0.171126 m/s`，同样未过门。full C0 继续为 `0.036964/0.052177 m/s`、lag=`0`，因此单独 translation 或 attitude 都不足，camera-motion 误差表现为 interaction。983 origins 全覆盖、construction/support failure=`0`，reserved rigid held-out 未访问。完整证据见 `docs/results/TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_SUBCHANNEL_ORACLE_DECOMPOSITION.md`。targeted regression=`5/5 PASS`，predecessor oracle=`6/6 PASS`，tracked-velocity=`12/12 PASS`；fresh 全工作区回归=`544 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。

Coherent runtime camera relative-motion source architecture theory/build 已按 plan `0a7448e` 完成并冻结 `COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新候选只使用同一 `VehicleOdometry` record 的 NED velocity + body-FRD angular velocity、同一 mapped sample/reset/release contract，以 B0 current body/camera pose 为唯一 endpoint anchor，translation 做 causal piecewise integral、rotation 做 backward right-multiplicative SO(3) integration，再用同一 frozen `T_BC` compose previous camera pose；因此 camera lever-arm translation 与 attitude 被一致耦合，而不是独立替换。source support gap 冻结 `<=0.024 s`，future receipt/sample-time usage 禁止。完整 theory/build/result 见 `docs/reference/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE.md`、`docs/reference/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_BUILD.md` 与 `docs/results/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_ARCHITECTURE.md`。

Coherent runtime camera relative-motion offline implementation + frozen design qualification 已按 plan `0a097ab` 完成，并冻结 `COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_DESIGN_NOT_SUPPORTED`。design `combined_s1` 中 B0 `983/983` origins exact replay，coherent source candidate=`983/983=100%`，future image/odometry/receipt/sample-time usage=`0/0/0/0`，boundary/reset/support-gap/integration/anchor failure均=`0`；但 camera-motion RMSE/P95=`0.218933/0.369085 m/s`，相对 B0 camera-motion RMSE=`0.171686 m/s` 的 ratio=`1.27519`，三个 accuracy gate全 FAIL。unchanged tracked deck-velocity RMSE/P95=`0.217277/0.361743 m/s`、best lag=`0`、worst-block=`0.235633 m/s`，同样 FAIL。按预注册 stop rule reserved rigid held-out 未打开，不允许调 24 ms gap、积分法、gain/bias、时间映射或因果规则。targeted regression=`10/10 PASS`，tracked-velocity predecessor=`12/12 PASS`；fresh 全工作区回归=`545 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_QUALIFICATION.md`。

Instantaneous camera-twist compensated visual deck-velocity architecture theory/build 已按 plan `b4bf46e` 完成并冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新 formulation 不重建 previous camera pose：current PnP 只给当前 metric Board geometry，same-corner KLT 给相邻 normalized image flow；同一 latest-prior VehicleOdometry sample 同时提供 `R_NB`、`v_B^N`、`omega_B^B`，camera twist 由 `omega_C^C=R_CB omega_B^B` 与 `v_C^N=v_B^N+R_NB(omega_B^B×t_BC^B)` 构造。未知量是 camera-frame deck relative translation `u^C` 与 deck angular velocity，直接通过 `qdot+J(omega_C×P)=J[I,-[r]_x][u;omega_D]` 求解，再由 `v_D^N=v_C^N+R_NC u^C` 恢复 deck velocity。candidate sample/release time=current image，latest-prior motion age必须<=24 ms，future receipt/sample禁止。完整 theory/build/result 见 `docs/reference/INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY.md`、`docs/reference/INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY_BUILD.md` 与 `docs/results/INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY_ARCHITECTURE.md`。

Instantaneous camera-twist visual deck-velocity offline implementation + frozen design qualification 已按 plan `1e91654` 完成并冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。design `combined_s1` 中 eligible/candidate=`983/983=100%`，future image/odometry/receipt/sample-time usage=`0/0/0/0`，motion age P95/max=`13.942/14.597 ms <24 ms`，construction/solve/nonfinite failure均=`0`。horizontal velocity RMSE/P95=`0.105894/0.190690 m/s`、best lag=`0`、pixel residual P95=`0.223767 px`、5-block RMSE=`0.121140/0.113997/0.089162/0.105921/0.096011 m/s`，仅 RMSE `>0.10` 与 worst-block `>0.12` 两项冻结门失败；其余 gate PASS。按 stop rule reserved rigid held-out 未访问，不允许通过放宽阈值、调 24 ms age、gain/bias、KLT/PnP/rank/condition或同 episode smoothing rescue。targeted regression=`10/10 PASS`、tracked predecessor=`12/12 PASS`；fresh 全工作区回归=`546 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_QUALIFICATION.md`。

Instantaneous camera-twist residual oracle decomposition 已按 plan `9ab8264` + construction freeze `1de47a7` 完成并冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_MODEL_INCONSISTENT`。B0 `983/983` origins exact replay，measurement-time/velocity max mismatch=`0/0`，RMSE/P95=`0.105894/0.190690 m/s`、best lag=`0`。physical current-time camera twist 按 nearest bracketing GT camera poses、span<=25 ms 预注册构造，但只有 `782/983=79.5524%` origins 有效；L0 physical linear-twist-only 在该子集降到 RMSE/P95=`0.070974/0.141744 m/s`，但 coverage<99% gate，不能宣称 dominant。A0 physical angular-twist-only=`0.263134/0.472245 m/s`，F0 physical exact same-corner flow-only=`0.114158/0.213551 m/s`；I0 all-ideal current-time twist+flow=`0.275372/0.497369 m/s` 且 sanity FAIL。额外只读一致性检查显示 runtime/physical angular-rate magnitude近似、方向 cosine median=`0.9986`，未发现简单符号/尺度翻转。严格 precedence 因 I0 fail 停在 model/time-semantics inconsistent；reserved rigid held-out 未访问。targeted regression=`6/6 PASS`、instantaneous predecessor=`10/10 PASS`；fresh 全工作区回归=`547 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_RESIDUAL_ORACLE_DECOMPOSITION.md`。

Frame-pair interval-consistent camera-twist compensated visual deck-velocity theory/build 已按 plan `5be51f5` 完成并冻结 `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新 source 对与 KLT 完全相同的 `[t_prev,t_cur]` 区间平均 camera twist：每个已 release VehicleOdometry knot 由同-record `R_NB/v_B^N/omega_B^B` 与 frozen `T_BC` 计算 `v_C^N/omega_C^N`，在 NED 中做 trapezoidal interval average；start boundary 只允许 current-image release 前已存在的 bracket interpolation，current boundary 仅 latest-prior hold，gap/hold age<=24 ms。平均 angular twist 再由 current `R_NC` 转回 current camera frame进入 frozen image-motion solve；measurement/release time固定为 frame midpoint/current image。完整 theory/build/result 见 `docs/reference/FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY.md`、`docs/reference/FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_BUILD.md` 与 `docs/results/FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE.md`。

Frame-pair interval camera-twist offline implementation + frozen design qualification 已按 plan `d0103f9` 完成并冻结 `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。design `combined_s1` candidate=`983/983=100%`，future receipt/sample use=`0/0`，current hold age P95/max=`13.942/14.597 ms`，support gap P95/max=`15.909/15.962 ms`，所有 support/reset/solve failure=`0`；但 horizontal RMSE/P95=`0.219169/0.364987 m/s`、worst-block=`0.237541 m/s`，accuracy/stability gates强 FAIL，best lag=`0`、pixel P95=`0.223767 px`仍 PASS。按 stop rule reserved rigid held-out 未访问，不允许调整24 ms、integration/timestamp/gain/bias/KLT/PnP/rank/condition或 smoothing。targeted regression=`11/11 + 10/10 PASS`；fresh 全工作区回归=`548 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_QUALIFICATION.md`。

Current-vs-interval camera-twist runtime subchannel ablation 已按 plan `7c670e8`、rotation-anchor amendment `9ae329a` 与 single-I/O provenance amendment `36f1f90` 完成并冻结 `CURRENT_INTERVAL_CAMERA_TWIST_ANGULAR_AVERAGING_DOMINANT`。`combined_s1` 上 B0/T0/R1/L1/A1/I1 均为 `983/983`、runtime/branch failure=`0`，B0 与 I1 在 `1e-9` 内复现 committed RMSE/P95/lag。B0/T0/R1/L1/A1/I1 RMSE=`0.105894/0.105563/0.105642/0.106951/0.206629/0.219169 m/s`；timestamp、rotation anchor、linear averaging 的 frozen material gate均 FAIL，只有 angular averaging A1/R1 ratio=`1.95593`、delta=`+0.100987 m/s` PASS，full interval I1/T0 ratio=`2.07618`。因此 interval angular average 是主要负贡献，frame-pair angular-averaging route关闭；reserved rigid held-out 未访问。targeted regression=`8/8 + 11/11 + 10/10 PASS`；fresh 全工作区回归=`549 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。

Causal current-image camera linear-velocity source audit 已按 plan `1c08655` 与 mapping freeze `40cab23` 完成并冻结 `CURRENT_CAMERA_LINEAR_VELOCITY_PHYSICAL_ORACLE_INSUFFICIENT`。`combined_s1` 的 `/simulation/uav/ground_truth_pose` 有 `2362` 条、约 `50 Hz` pose，visual-origin pose coverage=`983/983=100%`，但 linear/angular twist 均为 `2362/2362` 全零；对 central pose finite-difference 的 body/world linear hypothesis RMSE 都为 `0.913642 m/s`，angular RMSE=`0.402708 rad/s`，因此 physical twist frame/validity gate FAIL。正式 evaluator 已在该 gate 后提前停止，`runtime_source_accuracy_scored=false`，VehicleOdometry/VLP score均=`null`，避免把对零 twist 的误差当成 source 性能。VLP 仅保留 provenance：`2310/2347=98.4235%` causal mapper coverage，低于冻结 `99%`。targeted regression=`9/9 + 8/8 PASS`；fresh 全工作区回归=`550 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved rigid held-out 未访问。

Pose-derived physical camera linear-velocity oracle theory/build 已按 plan `640554a` 完成并冻结 `POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。固定 source为 physical UAV pose + frozen camera extrinsic得到 `p_NC(t)`，每个 visual current-image query严格用5个最近 GT camera pose（>=2 before/2 after、span<=100 ms、query distance<=60 ms）做 centered unregularized quadratic position fit；线性项即 current-time physical camera velocity。<=25 ms nearest bracketing chord只用于独立 sanity。预注册 mandatory gate：oracle coverage>=99%、support P95/max<=90/100 ms、fit residual P95/max<=5/15 mm、quad-vs-chord RMSE/P95<=0.10/0.20 m/s、chord common>=95%、5/5 blocks、worst block<=0.12 m/s。

Pose-derived physical camera linear-velocity oracle 已按 implementation plan `693808d` 完成 formal `combined_s1` qualification并冻结 `POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED`。固定 5-pose quadratic derivative 达到 oracle=`983/983=100%`、finite=`100%`、support P95/max=`80/84 ms`、fit residual P95/max=`0.0359/3.264 mm`，quad-vs-<=25 ms chord RMSE/P95=`0.028317/0.014561 m/s`、5/5 blocks、worst block=`0.057316 m/s`；但 strict chord common coverage 只有 `782/983=79.5524% <95%`，唯一 mandatory gate FAIL。按预注册 stop rule 不放宽 chord coverage、不评分 VehicleOdometry/VLP。targeted regression=`11/11 + 9/9 PASS`；fresh 全工作区回归=`551 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。rigid held-out 未访问。

Explicit simulator Ground-Truth velocity capture contract theory/build 已按 plan `e3bed21` 完成并冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_READY_FOR_IMPLEMENTATION`。Stage-A 审计确认现有 `/simulation/uav/ground_truth_pose` 由 `moving_deck_controller.cpp::on_world_pose()` 从 Gazebo pose/info 生成且只填 pose，因此历史 twist 全零是 publisher contract 而非物理静止。选定 Gazebo Sim 8 native `gz::sim::systems::OdometryPublisher` + Humble `ros_gz_bridge` 标准 `nav_msgs/Odometry`，不改外部 PX4；项目自有 opt-in `x500_mono_cam_down` model overlay 仅增加 3D、100 Hz、noise=0 native odometry。frame/time semantic 不靠消息约定猜测，首个 capture 必须用 central pose derivative / relative-rotation derivative 实证验证；visual-origin latest/bracket coverage>=99%、linear/angular RMSE/P95<=`0.05/0.10`、worst-block linear RMSE<=`0.08 m/s`，safe-altitude/no descent/NAV_LAND/Disarm 为硬门。完整文档见 `docs/reference/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT.md`、`docs/reference/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_BUILD.md` 与 `docs/results/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_ARCHITECTURE.md`。

Explicit simulator GT velocity capture implementation 已按 implementation plan `f6662ae` 与 runner-provenance amendment `c79f11c` 完成并冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_IMPLEMENTATION_READY_FOR_DESIGN_CAPTURE`。project-owned opt-in `x500_mono_cam_down` overlay 已安装，只增加 native 3D/100 Hz/noise=0 OdometryPublisher；`start_sitl.sh --record-uav-gt-velocity` 仅在 opt-in 时 prepend overlay、启动 one-way Gazebo->ROS odometry bridge并录制 `/simulation/uav/ground_truth_odometry`，默认路径不变。matrix runner只透传该 flag并写 manifest boolean；production landing C++无 GT topic subscription。test-first 初始因 validator 不存在失败，完成后新 contract=`8/8 PASS`、旧 recorder=`8/8 PASS`，safe-altitude dry-run保持 relative/final descent/contact disabled；fresh full workspace=`552 tests, 0 errors, 0 failures, 0 skipped`、overlay install path验证 PASS、`git diff --check=PASS`。完整证据见 `docs/results/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_IMPLEMENTATION.md`。

Explicit simulator GT velocity formal capture 已按 storage recovery plan `f3f3c18` 完成唯一授权 retry，并冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED`。首次 `/home` attempt 因 ENOSPC/SQLite `database or disk is full` 只记 infrastructure failure、不评分；唯一 `/tmp/simulator_gt_velocity_capture_20260903_retry/combined_s1` retry 来自 clean commit `f3f3c183f8bf815a1862b812d39ebca0417e99f0`，保持 combined seed1、PIRMPC、0.25 velocity FF、0.45 s lookahead、camera-debug/native-GT flags与全部 frozen gates不变。episode success/Safety/Planar/GT false-open/raw-sensor-input contract 全 PASS，raw image=`1399 @30.0438 Hz`、camera_info pairing=`100%`、VehicleOdometry=`4460`、descent/contact/NAV_LAND/Disarm=`0/0/0/0`；但 `/simulation/uav/ground_truth_odometry` 在 Bag 中 Count=`0`。bridge 与 recorder subscription均已建立，frozen validator 因 `GT odometry topic contains no samples` 在 numerical/frame/time/accuracy gate 前停止；因此这只证明 simulator-native source existence/capture contract 失败，不是 GT twist accuracy FAIL。rigid held-out、runtime-source scoring与 production source均未访问/修改。完整证据见 `docs/results/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_QUALIFICATION.md`。

Simulator GT odometry zero-sample publisher-chain diagnosis 已按 plan `6ca4828` 完成并冻结 `SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_ROOT_CAUSE_IDENTIFIED`。只读证据确认 PX4 standalone `px4-rc.gzsim` 用 `file://${PX4_GZ_MODELS}/${MODEL_NAME}/model.sdf` 加载顶层 `x500_mono_cam_down`，而旧 opt-in 只 prepend `GZ_SIM_RESOURCE_PATH`，没有改变 `PX4_GZ_MODELS`，所以 project `models_gt_velocity/x500_mono_cam_down/model.sdf` 从未被实例化；bridge/recorder存在而 Bag Count=`0` 因而完全可解释。project source/install overlay一致、OdometryPublisher library存在，plugin基本格式/library不是本次第一根因；`robot_base_frame` scoped-name差异保留为真正加载 overlay 后的次级验证风险。完整证据见 `docs/results/SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_PUBLISHER_DIAGNOSIS.md`。

Minimal PX4 top-level model-resolution repair 已按 plan `e60b3ed` 完成并冻结 `SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR_READY_FOR_CLEAN_CAPTURE_PLAN`。`start_sitl.sh` 现在先保存 PX4 `gz_env.sh` 提供的 upstream `PX4_GZ_MODELS`；默认路径继续只用 upstream root。只有 `--record-uav-gt-velocity` 时才将 `PX4_GZ_MODELS` 指向 installed `models_gt_velocity`，从而让 PX4 standalone 的顶层 explicit `file://` URI实例化 project overlay；同时 `GZ_SIM_RESOURCE_PATH` 继续保留 upstream `x500` 与 project close-range `mono_cam` nested lookup。test-first 新断言在修复前得到 `9 tests / 1 failure`，修复后 simulator-GT contract=`9/9 PASS`、attitude recorder=`8/8 PASS`、experiment/runner=`55/55 PASS`、shell syntax PASS，marine combined safe-altitude dry-run仍保持 fixed-lag control authority/relative descent/final descent/contact disabled；fresh full workspace=`552 tests, 0 errors, 0 failures, 0 skipped`。本阶段未生成新 Bag、未访问 rigid held-out、未修改外部 PX4/production。完整证据见 `docs/results/SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR.md`。

Clean simulator GT velocity capture re-qualification 已按 plan `5bc2d89` 完成并正式冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING`。唯一新 `/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1` 来自 clean commit `5bc2d893546bc0ad721d69422e3787dadc43885c`，episode success/Safety/Planar/GT false-open均 PASS；`/simulation/uav/ground_truth_odometry` Count从旧 run 的 `0` 恢复为 `3959`，existing GT pose=`2376`、VehicleOdometry=`4739`。frozen validator得到 source rate=`83.33 Hz`、period P95=`12 ms`、latest/bracket visual-origin coverage均=`99.9306%`、body-frame linear RMSE/P95=`0.03234/0.05469 m/s`、angular RMSE/P95=`0.04151/0.07865 rad/s`、worst 5-block linear RMSE=`0.03765 m/s`，所有 mandatory source/frame/time/derivative/safety gate PASS。runner 顶层 exit 1 仅因单 episode observed marker counts `{2,4}` 未满足 matrix aggregate `{2,3,4}`，episode evaluation本身 PASS；该既知 aggregate gate不参与本 GT contract。未访问 rigid held-out、未评分 runtime source、未改 production/下降权限。完整证据见 `docs/results/SIMULATOR_GT_VELOCITY_CLEAN_CAPTURE_REQUALIFICATION.md`。

Runtime camera linear-velocity source scoring against qualified native GT 已按 plan `1328fbc` 完成并冻结 `CURRENT_CAMERA_LINEAR_VELOCITY_RECORDED_SOURCES_LIMITED`。existing audit evaluator 只增加显式 `--gt-topic` 选择且 legacy `/simulation/uav/ground_truth_pose` 默认不变；test-first 为 `10 tests / 1 failure`，实现后 `10/10 PASS`。新 `combined_s1` 上 native GT physical validation再次独立 PASS：982/982 origins、body-hypothesis horizontal RMSE=`0.02848 m/s`、world=`0.08851 m/s`、ratio=`0.3218`、angular RMSE=`0.04151 rad/s`。VehicleOdometry 与 VLP 都为 `982/982=100%` causal coverage、best lag=`0`，但 camera horizontal RMSE/P95分别=`0.13044/0.20163` 与 `0.13059/0.20305 m/s`，worst-block=`0.14057/0.14078 m/s`，均未通过冻结 `0.10/0.20/0.12 m/s` absolute gates；VLP mapper coverage=`100%` 但相对 Odom RMSE ratio约=`1.0012`、无绝对下降，material rescue FAIL。结果说明 source absence/timing/VLP mapper不是当前 blocker，两个 recorded PX4 body-linear sources共享的 state-estimation quality更可能是限制。reserved rigid held-out未访问、production未改。完整证据见 `docs/results/RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_SCORING_AGAINST_NATIVE_GT.md`。

Full-coverage native-GT current-image linear-motion oracle 已按 plan `0728475` 完成并冻结 `INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_NOT_DOMINANT`。新 diagnostic 在 frozen new `combined_s1` 上先 exact replay B0：982/982 origins、per-origin time/velocity mismatch=`0/0`、aggregate RMSE/P95/best-lag mismatch=`0/0/0`；B0 horizontal RMSE/P95=`0.10572/0.20998 m/s`、best lag=`-0.05 s`、worst-block=`0.12400 m/s`。GTL0 仅把 body-origin linear velocity 换为 **current image time** 的 native GT，runtime attitude/angular lever-arm、same-corner flow、Board geometry与 solve全部不变；native GT support=`982/982=100%`、finite=`100%`、bracket P95/max=`12/12 ms`，但 GTL0 RMSE/P95=`0.13217/0.21416 m/s`、best lag=`0`、worst-block=`0.14980 m/s`、GTL0/B0 ratio=`1.2502`、absolute decrease=`-0.02645 m/s`，absolute/material gates均 FAIL。该 branch 证明 current-image-time ideal linear value 直接混入 latest-prior runtime motion state会破坏而非恢复 B0；reserved rigid held-out未访问、production未改。完整证据见 `docs/results/INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_ORACLE.md`。

Sample-time-coherent native-GT body-linear oracle 已按 plan `3ed40f7` 完成并冻结 `INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENCE_NOT_MATERIAL`。ST0 使用 B0 同一 latest-prior VehicleOdometry record 的 `sample_time_s` 查询 native-GT body linear，并保留该 record 的 attitude/angular lever-arm；native-GT support=`100%`、bracket max=`12 ms`，runtime motion age P50/P95/max=`6.0/13.9/14.4 ms`。但 ST0 RMSE/P95=`0.13608/0.22552 m/s`、worst-block=`0.15443 m/s`、ST0/B0=`1.2873`，相对 current-image GTL0 ratio=`1.0296`，absolute/material/mixed-time gates全部 FAIL。完整证据见 `docs/results/INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENT_NATIVE_GT_LINEAR_ORACLE.md`。

Full current-camera-twist native-GT interaction decomposition 已按 plan `51f8063` 完成并冻结 `INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_NOT_SUFFICIENT_VISUAL_INTERACTION_REMAINS`。B0 exact replay继续为 `982/982`、per-origin/aggregate mismatch=`0`，native-GT frame/support=`PASS/100%`。L0/A0/LA0/C0 RMSE分别=`0.13217/0.10447/0.12795/0.12824 m/s`；A0 虽将 P95 降到 `0.17433 m/s`，但 RMSE仅改善 `0.00124 m/s`、worst-block仍=`0.12237 m/s`，未达到 material gate；L0/LA0/C0 均明显恶化，完整物理 C0 ratio=`1.2131`。因此 camera-twist-only source tuning关闭为主路线，剩余误差指向 camera motion 与 measured visual-flow/current-geometry 的 model interaction。完整证据见 `docs/results/INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_INTERACTION_DECOMPOSITION.md`。

Coherent physical camera twist 下的 visual-flow/current-geometry interaction decomposition 已按 plan `6c1b11e` 完成并冻结 `INSTANTANEOUS_MEASURED_VISUAL_FLOW_ERROR_DOMINANT`。B0/C0 provenance均 exact replay；C0/F0/G0/FG0 coverage=`100%`、construction/solve failure=`0`。F0 仅将 normalized same-corner flow替换为 physical flow、runtime current geometry保持不变，即从 C0 `0.12824/0.20231/0.14544 m/s` 恢复到 RMSE/P95/worst=`0.07322/0.12083/0.08787 m/s`，F0/C0=`0.5710`、absolute decrease=`0.05502 m/s`，absolute/material gates全部 PASS；G0 只换 physical current geometry反而恶化到 RMSE=`0.14654 m/s`；FG0 full-physical positive control=`0.05943/0.10541/0.06817 m/s`，全部 absolute gate PASS。因此 first-order formulation本身有足够 headroom，当前主 blocker 已收敛为 measured/hybrid visual-flow endpoint 构造。完整证据见 `docs/results/INSTANTANEOUS_PHYSICAL_CAMERA_VISUAL_INTERACTION_DECOMPOSITION.md`。

Visual-flow previous/current endpoint decomposition 已按 plan `f4b9ae3` 完成并冻结 `INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_INTERACTION_SUPPORTED`。C0/F0 predecessor均 982 candidates exact replay，time/velocity mismatch=`0/0`、aggregate metric check PASS；C0/P0/Q0/F0 coverage=`100%`、physical geometry/projection/solve failure全0。P0只换 physical previous endpoint 后 RMSE/P95/worst=`1.00468/1.67159/1.09237 m/s`、P0/C0=`7.8343`，Q0只换 physical current endpoint 后=`0.91768/1.53180/1.05300 m/s`、Q0/C0=`7.1559`，两者 absolute/material gate均强 FAIL；只有 F0 两端同时 physical 时精确恢复 predecessor `0.07322/0.12083/0.08787 m/s`、F0/C0=`0.5710`、decrease=`0.05502 m/s` 并 PASS。因此端点误差不可按 previous/current 独立归因，主 blocker收敛为 endpoint-pair consistency interaction。targeted regression=`2/2 + 4/4 + 4/4 PASS`；fresh full workspace=`557 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_DECOMPOSITION.md`。

Endpoint semantics + differential-error diagnosis 已按 plan `4ae3c8f` 完成并冻结 `INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED`。运行时 C0 的 previous/current normalized endpoint 已确认就是同一 KLT measurement pair：15536 对 previous diff=`0`，current max/RMS diff=`1.14e-16/1.40e-17`；C0/F0 provenance exact replay，Acur/Aprev 在保留任一 measured absolute anchor、仅注入 physical `dq` 时与 F0 的 max velocity mismatch=`1.03e-14/5.04e-15 m/s`，aggregate RMSE/P95/lag mismatch均在 `1e-15` 量级并 PASS。absolute endpoint error 约 `7.52/7.50 px RMS`，但二者 cosine mean=`0.99364`、common-mode RMS=`7.51 px`，真正 differential-flow error 仅 `0.500 px RMS / 0.773 px P95`，冻结 differential/common RMS ratio=`0.06658`。因此上一阶段 P0/Q0 的巨大误差来自 measured/physical absolute anchor 混合；当前真正 blocker 是 `dq_measured-dq_physical`。targeted regression=`4/4 + 2/2 + 4/4 + 12/12 PASS`；fresh full workspace=`558 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_SEMANTICS_DIFFERENTIAL_ERROR_DIAGNOSIS.md`。

ArUco detector-to-detector vs seed-to-KLT differential-flow diagnosis 已按 plan `4da68cb` 完成并冻结 `INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_NOT_MATERIAL`。982/982 origins 与 15536/15536 tracks 完成精确 `(marker_id, corner_index)` identity match，duplicate/missing/undistort/solve failure全0，C0/F0 predecessor exact replay且 F0 positive control保持 PASS。KLT measured-vs-physical differential error=`0.49995 px RMS / 0.77310 px P95`；D0 detector-to-detector反而恶化为 `0.56038/0.92302 px`，detector/KLT RMS ratio=`1.12088`、absolute decrease=`-0.06043 px`。D0 deck-velocity RMSE/P95/worst=`0.13250/0.20755/0.14864 m/s`，相对 C0 `0.12824/0.20231/0.14544 m/s` 同样恶化，absolute/material gates均 FAIL。因此 KLT propagation 不是当前主 blocker，current KLT observation保留。targeted regression=`5/5 + 6/6 + 4/4 + 2/2 PASS`；fresh full workspace=`559 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/INSTANTANEOUS_VISUAL_FLOW_DETECTOR_VS_KLT_DIFFERENTIAL_FLOW_DIAGNOSIS.md`。

Current-anchor relative-motion physical differential re-anchoring diagnosis 已按 plan `172daa1` 完成并冻结 `INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_MATERIAL`。C0/F0 predecessor exact replay、15536 endpoint pairs 与 current KLT anchor max mismatch=`1.14e-16`，C0/F0/R0 coverage=`100%`、transform/projection/solve failure全0。absolute physical F0 measured discrepancy=`0.49995 px RMS / 0.77310 px P95`；R0 保留 current measured KLT/PnP 3D anchor、仅导入 GT frame-pair deck/camera relative motion后降到 `0.39291/0.61624 px`，R0/F0=`0.78591`、decrease=`0.10703 px`，两项 frozen material gate均 PASS。R0 deck-velocity RMSE/P95/worst=`0.06361/0.10839/0.07239 m/s`，比 F0 `0.07322/0.12083/0.08787 m/s` 更好且 absolute/material gates全部 PASS。因此此前 measured-vs-physical differential diagnosis 至少有 material 一部分来自 absolute physical projection/oracle alignment bias，不能继续直接用 absolute endpoint residual决定 runtime architecture。targeted regression=`5/5 + 5/5 + 4/4 + 4/4 PASS`；fresh full workspace=`560 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/INSTANTANEOUS_VISUAL_FLOW_CURRENT_ANCHOR_RELATIVE_MOTION_REANCHOR_DIAGNOSIS.md`。

Absolute projection deck-camera relative-pose decomposition 已按 plan `d799f0e` 完成并冻结 `ABSOLUTE_PROJECTION_RELATIVE_TRANSLATION_DOMINANT`。982/982 origins、15536 identities 全覆盖，runtime-current semantic max mismatch=`1.14e-16`，native-GT frame gate与 G0 KLT predecessor `7.5012799095 px RMS` exact replay均 PASS。G0 detector RMS/P95=`7.50152/13.05737 px`；只换 runtime PnP rotation 的 R0=`7.52137/13.09965 px`、material FAIL；只换 runtime PnP translation 的 T0=`0.40894/0.60768 px`、T0/G0=`0.05451`、decrease=`7.09259 px`、material PASS；full P0=`0.39350/0.59070 px` 且 positive control PASS。relative translation norm RMS=`0.245844 m`，其中 z RMS=`0.245740 m`、x/y仅=`0.00524/0.00485 m`。因此 absolute projection bias 主因收敛为 deck-camera relative-z origin discrepancy，rotation route关闭。targeted regression=`5/5 + 5/5 + 5/5 + 4/4 PASS`；fresh full workspace=`561 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/ABSOLUTE_PROJECTION_DECK_CAMERA_RELATIVE_POSE_DECOMPOSITION.md`。

Deck-camera relative-z origin contract audit 已按 plan `a234c9e` 完成并冻结 `DECK_CAMERA_RELATIVE_Z_UAV_BODY_ORIGIN_MISMATCH_DOMINANT`。982/982 origins support、source/config/model contract 与 native-GT frame gate均 PASS；native relative-z predecessor `0.2457403324 m RMS` exact replay。native-vs-legacy UAV body position z difference RMS/P95/max=`0.238169/0.239928/0.239999 m`，orientation RMS仅=`0.000155 rad`；叠加同一 camera extrinsic 后 camera-origin z difference仍=`0.238168 m RMS`。native UAV pose计算的 relative-z 对 PnP误差=`0.245740 m RMS`，换 legacy project body pose后仅=`0.006296 m RMS`、material attribution全部 PASS；Board plane camera-z contribution仅=`0.001978 m RMS`、远低于 `0.05 m` material gate。故 absolute oracle污染根因收敛为 native GT odometry pose-origin 与项目 body/base_link origin契约不一致，而非 camera rotation、deck/Board z或KLT/PnP。targeted regression=`5/5 + 5/5 + 9/9 PASS`；fresh full workspace=`562 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/DECK_CAMERA_RELATIVE_Z_ORIGIN_CONTRACT_AUDIT.md`。

Offline GT pose-origin alignment + oracle re-qualification 已按 plan `757876d` 完成 formal design scoring，并冻结 `OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ABSOLUTE_ORACLE_SUPPORTED_DOWNSTREAM_REQUALIFICATION_LIMITED`。固定模型语义 `r_OB^B=[0,0,-0.24] m` 后，aligned-native vs legacy body pose norm RMS=`0.000186 m`、z RMS=`6.74e-6 m`、orientation RMS=`0.000155 rad`、coverage=`100%`，alignment contract强 PASS；absolute detector projection从 native约 `7.50 px RMS` 恢复到 aligned `0.78862/1.16248/0.79309 px RMS/P95/worst`，runtime-PnP positive control仍为 `0.39350/0.59070/0.40223 px`，aligned-vs-PnP translation norm RMS仅=`0.00955 m`，故 absolute pose-origin oracle重新资格化成功。但 downstream frame-pair F0/R0 在相同 982/982 coverage、零 construction/solve failure、lag=`0` 下分别退化到 `0.12921/0.20528/0.14736` 与 `0.12946/0.20528/0.14758 m/s RMSE/P95/worst`，均失败冻结 `0.10/0.20/0.12 m/s` gate；原 predecessor F0/R0 `0.07322/0.12083/0.08787` 与 `0.06361/0.10839/0.07239 m/s` 均 exact replay。说明 absolute z-origin错误已解决，剩余 blocker 是 corrected pose-origin geometry 与现有 camera-twist/velocity/frame-pair physical-flow 的参考点一致性。targeted regression=`5/5 + 5/5 + 5/5 + 5/5 PASS`；fresh full workspace=`563 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ORACLE_REQUALIFICATION.md`。

Corrected pose-origin × camera-twist reference-point consistency diagnosis 已按 plan `3a40acc` 完成并冻结 `CORRECTED_POSE_TWIST_REFERENCE_POINT_MISMATCH_DOMINANT_AND_REPAIRED_OFFLINE_ORACLE`。native pose FD vs decoded linear velocity RMSE/P95=`0.02848/0.05103 m/s`，确认 native linear twist跟随 model origin `O`；aligned body FD若错误沿用 `v_O` 则=`0.09942/0.17883 m/s`，补固定 `R(ω×r_OB)` 后降到 `0.02043/0.03762 m/s`，aligned camera corrected=`0.02497/0.04554 m/s`，Q0 physical/material gates全部 PASS。`|R(ω×r_OB)|` horizontal RMS/P95=`0.09600/0.17233 m/s`，足以解释 aligned-U0约 `0.129 m/s` 回归；O->B->C 与 O->C direct velocity max mismatch仅 `4.45e-16 m/s`，solved candidate max mismatch=`4.48e-16 m/s`。982/982 coverage、zero failures下，aligned F0/R0 从 U0 `0.12921/0.20528/0.14736` 与 `0.12946/0.20528/0.14758 m/s` 恢复为 corrected `0.05945/0.10558/0.06822` 与 `0.05943/0.10518/0.06816 m/s RMSE/P95/worst`，所有 frozen downstream/material gates PASS。故 authoritative offline physical oracle 现固定为 **corrected pose O->B + corrected point velocity O->B->C**，旧 unaligned positive control仅保留历史解释，不再作为物理真值。targeted regression=`5/5 + 5/5 + 4/4 + 5/5 PASS`；fresh full workspace=`564 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/CORRECTED_POSE_CAMERA_TWIST_REFERENCE_POINT_CONSISTENCY.md`。

Corrected physical-flow measured differential re-baseline 已按 plan `6b59656` 完成并冻结 `CORRECTED_PHYSICAL_FLOW_KLT_MEASUREMENT_NOT_DOMINANT`。982/982 origins、15536/15536 identities、native-GT frame、corrected P0/R0和 aligned detector absolute projection均 exact replay；corrected KLT-minus-physical differential仅=`0.11009/0.23559 px RMS/P95`，detector-minus-physical反而=`0.28115/0.49267 px`。P0 corrected physical=`0.05945/0.10558/0.06822 m/s RMSE/P95/worst`；保持 measured KLT但换 corrected physical camera twist 的 M0=`0.06111/0.10432/0.06839 m/s`，仅比P0高`0.00166 m/s`，远未满足 frozen `>=0.02 m/s` material gate，故旧 `INSTANTANEOUS_MEASURED_VISUAL_FLOW_ERROR_DOMINANT` 不再成立。D0 detector diagnostic=`0.06732/0.11460/0.07243 m/s`、runtime RD0=`0.10927/0.21327/0.12994 m/s`，均差于对应KLT且 RD0 absolute gate FAIL。当前 gap 收敛为 M0 measured KLT+corrected twist `0.06111 m/s` 与 B0 measured KLT+runtime twist `0.10572 m/s` 的 camera ego-motion/twist差异。targeted regression=`5/5 + 5/5 + 5/5 + 5/5 PASS`；fresh full workspace=`565 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/CORRECTED_PHYSICAL_FLOW_MEASURED_DIFFERENTIAL_REBASELINE.md`。

Corrected-oracle runtime camera-twist decomposition 已按 plan `398d87b` 完成并冻结 `CORRECTED_CAMERA_TWIST_LINEAR_DOMINANT`。982/982 origins、native-GT frame、B0/C0 predecessor与 reconstructed B0 candidate均 exact replay，所有分支 coverage=`100%`、failure=`0`。B0=`0.10572/0.20998/0.12400 m/s RMSE/P95/worst, lag=-0.05 s`；只替换 corrected camera linear velocity 的 L0 即降到 `0.06316/0.13490/0.07019 m/s, lag=0`，absolute/material双 PASS；A0 angular-only=`0.10447/0.17433/0.12237`、R0 rotation-only=`0.10445/0.20786/0.12117 m/s`均不 material。LA0/LR0通过只是包含已 dominant 的 linear subchannel，AR0仍 FAIL；C0 full corrected=`0.06111/0.10432/0.06839 m/s`。direct runtime-vs-physical camera linear horizontal error RMS/P95=`0.08300/0.12899 m/s`，angular=`0.01158/0.02272 rad/s`、rotation=`0.01902/0.03360 rad`。因此当前 blocker收敛到 runtime current camera linear-velocity source。完整证据见 `docs/results/CORRECTED_ORACLE_RUNTIME_CAMERA_TWIST_DECOMPOSITION.md`。

Corrected-oracle runtime camera linear-velocity source re-qualification 已按 plan `130a349` 完成并冻结 `CORRECTED_CAMERA_LINEAR_RECORDED_RUNTIME_SOURCES_LIMITED`。982/982 origins、native-GT corrected reference-point、VO0 predecessor与 L0 positive control均 replay PASS，VLP mapper=`100%`、missing/future/branch failure=`0`。VO0 corrected source RMSE/P95=`0.08300/0.12899 m/s`，VLP0=`0.08319/0.12713 m/s`，两者均仅因 source RMSE 高于冻结 `0.08 m/s` gate而 FAIL；VO0 measured-KLT deck branch=`0.10572/0.20998/0.12400 m/s RMSE/P95/worst, lag=-0.05 s`，VLP0=`0.10598/0.20998/0.12365 m/s`，两者也都 FAIL。VLP相对VO无 source/deck material improvement，L0 corrected physical linear positive control仍为 `0.06316/0.13490/0.07019 m/s, lag=0`。因此现有 recorded runtime source族关闭，不能通过简单 VO→VLP source switch解锁 held-out。targeted regression=`5/5 + 5/5 + 10/10 + 9/9 PASS`；fresh full workspace=`567 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 `docs/results/CORRECTED_ORACLE_RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_REQUALIFICATION.md`。

当前 Dynamic Landing Readiness 子线的下一最高价值任务仍是 **runtime-only causal camera linear-velocity estimator design + design qualification**。必须先保存并提交独立 theory/build/qualification plan；只允许使用当前已经录制、因果可释放的 PX4/ROS runtime state构造最小 estimator，不得使用 Ground Truth输入或 held-out tuning。优先围绕 VehicleOdometry/VLP 已有速度序列做时间对齐、短历史稳健估计或同源融合，不重新打开 KLT/angular/attitude。candidate 必须先在 corrected camera point-velocity oracle 下通过 source accuracy/causality gate，再在 measured-KLT deck branch通过 `0.10/0.20/0.12 m/s` 与 lag gate；只有 design-qualified runtime-only estimator 才允许另行计划 rigid held-out qualification。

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
