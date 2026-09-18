# Runtime Control Ownership Contract

更新日期：2026-09-18

状态：**OFFLINE_RUNTIME_CONTRACT_PASS**；同时 **RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED**。2026-09-18 新隔离构建验证 70 个合成 GTest case；普通与 ASan/UBSan 构建均通过，受影响包 434 个 GTest case / 27 个 CTest target 通过。完整命令、修复前失败、计数口径及限制见[验证报告](../results/RUNTIME_CONTROL_OWNERSHIP_VALIDATION.md)。

本文仅定义首次 terminal controller 前的 ROS-free 控制权资格化逻辑；不实现 NMPC，不创建 ROS publisher，不发送 rate/thrust，不执行真实模式切换或恢复飞行动作。第 11 节保留编码前计划及中断续执行记录，不将旧产物混作新证据。

## 1. 目标与证据边界

唯一状态真源为 `RuntimeControlOwnershipStateMachine`。它只接收调用者提供的离线事实快照并输出结构化状态、意图、资格结果和失败原因。

本轮允许的结论只有：

```text
OFFLINE_RUNTIME_CONTRACT_PASS / FAIL
RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED
```

二者可以同时成立。合成输入通过不能证明运行时唯一 publisher、DDS/PX4 时钟、实际 command adoption、position→body-rate 无空窗切换或真实 position recovery 已资格化。

## 2. 已审计控制入口

当前 production 节点 `px4_aruco_landing_node.cpp`：
- 发布 `OffboardControlMode`、`TrajectorySetpoint`、`VehicleCommand`；
- 订阅 `VehicleStatus`；
- 当前没有 production `VehicleRatesSetpoint` / `VehicleThrustSetpoint` / `VehicleTorqueSetpoint` publisher。

参考工作树提交 `d3789b5` 的只读 PX4 审计确认：
- `OffboardControlMode` 的 body-rate 层级选择与 VehicleCommand ACK 不是同一协议；
- 仅看到 OFFBOARD nav state 不证明 body-rate 层级已激活；
- PX4 attitude controller 可产生内部 `vehicle_rates_setpoint`，外部 rate 输入存在竞争风险；
- commander 的 Offboard heartbeat freshness 不是 rate command freshness；
- DDS timestamp 会经过 PX4 time-offset 转换，零 timestamp 还可能被入口替换为当前 hrt。

因此本契约严格分离 request、request result、observed control mode 和 command adoption。

## 3. 状态与合法转换

状态：

```text
IDLE
APPROACH_CONTROL
TERMINAL_READY
HANDOVER_REQUESTED
HANDOVER_CONFIRMED
TERMINAL_CONTROL
ABORT
EXIT
```

正常路径：

```text
IDLE
 -> APPROACH_CONTROL
 -> TERMINAL_READY
 -> HANDOVER_REQUESTED
 -> HANDOVER_CONFIRMED
 -> TERMINAL_CONTROL
```

规则：
- IDLE 不能直接 request_handover；
- readiness 必须由显式 gate 进入 TERMINAL_READY；
- request 只生成 body-rate intent，不修改 observed mode；
- 本地 adapter 的 ACCEPTED 只记录 request result，不修改 observed mode；不是虚构的 body-rate VehicleCommand ACK；
- HANDOVER_CONFIRMED 仍无 terminal output 资格；
- 只有首命令连续性检查通过后才能进入 TERMINAL_CONTROL；
- 重复 request 不刷新原 deadline；
- ABORT/EXIT 锁存，普通事件不能自动重入；
- ABORT 恢复必须显式开始 recovery session，并等待新鲜 position feedback；
- EXIT 仅表示本地关闭，不声称飞行器已经安全回到 position control。

每次状态转换记录 from/to/reason/evaluation time/request generation 及关键 gate 摘要。

## 4. requested / observed / request result 类型

`RequestedControlMode`：
- NONE
- POSITION
- BODY_RATE

`ObservedPx4ControlMode`：
- UNKNOWN
- POSITION
- BODY_RATE
- INCONSISTENT
- INVALID

`ControlModeRequestResult`：
- NONE
- PENDING
- ACCEPTED
- REJECTED

Observed mode 只由 `Px4ControlModeFeedbackSnapshot` 解码。反馈至少包含 epoch、event sequence、feedback/source time 和已审计的 position/body-rate flags。

确认 body-rate 必须同时满足：
- 当前存在未完成的 handover request；
- feedback epoch 与 session 一致；
- feedback event_sequence 严格大于 request_event_sequence；
- feedback time 严格晚于 request time；
- feedback/state freshness 通过；
- VehicleStatus 与 VehicleControlMode 的 flags 组合符合固定版本规则且一致；position 本来就同时启用 rate 内环，不能要求只有一个 feedback flag 为 true；
- decoded observed mode == BODY_RATE。

确认同时要求 source timestamp 严格晚于 request，receive event_sequence 也严格更大。相等 source timestamp 即使有更晚接收序号也不能证明源事件发生在 request 后，保守拒绝；本地序号不是 PX4 request ID。没有新鲜有效反馈时 observed=UNKNOWN；每次有效时钟评估均重验原始快照，APPROACH、ABORT、EXIT 及提前超时返回也不保留过期模式。

## 5. 时间契约

所有时间均为调用者已映射到同一单调域的秒值，并带 `epoch`。

分别保留：
- command `source_time_s` / `command_creation_time_s`：底层来源采样和命令形成时刻；
- `RuntimeTimedEvidence.sample_time_s` / `receive_time_s`：反馈、vehicle state、heartbeat、readiness/recovery 各自的来源与接收时刻，不能互相刷新；
- `AttitudeSnapshot.sample_time_s`：独立 reference 的时刻，不是 body-rate 消息字段；
- 请求保存的 `RuntimeClock.now_s` / `event_sequence`：本地 request time/order；
- 当前 `RuntimeClock.now_s` / `epoch` / `event_sequence`：本次评估时钟和顺序。字段完整定义以头文件为准；不在库内进行 DDS 时间转换。

禁止：
- 时间为 0、NaN、Inf；
- future timestamp；
- source > creation；
- epoch 不匹配；
- evaluation time 倒退；
- heartbeat 更新替代 command creation/source freshness。

## 6. 旧输出来源与首命令连续性

handover 前必须由调用者冻结一份“实际有明确语义的旧下游输出快照”。

`TrajectorySetpoint.position/acceleration` 不等价于 normalized thrust/body-rate，禁止直接冒充旧输出。

当前 production position baseline 没有暴露已采用的 normalized thrust/body-rate 回传，因此真实首次 handover 的旧输出来源仍是运行时阻塞项。本轮只允许使用 synthetic fixture 验证软件逻辑。

命令语义：
- `normalized_thrust`：无量纲 collective demand，协议域 [0,1]，不是牛顿；
- `body_rate_frd_rad_s`：FRD roll/pitch/yaw，rad/s；
- command snapshot 本身不含姿态字段。

首命令必须提供独立、同 epoch 且时间对齐的 `AttitudeSnapshot`，两端都必须是 `REFERENCE_BODY_FRD_TO_NED`；缺失或用实际测量姿态替代均拒绝。有限性与单位范数校验先于角度计算，q 与 -q 视为同一姿态。

首命令至少检查：
- normalized thrust jump；
- roll/pitch/yaw 各轴 rate jump；
- 可配置的姿态角 jump；
- old→new command creation timestamp gap；
- source age / command age；
- vehicle-state age / feedback age；
- handover timeout；
- NaN/Inf、非法四元数、缺失旧输出、非法阈值。

阈值由调用者显式提供，必须包含非空 evidence/source label。本测试中的值均标记为 synthetic fixture，不是未来飞行资格化值。

## 7. watchdog 与失败语义

调用者必须周期调用 `evaluate(const RuntimeClock &)`；类本身没有 ROS 定时器。即使没有新命令，该入口也检查：
- handover deadline；
- recovery deadline；
- frozen previous command/source stale；
- active command/source stale；
- feedback stale；
- vehicle state stale；
- ownership prerequisite 丢失；
- clock regression/reset/epoch mismatch。

安全门、连续性、时钟或已激活模式失效时撤销 terminal eligibility 并锁存 ABORT（EXIT 保持本地关闭）。普通非法事件通常同态拒绝并记录原因，不等价于所有拒绝都进入 ABORT；active 中错误的首命令资格化等可能影响输出的非法事件也会撤销资格。每个事件先运行 watchdog，不能靠重复请求或新 heartbeat 跳过过期检查。不生成零推力、NAV_LAND、Arm/Disarm 或任何 rate/thrust 动作。

## 8. recovery 与 EXIT

ABORT 后恢复需要：
1. 显式声明独立 position recovery source available；
2. `begin_recovery()` 产生 POSITION request intent；
3. 等待 request 后的新鲜 POSITION feedback；
4. feedback 只置 `recovery_confirmed`，状态仍为 ABORT、terminal eligibility 仍为 false；
5. `acknowledge_recovery()` 显式确认，重验 position/state/heartbeat/recovery 后才回到 APPROACH_CONTROL，清除旧命令锚点。

缺少 recovery source 或 recovery timeout 均保持 ABORT；失败的恢复尝试不能普通重试延长 deadline，需要满足新 session 的显式 reset 前置条件。

EXIT 只锁存本地 shutdown 语义，撤销所有 terminal output 资格，不声称飞行器已恢复。

## 9. 构建与 ROS-free 验证

纯 C++17 入口仅依赖 GTest/Threads，不需要 source ROS：

```bash
cmake -S src/aruco_precision_landing_cpp/test/runtime_control_ownership \
  -B build/runtime_contract_20260918_resume1454/standalone_final
cmake --build build/runtime_contract_20260918_resume1454/standalone_final -j2
ctest --test-dir build/runtime_contract_20260918_resume1454/standalone_final --output-on-failure
```

使用新目录和 `-DOWNERSHIP_ENABLE_SANITIZERS=ON` 可执行 ASan/UBSan 版本。包级构建依赖 ROS 但本轮只执行无节点的 C++ 单元测试；独立 build/install/log、依赖路径和 colcon 完整命令见验证报告。`--log-base` 是全局选项，必须置于 colcon 子命令前。重验应改用新的证据目录，不覆盖修复前 XML。

测试仅使用普通 C++/GTest synthetic fixtures，不启动 ROS 节点、PX4、Gazebo 或 publisher。

## 10. 本轮验收

软件验收要求：
- A–N 类失败/正常场景均有合成测试；
- 任一安全失效路径 `terminal_output_eligible()==false`，普通非法事件另按同态拒绝契约验证；
- source/command/feedback/state age 各自独立；
- requested/observed/request-result 不相互伪造；
- recovery 不依赖 terminal controller；
- 静态搜索确认本轮未新增 production rate/thrust publisher 或 launch/safety switch。

运行时仍阻塞：
- 实际唯一 owner/publisher 证明；
- 旧 normalized thrust/body-rate 来源；
- DDS/PX4 clock epoch/offset transport；
- request 后真实 VehicleControlMode feedback；
- body-rate activation 与首命令 adoption/空窗；
- 独立 position recovery 的真实反馈闭环。

## 11. 本轮编码前实施契约与文件计划

### 11.1 现场与修改范围

主目录 `/home/j/ws_aruco_landing`，branch `feature/predictive-landing-window`，起点 `04c0f64477ae5caeeb04ae0f60b4be50b55d441e`。参考工作树 `/home/j/.devspace/worktrees/ws_aruco_landing-f5b8a5be`，HEAD `d3789b5184683a89bdc08100c8cc79146592d2ca`，只读。保护记录位于主目录忽略的 `build/runtime_contract_20260918_ownership_closure/protection_before.md`；高速 benchmark 已暂存、plot 脚本已修改、最终目标与文献对标文档未跟踪，均不得改动或提交。

拟修改授权的旧 ownership `.hpp/.cpp/_test.cpp`、包 CMake、本契约、SYSTEM_OVERVIEW 与 NEXT_DEVELOPMENT_PLAN；新增独立 regression tests、standalone ROS-free CMake、能力验证结果文档；必要时仅给 README/操作指南添加能力链接与不授权说明。不导入 contact/calibration 实现，不修改 production、launch、PX4、DDS、冻结 baseline 或安全门。

顺序：保存本计划 → 保存原始测试证据 → 用合法正常夹具增加旧 API 可运行的行为失败复现 → 实现/适配单一状态机 → 合成测试与隔离回归 → 增量文档 → 明确 allowlist 的精确本地提交 → 保护校验。新 API 编译缺失不算行为复现。

### 11.2 合法转换与失败优先级

| 事件 | 来源 → 目标 | 必要门 |
|---|---|---|
| start_approach | IDLE → APPROACH_CONTROL | 合法配置、时间域与事件序号 |
| set_terminal_ready | APPROACH_CONTROL → TERMINAL_READY | fresh position feedback、state、heartbeat、readiness/owner 与独立 recovery source |
| freeze_previous_command | TERMINAL_READY → 同态 | 真实语义的旧 normalized/rate 与独立 attitude reference 成对冻结；不得默认有效 |
| request_handover | TERMINAL_READY → HANDOVER_REQUESTED | 重验全部门和冻结历史；产生本地 generation/意图，不改变 observed |
| observe_feedback | HANDOVER_REQUESTED → HANDOVER_CONFIRMED | 当前请求后的双来源 fresh body-rate flags/status，严格时间与接收事件顺序 |
| qualify_first_command | HANDOVER_CONFIRMED → TERMINAL_CONTROL | 当前 generation，源/生成年龄、历史间隔、幅值、三轴跳变、姿态与所有持续门全部通过 |
| qualify_next_command | TERMINAL_CONTROL → 同态 | 同一守卫验证下一离线候选；不表示命令已被发送或采用 |
| fault / explicit abort | READY / REQUESTED / CONFIRMED / ACTIVE → ABORT | 立即撤销资格，保留第一故障锁存；无零推力等动作 |
| begin_recovery | ABORT → 同态 | 独立 recovery source 新鲜；本地 POSITION 意图和新 generation |
| fresh position feedback | ABORT → 同态 | 请求后的真实语义反馈，只标记 recovery_confirmed，不自动清锁存 |
| acknowledge_recovery | ABORT → APPROACH_CONTROL | 显式确认，position/state/heartbeat/recovery 仍新鲜；清旧锚点，必须重新 readiness |
| exit | 任意 → EXIT | 总是本地撤销；非法时间仍记录失败时间门，不证明飞行器恢复 |
| reset_session | ABORT / EXIT → IDLE | 显式确认、严格更新 epoch，新的 position/state/heartbeat/recovery 证据；不接管控制 |

非法事件记录同态拒绝及原因。重复 handover/recovery 不刷新 deadline。时钟错误锁存，不能用普通恢复偷偷改变 epoch。所有 mutating 事件和 evaluate/tick 都检查 deadline；CONFIRMED 仍受原 handover deadline。没有新输入时也检查缓存 command/source、feedback/status、vehicle、heartbeat、readiness/owner、recovery 年龄。过期后不允许通过刚来的 heartbeat 或 candidate 复活旧资格。

### 11.3 类型、事件与时间合同

独立类型：ownership state、RequestedControlMode、ObservedPx4ControlMode、ControlModeRequestResult；请求结果包装包含本地 generation，仅表示本地 adapter 的请求受理/拒绝，不伪装成 PX4 body-rate ACK。PX4 VehicleCommandAck 没有本地 generation；本轮不实现 ACK→body-rate 确认映射。

反馈按本机版本 VehicleStatus 的 nav_state/arming_state/failsafe 与 VehicleControlMode 的真实 flags 建模，分别保留来源和接收时间/epoch/接收顺序。不得新增虚假的 PX4 request_id 字段。接收序号是调用者单调事件序列，不是 PX4 请求关联证据。两条消息必须通过独立 freshness 与配对偏差检查。

所有秒值处于调用者已验证映射的单调域。now > 0，epoch > 0，事件序号严格递增（同一 now 可顺序处理不同事件）；source ≤ receive ≤ evaluation，command source ≤ creation ≤ evaluation。所有输入为有限值；0、未来、错误 epoch、reset、事件序号回退/重放立即拒绝。确认要求两条反馈的 source time 严格大于本轮 request time，且 receive sequence > request sequence；相等源时间即使接收更晚也不证明源事件发生在请求后，因此保守拒绝。新 session 必须显式更新 epoch；generation 跨 reset 不复用。

### 11.4 命令、姿态与显式阈值

normalized collective eta∈[0,1]，四旋翼 FRD 方向约定为 `[0,0,-eta]`，不是 N；本库不创建该 transport 消息。rate 为 FRD rad/s，必须有限且可表示为 float32。增加调用者显式幅值包络与跳变门；本轮拒绝超限，不通过 clamp 隐藏不连续。阈值均必须有非空来源，合法有限且有界；时间门严格正，四元数 norm tolerance 显式提供且 <1。

首命令与旧锚点的姿态连续性一律要求独立 **REFERENCE_BODY_FRD_TO_NED** Hamilton wxyz 快照，不用实际测量姿态冒充控制参考，不接受 UNKNOWN/MEASURED 语义。旧 reference 与旧 command 一起在 handover 前冻结；candidate 不能事后替换旧姿态。两端分别按显式 alignment 门对齐 command creation，并检查独立年龄。单位范数校验后使用 `2 acos(clamp(abs(q_old·q_new),0,1))`，q 与 -q 等价；NaN/Inf/零范数/任意非单位/溢出都拒绝。

检查 normalized thrust jump、三轴 rate jump、reference angle、旧新 source/creation gap、原始 source/creation 实际年龄，且持续检查 vehicle/feedback/heartbeat/ownership/recovery。fixture 内临时数值全部标为 synthetic，不形成飞行资格化域。输出只含资格、状态、意图、诊断，不返回可发布 PX4 message 或执行动作的 callback。

### 11.5 本机版本审计与旧输出缺口

本轮真实读取 PX4 HEAD `2ba5840a19ab00f92ce66ee5c09060745d3c6725`（四项历史 dirty 子模块未动），px4_msgs HEAD `f7d9fcb65e2cdf4cf556f658bde55682403dcc8c`（clean）。`ModeUtil/control_mode.cpp:125–160`：position 同时启用 position/velocity/altitude/climb/acceleration/attitude/rates/allocation；body_rate 仅 rates/allocation，均需 OFFBOARD。不能把 position+rates 视为互斥，也不能只看 OFFBOARD。

production `px4_aruco_landing_node.cpp:1654–1700,2352–2357,2565–2607,4797–4873` 只具现有 position publishing 和 VehicleStatus 缓存，没有 VehicleControlMode/ACK 订阅；模式/arm 请求与 observed nav/armed 条件分开，但没有终端层级监督。ABORT 在 `3827–3850` 设置当前 xy 与 abort_hover_alt position target；这不是独立终端恢复资格化。

旧 normalized/rate 理论来源是 PX4 mc_att_control 内部 `vehicle_rates_setpoint`（roll/pitch/yaw + thrust_body）；旧 reference 是 mc_pos_control 的 `vehicle_attitude_setpoint.q_d`，非 VehicleOdometry 的测量姿态。当前 DDS 配置有两者的输入、没有对应输出；也无 command adoption/原始 source time 输出证据。VehicleControlMode 与 VehicleStatus 输出虽配置存在，但 production 未消费，版本/installed binary/typesupport、端到端 timestamp 与配对尚未运行验证。不能从 TrajectorySetpoint p/a 倒推或以 0/hover 默认填充。

`mc_att_control` 与 DDS 外部 rates 可能竞争同一 uORB；rate consumer 缓存旧值，没有 command-source age watchdog。`COM_OF_LOSS_T` 检查 heartbeat 而非 rates。DDS 序列化加 offset、反序列化减 offset，零时间改当前 hrt，未来时间截断，不能用于证明原来源新鲜。本轮不改 transport，不发送 position-mode rate prestream；实际唯一 owner、切换空窗、旧输出/adoption、真实反馈与独立恢复保持阻塞。

### 11.6 选择性参考来源

- supervisor hpp/cpp：`dc50b06512f33a296195370bb6f1cbbb43f43333`，借鉴独立来源年龄和故障锁存，不引入其五态 API/compatibility alias。
- supervisor tests：`8716a9930ea1ac7dd9e1d8158a8dbf18da1e6ef9`，借鉴 heartbeat≠command、恢复不依赖求解器、显式清锁存场景。
- rate/thrust hpp/cpp/tests：`8716a9930ea1ac7dd9e1d8158a8dbf18da1e6ef9`，借鉴有限性、float32 协议范围、源/生成时间分离、证据来源；不导入物理映射/投影器或在线消息。
- PX4 audit：`a84359e806b4f894486a49df1d51c2ab7eb741f3`；runtime audit：`d3789b5184683a89bdc08100c8cc79146592d2ca`；旧契约：`d46e0e2ba925fb194d43f1fce10fed8989170d11`；资格化计划：`08030c5434d03ec9ed5acfc04584206cb68f6b06`。只引用依据并在本机复核，没有整份覆盖/合并。

### 11.7 隔离构建与验收计划

本段为中断前实施记录，历史证据根：`/home/j/ws_aruco_landing/build/runtime_contract_20260918_ownership_closure/`。原始 GTest 用 g++17 直接编译 ownership cpp 与 test，归档 `original.xml` 为 17 case 中 7 failures；这是 fixture/行为混合失败，不等于 7 个独立安全 bug。续执行只读取核对这些旧 XML，不把它们计为新运行；新证据根及实跑结果见 11.8 和验证报告。

拟新增 standalone 入口 `src/aruco_precision_landing_cpp/test/runtime_control_ownership/CMakeLists.txt`，仅 C++17、GTest、CTest，不依赖 ROS：

```bash
cmake -S src/aruco_precision_landing_cpp/test/runtime_control_ownership \
  -B build/runtime_contract_20260918_ownership_closure/standalone
cmake --build build/runtime_contract_20260918_ownership_closure/standalone -j2
ctest --test-dir build/runtime_contract_20260918_ownership_closure/standalone --output-on-failure
```

包回归另用全新 colcon build/install/log 子目录，`--log-base` 是 colcon 全局选项，放在子命令前。先审计测试入口再只运行纯 C++ 数学测试和相关安全静态测试；不执行包含未知启动动作的 Python/harness。实际命令、case/target 数、未运行项和依赖缺项写入结果文档，不能填历史数。

验收同时覆盖完整正常路径、非法重入、local result 与 feedback 分离、旧/等时反馈、错误 flags/epoch、双 deadline、独立年龄、幅值/姿态/时间/NaN/Inf、q/-q、无新输入 watchdog、模式/owner 丢失、恢复源丢失/超时、显式恢复/reset、EXIT。逐文件检查 static diff，无 production/launch/baseline/safety 变更；`git diff --check` 与 cached 检查；精确提交后保护哈希和 index mode/blob/stage 必须不变。

### 11.8 中断续执行的补充计划（编码前保存）

2026-09-18 续执行重新读取主目录、参考工作树及本机固定 PX4/px4_msgs，主目录 HEAD 未变。保护记录新增在 `build/runtime_contract_20260918_resume1454/protection_before.md`，历史 `ownership_closure` 产物原样保留，不计为本次重新执行的证据。

新的 `standalone_before` 隔离构建实际执行现有 66 个 GTest case，3 suites、0 failures，对应 1 个 CTest target 通过。检查发现待复现边界：watchdog 在非 terminal 守卫状态或提前超时返回时，可能保留已经过期的 observed mode 缓存。先在现有 regression test 文件增加 APPROACH、ABORT、EXIT、handover timeout 的行为断言，使用新的 `standalone_reproduction` 保存真实失败；随后只修改唯一 ownership 类的 watchdog，让每次有效时钟评估均重新解码缓存反馈，新鲜性失效时 observed=UNKNOWN。不得改变原始反馈/source 时间，不用请求或恢复意图伪造模式。

文件范围保持原计划；另允许在已审计的 `TERMINAL_NMPC_CONTROL_INTERFACE.md` 中针对 prestream/旧状态图增量澄清离线能力与禁止项，必要时仅给 README/操作指南加入口链接。最终使用 `standalone_final`、`standalone_sanitized` 和全新 `colcon_build/colcon_install/colcon_build_log/colcon_test_log`；包回归只选择已确认无飞行/采集启动行为的 C++ targets。结果分别报告继承的测试、续执行新增 case、实际 case/target/colcon 计数及未运行范围。没有完成新验收前不标记 PASS。
