# Terminal NMPC — PX4 Control Interface Gap Analysis

## 1. 目的

本文审计当前 ROS2/PX4 控制链，并冻结 future Terminal NMPC 的 control-interface 方向。

本文保留历史 interface selection/gap analysis，并于 2026-09-18 增加离线开发与在线执行的独立准入。本文不切换 PX4 mode、不开放 dynamic descent/contact。

### 1.0 2026-09-18 开发顺序调整（不改历史资格结论）

- **A / nominal-offline**：依据 [离线问题定义](TERMINAL_NMPC_PROBLEM_FORMULATION.md) 和 [实施准入计划](../plans/TERMINAL_NMPC_IMPLEMENTATION_READINESS_PLAN.md)，先交付已知合成节点下的 ROS-free 数学模型、OCP 和 C/C++ 工具链。允许 `NOMINAL_IDEAL_RATE` + `SYNTHETIC_DEVELOPMENT`，不代表 PX4 执行已辨识。准入全过后下一任务直接实现 synthetic ROS-free Terminal NMPC 与离线闭环；不等待真实接管或完整窗口。
- **B / PX4 active interface**：真实控制权、thrust/rate 映射、执行动态、时间与恢复仍独立资格化；A 不解除这些门。本轮无 publisher、flight node、模式切换或命令。
- **C / contact-feasible decision**：calibrated uncertainty、execution residual、contact/capture 与完整窗口继续独立验收。参考树首轮正式校准 `NOT_CALIBRATED`/零可信时域不因 A 改变；确定性 synthetic 模型不消费它。

下文 Phase A 的 `NOT_AUTHORIZED` 历史结论保留为当时结论及当前 B/C 的边界；不能再把它泛化成 A 的所有数值编码均被禁止。真实 `U_terminal^qual=EMPTY`，dynamic descent/contact 始终未授权。

Phase A 结论：

```text
primary Terminal NMPC candidate:
  collective thrust + body-rate setpoint
  -> OffboardControlMode.body_rate
  -> VehicleRatesSetpoint
  -> reuse PX4 multicopter rate controller + control allocation

baseline/fallback:
  current position-mode TrajectorySetpoint chain
```

该方向在 Phase C qualification 前仍为 `NOT_AUTHORIZED`。

### 1.1 Phase A assumptions

本文比较基于以下已审计前提：

- aircraft type 为 PX4 multicopter；
- local translational state 使用 NED，body angular-rate command 使用 body FRD；
- PX4 commit 固定为本文记录的 `2ba5840a19ab`，后续 PX4 升级必须重做 mode/message audit；
- proposed terminal controller 允许替换旧 outer position controller，但优先复用 PX4 已验证的 rate loop 与 control allocation；
- Phase A 不假设 body-rate 或 thrust command 能被瞬时、无误差实现，相关 dynamics/latency 必须在 Phase C 识别；
- Ground Truth 不属于 terminal interface input。

## 2. 当前项目真实控制链

`Px4ArucoLandingNode` 当前只发布：

```text
/fmu/in/offboard_control_mode
/fmu/in/trajectory_setpoint
/fmu/in/vehicle_command
```

当前 `publish_offboard_control_mode()` 固定：

```text
position          = true
velocity          = false
acceleration      = false
attitude          = false
body_rate         = false
thrust_and_torque = false
direct_actuator   = false
```

因此即使 `TrajectorySetpoint` 中包含 velocity/acceleration feedforward，PX4 仍工作在 position control chain：

```text
TrajectorySetpoint
-> PX4 multicopter position/velocity control
-> VehicleAttitudeSetpoint
-> PX4 attitude control
-> VehicleRatesSetpoint
-> PX4 rate control
-> VehicleThrust/VehicleTorque setpoint
-> control allocation
-> motors
```

当前项目源码没有：

```text
VehicleAttitudeSetpoint publisher
VehicleRatesSetpoint publisher
VehicleThrustSetpoint publisher
VehicleTorqueSetpoint publisher
```

所以 terminal attitude synchronization 目前不是 direct attitude/rate command。

### 2.1 与 proposed architecture 的显式 gap / conflict registry

| 当前假设/实现 | 与 proposed 的冲突 | Phase A 处理 |
| --- | --- | --- |
| UAV/deck center tracking 是主要 terminal state | 动态倾斜时真实安全由 landing-gear contact point 决定 | proposed state/constraints 改用 contact-reference + four support points；旧 center state只作 baseline |
| body/deck center relative velocity | 缺少 UAV/deck `omega×r` contact velocity | contact-point theory 强制 lever-arm term |
| deck-frame相对位置可按普通惯性坐标微分 | deck frame旋转时漏 `-omega_D×e_p` transport term | `CONTACT_POINT_TERMINAL_DYNAMICS.md` 明确 rotating-frame dynamics |
| terminal `6 deg/45 deg/s` monitor 可代表姿态安全 | 源码实际监测 UAV absolute roll/pitch 与 body rate，不是 UAV-deck relative state | 只保留 legacy recovery ceiling；relative attitude/rate = `NOT_AUTHORIZED` 直到资格化 |
| `TrajectorySetpoint` 可同时承担 terminal translation + attitude sync | PX4 position controller自己决定 roll/pitch，无法独立要求 deck attitude synchronization | 保留 baseline/fallback；proposed primary candidate下移到 body-rate + thrust |
| `position=true` 再同时置 `body_rate=true` 可形成混合模式 | PX4 OffboardControlMode按优先级 `position` 先命中 | future handover必须显式切 mode，不允许 flags叠加 |
| estimator covariance 可直接作为安全 probability | 当前 covariance 未做 shared calibrated confidence law | Dynamic Window只接受 Phase B calibrated uncertainty contract |
| current Predictive Window 就是 dynamic landing-time selector | 现实现只是 Reactive-open 后 future-tilt veto | proposed 单独定义 future touchdown interval feasibility |
| old Relative MPC input/constraints 必须被新 NMPC复用 | 会把新架构锁死在 4-state XY + acceleration FF | proposed state/input/solver允许重设计；旧 MPC仅 baseline |

这些 gap 是后续 Phase B/C 的输入条件，不得通过给旧 controller继续加补丁而“消除”。

## 3. 当前 PX4 capability audit

本机 PX4：

```text
commit = 2ba5840a19ab
```

`OffboardControlMode` 支持按优先级：

```text
position
else velocity
else acceleration
else attitude
else body_rate
else thrust_and_torque
else direct_actuator
```

重要结论：

> 不能同时设置 `position=true` 与 `body_rate=true` 后期望得到“位置 + body-rate 混合控制”。`position` 优先级更高，会启用完整 position→attitude→rate chain。

因此 future interface switch必须是显式 mode handover，而不是多 flag 叠加。

DDS `/fmu/in/*` 当前同时暴露：

```text
trajectory_setpoint
vehicle_attitude_setpoint
vehicle_rates_setpoint
vehicle_thrust_setpoint
vehicle_torque_setpoint
offboard_control_mode
```

## 4. PX4 message semantics

### 4.1 TrajectorySetpoint

PX4 message说明：

```text
position     NED, m
velocity     NED, m/s
acceleration NED, m/s^2
yaw          NED yaw
yawspeed     rad/s
```

它是 PX4 PID position controller 输入；姿态由 position controller 根据所需 thrust vector + yaw生成。

### 4.2 VehicleAttitudeSetpoint

当前 PX4 message同时包含：

```text
q_d
thrust_body[3]
yaw_sp_move_rate
```

所以“`VehicleAttitudeSetpoint`”与“collective thrust + attitude”在当前 PX4 API 中不是两个独立接口；前者正是后者的主要 transport。

对 multicopter，通常：

```text
thrust_body[x] = 0
thrust_body[y] = 0
thrust_body[z] = negative normalized thrust demand
```

### 4.3 VehicleRatesSetpoint

包含：

```text
roll  body FRD rad/s
pitch body FRD rad/s
yaw   body FRD rad/s
thrust_body[3] normalized [-1,1]
```

PX4 `mc_rate_control` 直接消费该 setpoint，并保留 rate PID 与 control allocation。

### 4.4 VehicleThrustSetpoint + VehicleTorqueSetpoint

配合 `OffboardControlMode.thrust_and_torque=true` 可绕过 PX4 attitude/rate controller，保留 control allocation。

这要求 companion 自己承担 torque-level dynamics/control，Phase A 不推荐作为主线。

## 5. Candidate A — TrajectorySetpoint position/velocity/acceleration

### 优点

- 当前工程已经完整跑通；
- fallback、arming/offboard、touchdown detector、existing safety chain 已有大量证据；
- 复用 PX4 position/velocity/attitude/rate 全部内环；
- 对 safe-altitude tracking 实现复杂度最低；
- BL0–BL2 可直接复用。

### 关键局限

PX4 position controller根据 translational thrust vector 决定 roll/pitch；外部只能额外给 yaw。

因此 Terminal NMPC 若仍只输出：

```text
p_sp / v_sp / a_sp / yaw
```

就不能独立指定：

```text
UAV roll/pitch to follow deck roll/pitch
+ translational contact-point acceleration
```

对于主动 deck attitude synchronization，这是结构性 controllability/interface limitation，不是简单调 position gain 能解决。

现有 fixed `+2 deg` terminal stabilization实际通过 horizontal acceleration bias间接倾斜 thrust vector，仍不是 direct attitude setpoint。

### Phase A 结论

```text
keep as BL/fallback
not preferred as final Terminal NMPC interface
```

## 6. Candidate B — VehicleAttitudeSetpoint / collective thrust + attitude

物理控制变量：

```text
u = [T_collective, R_N^{B,*} or q_d]
```

PX4 chain：

```text
VehicleAttitudeSetpoint
-> attitude controller
-> body-rate setpoint
-> rate controller
-> control allocation
```

### 优点

- 可以直接同步 deck roll/pitch/yaw；
- 保留 PX4 attitude + rate 两层成熟 inner loop；
- 比 torque-level interface安全边界清晰；
- NMPC 不需要自己生成 torque。

### 局限

- attitude setpoint 属于 SO(3) manifold control，不是简单欧氏输入；
- NMPC 内部必须建模 PX4 attitude-loop dynamics/lag，不能把 `q_d` 当作瞬时实际姿态；
- aggressive terminal maneuver可能受 attitude-loop bandwidth 限制；
- thrust仍是 normalized command，需要物理 `N -> normalized` 映射；
- 从 position mode handover 时必须保证姿态/thrust连续。

### Phase A 结论

```text
viable secondary candidate
preferred over TrajectorySetpoint if body-rate qualification fails
```

## 7. Candidate C — collective thrust + body rates

推荐 physical NMPC input：

```text
u = [T, omega_sp,x^B, omega_sp,y^B, omega_sp,z^B]
```

ROS/PX4 transport：

```text
OffboardControlMode.body_rate = true
VehicleRatesSetpoint.roll/pitch/yaw = omega_sp^B
VehicleRatesSetpoint.thrust_body = [0,0,-eta_T]
```

其中：

```text
T     = physical collective thrust [N] used inside model
eta_T = PX4 normalized thrust command after calibrated adapter
```

### 优点

1. 对 relative attitude synchronization最直接：body rate就是 attitude kinematics 的控制入口；
2. 保留 PX4 fast rate PID 与 control allocation，不要求 NMPC 自己输出 torque/motor；
3. 相比 attitude-setpoint interface，减少一层 attitude tracking dynamics；
4. 相比 TrajectorySetpoint，roll/pitch/yaw 不再被 translational position controller隐式决定；
5. 适合 contact-point relative state + nonlinear translational/attitude coupling；
6. fallback仍可切回 current validated position-mode baseline。

### 代价/风险

1. companion 必须自己完成 outer translational stabilization；
2. 必须识别 thrust mapping、rate-loop lag/bandwidth、command saturation/slew；
3. NMPC update/timing requirement明显高于当前 20 Hz outer loop；
4. body-rate mode下 local-position offboard health requirement比 position mode少，但 proposed controller本身仍依赖可靠 pose/velocity/attitude；不能把 PX4 commander检查较少误解成 sensor requirement消失；
5. thrust sign/frame错误会直接成为高风险 bug；
6. handover必须处理 integrator/reference discontinuity。

### Phase A 结论

```text
PRIMARY CANDIDATE
NOT_AUTHORIZED until Phase C safe-altitude qualification
```

## 8. Candidate D — collective thrust + body torque

物理输入：

```text
u = [T, tau_x, tau_y, tau_z]
```

PX4 transport：

```text
OffboardControlMode.thrust_and_torque = true
VehicleThrustSetpoint
VehicleTorqueSetpoint
```

### 优点

- 最接近 full rigid-body dynamics input；
- 不需要近似 PX4 rate-loop dynamics。

### 缺点

- companion 必须承担 angular-rate stabilization；
- torque normalized mapping/actuator effectiveness/control allocation边界更复杂；
- 对真实机参数、惯量、motor model依赖更强；
- 失配直接进入低层 torque command；
- 失去当前 PX4 rate-loop safety/reuse优势。

### Phase A 结论

```text
REJECT as default thesis implementation path
retain only as literature/upper-control-authority reference
```

除非 Phase C 证明 body-rate interface不能满足 terminal synchronization，才允许重新评审；不能直接跳到 torque-level 以“获得更多控制权”。

## 9. Interface comparison

| Interface | terminal roll/pitch independent control | PX4 loops retained | model burden | realtime burden | fallback maturity | Phase A decision |
| --- | --- | --- | --- | --- | --- | --- |
| TrajectorySetpoint pos/vel/acc | 否；姿态由 thrust vector隐式产生 | position+velocity+attitude+rate | 低 | 低 | 高 | baseline/fallback |
| VehicleAttitudeSetpoint = thrust+attitude | 是 | attitude+rate | 中 | 中 | 中/低 | secondary candidate |
| VehicleRatesSetpoint = thrust+body rates | 是，且直接控制 attitude derivative | rate | 中/高 | 高 | 需新 handover | **primary candidate** |
| thrust+torque | 是 | allocator only | 很高 | 很高 | 低 | rejected default |

## 10. 推荐 Terminal NMPC model boundary

推荐不要直接把 PX4 normalized command 当物理模型输入。

内部 physical model：

```text
p_dot^N = v^N
m v_dot^N = m g e_z^N + R_N^B [0,0,-T]^B + f_dist
q_dot = 0.5 Omega(omega_B) q
```

若 Phase C 证明 PX4 rate loop足够快，可先把：

```text
omega_B ≈ omega_sp
```

作为 qualified approximation；否则加入 identified rate-loop state/lag：

```text
omega_dot = f_rate(omega, omega_sp)
```

对真实 PX4 执行模型，禁止在资格化前预设“body rate完美瞬时跟踪”。A 路线则显式允许唯一 `NOMINAL_IDEAL_RATE` 合成模型，不将该假设写成实验结论；内部状态为 COM 的 `[p_G,v_G,q_NB]`，Hamilton `q_dot=0.5*q_NB⊗[0,omega_sp^B]`，显式 G↔B 变换见离线问题定义。

physical→PX4 adapter：

```text
T [N]
-> eta_T via identified thrust/hover mapping
-> thrust_body = [0,0,-eta_T]
```

该 adapter必须有 saturation、finite check、freshness和 fallback，不允许把 `T/mg` 直接当 normalized throttle而不资格化。

## 11. Candidate NMPC state/input/constraint space

本节保留 Phase A 的 candidate-space 历史分析，不是当前 A 路线的多候选实现。A 的唯一 10D COM 模型、14D 后端控制记忆、stage/terminal 角速度语义、33D 物理参数、19D 节点参数和 acados 配置已经由 [离线问题定义](TERMINAL_NMPC_PROBLEM_FORMULATION.md) 冻结；B 的实际执行模型仍待资格化。

### 11.1 Physical state candidate

```text
x = [p_B^N, v_B^N, q_NB, omega_B^B]
```

如果 rate-loop ideal approximation通过，可把 `omega_B` 作为 measured/algebraic state而不积分；若未通过则纳入 dynamic state。

### 11.2 Exogenous deck trajectory

```text
d(tau) = [p_D^N, v_D^N, R_N^D, omega_D^N, uncertainty]
```

上述含 uncertainty 的在线输入来自独立资格化的 calibrated predictor；A 路线仅使用 [离线问题定义](TERMINAL_NMPC_PROBLEM_FORMULATION.md) 冻结的 EXACT_SYNTHETIC_NODES，不接 Gazebo GT、仿真相位或真实 capture 的未来轨迹。

### 11.3 Control candidate

```text
u = [T, omega_sp^B]
```

### 11.4 Cost output

至少允许 penalize：

```text
contact-reference e_p^D
e_v^D
relative attitude phi
relative angular rate e_omega^D
control effort
control rate/slew
terminal feasibility margin
```

Phase A 不冻结权重。

### 11.5 Constraints

必须能表达：

```text
four-foot footprint
four-foot nonpenetration
contact-point normal/tangential velocity
relative attitude/rate
thrust/rate/slew
approach corridor
prediction uncertainty
solver/control latency
```

旧 4-state Relative MPC 的 `1.5 m/s²` input box不再是 proposed NMPC 的结构约束。

## 12. PX4 mode handover gap

当前 node每周期固定发布 `position=true`。

当前离线 handover 只以 `RuntimeControlOwnershipStateMachine` 为 ownership 状态真源；完整八态、独立 requested/observed/local request-result、显式恢复/退出见 [Runtime Control Ownership Contract](RUNTIME_CONTROL_OWNERSHIP_CONTRACT.md)。不再额外实现本文件早期设想的另一套五态 supervisor。该离线能力不改变当前 node 的 position publishing。

Phase C 必须冻结：

1. switch 前的入口所有权、首命令/旧缓存空窗及顺序；**禁止在 position 模式预发送 rate 命令**，不得将 position heartbeat/prestream 与低层 rate prestream 混淆；
2. first thrust/body-rate command 如何从已验证的旧下游输出和独立同语义姿态 reference 初始化；不是将位置/加速度、测量姿态或默认 hover 数值冒充旧控制参考；
3. position controller integrator/reference离开/重进的处理；
4. OffboardControlMode同一周期只启用一个最高层级 flag；
5. stale NMPC command如何触发 fallback；
6. fallback时如何避免 thrust/rate/position command discontinuity；
7. touchdown hold是否继续 rate mode还是退回其他模式。

Phase A 只选择接口方向；2026-09-18 的单一 ownership 实现仅通过合成输入软件验证。真实切换、旧输出来源、命令采用、时间传输和独立恢复仍未资格化；离线 PASS 不构成运行授权。

## 13. Safety fallback

推荐 future fallback hierarchy：

```text
Terminal NMPC valid + qualified
  -> body-rate mode

NMPC invalid / uncertainty invalid / solver miss before contact
  -> RECOVER
  -> explicit handover to validated TrajectorySetpoint position-mode fallback

hard interface/PX4 failure
  -> existing ABORT / safe behavior
```

禁止：

```text
body-rate command invalid
-> continue publishing last thrust/rate indefinitely
```

command age必须成为 hard gate。

## 14. Ground Truth boundary

NMPC state/interface adapter只能读取 production sources：

```text
ArUco/production deck estimator
PX4 VehicleOdometry/VehicleLocalPosition
calibrated prediction/uncertainty
```

禁止：

```text
simulation GT pose/twist
true deck phase
future simulator trajectory
```

PX4 interface qualification可以使用 GT offline评分，但 GT不能生成 command。

## 15. Phase C 必须识别/资格化的量

在首次 **PX4 active terminal command/interface qualification** 前，B 路线至少必须得到以下量；它们不是 A 路线确定性 synthetic ROS-free NMPC 编码的前置条件：

```text
T -> normalized thrust eta_T mapping
hover thrust estimate + valid range
body-rate command saturation
body-rate slew/command-rate limit
rate-loop step/frequency response or equivalent lag model
command-to-measured-rate latency
thrust command-to-vertical-acceleration response
cross-axis coupling evidence
safe control update period
mode handover transient
recovery authority
```

来源：

```text
PX4 configured parameters
+ current UAV/SITL system identification
+ later HIL/real hardware qualification
```

不得从旧 Relative MPC acceleration limits倒推 body-rate/thrust limits。

## 16. Phase C quantitative acceptance gates

Phase A 不捏造物理 tracking threshold，但冻结以下可客观判定的 interface gates：

```text
NaN/Inf published command                    = 0
wrong OffboardControlMode simultaneous flags = 0
body-rate/thrust sign/frame mismatch         = 0
unexpected Offboard/failsafe transition      = 0
unauthorized NAV_LAND/Disarm                 = 0
command timestamp regression                 = 0
stale command used after hard timeout        = 0
control set violation after adapter clamp    = 0
```

Realtime gate沿长期计划：

```text
NMPC solve P95 <= 0.5 * T_control
NMPC solve P99 <= 0.8 * T_control
hard deadline miss = 0 in qualification matrix
```

物理 rate/thrust tracking gate必须由 Phase C identification data在看 dynamic touchdown结果前预注册；如果不能建立稳定、可复现的 `U_terminal^qual`，body-rate interface保持 `NOT_AUTHORIZED`，改评 VehicleAttitudeSetpoint secondary candidate。

## 17. Future test matrix

### 17.1 ROS-free adapter tests

```text
physical T sign -> PX4 thrust_body z sign
FRD body-rate axis mapping
finite/saturation
rate/thrust slew
mode enum -> exact OffboardControlMode flags
invalid NMPC output -> no low-level setpoint
```

### 17.2 PX4 SITL safe-altitude qualification

顺序必须是：

```text
hover thrust hold
single-axis small body-rate excitation
combined attitude tracking
translation + attitude command
mode handover/recovery
only then contact-free terminal trajectory rehearsal
```

不能跳过 safe-altitude直接上 moving-deck contact。

## 18. Phase A 冻结结论

最终 Terminal NMPC 不再受旧 `TrajectorySetpoint acceleration FF` 架构约束。

推荐：

```text
collective thrust + body rates
```

原因是它在保留 PX4 rate loop/control allocation 的同时，允许 NMPC独立控制 translational thrust magnitude 与 attitude kinematics，能直接表达 contact-point relative pose/twist synchronization。

但 Phase A 只冻结方向：

```text
body-rate NMPC = PRIMARY CANDIDATE, NOT_AUTHORIZED
TrajectorySetpoint = VALIDATED BASELINE/FALLBACK
VehicleAttitudeSetpoint = SECONDARY CANDIDATE
thrust+torque = REJECTED DEFAULT
```

Phase C 完成 thrust/rate mapping、inner-loop identification、handover与 safe-altitude qualification 前，不实现/不运行 dynamic terminal contact。
