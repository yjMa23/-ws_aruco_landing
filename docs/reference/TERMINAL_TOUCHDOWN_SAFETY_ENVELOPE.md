# 终端触地安全包络与资格化契约

## 1. 目的

本文冻结 future Dynamic Landing Window 与 Terminal NMPC 必须共同满足的 terminal safety envelope。

核心原则：

1. 只使用几何、当前已验证生产门限、PX4/无人机控制能力、landing gear/contact model、预注册资格化实验或文献作为数值来源；
2. 不为了跑通 dynamic touchdown 填写新数值；
3. 尚未获得物理资格化证据的量不写 `TBD`，而冻结为 `NOT_AUTHORIZED`；
4. `NOT_AUTHORIZED` 在在线逻辑中的含义是对应 dynamic `COMMIT/contact` 集合为空，即 fail closed；
5. Phase B/C 可按本文规定的证据来源把 `NOT_AUTHORIZED` 升级成 numeric qualified bound，但不能根据 proposed 结果事后挑阈值。

本文不开放 dynamic descent/contact。

## 2. 状态量

使用 `CONTACT_POINT_TERMINAL_DYNAMICS.md` 的定义：

```text
e_p^D      contact-reference relative position
e_v^D      contact-reference relative velocity
phi        UAV-deck SO(3) relative attitude error
e_omega^D  UAV-deck relative angular velocity
h_i        four support-point signed deck-plane gap
v_t,i      support-point tangential relative velocity
v_n,i      support-point normal relative velocity
```

并保留 deck absolute motion：

```text
theta_D     deck tilt from local NED up
a_D / v_D  deck translational motion
omega_D    deck angular velocity
```

## 3. Evidence class

本文所有门限必须属于以下一种来源：

```text
GEO   = physical/simulation geometry, landing gear, deck footprint
PX4   = PX4 interface/parameter/control architecture
AIR   = UAV identified/qualified control capability
SIMQ  = pre-registered SITL/HIL qualification evidence
LIT   = literature bound with explicit applicability argument
LEG   = already-frozen legacy production safety gate
```

`LEG` 可以作为“不允许变宽”的初始上限，但不能被描述成已经证明了新的 contact-point 物理安全性。

## 4. Phase A 冻结的几何 hard constraints

### 4.1 Deck footprint containment — `GEO`

Marine platform：

```text
|x_D| <= 1.2 m
|y_D| <= 1.2 m
```

四个 UAV support point 的 deck-frame tangential projection必须全部位于该 polygon 内：

```text
(x_i^D, y_i^D) in P_deck, i=0..3
```

这是一条 exact geometry constraint，不允许用单一 center-distance 阈值替代。

### 4.2 Pre-contact non-penetration — `GEO`

对所有 `t < t_touch`：

```text
h_i(t) >= 0, i=0..3
```

理想 first contact：

```text
min_i h_i(t_touch) = 0
```

当前 TouchdownDetector 的：

```text
terminal_contact_max_geometry_gap_m = 0.03 m
```

只作为“接触附近/候选证据”上限，不是允许 3 cm 物理 penetration 的定义。因此：

```text
0 <= min_i h_i <= 0.03 m
```

可以作为进入 contact-candidate neighborhood 的 legacy geometry band；`h_i<0` 仍属于 physical penetration violation。

### 4.3 Landing gear geometry — `GEO`

冻结四支持点：

```text
[-0.125, -0.132, 0.227]
[+0.125, -0.132, 0.227]
[-0.125, +0.132, 0.227]
[+0.125, +0.132, 0.227] m in body FRD
```

更换机架、起落架、碰撞模型或真实机后，该组数值必须重新从 CAD/测量/URDF/SDF 冻结；禁止继续沿用 X500 数值。

## 5. Phase A 冻结的 legacy terminal eligibility ceilings

以下数值是已有 production safety/readiness 证据，可作为新 proposed 方法在资格化完成前**不能放宽的 ceiling**。

### 5.1 Tangential contact/reference error — `LEG + SIMQ`

现有 Reactive Landing Window：

```text
horizontal error enter <= 0.15 m
horizontal error exit  <= 0.25 m
```

Phase A 对 proposed 方法冻结：

```text
commit eligibility ceiling: ||e_p,xy^D||_2 <= 0.15 m
```

同时仍必须满足四足 footprint containment。

解释：`0.15 m` 是已有 readiness qualification，不是 deck edge geometry；后续可以通过更严格的 contact-point 资格化变小，不能仅为提高成功率变大。

### 5.2 Tangential relative velocity — `LEG + SIMQ`

已有：

```text
Landing Window enter relative horizontal speed <= 0.15 m/s
TouchdownDetector max relative horizontal speed <= 0.15 m/s
```

Phase A 初始 commit ceiling：

```text
||e_v,xy^D||_2 <= 0.15 m/s
```

真正 contact gate 以后必须升级为四 support-point `v_t,i` 约束；在未资格化前，不允许用中心速度通过而忽略某个 foot 的 `omega×r` tangential speed。

### 5.3 Normal relative velocity — `LEG + SIMQ`

已有两级：

```text
TouchdownDetector.max_relative_vertical_speed_mps = 0.12 m/s
terminal_contact_max_vertical_speed_mps            = 0.05 m/s
final_descent.contact_rate_mps                      = 0.03 m/s
```

Phase A 冻结语义：

```text
terminal approach eligibility:
  |e_v,z^D| <= 0.12 m/s

near-contact / contact-stall qualification ceiling:
  |e_v,z^D| <= 0.05 m/s

nominal legacy contact reference rate:
  0.03 m/s
```

这三者用途不同，禁止把 `0.12 m/s` 与 `0.03 m/s` 写成同一个 threshold。

最终 proposed contact 还必须约束：

```text
max_i |v_n,i| <= v_n,qualified
```

Phase A 不把中心 `0.05 m/s` 自动等同成 `v_n,qualified`；在 Phase C support-point qualification 前该 foot-level bound 状态为 `NOT_AUTHORIZED`。

## 6. Deck tilt envelope

### 6.1 Current production gate — `LEG + SIMQ`

已有 Reactive Window：

```text
enter deck tilt <= 5 deg
exit deck tilt  <= 8 deg
```

existing Predictive Window 也把 physical future tilt safety threshold 固定为 `5 deg`。

所以 proposed dynamic window 在没有新证据前：

```text
selected t_touch must satisfy predicted/robust deck tilt <= 5 deg
```

不允许为了扩大 landing opportunity 改成 8°；`8°` 是 exit hysteresis，不是 touchdown target。

### 6.2 Relative UAV-deck attitude is a different quantity

现有 terminal attitude safety monitor：

```text
absolute UAV roll/pitch trigger = 6 deg
clear                           = 4 deg
absolute body XY angular-rate trigger = 45 deg/s
```

源码实际输入是 PX4 UAV absolute roll/pitch 和 body angular rate，不是 UAV–deck relative error。

因此：

```text
relative roll/pitch/yaw contact bound = NOT_AUTHORIZED
```

`6 deg` 只能作为“新资格化不能无理由比现有 absolute recovery monitor 更宽”的 legacy ceiling，不能直接改名成 relative attitude threshold。

Phase C 必须从：

```text
landing gear geometry/contact load distribution
+ UAV attitude/rate tracking capability
+ dynamic deck SITL/HIL qualification
+ literature if needed
```

得到 `E_R,qualified`。在其提交前 dynamic contact set为空。

## 7. Relative angular-rate and deck angular-rate envelope

当前：

- deck future angular velocity trusted horizon只有 `0.20 s`；
- existing Predictive Window direct future angular-speed gate disabled；
- terminal `45 deg/s` 是 UAV absolute body-rate recovery trigger，不是 contact relative-rate proof。

所以 Phase A 冻结：

```text
UAV-deck relative angular-rate contact bound = NOT_AUTHORIZED
deck angular-rate touchdown bound            = NOT_AUTHORIZED
```

Phase B 必须先校准 deck angular-rate prediction；Phase C 必须资格化 UAV attitude/rate synchronization。二者都通过前 Dynamic Landing Window 不允许输出 production `COMMIT`。

## 8. Approach geometry

一个 future touchdown candidate 至少必须存在连续 approach trajectory，使：

```text
for t in [t0, t_touch):
  all support points inside allowed approach/footprint region
  h_i(t) >= 0
  state/prediction valid
  control inside qualified capability set

at t_touch:
  footprint contained
  min_i h_i in [0, 0.03] m candidate neighborhood
  contact/reference horizontal error <= 0.15 m ceiling
  relative tangential speed <= 0.15 m/s ceiling
  relative normal speed <= 0.12 m/s approach ceiling
  deck tilt <= 5 deg
  relative attitude/rate qualified constraints satisfied
```

“从高处直接跳到 terminal set”不构成 feasible touchdown opportunity。

## 9. Actuator/control constraints

### 9.1 Existing TrajectorySetpoint baseline — `LEG + PX4`

现有 Relative MPC 的 frozen horizontal contract：

```text
maximum_uav_speed_mps               = 2.0
maximum_acceleration_mps2           = 1.5
maximum_acceleration_increment_mps2 = 0.25 per 0.05 s cycle
```

terminal stabilization 也保持：

```text
total horizontal acceleration limit = 1.50 m/s^2
```

这些只能约束 BL1/BL2/legacy fallback，不要求 proposed Terminal NMPC 继续使用相同 acceleration-input architecture。

### 9.2 Proposed body-rate/thrust candidate — `PX4 + AIR`

对于推荐的：

```text
u = [collective thrust, body-rate_x, body-rate_y, body-rate_z]
```

Phase A 不 invent：

```text
thrust min/max
body-rate min/max
body-rate slew
collective thrust slew
inner rate-loop lag
motor/actuator lag
```

其 qualified control set 定义为：

```text
U_terminal^qual = EMPTY   # Phase A
```

在线语义：

```text
U_terminal^qual is EMPTY
=> dynamic terminal COMMIT/contact is NOT_AUTHORIZED
```

Phase C 必须从 PX4 configured bounds + current UAV/SITL/HIL system identification 得到非空集合并提交。该做法是明确的 fail-closed 状态，不是未定义 `TBD`。

## 10. Contact / penetration constraints

Phase A 冻结以下 failure：

```text
pre-contact h_i < 0                         = PENETRATION_VIOLATION
footprint leaves deck polygon               = FOOTPRINT_VIOLATION
nonfinite contact geometry                  = GEOMETRY_INVALID
support-point normal/tangential speed invalid= CONTACT_TWIST_INVALID
```

触地后由于物理仿真接触求解器可能出现微小数值压入，evaluator tolerance 必须：

1. 从 simulator contact model/step size 资格化；
2. 在看 proposed result 前预注册；
3. 与物理 `h_i>=0` 定义分开记录；
4. 不得用大 tolerance 隐藏穿透。

Phase A 不新增该 tolerance。

## 11. Safety envelope registry

| Quantity | Phase A bound/status | Source | Production meaning |
| --- | --- | --- | --- |
| deck footprint | `|x|,|y|<=1.2 m` | GEO | hard |
| X500 support geometry | four frozen points | GEO | hard for current simulated vehicle |
| pre-contact gap | `h_i>=0` | GEO | hard |
| contact-neighborhood gap | `0<=min h_i<=0.03 m` | LEG/GEO | candidate evidence |
| contact-reference horizontal error | `<=0.15 m` | LEG/SIMQ | commit ceiling |
| contact-reference tangential speed | `<=0.15 m/s` | LEG/SIMQ | commit ceiling |
| approach normal relative speed | `<=0.12 m/s` | LEG/SIMQ | eligibility ceiling |
| near-contact relative speed | `<=0.05 m/s` | LEG/SIMQ | contact-stall ceiling |
| legacy commanded contact descent rate | `0.03 m/s` | LEG | baseline reference only |
| deck tilt | `<=5 deg` at touchdown opportunity | LEG/SIMQ | physical opportunity ceiling |
| relative roll/pitch/yaw | `NOT_AUTHORIZED` | GEO/AIR/SIMQ required | dynamic contact closed |
| relative angular rate | `NOT_AUTHORIZED` | AIR/SIMQ required | dynamic contact closed |
| deck angular-rate bound | `NOT_AUTHORIZED` | prediction calibration + AIR/SIMQ | dynamic contact closed |
| proposed thrust/rate set | `EMPTY / NOT_AUTHORIZED` | PX4/AIR required | dynamic NMPC contact closed |
| BL1/BL2 horizontal accel | `1.5 m/s^2`, increment `0.25 m/s^2/50ms` | LEG | baseline only |

该 registry 不含任何 `TBD`；尚未资格化的量具有明确 fail-closed 状态。

## 12. Uncertainty interaction

Dynamic Landing Window 不得只检查 mean trajectory。对任意 safety quantity `g(x,d)`，必须使用 Phase B 提供的 uncertainty set/coverage contract。

在 robust-set 语义下：

```text
max_{delta in E(tau)} g(mu(tau), delta) <= 0
```

才算 future constraint safe。

如果 Phase B 最终选择 calibrated chance/quantile 语义，必须把：

```text
coverage level
calibration dataset
miscoverage definition
tail-event count
```

写入 decision provenance；不能把现有 covariance 直接当 probability。

## 13. Failure / fallback semantics

以下任一情况禁止 `COMMIT`：

```text
relative attitude/rate bound NOT_AUTHORIZED
U_terminal^qual EMPTY
prediction channel required by safety constraint not calibrated
prediction stale/invalid/nonfinite
trusted horizon shorter than required t_touch
control reachability unknown/infeasible
footprint violation
pre-contact penetration
future uncertainty set intersects unsafe region
PX4 mode/interface not qualified
```

若尚未 commit：输出 `WAIT`。

若已经 commit 且 recovery envelope仍可达：输出 `RECOVER`。

若 recovery source/command也失效或出现 hard safety violation：输出 `ABORT` 并进入既有安全 fallback；不得继续尝试 contact。

## 14. Phase B/C 资格化要求

### Phase B 必须提供

- deck position/orientation prediction residual by horizon；
- deck linear/angular velocity prediction residual by horizon；
- calibrated uncertainty set/coverage；
- stale/invalid/tail-event semantics；
- contact-point propagation所需 correlation/combined bound，或证明保守分解可用。

### Phase C 必须提供

- `U_terminal^qual`；
- UAV rate-loop/thrust response model；
- relative attitude contact bound；
- relative angular-rate contact bound；
- deck angular-rate可跟随上限；
- support-point `v_n/v_t` qualified contact bounds；
- control frequency/latency bounds；
- recovery authority。

这些量必须先在 safe altitude / offline contact model qualification 中冻结，再允许任何 dynamic contact smoke。

## 15. Acceptance criteria

Phase A 文档一致性门：

```text
no threshold without evidence class
no `TBD` in safety registry
all unqualified terminal quantities explicitly fail closed
no Ground Truth online source
no dynamic contact authorization
```

未来 promotion 的最小安全门：

```text
hard penetration violation = 0
footprint violation = 0
false-safe dynamic-window violation = 0
nonfinite command = 0
PX4 mode mismatch = 0
solver-invalid command publication = 0
NAV_LAND unauthorized trigger = 0
automatic Disarm unauthorized trigger = 0
```

任何一个非零都禁止扩大实验矩阵。

## 16. Phase A 冻结结论

Phase A 已把 terminal safety 问题分成：

1. exact geometry hard constraints；
2. 已验证 legacy eligibility ceiling；
3. 必须在 Phase B/C 资格化后才能变成非空的 proposed capability/contact set。

这允许后续重新设计 NMPC，同时防止用“先跑通再调阈值”的方式绕过未知的动态接触能力。
