# 接触点相对状态与终端动力学定义

## 1. 目的与范围

本文冻结 proposed terminal controller 之前必须统一的接触点几何、坐标、时间、相对状态和刚体运动学。

本文不实现 NMPC，不改变现有 controller，也不授权 dynamic descent/contact。后续 Terminal NMPC 的内部状态、离散化和 solver 可以重新设计，但必须与本文的物理接触输出语义一致。

### 1.1 Assumptions

- UAV 与 landing deck 在 terminal approach 内分别按刚体处理；起落架弹性、轮胎/滑橇柔性与接触冲量不进入 pre-contact kinematics。
- 当前几何数值仅对 PX4 X500 仿真机体与当前 2.4 m × 2.4 m Marine platform 有效；换真实机/起落架后必须重新冻结几何。
- `D` 原点为 landing platform top-surface center，甲板局部接触面在 Phase A 先按平面处理；局部非平面/柔性需要独立模型扩展。
- 所有构造相对状态的 pose/twist 必须属于同一物理时刻或具有明确、已资格化的时间对齐语义。
- 视觉/预测 uncertainty 不在本文中“吸收进几何公式”；其传播与安全消费由 uncertainty/window contract 单独定义。
- Ground Truth 仅可用于离线验证上述公式，不属于 online relative-state input。

## 2. 坐标系与旋转记号

统一使用：

- `N`：PX4 `local_ned`，`x=north, y=east, z=down`；
- `B`：UAV `base_link_frd`，`x=forward, y=right, z=down`；
- `D`：`deck_landing_up`，`x=deck forward, y=deck left, z=deck up`；
- `C_U`：UAV 虚拟接触参考点；
- `C_D`：甲板目标 touchdown reference；
- `C_{U,i}`：第 `i` 个起落架/滑橇支持点，当前 X500 `i=0..3`。

定义 `R_A^B` 为“把 frame `B` 中的向量分量旋转到 frame `A`”。因此：

```text
v^A = R_A^B v^B
R_B^A = (R_A^B)^T
```

现有视觉链仍遵守：

```text
T_N_D = T_N_B T_B_C T_C_M T_M_D
```

其中 deck pose 表示 `D -> N`。

### 2.1 FRD 与 deck-up 的必要 180° 基准

`B` 是 FRD，而 `D` 是 forward-left-up。即使 UAV 与甲板“姿态完全同步”，二者坐标轴也不是单位旋转。

若 UAV forward 与 deck forward 对齐、UAV 保持正常起落姿态，则理想相对旋转为：

```text
R_D^{B,*} = diag(1, -1, -1) = Rot_x(pi)
```

后续相对姿态误差必须先除掉这个固定轴约定，禁止直接把 `R_D^B ≈ I` 当成“姿态同步”。

若最终允许 touchdown yaw offset `psi*`，则目标可以扩展为：

```text
R_D^{B,*}(psi*) = Rot_z^D(psi*) Rot_x(pi)
```

Phase A 默认论文目标为 `psi*=0`；改变 touchdown yaw 需要独立几何资格化。

## 3. 已冻结 X500 接触几何

当前生产/诊断代码中的四个 X500 滑橇支持点来自 PX4 `x500_base` 模型，单位 `m`，frame `B=FRD`：

```text
r_B0^B = [-0.125, -0.132, 0.227]
r_B1^B = [ 0.125, -0.132, 0.227]
r_B2^B = [-0.125,  0.132, 0.227]
r_B3^B = [ 0.125,  0.132, 0.227]
```

四点几何中心：

```text
r_Bc^B = [0, 0, 0.227]
```

水平支持包络：

```text
half-length x = 0.125 m
half-width  y = 0.132 m
corner radius = sqrt(0.125^2 + 0.132^2) ≈ 0.1818 m
```

当前 Marine WAM-V landing platform：

```text
size = 2.4 m × 2.4 m
D origin = platform top-surface center
D z = upward normal
```

因此 Phase A 默认：

```text
r_Dc^D = [0, 0, 0]
```

即把 deck center 作为 nominal touchdown reference。以后若需要偏置 touchdown point，只允许通过显式 `r_Dc^D` 参数改变，不能改写 deck frame 原点语义。

## 4. 虚拟 contact-reference position

UAV 虚拟接触参考点：

```text
p_CU^N = p_B^N + R_N^B r_Bc^B
```

甲板 touchdown reference：

```text
p_CD^N = p_D^N + R_N^D r_Dc^D
```

定义 terminal contact-reference relative position：

```text
e_p^D = R_D^N (p_CU^N - p_CD^N)
```

其中：

```text
e_p,x^D, e_p,y^D = tangential touchdown-reference error
e_p,z^D           = normal-direction contact-reference gap
```

因为 `D z` 向上，UAV 在甲板上方时 `e_p,z^D > 0`。

该 `e_p` 用于 terminal tracking/reference，不替代四个真实支持点的 clearance constraint。

## 5. 刚体 contact-reference velocity

任何刚体上固定点 `C` 的惯性系速度满足：

```text
v_C^N = v_O^N + omega^N × r_OC^N
```

所以 UAV contact-reference：

```text
v_CU^N
= v_B^N
+ omega_B^N × (R_N^B r_Bc^B)
```

其中：

```text
omega_B^N = R_N^B omega_B^B
```

甲板 touchdown reference：

```text
v_CD^N
= v_D^N
+ omega_D^N × (R_N^D r_Dc^D)
```

contact-reference relative inertial velocity expressed in deck frame：

```text
e_v^D = R_D^N (v_CU^N - v_CD^N)
```

分解：

```text
v_t^D = [e_v,x^D, e_v,y^D]
v_n   = e_v,z^D
```

因为 `D` 本身在旋转，必须区分 `e_v^D` 与 deck-frame coordinate derivative：

```text
d/dt e_p^D
= e_v^D - omega_D^D × e_p^D

omega_D^D = R_D^N omega_D^N
```

因此 future NMPC 若直接把 `dot(e_p)=e_v` 用在旋转甲板上，会漏掉 rotating-frame transport term。本文 12D terminal state 中的 `e_v^D` 固定表示相对惯性速度，而不是 `e_p^D` 的简单时间导数。

只用 `v_B-v_D` 而忽略 `omega×r`，或在 deck frame dynamics 中忽略上述 transport term，在终端阶段都不再被认为是完整模型。

## 6. 四支持点位置与非穿透

每个 UAV 支持点：

```text
p_Ui^N = p_B^N + R_N^B r_Bi^B
```

甲板 upward normal：

```text
n_D^N = R_N^D [0,0,1]^T
```

第 `i` 个支持点相对甲板平面的 signed gap：

```text
h_i = (n_D^N)^T (p_Ui^N - p_D^N)
```

与 deck frame 表达等价：

```text
h_i = e_z^T R_D^N (p_Ui^N - p_D^N)
```

Phase A 冻结的理论 hard non-penetration constraint：

```text
h_i >= 0,  i=0..3, before planned first contact
```

`h_i=0` 表示理想几何接触。仿真 contact solver 的数值压入不得反向修改该物理定义；若以后 evaluator 需要数值 tolerance，必须独立记录为 simulator/evaluator tolerance，不能改写 `h_i>=0` 的物理语义。

## 7. 甲板上的瞬时对应点

对每个 UAV 支持点，在 touchdown 前定义其对 deck plane 的法向投影：

```text
rho_i^D = R_D^N (p_Ui^N - p_D^N)
bar_r_Di^D = [rho_i,x^D, rho_i,y^D, 0]^T
p_Di^N = p_D^N + R_N^D bar_r_Di^D
```

这表示当前瞬间位于 UAV support point 正下方/正上方的 deck material point。`bar_r_Di^D` 会随 UAV 相对运动变化，所以这里不是跨时间跟踪同一个 deck material particle；只使用该瞬时空间位置处的刚体速度场。

其瞬时刚体速度为：

```text
v_Di^N = v_D^N + omega_D^N × (R_N^D bar_r_Di^D)
```

UAV 第 `i` 个支持点速度：

```text
v_Ui^N
= v_B^N
+ omega_B^N × (R_N^B r_Bi^B)
```

support-point relative velocity：

```text
v_rel,i^D = R_D^N (v_Ui^N - v_Di^N)
```

进一步定义：

```text
v_n,i = e_z^T v_rel,i^D
v_t,i = [e_x^T; e_y^T] v_rel,i^D
```

真正 touchdown safety 必须最终约束 support-point `v_n,i/v_t,i`，不能只约束机体中心速度。

### 7.1 与当前 `DeckPlaneGeometry` 的差异

当前 `deck_plane_geometry.cpp` 已正确包含 UAV 与 deck 的 `omega×r` 项，但 deck lever arm 使用：

```text
deck_arm = p_Ui - p_D
```

即把刚体速度场扩展到 UAV support point 的当前三维位置。本文对 pre-contact 情况改为严格 deck-plane material-point projection `p_Di`。

当 `h_i=0` 时二者相同；当 `h_i>0` 时，使用 off-plane UAV point 延拓 deck velocity field 与严格 plane projection 的结果相差：

```text
Delta v = omega_D × (h_i n_D)
```

因此 Phase C 若建立 terminal helper，必须针对这个差异增加解析单元测试；不能不加说明地复制现有 shadow diagnostic 公式。

## 8. Footprint containment

Marine landing platform 在 `D` 中的 top-surface polygon：

```text
P_deck = {(x,y): |x| <= 1.2, |y| <= 1.2}
```

四个 support point 的 deck-frame tangential projection必须满足：

```text
[x_i^D, y_i^D] in P_deck, i=0..3
```

这是比“center error < 某标量”更直接的几何约束，并自动考虑：

- UAV yaw；
- UAV roll/pitch 对 footprint projection 的影响；
- landing gear 尺寸；
- touchdown reference offset。

当前 `0.15 m` horizontal Landing Window threshold 保留为 baseline readiness threshold，不再被解释为甲板边缘几何本身。

## 9. 相对姿态

当前相对旋转：

```text
R_D^B = R_D^N R_N^B
```

目标相对旋转：

```text
R_D^{B,*} = Rot_x(pi)      # psi*=0
```

定义 SO(3) error：

```text
R_err = R_D^B (R_D^{B,*})^T
phi = Log(R_err) in R^3
```

`phi=0` 表示 UAV landing gear plane 与 deck plane 完整姿态同步，而不是 `R_D^B=I`。

论文至少报告：

```text
relative roll error
relative pitch error
relative yaw error
geodesic attitude error ||phi||
```

对于安全约束，可以分别限制 roll/pitch/yaw，不能只报告 deck absolute tilt。

## 10. 相对角速度

若 UAV angular rate 来自 PX4 `VehicleOdometry.angular_velocity` 的 `B=FRD` 表达：

```text
omega_B^N = R_N^B omega_B^B
```

若 deck angular rate 已在 `N` 表达，则：

```text
e_omega^D
= R_D^N (omega_B^N - omega_D^N)
```

如果 deck predictor 后续改为在 `D` 表达 angular rate，必须先显式变换到统一 frame，禁止逐分量直接相减。

## 11. 冻结 terminal error state

Phase A 冻结的 controller-independent terminal error output 为：

```text
x_rel,c = [
  e_p^D(3),
  e_v^D(3),
  phi(3),
  e_omega^D(3)
] in R^12
```

这 12 维不是强制 NMPC 内部只能使用 12 维状态。

后续非线性预测模型更自然的 physical state candidate 是：

```text
x_B = [p_B^N(3), v_B^N(3), q_NB(4), omega_B^B(3)]
```

并把 deck predicted pose/twist 作为 time-varying exogenous trajectory。是否把 motor/thrust state、body-rate-loop state、disturbance state 加入 NMPC，留给 Phase C 的 interface identification；不得为了兼容旧 4-state Relative MPC 删除必要状态。

## 12. 时间语义

所有构造 contact-relative state 的量必须属于同一个物理时刻 `t_s`。

优先语义：

```text
t_s = accepted visual image sample time
```

当前工程已经对 image-time UAV pose 做 history interpolation，并用相同 sample 构造 deck 6DoF observation。

Phase C 前必须补齐的 timing gap：

| 量 | 当前在线可用 | 终端要求 |
| --- | --- | --- |
| UAV pose | image-time history 可用 | 使用 `t_s` |
| deck pose | image-time visual estimate | 使用 `t_s` |
| UAV linear velocity | PX4 online 可用 | 必须明确 latest-prior/interpolated `t_s` 语义 |
| UAV angular velocity | PX4 online 可用 | 当前 terminal geometry 使用 current sample；需冻结 `t_s` 对齐策略 |
| deck linear velocity | estimator online 可用 | 必须属于 `t_s`/prediction origin |
| deck angular velocity | 6DoF estimator online 可用 | 必须属于 `t_s`/prediction origin，并有 freshness/validity |

禁止把 image-time pose 与 control-loop current-time twist 无声明混合后称为严格 contact twist。

预测时：

```text
tau = 0 at prediction origin t0
physical time = t0 + tau
```

`prediction publish time`、`last accepted observation time` 和 `control evaluation time` 必须分开记录。

## 13. 单位

统一 SI：

```text
position/gap          m
linear velocity       m/s
angular error         rad internally; deg only report/config UI
angular velocity      rad/s
acceleration          m/s^2
thrust physical model N; PX4 normalized command另行定义
time                  s
```

## 14. Online source contract

Phase A 审计得到当前 production package 可用来源：

```text
/aruco/pose, /aruco/visible, /aruco/id
/fmu/out/vehicle_odometry
/fmu/out/vehicle_local_position
/fmu/out/vehicle_land_detected
deck GNSS fix/velocity only for coarse rendezvous/recovery
DeckMotionEstimator / TargetStateEstimator outputs
```

禁止来源：

```text
/simulation/deck/ground_truth
/simulation/uav/ground_truth*
MotionProfile future phase
offline evaluator labels
```

`src/aruco_precision_landing_cpp/src|include|config` 的 Phase A grep 审计未发现上述 Ground Truth topic/control dependency。

## 15. Contact-state invalid/failure semantics

任一条件均不能生成“默认安全”的 terminal state：

```text
non-finite pose/twist
invalid quaternion
frame mismatch
sample time regression
time alignment outside qualified bound
visual stale/invalid
UAV pose/twist stale
DeckMotionEstimator invalid/stale
contact geometry invalid
unqualified deck/UAV angular rate source
```

结果必须为：

```text
CONTACT_STATE_INVALID
```

Dynamic Landing Window 对该结果必须 fail closed；NMPC 以后只能走明确 fallback/recover，不能使用最后一次 contact state 无限 hold。

## 16. Future implementation landing points

本文不要求现在编码。Phase C 若实现，应优先形成 ROS-free core，例如：

```text
contact_relative_state.hpp/.cpp
terminal_contact_geometry.hpp/.cpp
```

然后由 `Px4ArucoLandingNode` 只负责数据适配/时间对齐。

不得在 node 内复制另一套不同 frame/sign 的公式。

## 17. 必须具备的解析测试

实现前先按本文建立测试规范：

1. `FRD ↔ deck-up`：理想 landing attitude 必须得到 `phi≈0`；把 `R_D^B=I` 输入必须不能误判为同步。
2. 四支持点平均值严格为 `[0,0,0.227] m`。
3. level static deck：四 `h_i` 相等。
4. pure UAV translation：contact velocity 等于 body translation。
5. pure UAV angular rate：验证 `omega_B×r_Bi`。
6. pure deck translation：验证相对速度符号。
7. pure deck rotation：验证 `omega_D×r_Di`。
8. pre-contact projection：验证当前 diagnostic lever arm 与 material-point lever arm 的解析差值 `omega_D×(h_i n_D)`。
9. deck footprint rotation/yaw：四足 containment 随姿态正确变化。
10. quaternion sign `q`/`-q` 不改变结果。
11. invalid/nonfinite/time regression 必须 fail closed。

纯解析 double-precision test 的目标：

```text
position/velocity equation absolute error <= 1e-9
rotation orthogonality/round-trip error    <= 1e-10
ideal relative attitude geodesic error     <= 1e-10 rad
finite/failure classification              = exact
```

这些是数值实现一致性门，不是物理 sensor accuracy 门。

## 18. Phase A 冻结结论

冻结：

- terminal tracking 以 contact-reference `C_U/C_D` 为中心，不再只用 body/deck center；
- safety 以四个真实 support point 为最终几何约束；
- translational contact velocity必须包含 UAV/deck `omega×r`；
- FRD 与 deck-up 的 180° fixed attitude convention 必须显式处理；
- terminal controller-independent error state 为 12D contact pose/twist error；
- 所有 pose/twist 必须有统一时间语义；
- Ground Truth 不进入 online contact state。

未授权：

- Terminal NMPC implementation；
- dynamic descent/contact；
- 用现有 center-only velocity 替代 contact-point velocity；
- 把现有 absolute UAV attitude monitor 伪装成 UAV–deck relative attitude constraint。
