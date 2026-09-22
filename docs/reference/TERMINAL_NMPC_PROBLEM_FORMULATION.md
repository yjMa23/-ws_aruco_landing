# Contact-Point Impact-Aware Terminal NMPC：名义离线问题定义

日期：2026-09-18。本文是本轮新模型编码前冻结的唯一确定性问题定义。实现准入结果见 [readiness](../results/TERMINAL_NMPC_IMPLEMENTATION_READINESS.md)，构建见 [offline build](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。本轮实现数学依赖，不生成/运行 landing controller 或 landing 闭环。

## 1. 三条独立资格路线

**A：NOMINAL/OFFLINE** 只接受已知合成甲板节点。允许用明确的 `NOMINAL_IDEAL_RATE`、`SYNTHETIC_DEVELOPMENT` 参数研究数值 OCP。**B：PX4 ACTIVE** 仍需真实 ownership、执行映射/动态、时间/恢复资格化。**C：CONTACT DECISION** 仍需 calibrated uncertainty、execution residual、contact/capture 与 window 证据。A 不以 B/C 全部完成为编码前置，也不改变 B/C 的未通过结论。

真实 `U_terminal^qual=EMPTY`；`TERMINAL_PX4_INTERFACE_NOT_QUALIFIED`、`RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED`、`DYNAMIC_DESCENT_CONTACT_NOT_AUTHORIZED` 始终保留。下文所有非几何数字均是开发算例，不能写进飞行安全包络。

参考树首轮正式报告（来源提交 `684c69f8f2b9af6666c47af8d2ce8c69c6b80023`）仍为 10/10 `NOT_CALIBRATED`、全部 trusted horizon=0 s；本轮只读报告，不重跑、不读取其正式评估样本调参。

## 2. 坐标、状态和控制

`N=local_ned`，`B=body_frd`，`D=deck_landing_up`；`R_AB` 将 B 分量转到 A。位置 m，速度 m/s，角/角速度 rad/rad/s，时间 s，质量 kg，惯量 kg m²，推力 N。

唯一物理状态与控制：

```text
x[0:3]   = p_G^N                 质心惯性位置
x[3:6]   = v_G^N                 质心惯性速度
x[6:10]  = q_NB = [w,x,y,z]      Hamilton，主动 B→N
u[0]     = T                    physical collective thrust，N
u[1:4]   = omega_sp^B            FRD body rate，rad/s
```

只有本模型显式采用 `NOMINAL_IDEAL_RATE` 时，预测角速度才等于 omega_sp。这是名义 pre-contact 假设，不是 PX4 瞬时完美跟踪的证据。没有 motor/lag/disturbance state；惯量仅用于瞬时冲击代理，不伪装成已辨识 rate dynamics。

12D `[e_p,e_v,phi,e_omega]` 是**接触误差输出**，不是内部 10D 状态。

后端使用控制历史记忆：

```text
z = [x(10), a(4)] in R14
a_k = u_(k-1), a_0 = previous_control
a_(k+1) = u_k
```

a 是离散控制记忆，不是独立角速度动态状态。stage k 的 contact twist 使用 u_k（区间右侧值）；terminal 节点使用 a_N=u_(N-1)（最后控制区间的左极限）。不存在 u_N；terminal 函数对额外 u 参数的导数必须为零。

## 3. 连续与唯一离散模型

```text
p_dot = v
v_dot = g [0,0,1] + R_NB(q) [0,0,-T]/m
q_dot = 0.5 * q ⊗ [0,omega_sp^B]
```

Hamilton 乘法 `[s1,v1]⊗[s2,v2]=[s1*s2-v1·v2, s1*v2+s2*v1+v1×v2]`。body-rate 在右侧相乘；不能误用惯性角速度左乘。

开发固定 `h=0.05 s,N=20,H=1.0 s`。唯一离散映射是 classical RK4：k1=f(x,u)，k2=f(x+h k1/2,u)，k3=f(x+h k2/2,u)，k4=f(x+h k3,u)；x_bar=x+h(k1+2k2+2k3+k4)/6，最后只把 q_bar 除以其范数。z_next=[F(x,u),u]。测试中的 h/2、h/4 仅检验同一 RK4 家族的收敛，OCP 不切换积分器。

R 使用 q/||q||，q_dot 使用原四元数；这是单位球邻域的明确可微延拓。每步最终归一化，不做不连续 q.w>=0 的状态翻转。q/-q 的位置/姿态物理输出等价，q_dot/F 的四元数分量相应变号，不能逐分量错误要求相等。

## 4. G↔B 与组合机型证据

定义 `r_BG^B` 为 body origin B 指向 COM G 的固定向量：

```text
p_B = p_G - R_NB r_BG
v_B = v_G - R_NB (omega_sp × r_BG)
p_CU = p_G + R_NB (r_Bc-r_BG)
v_CU = v_G + R_NB (omega_sp × (r_Bc-r_BG))
```

只有经过上述变换才可调用 ContactRelativeState 的 body-origin 输入。即使位置 offset 很小，速度的 omega×r 也不能省略。

本轮只读检查当前组合 SDF 的 include、link inertial pose、质量/惯量和参考点，并把实际位置/哈希列入结果；不调用 Gazebo，也不由单 link 质量猜整个相机/机架组合质量。完整组合模型若未完成 frame 解析与惯量合成，明确保持 **COMPOSITE_VEHICLE_DYNAMICS_NOT_QUALIFIED**。

开发配置采用 m=1.5、g=9.81、I_G^B=diag(0.025,0.030,0.045)、r_BG=[0.02,-0.01,0.03]、恢复系数 e=0.15；全部为 `SYNTHETIC_DEVELOPMENT`，非零 offset 也是人为构造而非实测。接触几何复用已冻结的 X500 四支持点和 2.4×2.4 m 矩形甲板，不修改原工厂/基线。

## 5. 数值参数布局（固定 33D）

```text
p[0]      m
p[1]      g
p[2:8]    Ixx,Iyy,Izz,Ixy,Ixz,Iyz，均在 G、B 轴表达
p[8:11]   r_BG^B
p[11:14]  r_Bc^B
p[14:17]  r_Dc^D
p[17:29]  四个 r_Bi^B，逐点 xyz
p[29:31]  deck half-length x、half-width y
p[31]     restitution e
p[32]     smooth positive-part epsilon，m/s
```

参数入口必须先验证来源标签非空且 evidence=`SYNTHETIC_DEVELOPMENT`、有限值、正 m/g、正定对称 I、0≤e≤1、epsilon>0、矩形/等高/不重复/非共线支持几何。极端不适定值和溢出不能返回有效结果。检查在数值优化表达式外完成。

## 6. 预测甲板输入与时间（每节点 19D）

```text
d[0:3]    p_D^N
d[3:6]    v_D^N
d[6:10]   q_ND (Hamilton wxyz，D→N)
d[10:13]  omega_D^D
 d[13:16] desired contact e_p^D
 d[16:19] desired contact e_v^D
```

传给旧接触核心前显式 `omega_D^N=R_ND omega_D^D`。核心的角速度字段不是 D 分量。

唯一第一版预测采样合同为 **EXACT_SYNTHETIC_NODES**：调用者用已知解析/人工一致轨迹在 `t_k=t0+k h,k=0..N` 直接求值。**本版本不做平移插值，也不做旋转 SLERP/外推**；给稀疏 knots 不会偷偷补齐。这一选择避免把独立插值姿态和 twist 拼成不一致刚体轨迹。N+1 个完整节点和严格网格（1e-10 s 数值容差）不足即拒绝；不复用最后节点补未来。下一轮无需另选插值策略，沿用 exact-node API。

请求带 known_synthetic=true、非空 provenance、epoch>0、epoch_origin_s>0、evaluation_time_s≥0、source_time_s≥0。source≤evaluation；最大开发 age=0.05 s，未来 source/过期/错误 epoch/回退由入口拒绝。预测节点本来位于未来，不能误当成未来传感器采样拒绝。局部 t0=0 合法；给 ContactRelativeState 的纯合成同事件时间显式设成 `epoch_origin_s+t_k>0`，四个 pose/twist timestamp 完全相同。

ContactRelativeState 本身允许任意有限、一致的时间零点且没有 epoch；ownership 要求严格正时间和显式 epoch。新入口负责上述明确适配，不声称两套旧合同自动兼容。它不向 ownership 发送命令，也没有 N→normalized thrust 映射。

所有 UAV/deck 输入四元数先按 `abs(norm-1)<=1e-8` 检验，再只修复 roundoff；不能借接触核心宽松归一化接受任意缩放或坏测量。此处的开发容差不覆盖 ownership 调用者的显式 tolerance。

## 7. 接触输出（39D）

`c=[e_p(3),e_v(3),phi(3),e_omega(3),e_p_dot(3),rho_0(3),v_rel,0(3),...,rho_3(3),v_rel,3(3)]`。

接触参考关系遵守 `CONTACT_POINT_TERMINAL_DYNAMICS.md`：

```text
e_p = R_DN(p_CU - p_CD)
e_v = R_DN(v_CU - v_CD)
e_p_dot = e_v - omega_D^D × e_p
phi = Log(R_DN R_NB diag(1,-1,-1))
e_omega = R_DN R_NB omega_sp^B - omega_D^D
```

每足 rho=R_DN(p_Ui-p_D)，h_i=rho.z，deck 速度场只在其平面投影 `(rho.x,rho.y,0)` 处取值；不加入投影坐标的移动速度。normal velocity 为 v_rel.z，**正=分离，负=接近**，tangent 为前两分量。负 gap 是有效几何得到的违规，绝不 clamp 到零或改称安全。

SO(3) 优化域限定 `||phi||≤2*pi/3`，排除 pi 多值/不可微边界。误差 quaternion q_e=conj(q_ND)⊗q_NB⊗conj([0,1,0,0])，仅在该域选 w_e>0 的局部分支。s=||v_e||，正常分支 phi=2 atan2(s,w_e) v_e/s；s²<1e-12 时用系数 `2/w_e - 2*s²/(3*w_e³) + 2*s⁴/(5*w_e⁵)` 乘 v_e，省略项 O(s^7/w_e^7)，域内 w_e≥0.5。inactive 分支分母也做有限延拓，避免 AD 在零姿态出现 0/0。几何 core 的 near-pi round-trip 通过不构成优化域外可微证明。

## 8. 最小冲击 / capture surrogate

仅用**单个显式等效接触点 C_U**，甲板为 prescribed rigid trajectory / infinite effective mass，无摩擦瞬时法向冲量，材料恢复系数 e。绝不把四足独立冲量相加，也不做 complementarity 或完整接触状态积分。

取 n^N=R_ND e_z、n^B=R_BN n^N、r=r_Bc-r_BG：

```text
kappa = 1/m + (r × n^B)^T (I_G^B)^(-1) (r × n^B)
m_eff = 1/kappa
```

vn 是 C_U 相对于**其在甲板平面投影处的材料速度场**的 normal speed，不是简单的 COM vertical speed；vt 同理。刚体冲量沿 n 使该接触的法向相对速度增量为 kappa*J。Newton 恢复律给出接近时 vn_plus=-e*vn，因此：

```text
s = max(-vn,0)                    approach speed
J = (1+e)*m_eff*s                 normal impulse proxy，N s
E = 0.5*m_eff*s²                  incident normal mode energy proxy，J
v_sep_plus = max(vn,0)+e*s        post-impact/separating trend，m/s
```

分离时不施加吸引冲量；e=0 的接近模式 v_sep_plus=0，e=1 时理想弹性回弹幅值=s。E 不是实际耗散能量；耗散模式量为 (1-e²)E。预接触 rate 假设只给出冲击前 omega，瞬时冲量代理不证明冲击后 actuator/rate 跟踪或 settle，不能用它宣称真实 rebound 已验证。

可微表达式用 `a_eps(v)=(sqrt(v²+epsilon²)+v)/2`：s_eps=a_eps(-vn)，分离正部=a_eps(vn)。`0≤a_eps(v)-max(v,0)≤epsilon/2`，epsilon=1e-4 m/s。J 高估≤(1+e)m_eff*epsilon/2；v_sep 高估≤(1+e)*epsilon/2；E 高估≤m_eff*s*epsilon/2+m_eff*epsilon²/8。成本使用平滑值；hard surrogate caps 使用这些非负保守上界，不借平滑放宽原始约束。最终评价同时报告/检查原始 signed vn、gap、raw J/E/separation。

优化 impact vector 7D：`[vn,vt_squared,m_eff,s_eps,J_eps,E_eps,v_sep_eps]`。与 tracking-only 的固定合成样本对比仅证明数学项确实响应更大 approach/impact/separation，不证明 NMPC 性能提升。

## 9. 缩放、成本、路径约束

配置独立存于 `config/terminal_nmpc_synthetic_development.json`。位置/速度/姿态/相对角速度 residual scales 分别 0.2 m、0.2 m/s、0.2 rad、0.3 rad/s。控制 effort scale=[m*g,1.5,1.5,1.5]，slew scale=[3 N,0.15,0.15,0.15 rad/s]（每开发步）。

stage residual 20D：

```text
r_k = [ (e_p-ref_p)/.2, (e_v-ref_v)/.2, phi/.2, e_omega/.3,
        (u-[mg,0,0,0])/[mg,1.5,1.5,1.5], (u-a)/[3,.15,.15,.15] ]
W = diag([10]*3,[5]*3,[2]*3,[1]*3,[.1]*4,[.2]*4)
```

terminal residual 15D（由 x_N,a_N,d_N 求值）：前12项同上，另 `[J_eps/.1,E_eps/.005,v_sep_eps/.02]`。W_N=diag([20]*3,[10]*3,[10]*3,[5]*3,[2,1,4])。总目标 `0.5*sum(h*r_k^T W r_k)+0.5*r_N^T W_N r_N`。阶段 h 缩放由后端设置一次，不能再重复乘。tracking preference 全部为软成本，第一版没有额外松弛变量；以下 hard geometry/control 不能偷偷软化。

path margins 39D，全部要求≥0，顺序固定：

1. 每足 `[h/.2,(hx-rho.x)/hx,(hx+rho.x)/hx,(hy-rho.y)/hy,(hy+rho.y)/hy]`，共20；
2. 每控制分量 `(u-lower)/scale,(upper-u)/scale`，共8；lower=[0,-1.5,-1.5,-1.5]，upper=[30,1.5,1.5,1.5]，scale=[30,1.5,1.5,1.5]；
3. 每分量 `1-(u-a)/slew,1+(u-a)/slew`，共8；
4. `1-phi²/(2*pi/3)²`，共1；
5. `q·q-.25,2.25-q·q`，共2（归一化映射保证可行轨迹节点单位范数；该域限制防止退化迭代）。

约束存在不保证 solver trial evaluation 永不离开开放数学域；若 trial 非有限或不收敛必须拒绝结果，不能修补为成功。初始状态入口单位范数必须通过。

## 10. 终端约束与初始可行性

terminal margins 42D：由 x_N 与 a_N 构造 c/impact，先上述20个几何 margin，然后：

```text
4× (0.01-h_i)/0.01
4× [(vn_i+0.05)/0.05, (0.02-vn_i)/0.05]          8项
4× [1-||vt_i||²/0.15²]
1-||e_p,xy||²/0.15²
1-||phi||²/0.10²
1-||e_omega||²/0.20²
1-J_eps/0.1, 1-E_eps/0.005, 1-v_sep_eps/0.02
```

终端处是 near-contact pre-impact 目标域，不要求整段飞行所有足同时触地；路径也不强制全程姿态贴甲板。倾斜时不得用 T=mg、固定位置的错误静止平衡作为可行参考。m/I/e/阈值全部 synthetic；不把本终端域写成真实 capture set。

z0=[x0,previous_control] 固定。请求先验证 x0/quaternion、完整 deck grid、previous_control 幅值、时间/来源和初始几何域；x0 违反固定几何 hard constraint 是初始可行性失败，不通过更改 x0/rescaling gap 伪造可行。u0 slew 相对真实输入的 previous_control，而非 solver 上一内部输出。

**解析 witness**：level deck q_ND=[0,1,0,0]，可取恒定水平速度 V_D；UAV q_NB=[1,0,0,0]、omega=0、T=mg、v_G=V_D+[0,0,0.03]。令 p_CU(t)=p_D(t)+[0,0,-0.03*(H-t)]，p_G=p_CU-(r_Bc-r_BG)。则 p_dot=v、v_dot=0、q_dot=0，四足 gap=0.03*(H-t)≥0，terminal gap=0、vn=-0.03、vt=0、phi=e_omega=0，previous_control=[mg,0,0,0] 保证 slew=0。上述 synthetic 冲击 caps 有余量。这个平移/缓慢接近 witness 不等于 NMPC 已求解或已执行接触。

## 11. C++ solver I/O、warm start 与失败语义

下一轮直接实现 `TerminalSolveRequest -> TerminalSolveResult`，请求含 x0、previous_control、ModelParameters（含证据标签）和 SyntheticDeckTrajectory（N+1 节点、时刻、epoch、provenance）；结果保留 raw backend_status、elapsed、KKT/dynamics/constraint residual、失败原因，只有通过完整校验才含 optional candidate（N+1 z、N u、cost）。本轮只定义 I/O 和可运行的输入/数学校验，不提供返回成功的空 controller。

warm start：同配置/epoch/grid 相邻一次请求才允许将上次**已验证**解平移一个节点，重置 x0/a0，按新控制重滚 F 保持动力学初值；最后控制保持仅用于初值。首次/错误 epoch、网格/配置改变、失败/超时或无已验证解必须 cold reset，清 primal/dual/history；warm start 不是输出 fallback。下一轮实现这些序列逻辑，本轮不运行 landing solve。

唯一 backend：acados v0.4.0、CasADi3.6.7、DISCRETE、SQP（非 RTI）、GAUSS_NEWTON、PARTIAL_CONDENSING_HPIPM、MERIT_BACKTRACKING、max_iter=100、KKT四项 tol=1e-8、QP max_iter=100、Levenberg-Marquardt=1e-6。第一版 condensing N=5；用 classic Riccati（ric_alg=0）兼容控制记忆的半正定方向。开发 deadline=1.0 s，仅结果过时拒绝门，不是硬实时中断保证，也不是飞行频率资格化。

成功必要条件：raw status=0、输出 finite、KKT max≤1e-7、离散 defect≤1e-8、scaled margins≥-1e-8、quaternion norm error≤1e-8、输入/解属于冻结域、未过 deadline。另外逐项报告 raw gap/速度/surrogate；任何 h<0 都保留物理违规标志，数值容差只是浮点求解验收，不能称安全。绝不 clip 负 gap 或只检查平滑值。

状态分离：INVALID_INPUT（未调用 solver）、NOT_CONVERGED（迭代/步长退出）、SOLVER_FAILURE（非有限/后端错误）、INFEASIBLE_WITH_CERTIFICATE（有独立数学证据）、TIMEOUT、REJECTED_CANDIDATE、VALIDATED_CANDIDATE。任一非成功时 candidate 不存在。非零 acados status 单独不能证明 infeasible；不返回零推力或沿用最后命令。

## 12. 生成接口与验收门

为了 C++/符号同输入检查，扁平输入 w=[z14,u4,d19,p33] 共70维。输出顺序：continuous10、discrete14、contact39、smooth impact7、stage residual20、terminal residual15、path margins39、terminal margins42，合计186。同时生成各独立 CasADi Function 及 dense 186×70 Jacobian C 接口，column-major。

必须实测：C++与生成C绝对一致性≤1e-9（大尺度量另报告相对误差）；central difference 步长 `1e-6*max(1,abs(w_j))`，导数误差门 `abs(AD-FD)≤3e-6+2e-5*abs(FD)`；独立比较每个输出块，包含 q/-q、零姿态、非零lever arm、旋转甲板、接近/分离和参数扰动。FD 不穿过 pi 分支或非法参数边界。RK4 quaternion norm≤1e-12，解析基本动力学≤1e-9。所有门是数值门，不是物理精度。

acados smoke 使用与 landing 无关的标量非线性 OCP，生成 C solver 并由 C++ 实际求解；记录正常 residual、约束、重复/warm/cold、非法输入和合法但矛盾的约束。单个 toy OCP 时间不外推目标 NMPC realtime。生成 provenance 包含生成器/配置/版本/产物哈希；不提交 venv、third-party 或生成产物。

## 13. 官方依据

- acados Python/C code-generation、cost stage scaling、状态/约束接口：https://docs.acados.org/python_interface/
- acados C interface：https://docs.acados.org/c_interface/
- CasADi symbolic differentiation / C code generation：https://web.casadi.org/docs/
- 实际 API 以固定 acados commit `43354449192aa51557abda37d1bc17d907077354` 源码为准，不将浮动官网新 API 默认为旧版本可用。

刚体点速度、COM 变换、有效质量与单接触 Newton 恢复律在本文给出完整代数依据；未借助未辨识材料参数作真实触地安全声明。
