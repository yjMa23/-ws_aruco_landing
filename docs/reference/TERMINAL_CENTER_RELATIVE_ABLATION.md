# 中心相对与接触点相对终端 NMPC 消融理论合同

本合同预注册 [FINAL §5.5](../plans/FINAL_THESIS_RESEARCH_TARGET.md#5-必做证据链) 中的中心相对与接触点相对真实控制消融，也为 `contact_kinematics` 和 `terminal_control_and_capture` 提供同请求证据。017 独立审查确认缺少真正的 CENTER 求解器。待检验问题是在同一请求、数值后端和四足安全门下，内层追踪参考及捕获集合是否改变实际求解结果、首命令和采用资格。该设计联合消融参考坐标与内层捕获信息，不能单独归因给某个成本项。该模型限定冻结 X500 几何、平面刚性甲板与可用的同步合成 pose/twist，理想体速率跟随只适用于原名义预接触模型。现有 [impact 消融](TERMINAL_IMPACT_ABLATION.md) 的 TRACKING_ONLY、旧 COM flag、Rule-based、Relative MPC 和 PIRMPC 均不构成本对照的 CENTER_RELATIVE。既有基线保持封存。

## 1. 公共物理、输入和时钟

采用原 [接触运动学](CONTACT_POINT_TERMINAL_DYNAMICS.md)、[OCP](TERMINAL_NMPC_PROBLEM_FORMULATION.md) 和 [冻结配置](../../src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json)。物理状态 \(x=(p_G^N,v_G^N,q_{NB})\) 为 10D，增广 \(z=(x,a)\) 为 14D，\(a_k=u_{k-1}\) 是上一实际命令。\(u=(T,\omega_{sp}^B)\) 为 4D，单位 N、rad/s。\(N\) 坐标系为 local NED，\(B\) 为 FRD body-origin（前、右、下），\(G\) 为 COM，\(D\) 为甲板面中心处的 deck-up（前、左、上）。\(R_{AB}\) 将 B 中向量旋到 A，Hamilton 四元数采用 wxyz。动力学

```text
p_G' = v_G
v_G' = (0,0,g) + R_NB (0,0,-T)/m
q_NB' = 0.5 q_NB ⊗ (0,omega_sp^B)
z_(k+1) = [RK4_h(x_k,u_k) with final quaternion normalization, u_k]
```

同一个 `TerminalSolveRequest` 固定 \(x_0,a_0\)、21 个甲板节点、时间/来源、物理参数和绝对 \(T_c\)。本配对只取首请求，\(h=0.05\) s、20 控制段、\(T_c=t_0+1.0\) s。时间以请求原 epoch 为准，节点在 \(t_0+kh\)，源与评估在 \(t_0\)，禁止用未来采样时间充当当前观测。参数仍为 deck19 + physical33 + 两个旧 variant flags，其中 deck19 依次为甲板位置 3、速度 3、姿态 4、角速 3、原期望位置 3、原期望速度 3。flags 两者恒零，请求 variant 为 `kFull`。姿态、位置、速度与角速同步，阶段刚体速度使用 \(u_k\)，终端使用 \(a_{20}\)，没有 \(u_{20}\)。非有限、非法姿态或不一致时钟按原请求入口拒绝。合成轨迹只来自显式 `EXACT_SYNTHETIC_NODES`，无 Gazebo GT、实测未来、评测数据或控制器反向数据流。

冻结数据 \(m=1.5\) kg，\(g=9.81\) m/s²，COM 惯量对角 \((.025,.030,.045)\) kg·m²。\(r_{BG}^B=(.02,-.01,.03)\) m，虚拟接触参考 \(r_{BC}^B=(0,0,.227)\) m，\(r_{DC}^D=0\)。足编号 0…3 对应 \((-.125,-.132),(.125,-.132),(-.125,.132),(.125,.132)\) m，FRD z 均 \(+.227\) m。甲板半长宽 \(h_x=h_y=1.2\) m，恢复系数 .15，速度平滑量 .0001 m/s。

## 2. 中心误差、参考与外层物理

设 \(b\) 为当前用于运动学的 FRD 指令角速，\(w=\omega_D^D\)，\(P(x,y,z)=(x,y,0)\)，\(U=R_{DN}R_{NB}\)。\(p_B,v_B\) 与 COM 的关系及中心定义为

```text
p_B = p_G - R_NB r_BG
v_B = v_G - R_NB (b × r_BG)
rho_B = R_DN (p_B - p_D)
Q_sync = diag(1,-1,-1)
h_B = -min_i (Q_sync r_Bi)_z = 0.227 m
p_ref_center^D = r_DC^D + desired_contact_position^D + (0,0,h_B)
e_p = rho_B - p_ref_center^D
e_v = R_DN (v_B - v_D)
rho_B_dot = e_v - w × rho_B
e_p_dot = e_v - w × (e_p + p_ref_center^D) - p_ref_center_dot^D
```

\(Q_{sync}=R_x(\pi)\) 为合法 FRD→deck-up 同步目标。世界参考姿态是每节点 \(R_{ND}Q_{sync}\)，故 \(h_B\) 在 D 中恒定。四支持点的最低同步高度在此参考正好等于甲板平面。中心高度由目标姿态和几何决定，与候选姿态无关，被倾斜的实际足不由 \(h_B\) 表示。当前冻结 \(r_{DC}\) 与两个期望向量均为零。速度残差仍减请求原速度参考（本场景为零）。速度捕获直接用 \(e_v\)，与旋转坐标导数 \(\dot e_p\) 分开。以 \(a_G=\dot v_G,a_D=\dot v_D\) 表示惯性系加速度。式中运输项来自 \(\dot R_{DN}=-[w]_\times R_{DN}\)，其杆臂为 \(\rho_B\)。在固定命令开区间还可得 \(\dot e_v=R_{DN}(a_G-R_{NB}[b\times(b\times r_{BG})]-a_D)-w\times e_v\)。命令跳变时对速度取左右极限，连续导数只用于开区间。

原 CONTACT_POINT 令 \(C_U=p_B+R_{NB}r_{BC}\)，\(V_{CU}=v_B+R_{NB}(b\times r_{BC})\)，\(C_D=p_D+R_{ND}r_{DC}\)，\(V_{CD}=v_D+R_{ND}(w\times r_{DC})\)。其 `ep_c,ev_c` 分别是这些位置、速度之差在 D 中的表达。两臂公共 \(\phi =\log(UQ_{sync}^T)\)、\(\delta\omega=Ub-w\)。四足物理由同场景状态独立重算。

```text
rho_i = rho_B + U r_Bi
vrel_i = e_v + U (b × r_Bi) - w × P(rho_i)
gap_i = rho_i,z
vn_i = vrel_i,z                # 负接近，正分离
vt_i = (vrel_i,x, vrel_i,y)
```

原 impact 在虚拟接触点及其甲板平面投影处计算 \(v_n,v_t\)。\(r=r_{BC}-r_{BG}\)，\(n_B=R_{NB}^TR_{ND}e_z\)，\(m_{eff}=[1/m+(r\times n_B)^TI_G^{-1}(r\times n_B)]^{-1}\)。令 \(s_\pm=(\sqrt{v_n^2+\epsilon^2}\pm v_n)/2\)，\(J=(1+e)m_{eff}s_-\)（N·s），\(E=m_{eff}s_-^2/2\)（J），\(V_{sep}=s_++e s_-\)（m/s）。原非平滑诊断仍另报，使用 \(s_-=\max(0,-v_n),s_+=\max(0,v_n)\)。外层不会把虚拟接触点 J/E 冒充四足冲击解，也不会把中心速度冒充足速度。

## 3. 两个实际 OCP 的索引合同

CONTACT_POINT 直接生成 canonical full OCP。CENTER_RELATIVE 在生成 C 之前替换下表的符号表达式。零基闭区间，所有成本尺度、权重、时域与维度同原接口。代价为 \(h\sum_{k=0}^{19}r_k^TWr_k/2+r_{20}^TW_er_{20}/2\)。约束保留原 \([0,10^{12}]\) 界，停用行恒 1，停止成本的分量恒 0，二者导数恒零。阶段 0 与普通路径必须使用同一表达式。

记 \(g_B=\rho_{B,z}-h_B\)，\(F(\rho ,g)=[g/.2,(h_x-\rho_x)/h_x,(h_x+\rho_x)/h_x,(h_y-\rho_y)/h_y,(h_y+\rho_y)/h_y]\)。\(L(v)=[(v_z+.05)/.05,(.02-v_z)/.05]\)，\(S(v)=1-\|v_{xy}\|^2/.15^2\)。这些中心行仅描述一个点及其参考平面，不表达足迹、真实间隙或接触速度。

| 向量与索引 | CONTACT_POINT | CENTER_RELATIVE |
|---|---|---|
| stage20 0–2 | \((ep_c-d_{13:16})/.2\) | \(e_p/.2\) |
| stage20 3–5 | \((ev_c-d_{16:19})/.2\) | \((e_v-d_{16:19})/.2\) |
| stage20 6–8、9–11 | \(\phi/.2,\delta\omega/.3\) | 原值 |
| stage20 12–15、16–19 | \((u-[mg,0,0,0])/[mg,1.5,1.5,1.5]\)，\((u-a)/s\)，\(s=[3,.15,.15,.15]\) | 原值 |
| terminal15 0–2、3–5 | 同 stage 平移，角速取 \(a\) | 同中心 stage 平移，角速取 \(a\) |
| terminal15 6–8、9–11 | 同 stage 姿态、角速，取 \(a\) | 原值 |
| terminal15 12、13、14 | \(J/.1,E/.005,V_{sep}/.02\) | 0、0、0。中心没有接触冲量、能量或分离速度 |
| path39 0–4、5–9、10–14、15–19 | 足 0、1、2、3 各 \(F(\rho_i,gap_i)\) | 0–4 用 \(F(\rho_B,g_B)\)，5–19 恒 1 |
| path39 20–27 | 每个 \(u_j\) 的上下界裕度，原缩放 \([30,1.5,1.5,1.5]\)，原下界 \([0,-1.5,-1.5,-1.5]\) 上界 \([30,1.5,1.5,1.5]\) | 原值 |
| path39 28–35 | 每通道 \(1-(u_j-a_j)/s_j,1+(u_j-a_j)/s_j\) | 原值 |
| path39 36、37、38 | \(1-\|\phi\|^2/(2\pi/3)^2,\|q\|^2-.25,2.25-\|q\|^2\) | 原值 |
| terminal42 0–4、5–9、10–14、15–19 | 各足的 \(F\)，使用终端状态 | 0–4 用 \(F(\rho_B,g_B)\)，5–19 恒 1 |
| terminal42 20、21、22、23 | 足 0、1、2、3 各 \((.01-gap_i)/.01\) | 20 用 \((.01-g_B)/.01\)，21–23 恒 1 |
| terminal42 24–25、26–27、28–29、30–31 | 足 0、1、2、3 各 \(L(vrel_i)\) | 24–25 用 \(L(e_v)\)，26–31 恒 1 |
| terminal42 32、33、34、35 | 足 0、1、2、3 各 \(S(vrel_i)\) | 32 用 \(S(e_v)\)，33–35 恒 1 |
| terminal42 36 | \(S(ep_c)\)，此行的 .15 单位为 m | \(S(e_p)\)，同尺度 |
| terminal42 37、38 | \(1-\|\phi\|^2/.10^2,1-\|\delta\omega\|^2/.20^2\) | 原值 |
| terminal42 39、40、41 | \(1-J/.1,1-E/.005,1-V_{sep}/.02\) | 全恒 1。移除内层 impact/separation 条件 |

符号索引来自 [canonical `build_ocp`](../../scripts/generate_terminal_landing_ocp.py) 与 [`residuals_and_margins`、`contact_output`、`impact_output`](../../scripts/generate_terminal_nmpc_model.py)。C++ 原行由 [`TerminalNominalModel::stage_residual`、`terminal_residual`、`path_margins`、`terminal_margins`](../../src/aruco_precision_landing_cpp/src/terminal_nominal_model.cpp) 计算，足由 [`ContactRelativeState::compute`](../../src/aruco_precision_landing_cpp/src/contact_relative_state.cpp) 独立重算。CENTER 内层必须另有独立公式核验。使用中心点代理移除重复足行本身改变可行域，中心合格的状态仍可能有真实足越界，外部门将拒绝。两臂共享实际采用标准，内层能力和数值行为可以不同，规模相同不代表可行域等价。

## 4. 外部门与一对红绿验证

两个实际后端都必须调用 `terminal_landing_acados_solve`。两者采用同一原曲率失败门和 `TerminalNmpcSolver::validate_candidate_evidence` 所使用的 full 验收，包括 raw success、KKT ≤ 1e−7、x0/控制记忆与动力学缺陷 ≤ 1e−8、四元数误差 ≤ 1e−8、原路径39/终端42裕度 ≥ −1e−8、全部原始足间隙非负、1 s 开发截止。独立连续检查与控制采用沿既有 [full-duration 实现](../../src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_full_duration.cpp)。失败不产生可执行控制，失败末态不可作初值，独立门夹具不可当作后端结果。

- 主配对取冻结 `SYN_ROLLPITCH` 首请求，绝对 \(t_0=1000\) s、\(T_c=1001\) s，原非对称 COM 杆臂、roll 与 pitch 相位均保留。甲板滚转幅值 2°、角频率 .50 rad/s、相位 .10 rad，俯仰幅值 1.5°、角频率 .40 rad/s、相位 −.20 rad。在同一节点，\(w\times P(\rho_i)\) 的 z 分量为 \(w_x\rho_{i,y}-w_y\rho_{i,x}\)，左右同 x 的足由 \(y=\mp.132\) 产生相反滚转贡献。终端 rollout 的实际体角速项可能抵消它；相对滚转不同则足法速不同。冻结虚拟参考点在机体平面中居中，中心速度无法看出左右足相反的变化。求解状态、首控制和是否执行可能相同或不同，均需保存。
- 负例一是零角速算术对照。同一个冻结几何、同步姿态，令 \(w=b=0\)，保留同同步中心位置及一组公共平移速度，预期运输项与足点转速差消失，\(ep_c=e_p,ev_c=e_v=vrel_i\)（冻结零参考）。这只验运动学，完整 OCP 仍含不同成本和约束。
- 负例二在主配对终端同一甲板节点造独立门夹具。取 \(U=Q_{sync}\)，\(\rho_B=(0,0,.232)\) m，\(e_v=(0,0,-.03)\) m/s，\(Ub=w+(.19,0,0)\) rad/s，用上式逆变换设置 \(p_G,v_G,b\)。中心 gap .005 m、法速 −.03 m/s、切速 0、相对角速 .19 rad/s，中心终端代理通过。四足都是 .005 m，\(vn_i=-.03+.19(Ur_{Bi})_y\)，一侧 −.05508 m/s 触发原 −.05 m/s 门，另一侧 −.00492 m/s。因 footprint 投影只去掉 z，剩余 \(w\times(0,0,-.227)\) 对法速无贡献，切速须按完整向量重算。验收要求独立物理计算和双方共用原 terminal42 检查均拒绝该证据，并列全部触发索引。夹具只证明局部终端门拒绝，不伪造可行前缀、raw status 或执行记录。若真实求解未产出可核验候选，真实控制资格仍未建立。

两个进程按 [构建与证据合同](../guides/TERMINAL_CENTER_RELATIVE_ABLATION_BUILD.md) 记录原始状态、内外层资格、输出命令及执行。主配对仅支持这一合成窗口的机制比较。未校准预测与真实执行残差保持 DATA_GAP，本合同不提供动态接触安全、实际成功率、实时资格或 PX4 资格。
