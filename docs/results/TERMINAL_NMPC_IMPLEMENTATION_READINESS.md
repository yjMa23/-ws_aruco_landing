# Terminal NMPC Implementation Readiness

日期：2026-09-22
路线：A — nominal / offline route
结论：**OFFLINE_NMPC_IMPLEMENTATION_READY**

本报告只冻结“可开始 deterministic ROS-free Terminal NMPC 数值实现”的准入证据，不代表真实 PX4 接管、真实组合机动力学、正式预测不确定性或动态接触已经资格化。模型定义以 [TERMINAL_NMPC_PROBLEM_FORMULATION](../reference/TERMINAL_NMPC_PROBLEM_FORMULATION.md) 为唯一数学合同，构建入口见 [TERMINAL_NMPC_OFFLINE_BUILD](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。

## 1. 最终准入矩阵

| Gate | 结果 | 本轮真实证据 |
| --- | --- | --- |
| contact core in main checkout | **PASS** | `contact_relative_state.hpp/.cpp` 已在主 checkout 登记进 package CMake；未继承 reference worktree 的历史 PASS。 |
| contact tests | **PASS** | `ContactRelativeStateTest`：**37/37 PASS**。覆盖 NED/FRD/deck-up、UAV/deck `omega×r`、contact velocity、rotating-frame transport、4-foot footprint、signed gap/normal velocity、q/-q、invalid/nonfinite/timestamp/overflow。 |
| nominal predictive model executable | **PASS** | 新增 `TerminalNominalModel`，固定 10D COM state、4D physical thrust/body-rate input、Hamilton/right-multiply、NED +z gravity、FRD -z thrust。 |
| RK4 / quaternion tests | **PASS** | `TerminalNominalModelTest`：**16/16 PASS**；包含 hover、free fall/translation、pure body rotation、quaternion norm、q/-q、RK4 h/h/2/h/4 convergence。 |
| G↔B consistency | **PASS** | 显式使用 `p_B=p_G-R r_BG`、`v_B=v_G-R(omega×r_BG)`；non-zero `r_BG` direct-vs-wrapper closure test PASS。 |
| contact output consistency | **PASS** | C++ nominal model → ContactRelativeState 输出数值闭合；negative gap 保持 signed violation，不裁剪。 |
| impact / capture surrogate | **PASS** | 单等效接触点实现 `kappa/m_eff/vn/vt²/s/J/E/v_sep`，同时保留 raw signed/raw positive-part 量；separating contact 无 raw attractive impulse，`vn<0` approach、`e=0/1`、smooth error bound、lever arm/SPD inertia tests PASS。 |
| synthetic development config | **PASS** | `terminal_nmpc_synthetic_development.json` 固定 `evidence=SYNTHETIC_DEVELOPMENT` 与 `EXACT_SYNTHETIC_NODES`；未混入真实 PX4 thrust map/rate lag、正式 uncertainty 或 Gazebo future GT。 |
| symbolic model generated | **PASS** | CasADi **3.6.7** 生成 continuous/RK4/contact/impact/stage residual/terminal residual/path/terminal constraints。输入 `w∈R70=[z14,u4,d19,p33]`，输出 `y∈R186`。 |
| backend control-memory contract | **PASS** | `z=[x10,a4]`，stage contact twist 使用 `u_k`，`a_(k+1)=u_k`；terminal 使用 `a_N=u_(N-1)`。terminal residual/constraint rows 对 dummy current `u` 的 symbolic derivative **0**。 |
| 33D/19D layout | **PASS** | physical parameters 33D 与 deck/reference node 19D 按冻结 problem formulation 原序列实现并测试。 |
| C generated functions compiled | **PASS** | `terminal_nmpc_model.c/.h` 在 ignored readiness build 中由 C compiler 实际编译、链接到 C++ standalone harness；generated code 未加入 Git。 |
| C++ generated-model call | **PASS** | hover / translation / attitude / body-rate / non-zero `r_BG` + moving/rotating deck / near-boundary 多组样本，generated C 与 C++ nominal reference 在 `1e-9` 数值门内 PASS。 |
| central-difference derivative validation | **PASS** | 显式 dense **186×70** CasADi Jacobian 对独立 C++ central finite difference，`h_j=1e-6 max(1,|w_j|)`，逐元素门 `3e-6 + 2e-5|FD|`；全矩阵 PASS。 |
| SO(3) / small-angle contract | **PASS** | zero attitude 与 small-angle branch finite；q/-q physical blocks 一致；optimization sample/domain 保持 `<=120°`。未声称 near-π 全域可微。 |
| OCP/backend contract | **PASS** | frozen config 为 `DISCRETE + SQP + GAUSS_NEWTON + PARTIAL_CONDENSING_HPIPM + MERIT_BACKTRACKING`，`max_iter=100`、`qp_iter_max=100`、`tol=1e-8`、LM=`1e-6`、`cond_N=5`、`ric_alg=0`。 |
| real acados codegen | **PASS** | acados **v0.4.0**, commit **43354449192aa51557abda37d1bc17d907077354**；真实生成并编译 `libacados_ocp_solver_terminal_smoke.so`，不是 mock/QP substitute。 |
| C++ real solver smoke | **PASS** | generated acados C solver 由 `nonlinear_ocp_smoke.cpp` 直接 C/C++ API 调用。 |
| nominal feasible cold solve | **PASS** | raw acados status `0`，SQP iter `7`；返回有限 `u0`/`xN`。 |
| warm-start solve | **PASS** | same problem warm solve raw status `0`，SQP iter `0`；结果与 converged solution 一致。 |
| exact repeated solve deterministic | **PASS** | 两次 cold replay raw status/`u0`/`xN` 一致，比较门 `1e-14` PASS。 |
| perturbed initial state | **PASS** | `x0=0.405` raw status `0`，SQP iter `7`。 |
| invalid/nonfinite input handling | **PASS** | NaN 在进入 solver 前拒绝：`solver_called=false`，raw status `N/A`，valid control 不存在。 |
| contradictory valid constraints | **PASS** | terminal 同一状态同时要求 `x_N>=1` 与 `x_N<=0`；真实 solver raw status `4` (`ACADOS_QP_FAILURE`)，wrapper 分类 `EVIDENCE_BACKED_INFEASIBLE`，不伪造 valid control。 |
| raw status / semantic separation | **PASS** | `CONVERGED / NOT_CONVERGED / SOLVER_FAILURE / INVALID_INPUT / EVIDENCE_BACKED_INFEASIBLE` 分离；`ACADOS_MAXITER`、`ACADOS_QP_FAILURE`、invalid input 具有不同语义。 |
| standalone offline regression | **PASS** | standalone CTest **3/3 PASS**：generated-model C++, symbolic Python contract, real acados C++ smoke。 |
| affected package regression | **PASS** | 主 checkout 独立 readiness build/test 最终 `colcon test-result`：**622 tests, 0 errors, 0 failures, 0 skipped**。 |
| frozen Relative MPC regression | **PASS** | `relative_mpc_controller_test`：**31/31 PASS**；`relative_velocity_mpc_controller_test`：**7/7 PASS**。 |
| scope / protection | **PASS** | protection checker 保持主分支/HEAD 起点、4 个明确 protected dirty/index 内容、其余 unrelated tree/index hash、reference worktree identity/status/content hash不变。 |
| PX4/Gazebo/flight/contact prohibition | **PASS** | 本轮未启动 PX4 SITL、Gazebo、flight node，未发送 body-rate/thrust，未执行真实 handover/dynamic descent/contact，未运行 calibration/held-out capture。 |
| git diff --check | **PASS** | 实现与文档同步后的 working-tree diff 检查通过；提交前再次重跑。 |

## 2. 数学与实现冻结

### 2.1 Nominal model

```text
x = [p_G^N(3), v_G^N(3), q_NB(wxyz,4)] ∈ R10
u = [T, omega_sp_x^B, omega_sp_y^B, omega_sp_z^B] ∈ R4

p_dot = v
v_dot = g[0,0,1] + R_NB(q)[0,0,-T]/m
q_dot = 0.5 q ⊗ [0,omega_sp^B]

classical RK4
dt = 0.05 s
N  = 20
H  = 1.0 s
```

只在完整 RK4 step 后归一化 quaternion；没有 `q.w>=0` 离散翻转，没有 actuator/motor/disturbance state 扩展。

### 2.2 Contact / impact

G→B 与接触点运动学保留 non-zero `r_BG` 的平移和速度杆臂项。support-point relative velocity 使用对应 deck-plane material point，不把 moving projection coordinate 当额外物理速度。impact 仅为冻结的 **single equivalent contact-point surrogate**；没有实现 four-foot impulse sum、complementarity、frictional multi-contact 或 post-impact rigid-body simulation。

### 2.3 Symbolic backend

CasADi generated functions 与 C++ reference 使用同一 33D physical parameter / 19D node layout。aggregate generated contract：

```text
w = [x10, a4, u4, d19, p33] ∈ R70
y = [
  continuous10,
  discrete14,
  contact39,
  impact7,
  stage_residual20,
  terminal_residual15,
  path_margins39,
  terminal_margins42
] ∈ R186
```

Jacobian 显式生成 dense `186×70`，避免把 CasADi sparse storage 误当 dense buffer。

## 3. 工具链说明

固定依赖：

```text
CasADi 3.6.7
acados v0.4.0
acados commit 43354449192aa51557abda37d1bc17d907077354
tera_renderer v0.0.34
```

acados v0.4.0 在运行时打印了“官方列出的 CasADi supported list 到 3.6.6”为止的 warning；本项目冻结版本仍是 3.6.7，因此没有改版本绕开。3.6.7 的 symbolic C generation、真实 acados codegen/build 和 C++ solver smoke 本轮均实际通过，故该 warning 记录为 provenance warning，不作为 mock PASS。

GitHub release renderer 二进制读取曾超时。恢复方式是在 ignored readiness build 目录内使用隔离的本地 Rust/Cargo 工具链，从官方 `acados/tera_renderer` tag `v0.0.34`（commit `c41c5a03a03a42d3ac5084ddcd415502f7721b05`）构建 renderer，再通过 `TERA_PATH` 运行 codegen。未 sudo、未修改系统 Rust/Cargo、未提交第三方依赖或 generated C/solver。

acados smoke 的 wall time 只证明 codegen/solver/toolchain 在当前机器可运行，**不是 future production NMPC realtime qualification**。

## 4. 证据边界

本轮 synthetic 参数：

```text
evidence = SYNTHETIC_DEVELOPMENT
```

因此仍明确保持：

```text
COMPOSITE_VEHICLE_DYNAMICS_NOT_QUALIFIED
RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED
TERMINAL_PX4_INTERFACE_NOT_QUALIFIED
DYNAMIC_DESCENT_CONTACT_NOT_AUTHORIZED
U_terminal^qual = EMPTY
```

以下路线本轮为 **NOT_RUN**，且不是 A-route nominal 编码前置条件：

| 独立路线 | 本轮状态 |
| --- | --- |
| PX4 real ownership / active body-rate-thrust interface qualification | **NOT_RUN** |
| composite vehicle mass/inertia/reference-point physical qualification | **NOT_RUN** |
| production thrust mapping / rate-loop execution model identification | **NOT_RUN** |
| formal prediction-uncertainty calibration / held-out capture | **NOT_RUN** |
| complete Contact-Feasible Window qualification | **NOT_RUN** |
| PX4 SITL / Gazebo known-trajectory integration | **NOT_RUN** |
| dynamic descent / physical contact | **NOT_RUN** |
| production realtime NMPC qualification | **NOT_RUN** |

A PASS 不推导任何上述 B/C route PASS。

## 5. 最终结论

所有 **A：nominal/offline route** 必要准入门均有本轮主 checkout 的真实执行证据，未使用 mock、历史 PASS 或未运行结果制造通过。

```text
OFFLINE_NMPC_IMPLEMENTATION_READY
```

本轮到此停止，不自动进入下一轮。

**下一任务唯一变更为：实现 ROS-free、已知合成甲板轨迹驱动的 contact-point impact-aware Terminal NMPC，并进行离线闭环验证。**

下一任务直接复用本轮冻结的 nominal model、ContactRelativeState、`EXACT_SYNTHETIC_NODES`、stage/terminal residual、constraints、impact surrogate 和 acados backend；可开始完整 landing OCP assembly、receding-horizon solve loop、warm start、known synthetic deck trajectory propagation、static/translation/heave/rollpitch/combined、deliberately infeasible case 与 A-CP/A-PRED/A-ATT sanity。本报告不授权自动执行这些下一轮工作。
