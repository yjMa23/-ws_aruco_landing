# Terminal NMPC 离线实现准入实施计划

日期：2026-09-18。能力范围：ROS-free 数学依赖、确定性 OCP、C/C++ code generation 与独立求解器 smoke；不是 landing controller 实现、闭环运行或飞行授权。编码前保存本文及 [问题定义](../reference/TERMINAL_NMPC_PROBLEM_FORMULATION.md)、[构建说明](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。

## 1. 交付目标与独立准入

A. **nominal/offline NMPC development**：接触核心进入主目录；质心状态模型、离散映射、接触输出、代价/约束、冲击代理可运行；导数有独立校验；固定 acados 后端的生成 C 求解器由 C++ 实际调用。

B. **PX4 active command/interface qualification**：真实唯一 owner、旧输出、时间传输、handover、物理 thrust/rate 映射、执行动态、恢复分别验收。本轮不执行；A 通过不等于 B 通过。

C. **calibrated uncertainty + execution residual + contact-feasible decision**：预测不确定性、触地时间/状态残差与 contact-feasible window 分别验收。未校准继续阻塞依赖它的真实安全决策，不阻塞 A 的已知合成输入数学开发。

只有本轮结果报告全部必要门通过，下一任务才直接变为：**实现 ROS-free、已知合成甲板轨迹驱动的 contact-point impact-aware Terminal NMPC，并进行离线闭环验证**。不再要求先完成真实接管、完整系统辨识、校准或完整窗口；也不把历史 FAIL 改成 PASS。

## 2. 现场与保护

主目录 branch `feature/predictive-landing-window`，起点 `d2ee0a2675614ccc74866a1d0090d8fd44f9ebdf`。参考树 branch `feature/contact-terminal-foundation`，HEAD `d3789b5184683a89bdc08100c8cc79146592d2ca`，全程只读。

保护记录：忽略目录 `build/terminal_nmpc_readiness_20260918/protection_before.json` 和只读检查器 `protection_check.py`。记录四项既有 dirty 内容、整个无关文件集合的内容/mode 摘要、index mode/blob/stage 摘要、参考树 HEAD/status/内容摘要。参考树原 untracked build/install/log 一并保护、不复用。

以下路径只读，绝不修改/暂存/取消暂存/提交：

```text
docs/plans/HIGH_SPEED_CONSTANT_VELOCITY_RELATIVE_MPC_BENCHMARK_PLAN.md
scripts/plot_typical_moving_deck_landing_trajectory.py
docs/plans/FINAL_THESIS_RESEARCH_TARGET.md
docs/reference/PROCHAZKA_2024_MPC_FAA_BENCHMARK.md
```

## 3. 文件 allowlist

```text
docs/plans/TERMINAL_NMPC_IMPLEMENTATION_READINESS_PLAN.md
docs/reference/TERMINAL_NMPC_PROBLEM_FORMULATION.md
docs/guides/TERMINAL_NMPC_OFFLINE_BUILD.md
docs/guides/CONTACT_RELATIVE_STATE_BUILD.md
docs/results/TERMINAL_NMPC_IMPLEMENTATION_READINESS.md
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/reference/TERMINAL_NMPC_CONTROL_INTERFACE.md
README.md
src/aruco_precision_landing_cpp/README.md
src/aruco_precision_landing_cpp/CMakeLists.txt
src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/contact_relative_state.hpp
src/aruco_precision_landing_cpp/src/contact_relative_state.cpp
src/aruco_precision_landing_cpp/test/contact_relative_state_test.cpp
src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/terminal_nominal_model.hpp
src/aruco_precision_landing_cpp/src/terminal_nominal_model.cpp
src/aruco_precision_landing_cpp/test/terminal_nominal_model_test.cpp
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/CMakeLists.txt
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/generated_model_test.cpp
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/nonlinear_ocp_smoke.cpp
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/test_symbolic_contract.py
src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json
scripts/generate_terminal_nmpc_model.py
scripts/generate_nonlinear_ocp_smoke.py
scripts/terminal_nmpc_requirements.lock
```

不修改原 DeckPlaneGeometry、ownership 状态机、冻结 baseline、production node、launch、PX4、px4_msgs。包 CMake 只增量登记必要数学源码/测试；不复制参考树整个 CMake，不导入第二套 supervisor。

## 4. 逐文件迁移来源（已现场核对）

参考树下 contact 核心的头文件、cpp、test 各自 `git log -1 -- <file>` 均为 `97fcc33f3c5ae32a223e8fa8ccd3e3756f1624ae`，三者已经分别核对，不由其中一个推断另两个。

| 文件 | 来源提交 | 使用方式 |
|---|---|---|
| contact_relative_state.hpp | 97fcc33f3c5ae32a223e8fa8ccd3e3756f1624ae | 选择性迁入公开数据类型/纯数学 API |
| contact_relative_state.cpp | 同上，单独核对 | 选择性迁入；唯一既有依赖为 DeckPlaneGeometry 几何工厂 |
| contact_relative_state_test.cpp | 同上，单独核对 | 在主目录新构建重新运行，不继承历史 37-case PASS |
| CONTACT_RELATIVE_STATE_BUILD.md | ff907f94a04a25b0946560d38938db5249acd225 | 适配为主目录独立构建，不复制历史构建路径 |
| CONTACT_RELATIVE_STATE_REQUALIFICATION.md | a84359e806b4f894486a49df1d51c2ab7eb741f3 | 只读来源，不把历史计数作为本轮结果 |
| PREDICTION_UNCERTAINTY_CALIBRATION_FORMAL_HELDOUT.md | 684c69f8f2b9af6666c47af8d2ce8c69c6b80023 | 只读引用首轮 10/10 NOT_CALIBRATED、全部 0 s；不读取数据调参 |

原始 SHA256 见保护记录；迁入有适配时在结果中区分来源和本轮修改。

## 5. 冻结的最小数学方案

唯一物理状态 `x=[p_G^N(3),v_G^N(3),q_NB(wxyz,4)]`，控制 `u=[T(N),omega_sp^B(rad/s,3)]`；`NOMINAL_IDEAL_RATE` 假设仅属于确定性合成模型，不是 PX4 跟踪实验证据。重力 NED +z、推力 FRD -z、Hamilton 右乘 body-rate quaternion kinematics。

唯一离散映射为 classical RK4 后归一化 quaternion，开发网格 `dt=0.05 s,N=20`。后端用 `z=[x,a] in R14`、`a_next=u` 表达上一控制的记忆；a 不是角速度动态状态。stage contact twist 用 u_k；terminal 用 a_N=u_(N-1)，不存在 u_N。

G/B 不混用：显式 `r_BG^B`，`p_B=p_G-R_NB r_BG`、`v_B=v_G-R_NB(omega×r_BG)` 再输入接触核心。先只读审计实际组合 SDF；不从单 link 质量猜整机。m/I/offset/恢复系数和开发阈值统一 `SYNTHETIC_DEVELOPMENT`，真实组合机型仍未资格化。

优化表达式只含平滑数值关系和有明确误差界的小角/正部延拓；source/epoch/NaN/有效性在外部守卫。SO(3) 主值误差的求解域限制在 120° 内，不能由 near-pi round-trip 宣称全域可微。

本轮实际函数：continuous dynamics、RK4 mapping、12D contact error/四足/transport output、stage/terminal residual、path/terminal constraints、单等效接触 impact/capture surrogate。参数布局、缩放、约束与解析 witness 见问题定义。

## 6. 工具链与生成策略

主选且唯一后端：CasADi `3.6.7` + acados `v0.4.0`（远程 tag 已核实为 `43354449192aa51557abda37d1bc17d907077354`），SQP / Gauss-Newton / PARTIAL_CONDENSING_HPIPM / DISCRETE / merit backtracking；不以 RTI 一步代替收敛。

在 `build/terminal_nmpc_readiness_20260918/` 下建立专用 venv、依赖源码/prefix、generated、standalone、regression 和日志。仅构建所需 acados/BLASFEO/HPIPM，不修改系统 ROS 或旧 OSQP。生成 C 与依赖不提交；提交可重建 generator、JSON 配置、依赖锁与明确命令。实际兼容性以编译及 C++ 求解通过为准，失败不做 mock rescue。

## 7. 执行/验证顺序

1. 保存本计划、完整数学定义和构建说明，再迁移/编码。
2. contact core 在主目录独立 GTest：FRD/deck-up、双方 omega×r、投影速度、transport、footprint、负 gap、q/-q、非法/时间/溢出。
3. 名义 C++：参数证据/正定惯量、hover/freefall/平移/纯转动、归一化/步长收敛、非零 G/B、接触与原 core 一致。
4. CasADi 生成模型/残差/约束/导数 C；C++ 编译调用，同输入与独立 central differences 校验 dynamics/contact/cost/constraints 的 Jacobian；Python 检查 layout、域、解析 witness 与 acados 表达能力。
5. 与 landing 解耦的小型非线性约束 OCP：生成 C solver，C++ 实际求解正常/重复/warm/cold、输入非法、有效但矛盾的约束；保留 raw status，独立区分 not-converged、failure、invalid 和有证据 infeasible。计时不推导目标 NMPC realtime。
6. 独立 ownership 以及受影响几何/冻结 baseline 离线回归；先确认 harness 不启动节点，只运行明确 C++ targets。
7. 增量同步文档、逐文件检查、diff/check/cached/check、精确本地提交与提交后保护校验。不 push。

## 8. 必要准入门

结果报告逐项 PASS/FAIL/NOT_RUN：contact core in main；predictive model executable；differentiable outputs/cost/constraints validated；impact/capture surrogate executable；OCP and backend contract frozen；C/C++ codegen and real solver smoke passed；isolated regressions passed；scope/protection checks passed。

全部必要门通过才能 `OFFLINE_NMPC_IMPLEMENTATION_READY`；否则 `OFFLINE_NMPC_IMPLEMENTATION_BLOCKED` 并列实际缺项。始终保留 `RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED`、`TERMINAL_PX4_INTERFACE_NOT_QUALIFIED`、`DYNAMIC_DESCENT_CONTACT_NOT_AUTHORIZED`、`U_terminal^qual=EMPTY`。

本轮结束停止；不自动组装/求解 landing OCP，不运行 NMPC 闭环，不启动任何 PX4/Gazebo/flight node/接触或新校准实验。
