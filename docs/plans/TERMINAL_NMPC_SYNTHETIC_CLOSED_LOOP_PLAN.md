# Terminal NMPC Synthetic Closed-Loop Implementation Plan

日期：2026-09-23

本计划只覆盖 A 路线：ROS-free、已知解析甲板轨迹、contact-point impact-aware Terminal NMPC 的 deterministic nominal offline closed loop。不会启动 PX4 SITL、Gazebo、flight node，不接入 production controller，不发布 body-rate/thrust，不改变 RuntimeControlOwnershipStateMachine，不执行动态真实接触，不进行 prediction uncertainty calibration 或 Contact-Feasible Window 实现。

## 1. Solver API

新增 `TerminalSolveRequest -> TerminalNmpcSolver::solve() -> TerminalSolveResult`。

请求固定包含：

- `x0`
- `previous_control`
- `TerminalNominalParameters`
- `SyntheticDeckTrajectory`
- solver configuration fingerprint / variant switches

结果固定包含：

- semantic status
- raw acados backend status
- elapsed time
- SQP iterations
- KKT max residual
- max discrete dynamics defect
- minimum path / terminal margin
- quaternion norm error
- failure reason
- optional candidate: `z[0..20]`, `u[0..19]`, total cost

只有完整 candidate validation 通过后才返回 `VALIDATED_CANDIDATE` 和 candidate。

## 2. Synthetic trajectory API

`SyntheticDeckTrajectory` 固定为 `EXACT_SYNTHETIC_NODES`，21 个节点，`dt=0.05 s`，`N=20`，包含：

- t0...tN
- epoch
- epoch_origin_s
- source_time_s
- evaluation_time_s
- provenance
- known_synthetic=true
- 每节点 `p_D, v_D, q_ND, omega_D^D, desired e_p/e_v`

解析 generator 至少支持 STATIC、CONSTANT_TRANSLATION、HEAVE、ROLL_PITCH、COMBINED。姿态与角速度由同一解析轨迹生成；不插值、不 SLERP、不读取 Gazebo GT、simulator phase、rosbag 或 production estimator。

## 3. Closed-loop semantics

每周期：

1. 从当前 synthetic UAV state 和 previous applied control 生成当前时刻未来 1 s 的 exact deck nodes。
2. 调用 Terminal NMPC。
3. 只有 `VALIDATED_CANDIDATE` 才应用 `u_0`。
4. plant 使用同一 `TerminalNominalModel::rk4_step(dt=0.05)` 推进一步。
5. 更新 previous_control=`u_0`。
6. 任一非成功 solve 立即以显式失败结束 episode，不生成 fallback command。

该执行只称 `nominal offline closed-loop`。

## 4. Warm-start contract

仅当上一结果为 VALIDATED_CANDIDATE，且 config/model/grid/epoch semantics 相同、请求相邻时允许 warm start。

warm start：

- shift 上次解一节点
- 替换新的 z0=[x0, previous_control]
- 按新 control sequence 重新 roll nominal dynamics
- 最后一控制只作为初值

首次、上一失败/超时/rejected、epoch/config/grid/parameter 改变、请求不连续时 cold reset。warm start 绝不作为 fallback。

## 5. Failure semantics

严格区分：

- INVALID_INPUT
- NOT_CONVERGED
- SOLVER_FAILURE
- INFEASIBLE_WITH_CERTIFICATE
- TIMEOUT
- REJECTED_CANDIDATE
- VALIDATED_CANDIDATE

任何非成功状态 candidate 必须为空。非零 acados status 本身不能被分类为 infeasible；只有独立数学证据才允许 `INFEASIBLE_WITH_CERTIFICATE`。

## 6. Real landing OCP

必须使用冻结问题定义：

- z∈R14=[x10,a4]
- u∈R4
- N=20, dt=0.05 s
- DISCRETE RK4
- stage residual 20D
- terminal residual 15D
- path margins 39D
- terminal margins 42D
- stage contact twist uses u_k
- slew compares u_k-a_k
- a_(k+1)=u_k
- terminal uses a_N=u_(N-1)

backend 固定：CasADi 3.6.7 / acados v0.4.0 commit 43354449192aa51557abda37d1bc17d907077354，SQP + GAUSS_NEWTON + PARTIAL_CONDENSING_HPIPM + MERIT_BACKTRACKING，max_iter=100，QP max_iter=100，tol=1e-8，LM=1e-6，cond_N=5，ric_alg=0。

## 7. Validation

输入在 solver 调用前拒绝：nonfinite state/control、非单位四元数、非法 synthetic evidence、非法参数、节点数/网格错误、缺 provenance、known_synthetic=false、未来 source、stale、epoch<=0/mismatch、wrong horizon、非法 deck node、合同要求拒绝的初始 hard geometry violation。

candidate 只有同时满足以下条件才有效：

- raw acados status=0
- 全解有限
- KKT max <= 1e-7
- discrete dynamics defect <= 1e-8
- scaled path / terminal margins >= -1e-8
- quaternion norm error <= 1e-8
- frozen SO(3) domain
- elapsed <= 1.0 s development deadline

所有 raw signed gap 保留，不裁剪。

## 8. Scenarios

固定 deterministic 场景：

- SYN_STATIC
- SYN_TRANSLATION
- SYN_HEAVE
- SYN_ROLLPITCH
- SYN_COMBINED
- SYN_INFEASIBLE

先用冻结 formulation 的 translation + slow approach 解析 witness 建立首个 positive control，再扩展其余场景。禁止随机搜索可收敛参数。

## 9. Metrics

每周期记录：semantic/raw status、solve time、SQP iter、cost、KKT、dynamics defect、path/terminal margin、contact e_p/e_v/phi/e_omega、4-foot gap/vn/vt、impact vn/vt²/m_eff/J/E/v_sep、u/delta_u、quaternion norm。

episode summary：success/failure reason、max violation、min raw gap、terminal contact errors、max J/E/v_sep、solve mean/P95/P99/max、warm accepted/reset counts。

## 10. Ablation sanity

使用 configuration switches，不复制 solver：

- A-CP：center-relative terminal formulation sanity
- A-PRED：未来 deck trajectory 改为 current-state/ZOH reference
- A-ATT：禁用 terminal attitude/rate objective/constraint channel

只验证开关改变预期数学通道且其余 layout/model 不被静默修改；不要求 P-FULL 必然优于 ablation。

## 11. Tests / regressions

targeted：

- request / trajectory validation
- exact node/grid / epoch/provenance
- cold/warm/warm-reset
- deterministic repeat
- candidate validation
- backend status preservation
- not-converged / solver-failure / infeasible / timeout / rejected separation
- no candidate on failure
- six closed-loop scenarios
- A-CP/A-PRED/A-ATT sanity

regression：

- ContactRelativeState
- TerminalNominalModel
- generated symbolic model
- real acados smoke
- relative_mpc_controller_test
- relative_velocity_mpc_controller_test
- affected package build/test

## 12. Scope protection and exact commit allowlist

保护开始时四项历史 dirty/index state 原样不变。禁止 `git add .` / `git add -A`。提交前后运行 protection checker。

本轮允许修改/新增：

- docs/plans/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_PLAN.md
- docs/results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md
- docs/reference/SYSTEM_OVERVIEW.md
- docs/plans/NEXT_DEVELOPMENT_PLAN.md
- README.md
- src/aruco_precision_landing_cpp/README.md
- src/aruco_precision_landing_cpp/CMakeLists.txt
- src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json
- src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/terminal_nmpc_solver.hpp
- src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/terminal_synthetic_deck_trajectory.hpp
- src/aruco_precision_landing_cpp/src/terminal_nmpc_solver.cpp
- src/aruco_precision_landing_cpp/src/terminal_synthetic_deck_trajectory.cpp
- src/aruco_precision_landing_cpp/test/terminal_nmpc_solver_test.cpp
- src/aruco_precision_landing_cpp/test/terminal_synthetic_deck_trajectory_test.cpp
- src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/CMakeLists.txt
- src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_closed_loop.cpp
- scripts/generate_terminal_landing_ocp.py

若实际需要其他本轮文件，必须保持用途直接相关并在结果报告中明确列出。

## 13. Final result document / commit gate

最终结果写入 `docs/results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md`，逐项使用 PASS/FAIL/NOT_RUN。

仅当 targeted tests、necessary closed-loop gates、affected/full regression、protection、`git diff --check` 全通过时，才能写：

`TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_READY`

并创建精确本地提交：

`feat(nmpc): validate synthetic terminal closed loop`

否则写：

`TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_BLOCKED`

并保留真实 blocker，不制造 readiness。

通过后下一任务唯一变更为：设计并实施 known-trajectory SITL safe-altitude Terminal NMPC shadow/rehearsal 的独立资格化方案；本轮停止，不自动进入 SITL。

## 14. 2026-10-09 精确收敛修复执行协议（编码前冻结）

唯一目标：修复固定 SYN_ROLLPITCH cycle_index=2 的数值阻塞并完成本轮 nominal/offline 验收。不重新实现模型，不进入 readiness audit、SITL、PX4、calibration、production window 或真实接触。

本轮真实 checkout HEAD 起点 `938943a70b11ba569341f5809e6c9a7b82c88e7e`；独立 RUN 为 `build/terminal_nmpc_convergence_20261009_224234/`。原始源码已经在 RUN/baseline 重新 codegen/build，严格复现 warm/cold raw=2、cold SQP=100、KKT=3.96892e-06。此时尚未证明根因。旧 RUN 不覆盖。

### 14.1 顺序与可验证交付

1. 精确失败重放：在第三个请求进入 backend 前保存 request、两个已成功前缀请求及最后已验证 z/u。数字按 IEEE-754 位模式序列化（不 normalize、不四舍五入、不补节点），保留全部 evidence/epoch/provenance/time 字段；对往返后的字节做相等测试。另保存实际初始化 primal/dual 和本次加载生成库 fingerprint。
2. 收敛诊断：给现有 solver 增加每次 attempt 独立 diagnostics，保留 raw、SQP、四种 residual、QP status/iterations、alpha、初始化、reset 理由与耗时。读取固定 v0.4.0 `ocp_nlp_sqp_get` 的 statistics；不启用新版 store_iterates，不改变 solver options。失败 iterate 不进入 candidate/history/control。warm 的 diagnostics 必须在 cold retry reset 前复制。
3. 固定 A/B/C/D 对照，先测量再修复：A=相同成功前缀重建既有合法 warm 状态，目标请求只 solve 一次；B=同一 capsule reset 后 cold；C=全新 capsule 相同 cold 初值；D=只用成功前缀已验证解构造原有 shifted/rerolled primal，但换全新 capsule（干净 dual/QP/globalization），目标只 solve 一次。B/C 的数值初值必须逐位相同。前缀是历史状态重建，单独记录，不算作目标请求的重试。禁止读取失败输出作为下一次初值。
4. 最小修复：只有得到同输入证据后才能修改参数接线、生命周期或确定性通用初始化。任何实验先记录假设，单因素比较；不搜索参数/控制序列。单独检验 generator 默认 variant 与 runtime 覆盖是否有关。
5. 数学/回归：复用冻结 reference/CasADi 数学，检验 FULL/A-ATT 的 stage 和 terminal 各通道、A-CP/A-PRED、dt 单次缩放、控制记忆、合法域 Jacobian。补齐 candidate 初始 x0/a0、nonfinite/KKT、defect/constraint/quaternion/domain/deadline 拒绝测试及失败 history 清除。
6. 提交门：固定六场景（正常各 3 周期=0.15 s，非完整降落）、actual plant 最后状态与预测终端分列；重跑 targeted、generated math、real scalar smoke 和受影响安全 C++ colcon 回归。所有必要门 PASS 并逐文件 protection/index/diff 检查一致才精确本地 commit；否则保留 BLOCKED，不提交假完成。

### 14.2 数学不变性与诊断接口

冻结 x10/z14/u4、deck19/physical33/runtime54、N=20、dt=.05、Hamilton/right multiplication、classical RK4 后归一化和 a_next=u。20/15 residual 与 39/42 margins、所有参数/权重/scales/阈值/backend 数值配置不变。diagnostic 单次入口与 normal solve 共享同一个 Impl/initialize/configure/validate 路径，不创建第二套 solver 或公式。单次入口只选择既定初始化/重置策略，不允许注入任意控制或失败 history。

固定版本公开 `x/u/pi/lam/sl/su/z`，当前问题 sl/su/z 维数为零；没有 `t` 的公开 out_get/out_set，不假装已保存不存在的接口。statistics 列为 iteration,res_stat,res_eq,res_ineq,res_comp,qp_status,qp_iter,alpha（从本地源码核对，QP/alpha 的 row i 对应到达 iterate i 的上一步）。不使用 unsupported API。

### 14.3 本轮实际 allowlist（开始后不得扩展）

第12节是历史初稿范围；本轮只以下清单为准，机器可核验副本在 RUN/allowlist.json，SHA256=`b19439d0b3902aa60c3d8ccc3f2c5e982d4ef90016aeca7d389aa64afb1c1598`：

```text
README.md
docs/guides/TERMINAL_NMPC_OFFLINE_BUILD.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/plans/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_PLAN.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md
scripts/generate_terminal_landing_ocp.py
scripts/generate_terminal_nmpc_ocp.py
scripts/generate_terminal_nmpc_model.py
src/aruco_precision_landing_cpp/README.md
src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/terminal_nmpc_solver.hpp
src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/terminal_nmpc_closed_loop.hpp
src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/terminal_synthetic_deck_trajectory.hpp
src/aruco_precision_landing_cpp/src/terminal_nmpc_solver.cpp
src/aruco_precision_landing_cpp/src/terminal_nmpc_closed_loop.cpp
src/aruco_precision_landing_cpp/src/terminal_synthetic_deck_trajectory.cpp
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/CMakeLists.txt
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_solver_test.cpp
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_closed_loop_test.cpp
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_replay.cpp
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_snapshot.hpp
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/test_landing_contract.py
src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/generated_model_test.cpp
```

config、nominal/contact reference C++ 与 production 代码均在 scope 外，内容/mode/index 不变；allowlist 不是必须修改的清单。保护基线在任何源码/文档修改前已保存：899 个 scope 外文件逐文件 hash/mode、scope 外 index 和四项 protected status/index/content/mode。ignored RUN 只存诊断和构建产物，不提交。

### 14.4 固定请求对照后的一次预注册初值实验 E

A/B/C/D 已全部真实复现 raw=2。B/C 的初值及全迭代统计逐位相同；A/D 的 primal 和求解结果逐位相同。因此本输入不支持 reset/internal-memory 根因。独立单次 cold C-interface 重放与 C++ 残差逐位相同；导数诊断在失败 iterate 附近得到最大 exact/Gauss–Newton 曲率比 2.7302567543，alpha=.7 对应线性化因子 -0.9111797280，与后期 stationarity 约 .911 的缓慢衰减吻合。失败 iterate 只存 ignored diagnostic，不用于任何后续初值。

E 假设：同固定 horizon 坐标下，连续相邻请求的最优控制具有可利用的一阶趋势；由最近两个已验证解作无参数 secant prediction，可减少该慢模态的初始误差。只试一次预定义构造：`u_guess[k] = 2*u_previous[k] - u_older[k]`（k=0..19，对齐 horizon 坐标而非物理绝对时间），顺序投影到既有 control/slew 初始化边界，再从真实 x0/a0 用冻结 RK4 重滚。不存在新 gain、随机搜索、deck-rate guess 或失败 iterate。两个历史解必须同配置/epoch 且连续、通过完整 candidate 门；没有两份历史时仍保留原有初始化。E 先在新 capsule、同一目标 request、原生成库中调用 backend 恰好一次，只改变 primal；不改变优化器算法或数值配置。若仍不能达标，记 FAIL，不借改变 secant 系数、延长迭代或反复失败续算救援。

E 实测 FAIL：raw=2、100 iterations、res_stat=3.6043595613e-06，未修改生产于离线结果的初始化策略，也未继续搜索 secant 系数。

### 14.5 曲率证据后的预注册单次导数预测实验 F

假设：慢模态来自 exact/GN 曲率不匹配，单纯平移/外推控制没有消除该方向的初始误差。可否在不改变 acados 的 GAUSS_NEWTON 配置、不消费失败 iterate 的前提下，用一个已验证解的局部 stationarity 灵敏度作初值预测？本实验只定义一次确定性线性代数步骤，不执行另一套优化器，不迭代或线搜索。

复用 canonical OCP 的 F/r/W，消去动力学得到同一目标 `J(U;request)`（不是新模型/目标）。取上一已验证解的同 horizon-coordinate 控制 `Ubar`，计算 `g_old=grad J(Ubar;old_request)`、`H_old=hessian J(Ubar;old_request)` 和 `g_new=grad J(Ubar;new_request)`。仅在旧解具有严格正的自由不等式余量且 H_old 为有限正定矩阵时，构造 `U_guess=Ubar-H_old^{-1}(g_new-g_old)`；用一次直接线性分解，不使用 damping/gain/可调阈值，不重复校正。随后按原 control/slew 边界投影初值并从新 x0/a0 重滚冻结 RK4，fresh capsule 单次 acados solve，严格沿用原 candidate 门。记录线性预测和 backend 分开耗时，完整 request 耗时必须计入 deadline。若不满足该数学域或失败，则仅保留原 warm/cold 语义，不把失败解续算。实验输入仅来自原 binary snapshot 中的已验证 prefix；诊断失败 iterate 文件不读取。

F 实测 FAIL：raw=2、100 iterations、res_stat=3.5821867285e-06；只保留 ignored 实验记录，不接入 solver，不继续做重复 Newton/失败续算。

### 14.6 终端近接触信息丢失的预注册单因素实验 G

新证据：冻结 impact 函数在上一已验证解的终端给出 `v_n=-8.73277545956e-05 m/s`，但原有 shift-controls + 全 horizon reroll 把本次 terminal guess 变成 `v_n=+0.0126097170894 m/s`。A/D 均会抹去该近接触法向速度信息；E/F 也都依赖全状态 reroll，未专门保留此独立 multiple-shooting 初值量。

G 只修改当前 terminal 节点猜测的 COM 速度，不改 request.x0、u/a、模型、权重、约束或求解器配置：先按原方式 shift 已验证 u 并 reroll，使用同一个冻结 impact evaluator 计算当前终端 `v_n_guess` 和旧已验证终端 `v_n_validated`，再令 `v_G,N_guess += n_deck,N * (v_n_validated - v_n_guess)`。因为冻结定义对 COM 速度的法向投影导数就是 `n_deck,N`，这是确定性的单次分量保留，不是外部优化/参数搜索；不使用失败 iterate、也不重新引入 deck angular-rate guess。只改 N 节点初值，保持 a_N=u_(N-1)，不增加 u_N。

该初值允许存在最后一个 shooting interval 的 dynamics defect；这是初始 primal，不是可执行 candidate。acados 必须在原100次上限和原1e-8 defect/constraint门内真正修复缺陷才可返回。fresh capsule 单次求解与 D 同输入对照，记录改前/后法向速度及初始 terminal defect。先固定请求验证；通过后才准备用于正常 warm 初始化，并保留原 A/D legacy diagnostic 路径供精确回归。冷启动保持原样。

G 实测仍 FAIL：raw=2、100 iterations，res_stat 降为 4.92562020199e-08（相比原 warm 约73倍改善），但 raw=0 是不可放宽的必要门，故不判通过、不接入默认路径。

### 14.7 G 的单因素导出对照 H：只预测终端法向分量

G 证明保留 terminal normal 信息能显著降低慢模态的初始误差；其零阶保持仍不够。H 不更改其它初值，只把 G 使用的旧 `v_n` 常数换为相邻两次**已验证** terminal-normal 量的固定步长一阶外推：`v_n_predict = 2*v_n_last - v_n_older`。两份历史必须同配置、同 epoch、同 origin/provenance，且请求相邻 dt=.05；没有两份合法历史时保持原 shift/reroll。没有新系数或搜索，无失败 iterate。仍只对 terminal COM 速度做一次法向修正，fresh capsule 调用一次原 acados，完整记录结果。该对照是在 G 找到的物理分量上作无参数局部时间预测，不是重新搜索 E 的控制序列 secant 系数。若不能通过则保持 BLOCKED。

H fresh-capsule 实测仍 raw=2、100 iterations、res_stat=1.72007929289e-08，未达原 raw=0 门。补充 H-WARM 单因素对照：重建两个原已验证前缀后，在同一 capsule 上使用完全相同 H primal，只比较已有 globalization/dual state 与 fresh capsule 的影响。两个前缀单独报告，目标请求仍只调用一次；不读取 H 的失败输出。A/D 的旧比较只排除了原 dynamics-feasible reroll 初值下的 memory 差异，不能替代新 terminal-defective 初值的这个对照。

### 14.8 2026-10-10 续接与预注册单因素实验 I

续接使用同一真实 checkout 与原 allowlist/protection baseline；`protection_comparison_resume_20261010_before.json` 逐项比较 PASS（899 个 scope 外文件）。没有遗留构建进程。H-WARM 已落盘，目标 raw=2、100 SQP、res_stat=1.7200792928884212e-08；不能视为成功，亦不接入默认初始化。

I 假设：全 horizon dynamics reroll 的最后一次延拓破坏了上一已验证 near-contact terminal **完整物理状态**，而只保持单个法向速度未保留位置/姿态与其它速度分量的一致性。采用 multiple-shooting 的确定性末端零阶保持对照：其余 z[0..19] 与 u[0..19] 保持原 D 路径逐位相同，仅令 z_N.x = last_validated.z_N.x；a_N 仍等于本次 u_(N-1)。不修改 x0、previous_control、deck nodes 或任何模型/成本/约束/数值选项。不使用已失败 iterate，不加入 gain、阈值、二阶优化或场景条件。尾部初值允许 dynamics defect，但成功 candidate 仍必须通过原 defect<=1e-8、raw=0 和全部其它门。

先在新的 ignored `resume_20261010` 子目录以原 fingerprint 的生成库与同一 snapshot 作一次 fresh capsule 求解，对照 D（原 shifted/rerolled primal）。记录初始 defect、terminal normal、四种残差、逐次统计与完整耗时；不得在失败后对同一解续算。只有固定请求成功才实施通用 warm 初值修复，然后单独重建本轮生成物、精确 C++ replay、六个固定场景、数学与安全包回归。若失败，保留原默认路径并如实收口诊断、回归和 BLOCKED 文档，不通过放宽门或搜索参数制造通过。

### 14.9 2026-10-10 实际执行与剩余门

I 实验已单独运行一次：raw=2、SQP=100，四项残差 `[1.48405128547191e-7,1.1102230246251565e-16,0,1.120547262490726e-14]`，backend 时间 `0.172819908 s`。结果不满足冻结门，不接入默认 solver，不读取失败输出作历史。证据为 `resume_20261010/terminal_state_hold/`。该实验初始 z/u、terminal normal 和库/snapshot hash 已保存；初始 dynamics defect 未单独汇总，只能由保存初值复算，不把计划项写成已测。

本次随后完成当前源码的新 math/landing/scalar-smoke codegen、独立构建、原 lossless snapshot C++ replay 和全 reference 收集。重放入口的 dladdr 确认本次新库，prefix candidate 与 warm 初始化逐位等于原 snapshot；B/C 全数值结果逐位一致，A/D primal 逐位一致且最终残差相同。CURRENT 明确保存 warm→cold 两个失败 attempt，总耗时 `0.347749171 s`，不只报告 cold 时间。

修复了此前新增拒绝路径测试中 acados enum 与 int 混合 initializer_list 的编译错误。补齐闭环日志的实际最终状态/执行时长与预测终端量分离、每次 attempt 完整统计和独立 C++ plant 推进核对；每个已应用控制必须有 validated candidate，失败不产生 state_after 或假命令。将诊断契约与 exact-request promotion 注册为不同 CTest target，二者默认都运行，promotion 仍保持失败。第一次/第二次失败构建日志和最终成功构建日志全部保留。

本次结果：standalone 5/7 CTest PASS，失败为精确请求 promotion 与 ROLLPITCH reference。数学 generated-C 7/7、symbolic 7/7、landing contract 8/8、solver/trajectory/snapshot/拒绝契约 14/14 PASS；closed-loop GTest 3/4 PASS。STATIC/TRANSLATION/HEAVE/COMBINED 各3周期通过，ROLLPITCH 仅2周期，不可行情形0控制正确拒绝；A-CP/A-ATT 两周期成功，A-PRED 显式失败符合消融契约。隔离 colcon 构建与本包安全 C++ 回归完成：487 GTest case / 29 CTest target PASS，原始 colcon 汇总516、零错误/失败/跳过，不是复用旧日志。

主证据索引为 `resume_20261010/evidence_summary.json`，逐 attempt 在 `resume_20261010/replay/`，详细 standalone 输出在 `resume_20261010/standalone/Testing/Temporary/LastTest.log`，独立 colcon 输出在同目录 `colcon_build/` 与 `colcon_*_log/`。只确认 stationarity 是当前失败通道及同输入 reset/fresh 无差异；唯一可修复根因仍未证实。状态保持 `TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_BLOCKED`，本轮不创建完成提交。最终保护比较与 diff check 以当前验证报告为准。

当前执行方法由下节约束，不再预安排新的初值实验；§14 的数字均为历史证据。

## 15. 2026-10-10 residual/iterate 与完整 stationarity 诊断预注册

### 15.1 范围、来源与执行次序

使用原 checkout、原24项 allowlist 和原 protection baseline，新证据目录为 `build/terminal_nmpc_stationarity_20261010/`。开始比较已确认899个范围外文件、范围外 index、四项 protected 内容/mode/index/status 与旧基线一致。旧 RUN/依赖只读。原 `rollpitch_cycle2.bin` SHA256 固定为 `25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250`，不重新构造请求。

先冻结本节，再修改现有 solver/replay/test 的诊断实现并在新 RUN codegen/build。正常策略重建原两次前缀并逐位核对已验证 candidate，然后只对原目标执行现有 warm→reset-cold 策略。A–D legacy replay 入口保留，不重复 E–I。保存原始结果后，才进行零次 solve 的导数求值；最后独立执行六场景、消融、全部 targeted 与已审计安全包回归。任何必要门失败仍为 BLOCKED，不提交。

### 15.2 固定源码与时刻语义

依据本地 acados commit `43354449192aa51557abda37d1bc17d907077354` 的 `ocp_nlp_sqp.c`：关闭 `eval_residual_at_max_iter` 时，第100次更新完成后跳过重新线性化，缓存四残差对应 iterate99，实际 primal/dual 为 iterate100；statistics 第100行四残差沿用99，QP/alpha 列描述99→100的更新。成功退出时残差与输出属于同一 iterate。必须同时记录新生成 C、runtime typed options、实际 dladdr 库路径及 hashes，不能仅依赖默认值。未捕获的 iterate99 primal/dual 标记不可用，不从末态倒推或用 max_iter=1 循环模拟。

该版本 C 接口 `ocp_nlp_eval_residuals` 只调用 `ocp_nlp_res_compute` 汇总缓存，不更新 Jacobian。末态 backend 对照采用同一生成库的独立 evaluation capsule：复制已落盘的实际 final z/u/pi/lam 和原参数/固定边界，调用原版 alias/initialize/approximate_qp_matrices/approximate_qp_vectors_sqp 后求残差。这个 capsule 不调用 NLP/QP solve、不执行 update_variables、不改变任何 options，不将失败输出交给控制器或后续求解。原 capsule、原 raw/status/residuals/statistics 均保持不变；求值前后 out 逐位核对。诊断耗时单列，不混入原请求的求解计时。

### 15.3 完整 stationarity、布局与一致性门

复用 canonical `build_ocp` 的 AD 表达式，不复制物理模型。阶段变量按 backend `[u4,z14]`、终端按 `[z14]`。重建

```text
L = J + sum pi_k^T (F_k(z_k,u_k)-z_(k+1))
      + sum lambda_lower^T(lower-h) + lambda_upper^T(h-upper)
r_stat = grad J + dynamics contribution + nonlinear-bound contribution + fixed-z0-bound contribution
```

原预注册按初始路径约束已接入假设了 `[lb_z0(14),lh(39),ub_z0(14),uh(39)]`。第一次诊断在任何完整 KKT/曲率数字产生前即因实际 lam 长度28而停止（`analysis.log`）。随后新生成 header/C/JSON 与固定模板共同证实：当前 **NH0=0**，初始实际布局只有 `[lb_z0(14),ub_z0(14)]`；中间为 `[lh39,uh39]`，终端为 `[lh42,uh42]`。这是现有初始 path 约束接线缺口，不是可随意补齐的未知乘子。诊断必须按实际 backend 布局重建，另行报告首节点39维物理 margin（由 candidate validator 检查），不能把未接入的约束冒充已接入，更不能先声称这是收敛根因。后续处理该缺口须单独保留修复前后生成物与同输入证据。包含全部 memory 状态、初始14维固定条件及其乘子；不能以 margin>0 为由删除非零乘子。固定版本 `ACADOS_INFTY=1e10`，生成的 `uh=1e12` 在可行性/互补残差中被 dmask 置零，但 stationarity 按真实 adjoint/乘子实现逐项核对，不自行丢弃上界项。保持原 q 的冻结可微延拓，不修补或归一化被测 iterate；stage cost 仅缩放一次 dt=.05。

看到本轮数值之前冻结以下纯诊断一致性阈值：完整 stationarity 向量逐分量误差不超过 `5e-11 + 64*eps*max(1,sum(abs(component_contributions)))`；这是对多个梯度/伴随量抵消时浮点累积的绝对尺度预算，远小于原 candidate 的1e-7门，不替代后者。矩阵重建/分解及 backend GN+LM 比较采用 `1e-9 + 2e-12*max(1,abs(reference_entry))`；切空间动力学一致性采用 `1e-10` 绝对误差。所有阈值在失败时保留，不能事后放宽。

输出完整向量、最大分量 stage/group/name/带符号值，cost/dynamics/constraint/bound 各项贡献，各 stage/变量组最大值，以及与同 iterate backend 全向量/范数的误差。比较 cycle0、cycle1、cycle2 warm 和 cold 的各实际末态。reduced gradient 单独命名，不能代替完整 stationarity。

### 15.4 曲率与 LM

分别保留：实际缓存的 GN QP Hessian（明确其对应 iterate）、末态零次 solve 重算的 GN QP Hessian、multiple-shooting exact Lagrangian Hessian、严格 dynamics rollout 的 reduced-objective exact Hessian。

以实际末态 Jacobian 构造374×80动力学可行切映射 T：delta z0=0，delta z_(k+1)=A_k delta z_k+B_k delta u_k，包含 memory。固定源码实际 LM 为每个 stage 的 `dt*1e-6 I18` 和 terminal 的 `1e-6 I14`，投影必须为 `T^T LM_full T`，不是80维 `LM*I`。缓存QP的投影使用其自身缓存A/B，不能混用末态 Jacobian。末态 GN+LM 与同一 evaluation capsule 的实际 QP矩阵逐项比较后，才解释广义特征值。

对 stage position/velocity、stage attitude/rate、control effort、slew、terminal position/velocity、terminal attitude/rate、impulse J、energy E、separation v_sep，以及真实 pi/lam 的动力学/约束二阶项分别计算 exact/GN 通道矩阵。通道之和必须恢复完整矩阵；沿主导广义特征方向报告带符号贡献。reduced objective 在原 z0 上重新 rollout，只作为独立导数定义，明确其与原末态的 dynamics defect 及 off-stationary Lagrangian 区别，不能替换实际输出。无中间 iterate 时不宣称观测到带符号逐次交替，`1-alpha*lambda` 只作局部线性化线索。

### 15.5 修复、停止与提交门

只修复有同输入测试/导数证据的参数、索引、布局、链接、生命周期或数值稳定性实现缺陷。不修改模型/目标/约束/scales/epsilon、初始化策略、solver配置、场景或candidate门；不运行另一优化器救援，不改变 residual 参数化。诊断口径修正单独验收，不能称为收敛修复。

若完整证据只支持 GN 近似与局部曲率的适配问题而没有已证实的范围内实现缺陷，停止初值尝试，在本计划给出一个尚未执行的单因素数值配置独立资格化方案，保留原冻结配置对照且不修改开发 config。最终收敛仍由原 raw=0、candidate、exact-request、六场景、数学/受影响回归门决定；未全通过时保留代码和证据、禁止完成提交，且不自动进入 SITL/PX4/Gazebo。

### 15.6 本轮实施结论与停止位置

本轮新RUN实际完成三套codegen/build、原snapshot正常策略重放、完整stationarity/curvature诊断和standalone/colcon回归。证据见 `build/terminal_nmpc_stationarity_20261010/stationarity_report.json`、同名NPZ、`replay/`及[evidence说明](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)。原模型/配置/生成器未改，原snapshot前缀candidate与目标初始化逐位一致。

已证实缓存为iterate99、实际输出为100；诊断字段与末态pi/lam采集已修正。独立完整KKT向量与同iterate backend最大误差2.994e-15，最大分量均在terminal `v_G_z`。cycle2 warm/cold末态stat分别3.283900010905838e-6 / 3.616266605194207e-6，均raw2；完整原请求0.345332111 s。点态主导曲率主要来自v_sep残差的非GN项，其次J；实际LM与动力学乘子项已单列。GN+LM/完整Lagrangian/分通道矩阵一致性通过；没有中间primal/dual，不能声称已经观测到交替振荡或证明原配置不可能收敛。

新发现NH0=0接线缺口，严格 `landing_initial_constraint_coverage_gate` 保持红灯；**本轮尚未补接**。这与数值收敛阻塞的因果关系尚未证实，不能直接跳到“没有实现缺陷，只有GN配置问题”的结论。对实际布局的诊断修正不是缺失约束修复。

standalone本轮6/9 CTest PASS、3 FAIL：原exact-request、原完整reference、新NH0覆盖门。分层为27个GTest（25PASS/2FAIL）、21个Python（20PASS/1FAIL）、1个scalar smoke目标。新包级隔离回归487个GTest/29个CTest通过，colcon原始汇总516不是独立GTest数。六场景除ROLLPITCH第三次请求失败外，其余按原要求通过；A-PRED仍为显式求解失败，不能以消融契约PASS改称求解成功。

本轮停止在 **诊断修复完成，收敛未解决，NH0绑定未修复**。保持BLOCKED，不提交，不重试E–I、不执行下面的修改配置solver，也不进入SITL。

### 15.7 已执行：初始path39绑定的最小修复与独立同输入资格化

2026-10-10按§16实际完成：绑定与输入/数学/layout资格化PASS，但原fixed request、完整reference及HEAVE fresh-cold回归FAIL；结果见[验证报告C节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)。本节以下保留原执行协议，不再作为未完成任务；唯一下一任务转至§15.8，本轮不执行。

这是已测生成接口缺口的独立实现修复，不是新的warm-start设计。先读取本轮原始snapshot/生成物hash、完整梯度证据和新增红灯测试；保留当前NH0=0生成库为历史对照，所有新输出在另一个ignored RUN。

修复位置仅为canonical `build_ocp` 的初始约束接线：把**同一现有path39表达式**显式绑定到 `con_h_expr_0`，设置与普通path相同的 `lh_0/uh_0`，不复制模型、不增加物理约束定义、不改权重/参数/scales/epsilon。不同时修改Hessian/LM/globalization/max_iter/tolerance、初始化或scenario。增加函数/导数同输入比较和有效NH0=39、nbx0=14、lam0=106布局检查；stage1–19与terminal布局应不变。已有完整KKT重建必须覆盖新增真实初始path乘子。

必须重新codegen/build，核对dladdr和所有hash；在原固定物理请求及原前缀上记录修复前后结果，不改写旧snapshot。若原前缀candidate或warm初始化无法逐位复现，明确记录差异、各candidate按原数学门复验的结果和正常history接受/拒绝原因，不可关闭原一致性检查、静默更换snapshot或把repaired-path结果充作legacy逐位PASS。原raw0/candidate/完整elapsed门继续有效，两个原promotion门仍需真正通过；一个覆盖修复不能自动宣称收敛修复。

之后运行全部六场景、消融数学通道、失败拒绝/history、完整KKT/曲率、C++ plant及安全包回归。若仍存在未解释的原请求/前缀一致性差异或任一必要门失败，继续BLOCKED，不提交“完成”。

### 15.8 唯一下一任务、尚未执行：Terminal NMPC数值配置独立资格化

状态 **NOT_RUN / NOT_AUTHORIZED_IN_THIS_ROUND**。本轮初始绑定及同输入数学/layout资格化已通过（§16），GN原fixed request及reference仍失败，因此按冻结分支将本节列为下一轮唯一任务。本轮未改开发config、未生成/运行EXACT solver。后续两臂共用NH0=39/lam0=106，不再同时修改绑定；另须覆盖本轮HEAVE相邻请求fresh-cold raw4（QP status3）和A-PRED负raw support gap拒绝语义。

唯一对照因素建议为 `hessian_approx: GAUSS_NEWTON -> EXACT`。现有点态证据为：实际H_L/(GN+LM)主导广义特征值cycle2 cold=2.730253856384，v_sep的exact-GN贡献1.525625432815、J为0.204623528848；未见梯度/生成导数与backend不一致。对照目的是检验被GN遗漏的残差二阶项是否影响固定请求的有限迭代收敛，不预承诺EXACT必然成功。

两个臂使用**完全相同、已独立完成绑定资格化的**物理模型、残差逐项定义、权重、约束、scales/epsilon、RK4/q延拓、初始状态和control-memory、request/scene/seed/周期、solver/依赖版本、max_iter/tol、LM=1e-6、MERIT_BACKTRACKING、cond_N=5、ric_alg=0。只在单独实验清单与新生成目录选择Hessian近似，不覆盖原开发config、原GN库或原结果。原NH0=0/GN证据另外保留，不能把“NH0修复+EXACT”两个差异伪装为单因素。

资格化先做同输入 residual/Jacobian/cost/margin/domain一致性、实际QP Hessian与解析相应Hessian比较、加载库核对，再执行原fixed request的正常策略、全部六场景、消融和安全回归。按同样raw0、KKT<=1e-7、defect/margin/qnorm原门及完整elapsed<=1s验收；保留每个attempt、QP错误、非有限、超时和失败不推进证据。EXACT可能产生不定QP或globalization失败；一旦出现，不追加LM调参、另一优化器、更多迭代或失败续算救援。

EXACT的新结果只能登记为**新数值配置独立资格化结果**。即使通过，也不能追认历史GN配置PASS，不能直接改写总体READY；必须独立审批配置基线迁移，保留原红灯历史、绑定修复证据和新的完整验收记录。该方案不是本轮执行项，SITL/PX4/Gazebo仍不自动启动。

## 16. 2026-10-10 初始 path39 绑定修复协议（本轮编码前冻结）

本轮 RUN=`build/terminal_nmpc_initial_constraint_binding_20261010_222641`。使用同一 checkout、§14.3 原24项 allowlist 与原始 protection baseline；开始比较确认899个范围外文件及四项历史内容/mode/index/status均无差异。旧 convergence/stationarity 两个 RUN 的全部文件/hash/mode已快照，旧库、日志、snapshot只读。原binary snapshot SHA256继续为 `25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250`。

### 16.1 单一修改与资格化顺序

先用未修改源码的 coverage test、只读旧二进制/旧库，向新 RUN 重现 NH0=0、nbx0=14、lam0=28 和 legacy 前缀/初始化逐位关系及原 raw2。随后仅在 canonical generator 将同一 `path_margins` 绑定 `con_h_expr_0`，并复制普通 path 的 `lh/uh` 至 `lh_0/uh_0`。数学定义不变，但实际 backend 约束覆盖改变；不得称两个 backend 问题完全相同。所有新生成物仅经 canonical codegen 产生，不手改生成 C/JSON/header。

重新检查实际 NH0=39、nbx0=14、lam0=106，中间 nh39/lam78、terminal nh42/lam84；无新增变量/slack。核验初始约束函数及Jacobian真实接入、边界逐项相同，dladdr实际加载本RUN库。成本、动力学、终端表达式、参数、场景、求解器选项和初始化策略保持不变。

### 16.2 三类证据不能互相替代

**LEGACY REPRODUCTION**：只读旧artifact运行原前缀candidate、目标完整初始化的逐位断言及MAXITER证据。原断言保留为显式legacy测试/入口；历史失败仍为FAIL，历史失败复现成功不计当前收敛成功。缺旧artifact即具体报告，不重造输入。

**REPAIRED SAME-INPUT REPLAY**：直接读原binary。先对原target分别fresh-cold/reset-cold，使用既有cold构造，严格比较同版本完整初始化与数值结果；跨版本只比较可比较的z/u，实际dual维数分别记录，不补零/截断/导入旧dual。再用正常solve重放两个原prefix并保存新旧candidate逐字段差异和完整validator结果；不要求跨版本输出逐位相同。对原target正常solve，保持全部x0/previous_control/deck/参数/variant/epoch/sequence/time/provenance；由原warm eligibility自然接受或reset，禁止为了warm修改target。将原request编码身份和原snapshot字节往返单独核验。该组不是新控制推进得到的闭环。

**REPAIRED CLOSED LOOP**：从六个原initial_state运行原周期数，每步只应用修复版VALIDATED_CANDIDATE.u0，经独立C++ RK4核对state_after。原fixed target与新闭环第三请求分开，actual final与predicted terminal分开。一个场景失败仍采集其余；失败不推进plant，不生成假命令。

### 16.3 预注册测试与数值门

h0/generated-C/canonical/path39/C++ reference同输入值误差<=1e-9；h0对z/u及既有参数通道AD比较<=1e-9。有限差分沿用 `step=1e-6*max(1,abs(input))`、误差 `3e-6+2e-5*abs(FD)`，不穿越原合法域，不根据结果改门。确定性求值fixture为正常u0、幅值合法但相对a0的thrust slew为1.1倍原上限、thrust幅值31N（超过冻结30N）；不增加求解/搜索样本。验证幅值使用u0、slew使用u0-request.previous_control及对应Jacobian。FULL/A-CP/A-PRED/A-ATT的原语义、特别是初始和path约束不被A-ATT关闭。

完整374维stationarity使用真实新增初始path乘子；依据固定源码/运行时核验 `[lb_z0(14),lh0(39),ub_z0(14),uh0(39)]`，不按总长度猜测。沿用§15.3的逐分量 `5e-11+64 eps*max(1,sum(abs(contributions)))`、矩阵 `1e-9+2e-12*max(1,abs(reference))` 和切空间1e-10门。同一末态primal/dual/导数、20段动力学、初始memory、terminal、dt与实际GN+LM均覆盖；缓存residual99和重算末态100分别保存，不改原raw。这里只重用导数诊断，不运行EXACT配置solver。

当前必要测试不再强制历史Bug永远MAXITER；另保留实际非成功不返回candidate、失败清history及同版本reset确定性。legacy专属断言与当前promotion明确分组，不用skip/WILL_FAIL/过滤必要门制造PASS。当前normal solve继续要求raw0、finite、KKT<=1e-7、defect<=1e-8、margin>=-1e-8、qnorm<=1e-8、SO(3)域、原物理拒绝语义及完整请求<=1s。

### 16.4 回归、停止和提交门

本RUN重跑全部数学/初始runtime/function/Jacobian、original fixed-request promotion、六场景、消融、candidate拒绝、warm/reset/history、snapshot、完整stationarity/时刻和real scalar smoke；再按构建指南隔离colcon build/test/test-result，仅执行已审计安全C++目标。GTest/Python/CTest/colcon分别重新计数，命令、PID、退出码、日志及hash留证。超时先读进程/日志，不重复启动相同构建。

分别登记Binding、Same-input/math/layout、Original fixed-request、Repaired closed-loop、Regression/protection和Overall。任何输入身份/数学/未知layout差异未解释即BLOCKED且不转Hessian；绑定和数学通过但GN收敛失败则写“初始约束缺口已修复，数值收敛仍未解决”，保持BLOCKED、不提交，唯一下一任务为另行授权的§15.8 GN/EXACT独立资格化，本轮立即停止数值尝试。只有全部当前必要门通过才READY并精确本地提交；历史staged HIGH_SPEED不夹带，禁止push。之后唯一下一任务才可变为safe-altitude shadow/rehearsal独立资格化设计，本轮不执行SITL。

### 16.5 实际结束分支：绑定通过，GN数值验收仍BLOCKED

执行结果已写[验证报告C1–C7](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)。Binding/Same-input-math-layout PASS，original fixed-request FAIL（normal warm/reset raw2，完整0.348333290s），repaired reference FAIL（ROLLPITCH只2/3周期），regression FAIL（HEAVE相邻fresh-cold raw4），protection单独PASS。当前standalone为27/30 GTest、30/30 Python、7/10 CTest通过；legacy另1/1；包级新487/487 GTest、29/29 CTest通过。未stage/commit/push，未运行EXACT/SITL或新的初始化实验。

原binary身份与原schema保留，跨版本dual布局差异已解释，原prefix输出变化逐字段留证并按原1e-8 eligibility自然cold/warm；新闭环第3请求不替代原固定请求。首轮两个测试衔接错误已修正并完整重跑，实际数值失败未改判。证据索引在本RUN的`evidence_summary.json`与`actual_results.json`。本轮按§16.4分支B停止；下一任务仅§15.8，不再循环补绑或重试E–I。

## 17. GN / EXACT Hessian 单因素独立资格化（2026-10-10 编码前冻结）

本轮明确授权执行§15.8，不沿用其中上一轮的NOT_AUTHORIZED措辞。RUN=`build/terminal_nmpc_hessian_qualification_20261010_232640/`；同一真实checkout，原24项allowlist及原始protection基线不变。开始比较PASS，原ROLLPITCH SHA256仍为`25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250`。默认GN、production、第三方、旧RUN、历史index不动；本轮任何结果均不stage/commit/push、不启动SITL/PX4/Gazebo。

### 17.1 因素、数学与数值冻结

仅canonical `build_ocp`/CLI显式选择`hessian_approx=GAUSS_NEWTON|EXACT`，默认仍GN。两臂NH0=39/nbx0=14/lam0=106，x10/z14/u4/deck19/physical33/runtime54、20×.05s、Hamilton右乘/原RK4与四元数延拓、a_next=u/terminal a_N、residual20/15、path39/terminal42完全相同。config、模型、权重/scales/epsilon、场景/周期、初始化及candidate门冻结。

固定CasADi3.6.7/acados commit43354449192aa51557abda37d1bc17d907077354。DISCRETE/SQP/HPIPM/MERIT_BACKTRACKING/max_iter100/QP100/tol1e-8/LM1e-6/cond_N5/ric_alg0不变；比较**全部生成JSON有效options**，不是只比较手工清单。固定模板`acados_solver.in.c`在EXACT分支绑定cost/dynamics/initial/path/terminal Hessian并设置exact_hess及exact_hess_cost/dyn/constr；记录其派生变化，不手动关闭模块、不改正则化/globalization/QP容差/warm设置。生成C/JSON/header/库、依赖、输入、源码和runtime链接都留hash。

### 17.2 固定输入及运行顺序

原ROLLPITCH只读原binary/schema及原prefix，不能用新闭环第三请求替代。若旧RUN无无损HEAVE失败snapshot，在任何EXACT求解前，按现有`HeaveAdjacentWarmAndFreshColdHaveSameSolveSemantics`相同GN/NH0=39、C++ RK4及request组装捕获一次：正常成功prefix及完整validator、相邻request、fresh-cold backend调用前的实际初始化、GN warm/cold结果和加载库。使用原snapshot格式，在本RUN保存新HEAVE binary/JSON/hash；不搜索状态制造raw4。未复现时原结果保留，先解释输入/构建/初始化差异，不宣称解决。

顺序：保护/协议 → 最小接线/HEAVE输入冻结 → 两臂独立codegen/build → 无solve数学/实际Hessian门 → 预注册固定输入求解 → 各臂normal策略/自身HEAVE相邻回归 → 六场景/消融/完整standalone → 共同scalar及隔离安全colcon → 保护与结果同步。不同臂独立进程/目录，同一C++源码，不混载同名符号。

### 17.3 零次solve数学与Hessian门

复用canonical表达式、generated C和C++ reference，值/Jacobian/有限差分沿用§16.3，覆盖全部variant、dt一次、control-memory、terminal无u_N。以合法且已验证的prefix样本同一primal/dual先作独立evaluation；失败iterate只用于只读诊断。GN真实QP矩阵对GN+LM；EXACT真实QP矩阵对**完整Lagrangian Hessian+LM**：包含cost、20段dynamics、初始path39、中间path、terminal42，以及真实upper-minus-lower排列/符号。不是只对cost求二阶导。

复用§15.3矩阵`1e-9+2e-12*max(1,abs(reference))`、完整stationarity`5e-11+64eps*max(1,sum(abs(contributions)))`、切空间1e-10；LM为stage dt*1e-6 I18、terminal1e-6 I14，完整空间后投影。GN专属矩阵断言保留，新增EXACT分支；EXACT不要求正定，非正定只报告，不改LM/投影/正则化。实际函数/链接不成立即BLOCKED，不盲跑大量求解。

### 17.4 预注册次数、历史及闭环

每个固定ROLLPITCH/HEAVE request每臂fresh-cold一次、reset-cold一次（4组×2attempt），原cold构造的z/u/pi/lam/runtime逐位比较，同臂reset/fresh结果检查确定性，耗时不要求逐位相同。失败输出不续算。每臂normal-policy各完整重放原prefix序列一次，仅本臂完整VALIDATED_CANDIDATE进入history；prefix差异量化，target.previous_control不变，eligibility自然warm/cold。prefix失败则normal target未到达，不伪造history；独立cold组仍可执行。正常策略包含历史差异，不能冒充严格同初始化对照。

每臂另运行一次自身HEAVE相邻warm/fresh-cold回归。六个原场景各一次，正常reference保持3周期、INFEASIBLE不调用backend；每步只应用本臂candidate.u0，独立C++ RK4校验state_after/final。episode失败立即停止推进，其他独立场景继续；消融沿用原周期及A-PRED“有限成功或明确失败”契约，负raw gap仍拒绝。完整suite的一次回归重复属于复现，不计新增独立实验；明确基础设施错误允许最小修复后以新运行身份重验，旧日志不覆盖。

### 17.5 日志、时刻和成功门

每attempt保存输入/配置身份、raw/semantic、四残差、SQP/QP/status/statistics、initial/final primal/dual、warm/reset原因、backend/完整累计时间及candidate/reason。MAXITER cache99/out100只在固定源码/实际选项支持时使用；QP_FAILURE/MINSTEP等按实际退出点记录，未知字段null/NOT_AVAILABLE，不用0冒充。独立末态导数不覆盖原raw/cache，不调用NLP/QP solve或update。

candidate继续要求raw0、finite、KKT<=1e-7、defect<=1e-8、scaled margin>=-1e-8、qnorm<=1e-8、冻结SO(3)域、原raw gap/physical拒绝及**完整请求含所有attempt和validation<=1s**。1s不是50ms实时性证据。QP失败/非有限/不收敛/candidate违规/超时按该组FAIL保留，不加救援搜索、迭代、优化器或初值实验。

### 17.6 全回归、计数与结束分支

GN/EXACT顺序运行各自全部适用standalone，不skip/WILL_FAIL/禁用必要门；生成数学、初始runtime、真实Hessian/full stationarity、固定promotion/HEAVE、reference/消融/snapshot/拒绝/history/plant必须覆盖。LEGACY复现与共同scalar单列，不充作任一landing成功。隔离colcon按指南§5 build/test/test-result，仅既有已审计安全C++目标；另含ownership独立回归。所有GTest/Python/CTest/包级包装从本轮XML/日志重新统计，不复用旧计数。

比较有效且EXACT全部必要门实际通过才`TERMINAL_NMPC_EXACT_HESSIAN_QUALIFICATION_PASS`；比较有效但有必要门失败为`..._FAIL`；输入/数学/链接等使比较无效或未完成为`TERMINAL_NMPC_HESSIAN_COMPARISON_BLOCKED`。GN失败不改判，不阻止完整比较收口。PASS下一任务仅“将默认离线数值基线迁移到已独立资格化的EXACT，完成配置/文档/完整回归冻结及满足门后的精确本地提交”；FAIL只指定真实首要阻塞的独立后续任务；BLOCKED只修实际对照问题。本轮默认GN与总体BLOCKED均不自动迁移，U_terminal^qual=EMPTY及全部真实资格限制不变，文档同步后停止。

### 17.7 本轮执行收口与分支B

本节协议实际执行完毕，结果为**`TERMINAL_NMPC_EXACT_HESSIAN_QUALIFICATION_FAIL`**，不是生成/链接BLOCKED。新HEAVE snapshot在EXACT运行前以GN捕获，SHA256=`5964302df152a83d0550f0533aa755933bf7120468e91b81387ba6e3849e08a4`；成功prefix样本SHA256=`5ade61c544cda7cb9e300ed9f08ea69276c29b9d991d4289fe8dce4b2bc6f283`。原ROLLPITCH不变，新GN库与绑定修复版逐字节相同。全部有效options仅Hessian模式不同，独立dladdr/ldd与同样本完整Lagrangian/GN矩阵门通过。

预注册fresh/reset各一次：原ROLLPITCH两臂raw2；冻结HEAVE GN raw4、EXACT raw2；EXACT各正常prefix0均raw2，正常target NOT_REACHED，没有用失败history继续。GN reference四场景3/3、ROLLPITCH2/3，EXACT全部五可行场景0/3；两臂INFEASIBLE证书不调backend。自身HEAVE相邻回归GN warm0/cold4失败；EXACT自己的prefix失败，邻接请求无法合法产生。不同normal历史与同初始化cold对照未混淆。

两臂初次full suite已保存，修正两项明确诊断fixture错误后各完整重跑一次：首QP早退的bound dual允许真实0；reduced-adjoint恒等式在相同canonical严格rollout求导，不再混比带defect的另一条iterate。原错误对照/失败日志保留；未改矩阵阈值、backend原始数值、初始化或candidate门。最终GN27/31、EXACT17/31 GTest；两臂44/44 Python、10/13 landing CTest，含legacy/scalar原包装各12/15、exit8。共同新package487/487 GTest与29/29 CTest，ownership70/70与1/1，scalar PASS，legacy重复1/1单列；不能合成“全部PASS”。JUnit截断导致的汇总脚本失败仅改读已落盘完整日志，不触发任何追加求解。

唯一下一任务固定为**EXACT首请求不收敛的部分凝聚曲率前提资格化**，详见NEXT_DEVELOPMENT_PLAN §10。当前cond_ric_alg=1、QP ric_alg=0、NO_REGULARIZE；同合法样本EXACT完整/状态Q非正定、dynamics投影正定，只构成下一核查依据，非已证明的故障根因。本轮不执行新condensing实验、参数/初始化搜索或默认迁移，完整结果/证据见[验证报告D节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)及RUN `actual_results.json`/`evidence_summary.json`。

## 18. 2026-10-11 部分凝聚单因素资格化（编码前冻结）

本次用户GOAL授权持续离线实现与独立测试，覆盖旧§17“本轮结束停止”的轮次限制；SITL、production接管、动态下降/接触、正式采集、实机以及stage/commit/push禁令保持。范围仅A路线数值配置资格化，不迁移默认GN。

输入：原ROLLPITCH binary SHA256=25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250、已冻结HEAVE binary SHA256=5964302df152a83d0550f0533aa755933bf7120468e91b81387ba6e3849e08a4、原正常prefix/六场景/消融，以及原实际cache99 QP矩阵。旧GN/EXACT及依赖只读。输出：新ignored RUN `build/terminal_nmpc_condensing_qualification_20261011/` 的数学比较、生成库、真实链接、完整请求结果、JUnit/XML、命令/退出码/时间和保护结果。

理论：每个凝聚块用线性化动力学建立 `w=T*y+t`，因此精确凝聚Hessian为 `T^T*H*T`；块末状态不计入该块时也必须按实际cond_last_stage处理。固定HPIPM的cond_ric_alg=1平方根路径通过Cholesky递推状态Q，要求被factor的矩阵正定；cond_ric_alg=0使用直接对称矩阵乘，不要求完整状态Q正定。可行控制方向曲率为正不等于完整Q正定。先在原actual cached QP/固定源码独立核查这项前提及两个凝聚矩阵，未证明前提差异则停止求解对照。零次NLP/QP solve，不从失败iterate构造初始化。

单一因素：同一EXACT OCP只将 `qp_solver_cond_ric_alg=1` 改为0，QP自身ric_alg仍0。不改Hessian模块、regularization、LM、globalization、tol、迭代上限、cond_N、数学、阈值、初值、固定请求或baseline。canonical generator提供独立CLI选择，省略参数保持原1，默认config保持GN不变。测试逐字段比较EXACT1/EXACT0完整生成JSON（仅此选项和输出路径不同）及公共generated-C字节一致，保留原GN/EXACT资格化模式。

执行顺序：保护快照及协议→actual QP前提/凝聚数学→最小CLI及测试→math/scalar/EXACT0生成构建→合法同样本zero-solve完整Hessian/导数及配置/链接门→固定ROLLPITCH、冻结HEAVE各fresh/reset一次与正常prefix策略→原全部3周期六场景/2周期消融/自身HEAVE相邻/warm-cold-reset/失败history门→独立安全包级与ownership回归→文档与保护。各操作唯一输出名，不覆盖旧证据；无搜索、重试救援或失败candidate应用。

验收：原raw0、KKT<=1e-7、defect<=1e-8、scaled margin>=-1e-8、qnorm<=1e-8、原raw signed gap与SO(3)域及完整请求<=1s门不变。矩阵门沿用逐元素1e-9+2e-12*max(1,abs(reference))；同时报告本轮预注册的maxabs门，后者不替代原门。actual cache99和out100分开。normal prefix失败标NOT_REACHED，失败清history/candidate为空/plant不推进。数学PASS只说明凝聚一致性；只有固定两请求及全部必要回归PASS才能标独立配置合格。若FAIL，保留具体剩余根因和全部失败，不以3周期smoke称最终方案完成。

## 19. 2026-10-11 可行方向负曲率的独立PROJECT资格化（编码前冻结）

§18已实际运行：固定两请求、六场景、history全部通过，但A-ATT首QP raw4/MINSTEP，仍不合格。原A-ATT输入和末态逐位相同，pi/lam=0、821个不等式均严格内点；cached H的固定delta-z0动力学切空间存在两个负特征值，min=-1.0951920744455088。这是数值QP非凸证据，不声称已重建IPM barrier全部内部原因。

本次用户GOAL授权继续离线修复；保持原EXACT0/NO_REGULARIZE失败、默认GN及全部冻结基线只读。输入为原固定ROLLPITCH/HEAVE、同正常prefix/六场景/消融，以及原A-ATT首QP H/A/B；输出位于同新RUN下独立`project/`，不得覆写`exact/`结果。

唯一因素：相对§18的EXACT0，只改变 `regularize_method: NO_REGULARIZE→PROJECT`。epsilon保持pinned模板/库默认1e-4，不搜索。SQP、EXACT模块、cond_ric=0、QP ric=0、LM=1e-6、globalization、容差/迭代、请求/初值/物理门全部不变。PROJECT在每个stage完整[u,z]和terminal状态Hessian执行 `V diag(max(lambda,epsilon)) V^T`，只改变QP近似，不改变NLP代价、梯度、约束或动力学。它保证该数学QP目标正定，不保证整个SQP或candidate物理可行；不采用更复杂的experimental reduced-Hessian实现。

先以实际固定A-ATT H/A/B零次solve调用pinned PROJECT，与独立NumPy eigenclip按原逐元素1e-9+2e-12*max(1,abs(reference))核验，并证明动力学投影正定、A/B/梯度/约束/primal-dual不变。callback、PROJECT enum2和实际epsilon单列。generated-C和完整JSON单因素门先通过，再执行固定两请求fresh/reset/normal与完整suite；上轮固定初始化逐位相同，失败history仍不消费。

新的zero-solve evaluator将pre-regularization H_L+LM与post-regularization QP H分开；前者继续原canonical AD核验，后者与独立PROJECT参考比较。NLP KKT只来自原代价/约束，不以正则化H改判。所有原收敛、raw gap、plant、1s完整请求门保持。全部必要门真实通过才标该独立配置合格；完整时段/窗口/预测校准/真实PX4仍须后续验收。未stage/commit/push或解锁SITL/接触。


## 20. 2026-10-11 PROJECT stationarity 精度独立资格化（编码前冻结）

§19全部数学/配置门、六场景和消融通过，原ROLLPITCH正常prefix1却raw4；正常target NOT_REACHED。prefix0相对EXACT0 thrust差=-5.78104302e-8，超过原history previous_control逐分量1e-8门，正确cold-reset后失败。其NLP cost差仅-1.34e-13、stationarity=2.33822e-9，支持“相近局部解但停止精度不足以保证控制匹配”的待验证假设，不证明同解或问题已解决。不能放宽history门或更换冻结previous_control。

本次GOAL授权继续单次离线资格化。输入仍原ROLLPITCH/HEAVE、正常prefix、六场景、消融，输出新RUN的独立`precise/`目录，旧`exact/`、`project/`只读。相对§19唯一外部选项因素为`nlp_solver_tol_stat: 1e-8→1e-11`；默认生成仍1e-8，默认GN JSON不迁移。固定pinned acados SQP setter同时将该值传给QP solver；原qp_solver_tol_stat=null，因此实际SQP tol_stat及HPIPM res_g_max均为1e-11。明确记录这一派生效应，不另设QP override。eq/ineq/comp均仍1e-8，max_iter100、QP100、EXACT、PROJECT/epsilon1e-4、cond_ric0/QP ric0、LM、globalization、初始化、请求以及全部物理/candidate/KKT/history/完整请求1s门不变。

先核验全部生成JSON只有该选项及路径变化、公共数学C字节一致、实际运行时NLP四容差和HPIPM四容差与pinned派生值一致；同合法样本零次solve Hessian/梯度/PROJECT及原数学门通过才求解。然后原固定两请求各fresh/reset一次及正常prefix策略、自身HEAVE相邻、六场景3周期/消融2周期和完整standalone原门。新停止精度可能引发更多迭代、MAXITER/MINSTEP/时间失败，任何失败照实保留，不追加tol搜索或修改验收。若全部必要门PASS才认定独立数值配置资格化通过；不等于完整着陆时段/校准窗口/真实接口或触地完成。不stage/commit/push，不启动SITL。


### 20.1 实际收口（不是GOAL最终完成）

§18–20比较均有效、数学及实际链接门通过。EXACT0原固定ROLLPITCH/HEAVE、六场景、history通过，但A-ATT首QP非凸/raw4；PROJECT及精度臂消融通过，原ROLLprefix1正确因history匹配失败转cold后raw4。精度臂prefix0 stat已1.83198e-12、thrust差仍约-5.814e-8，tol假设失败，不继续容差搜索。三臂GTest为30/31、29/31、29/31，Python45/45、47/47、48/48，landing CTest12/13、11/13、11/13；包级487/487及29/29、ownership70/70及1/1通过，不能抵消必要失败。

最终数值状态TERMINAL_NMPC_NUMERIC_CONFIGS_NOT_QUALIFIED，默认GN/总体BLOCKED不迁移。结果/失败/基础设施最小修正/保护见验证报告E节及新RUN actual_results_final.json/evidence_summary.json。GOAL继续，下一最小实现为统一的实际可行方向曲率触发PROJECT，需先独立协议/零solve数学与全原冻结验收；其后固定绝对终端时刻完整离线演练。未stage/commit/push，不接SITL或真实控制。


## 21. 统一动力学可行方向曲率触发PROJECT（2026-10-11 编码前冻结）

输入为当次真实SQP线性化的完整H_L+LM（[u4,z14]、terminal z14）、A/B、initial equality索引与固定options。输出为每callback曲率/决策/错误和QP近似；原NLP、request、物理门及failure/history语义不变。目的为在QP已有正曲率时保留EXACT0数学，在非凸或数值不确定时统一用PROJECT；不依赖scenario、variant、phase、过去失败或GT。此策略仍需实际资格化，不预设它一定收敛。

假设固定N20、nz14、nu4/nuN0、ns0，真实idxb[0][idxe[0][j]]恰覆盖14个初始状态（包含control-memory），所有H/A/B有限。否则记录guard错误并拒绝整个attempt。坐标/单位沿用原nominal状态；H为当前scaled objective的二阶量，决策不使用物理概率。初始齐次方向Z0=0，即便初始等式affine RHS非零也成立。E_k选第k个4维control块，Z_{k+1}=A_k Z_k+B_k E_k；阶段T_k=[E_k;Z_k]、terminal T_N=Z_N，Hred=ΣT_kᵀH_kT_k∈R80×80。仅从lower H镜像到自有buffer，禁止为了分析先写回RSQrq。

固定触发规则：rho=64*machine_epsilon*80*max(1,||Hred||_infinity)。lambda_min>rho时完全不修改QP；lambda_min<=rho时调用pinned PROJECT默认epsilon1e-4。rho是预注册数值不确定预算，不宣称已证明T递推/矩阵乘法/谱算法全链路误差上界；零附近归为数值不确定，不把小正值说成负曲率。PROJECT epsilon是投影下界，不是触发门。投影后重新检查Hred有限及lambda_min>rho；不满足则guard错误。finite/结构/eigensolver错误均fail-closed，不用替代command。

实现落点仅现有terminal_nmpc_solver.hpp/.cpp、offline CMake/test/replay/snapshot/Python及文档，原24项allowlist不扩张。新ignored RUN=`build/terminal_nmpc_curvature_guard_qualification_20261011/`，旧四RUN/固定输入/默认config/model/trajectory/runner只读。新增显式CMake TERMINAL_CURVATURE_GUARD，默认OFF，不进入production包。新control与guarded两臂共用同一标准EXACT/cond0/PROJECT/tol1e-8生成库，仅C++adapter OFF/ON不同。全有效JSON/公共generated数学保持相同；adapter实际身份单列，不假称JSON自带guard。

保留native PROJECT config/opts/memory。每capsule自有首成员标准布局config wrapper完整复制native回调，仅替换regularize/regularize_lhs；context保存qp_in和原native callback，rhs/dual回调保持。precompute/create后安装，析构/recreate先恢复原pointer，fresh独立安装，reset清trace/error。零solve evaluator使用同helper。无TLS/global map，不改第三方/手写generated C。callback noexcept并捕获异常，不跨C抛出；不能直接中止void callback内的QP，因此backend返回后先检查guard error，保留raw但强制语义失败/清history/无candidate，在warm重试或candidate提取之前执行。完整请求仍含guard计算/trace复制及validation，原1s门不放宽。

每callback记录编号、原H/A/B、Hred谱/rho、是否投影、post H（投影时）与错误；编号不是QP solve次数（SQP成功终止前也调用regularize）。solve-end cached H明确为post-regularization缓存；原H_L+LM来自callback入口及独立canonical AD核验，不以修改后H代替原NLP二阶导。冻结binary schema和原snapshot往返不改。

验收顺序：独立保护/协议/构建说明→模块实现→两臂隔离构建→零solve同合法样本与合成QP正/负/零/near-zero等号、NaN/Inf/overflow、错误initial index、重复调用/两capsule/reset/lifecycle门→独立NumPy T/Hred/PROJECT原逐元素矩阵门→同固定ROLL/HEAVE fresh/reset/normal一次与全原六场景/消融/warm-cold-reset/失败history/无plant/完整时间门→新安全包级和ownership回归→文档/保护。另显式FAULT_INJECTION测试guard callback错误而backend raw0时仍拒绝candidate并清history，下一请求自然RESET_COLD；注入不修改QP，不能把注入失败伪装成真实eigensolver故障。所有原阈值/迭代/请求/周期不变，不skip/WILL_FAIL/混合配置。

只有guarded同一配置原全部必要门及新增guard数学/lifecycle/failure实际通过，才标TERMINAL_NMPC_CURVATURE_GUARD_QUALIFICATION_PASS；失败保留实际输入/trace/原raw，无容差/LM/初值搜索。control继续如实保留原PROJECT序列FAIL。PASS只移交完整绝对终端时刻离线演练与数值配置冻结，不等于预测校准/窗口/真实PX4/触地/反弹/50ms实时资格。用户GOAL授权继续离线；不stage/commit/push，不启动SITL/真实控制。


## 22. 固定绝对终端时刻的完整离线闭环（2026-10-11 编码前冻结）

RUN=`build/terminal_nmpc_full_duration_20261011/`。本节只授权 ROS-free 显式合成输入与独立评价；不接在线估计/窗口/控制，不解锁 SITL/PX4/Gazebo、动态下降/接触、正式采集或实机。§21数值资格化及旧证据只读，默认GN/guard OFF、冻结三个对比基线不迁移。新allowlist只在本RUN扩展，旧24项allowlist与Git index不改。

### 22.1 输入输出与缩短时域

原request默认仍20×0.05 s、原21节点预测契约不变。仅新增可选绝对 `fixed_terminal_time_s`；给定时由 `N=round((T-request_time_s)/0.05)` 唯一导出有效区间数，要求有限、1≤N≤20、网格误差≤1e-10，并检查 epoch_origin+node_time[N]=T。原21节点全部校验，再只取前N+1节点提交有效问题；无N0请求。candidate/initial/linearization/event保留原数组容量并携带active_steps，未使用尾部不得作为命令/末态证据。原binary schema不变，写入fixed模式/非20候选必须明确拒绝，避免字段丢失；JSON按有效前缀输出。

每次N改变使用同一只读EXACT/cond_ric0/PROJECT生成库的 create_with_discretization(N, N个0.05)，独立capsule/precompute及guard，先成功建立新实例再detach/free旧实例；禁止hook后调用update_cond_N。cond_N=min(N,5)，所有其它有效solver选项/物理门不变。guard检查实际1..20维度与指针；M=4N，Z0=0，Z(k+1)=AkZk+BkEk，Tk=[Ek;Zk]，HN用ZN，Hred=ΣTkᵀHkTk；rho=64eps M max(1,||Hred||inf)。λmin>rho完全不改QP，否则调用原PROJECT/epsilon1e-4并用原后验门；N20运算顺序与原门保留。N1独立公式为R0+B0ᵀQN B0，A0和S0无贡献。

仅同epoch、同绝对T、相邻序号/时间、同模型/来源/variant且previous_control逐分量≤1e-8并经完整验证的history可用。缩短模式要求前Nprev=N+1，primal精确用旧u[k+1]尾段再从当前独立plant x0重新rollout；新capsule不搬dual/PROJECT内存。滚动模式原尾控hold不变。切换模式/T/异常时钟/reset/任何失败清history或合法cold；失败空candidate、不推进plant、不编造命令。

### 22.2 独立连续plant与评价

只新增offline test目录的terminal_continuous_plant与full_duration runner；不修改已验证nominal model/trajectory generator/旧short runner。DTO与冻结参数可复用，plant/evaluator不得调用原dynamics/RK4/contact/margin/SO3实现。Hamilton wxyz、FRD→NED；p'=v，v'=g e3-(T/m)R(q)e3，q'=.5 q⊗(0,omega)，每0.05 s零阶保持ideal-rate控制；小步RK4中仅R使用归一化q，完整小步后归一化，不翻qw。

主反馈plant每周期10×0.005 s，完整记录200小步；同一命令序列独立20×0.0025 replay，并记录所有共有时刻误差，逐分量p/v及符号不变姿态误差≤1e-9。另独立ZOH解析参考：Ω=skew(omega)，R(t)=R0 exp(Ωt)，J1=ΣΩ^k t^(k+1)/(k+1)!，J2=ΣΩ^k t^(k+2)/(k+2)!；v=v0+g e3t-(T/m)R0J1e3，p=p0+v0t+.5g e3t²-(T/m)R0J2e3，q右乘角速度指数。采用long-double 20项，|omega|dt≤0.13的截断余项明确计算；冻结浮点对照预算1e-10，不能以经验步长一致性冒充严格积分误差上界。

独立analytic甲板 p=p0+v_trans t+heave_sine，R=diag(1,-1,-1)Rx(roll)Ry(pitch)，omega_D=(roll_dot cos(pitch),pitch_dot,roll_dot sin(pitch))。只在独立评价使用truth。接触s_i=r_Bi-r_BG；p_i=pG+RBs_i，v_i=vG+RB(omega_B×s_i)，rho_i=RDᵀ(p_i-pD)，vrel_i=RDᵀ(v_i-vD)-omega_D×(rho_ix,rho_iy,0)，gap=rho_iz。中心ep/ev/姿态log/角速同步与impact完整独立实现；平滑impact定义canonical约束，raw值另报。

Path39和terminal42布局/数值/支持点/参数沿用原理论逐项，不改scaled≥-1e-8和raw gap≥0；保留所有支持点上下界。周期内slew的a为周期前实际控制，末态a_N为最后实际控制，不虚构u_N。ideal-rate跳变记录左右侧。间隔内g''界 M=(AlphaD+OmegaD²)Rr+2OmegaD Vr+AG+OmegaB²|s_i|+AD，AG=g+T/m，Vr=|vG_left|+AGh+VD+OmegaB|s_i|，Rr=|r_left|+Vr h；OmegaD/AlphaD/VD/AD取冻结正弦幅度频率上界。gap低估=min(gL,gR)-Mh²/8-1e-10，footprint同界；用解析参考对照端点。仅称NUMERICAL_INTERVAL_ENVELOPE（未有形式化浮点上界/安全概率）；负低估为UNRESOLVED，不以正采样值制造PASS。

无效plant输入/积分溢出事务性返回失败，输出不变。validated控制实际施加后发生物理违反：保留首个实际违反小步/左右跳变与命令，停止后续命令，记ACTUAL_PLANT_FAIL；不得擦除trace、改称solver失败或fallback。

### 22.3 验收顺序与冻结门

先保护/本协议→实现→纯数学模块→全部N1..20 zero-solve实际capsule/layout/guard/PROJECT与独立NumPy→原N20全必要回归→新缩短生命周期/失败/完整场景→完整证据/文档/保护。未通过N<20数学门不执行缩短求解。

独立矩阵仍逐元素1e-9+2e-12 max(1,|reference|)，谱/rho/触发原门不变；每N正定、完整stage不定但reduced正定、负、零、nextafter below/equal/above rho；N1解析与A/S不变；N20原13非法fixture保留，N1有限A无法tangent overflow明确记不适用、不冒充PASS。actual ric0凝聚按真实块长/保留状态/降序控制重建S/Hcond并核验THT、动态与初始等式降维，不能复用N20偏移。模块测试同时覆盖hover/freefall/3轴指数/q±/非零杆臂/步长收敛/非法参数与事务失败、独立deck/contact/margins原1e-9比较。

完整episode绝对T=origin+1 s，k0..19请求N20..1，固定五原可行场景值与一个原不可达场景，原short三周期/消融两周期测试保留。分别做完整四消融，报告原物理门的真实成败，不以其关闭目标而放宽评价。success仅20合法命令、完整1s、独立plant/replay/解析对照、actual terminal42/raw几何及path39/数值间隔门全部通过，名为PRECONTACT_ENVELOPE_REACHED，不叫触地、反弹或稳定性。无解证书backend/plant调用均0；warm/cold/reset/故障失败清history测试不造假命令。记录每请求/activeN/初值/参数/末态/全部guard事件/raw语义/KKT/全请求耗时/实际小步/全部39与42margin/首违反/interval/replay，完整请求≤1s门不变，另报mean/P95/P99/max，不宣称50ms实时。

隔离standalone按指南§12构建，同只读库和固定依赖；只执行安全离线targets，必要回归失败原样保留。无新增依赖、stage/commit/push。数学/短周期/完整名义precontact通过均不等于总体GOAL；预测校准/不确定性窗口/真实接口/接触过程/冻结baseline完整比较仍独立未完成。

### 22.4 编码核对后的求解前澄清

原diagnose_once(kExistingWarm)要求实际eligible history，无history拒绝而非自动cold。完整runner预先固定：cycle0用kResetCold，其后用kExistingWarm，每请求仅单次backend，无失败救援重试；显式reset-cold对照每周期cold。原solve rolling自动retry保持旧合同。本轮未执行N<20 solve时已记录此澄清。证书/无attempt JSON初始化=null并标initialization_available=false；有效request前缀另附完整21输入nodes/time，所有原输入可复核。

### 22.5 原N20证据兼容修正（新缩短求解前）

本轮原preflight 5/6通过、exit8，唯一失败为新增active_steps改变原validated-prefix整对象JSON身份；matrix/stationarity门仍通过。保留失败log/XML，N20 initialization/candidate对象沿用旧字段（N由21/20容量及外层request/result/attempt追溯），仅N<20对象显式加active_steps；原binary不改、原测试不改、阈值不改。重跑新身份的zero evaluation/preflight后才继续。完整runner新增逐共有时刻finer/解析状态及p/v/姿态误差，保留首物理违反样本；margin差另报告，不替代物理门。故障清单在fault_injection_manifest.json求解前冻结。

### 22.6 完整冻结snapshot身份门

修正initial/candidate后preflight全部6/6通过；original regression的数值/原ROLL/HEAVE/短周期通过，但2项原snapshot整对象身份仍因request/initialization_available元数据失败（14/16 exit8）。原滚动N20 JSON完整payload继续保持旧schema，固定T模式才新增request前缀/完整nodes/初始化available字段；result/attempt/event始终保留实际N/T。不改原whole-equality测试，全部失败保留，最终重建与全原回归重新运行。漏传LD_LIBRARY_PATH的中间harness运行也单独保留exit8，已按指南声明环境修正。新增allN适用故障1029项零solve gate与原13项同时保留。


### 22.7 自动模式/终端时刻失效的补充门（求解前）

原生命周期已通过，但return-N20之前显式reset只证明reset，不能证明自动模式/T变更失效。保留原测试和8条结果；仅追加独立3call fixture：原TRANSLATION初值cycle0固定T=origin+1，实际validated u0及独立plant推进.05后cycle1固定T=origin+1.05，再推进.05后cycle2滚动/null T。三次均N20、相邻时间/序号/实际previous_control完全匹配、无显式reset，排除resize/reset作为cold原因；后两次必须报告mode/T changed，单次RESET_COLD、真实u初值恒等本次previous、pi/lam全0、candidate有效。一次新进程/独立cwd lifecycle_supplement，任何失败保留，不重复完整场景。此前原16门、allN零solve、完整五可行及不可行/四消融结果保持。补充测试产物/patch/source hash单列，独立数学event重新覆盖所有新增记录。


### 22.8 实际收口

`TERMINAL_NMPC_FIXED_T_PRECONTACT_CLOSED_LOOP_QUALIFIED`：五原可行每个20commands/1s/actual42通过；INFEASIBLE零backend/命令/推进；四消融实际3/4，A-CP raw2/NOT_CONVERGED在.25s停止。原42及新增22GTest、48Python、22不同CTest全部通过，安全包487/487与29/29、ownership70/70与1/1。162math/1029fault、177backend记录2100有效event及独立连续actual重算PASS；7注入事件单列。全部基础设施错误保留，不改原输入/阈值。当前只是nominal precontact资格，非真实接触/概率/接口/实时验收。下一未完成模块见NEXT§10，详细结果报告G节；旧N20和全部历史证据保持。
