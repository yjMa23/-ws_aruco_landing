# 移动船舶无人机自主降落系统总览

## 2026-12-01 动态首触后支撑闭合预算（有限独立验收）

封存 seed 0 原配对的独立只读复算显示，首触时对侧净空约 9.6–9.7 mm，1001.820 s 采样卸载、1001.830 s 采样反弹；1001.900 s 最迟 quiet 起点对侧仍 8.17–8.37 mm。反力主导初段 COM 法向分离，姿态伺服和接触力矩均促成低侧分离。纯横滚无接触力矩切片不能外推完整模型不可行，完整支撑可达性为 UNKNOWN。60 pins、18 离线检查和原证据复验通过，未新增实验或科研资格（2/8）。参见[诊断](CONTACT_DYNAMIC_POSTCONTACT_SUPPORT.md)、[验收](CONTACT_DYNAMIC_POSTCONTACT_SUPPORT_ACCEPTANCE_20261201.json)、[同尺度矢量图](figures/dynamic-postcontact-support-20261201.pdf)。

## 2026-12-01 离线 MPC 窗口接口独立验收（有限软件范围）

同版 JSONL schema 1 query/execute 与冻结运行包已独立验收；WAIT 实际推进 50 ms 规划周期（5 ms plant 步长），重新观测与规划，保留原绝对截止。两臂独立构建、边界单测及契约测试通过，另有 Linux x86_64/glibc 2.41 隔离验证，未取得 wlsea1 资格。详见[验收摘要和源码 SHA-256](CONTACT_WINDOW_RL_INTERFACE_ACCEPTANCE_20261201.md)。

固定解析升沉、横摇、偏置落点，seed 0，Tc=1001 s，deadline=1002 s；中心相对与接触点两臂均超时未首触，100 ms/1 s 驻留均未观测。只接受接口与负结果可复现性，不接受物理窗口、预测校准、指定首触脚冲击约束或动态首触后能力；不改变原科研验收项。正式 VRX/PX4 等依赖保留为延期。下文历史记录按各自原日期和适用域解释。

## 2026-12-01 原绝对截止下的动态首触诊断（有限独立验收）

冻结 seed 0 两臂各有 18 条实际终端 u0、20 次捕获采用、200 个捕获采样；Tc=1001 s 至原 1002 s 截止最小 gap 分别只净闭合 2.371/2.342 mm，仍余 1.601/1.647 mm，最大足切速为 0.17694/0.17940 m/s，均未首触、100 ms/1 s 驻留未观测。独立复算六项回归通过，封存结果逐字节一致；侧向推力投影积分与记录 COM 横向速度增量一致。候选分相规格尚不构成联合可行性证明，未修改控制律、未新运行仿真，不增加科研资格。见[诊断与规格](CONTACT_DYNAMIC_FIRST_TOUCH_REACHABILITY.md)、[独立验收摘要](CONTACT_DYNAMIC_FIRST_TOUCH_REACHABILITY_ACCEPTANCE_20261201.md)。

## 2026-12-01 联合首触候选（有界离线独立验收）

从 seed 0 两臂原 Tc=1001 s 的实际交接状态及旧命令出发，分别进行一次固定 SLSQP 搜索；名义 1001.800 s 选脚 gap 为 +6.658e−14 m、−1.876e−14 m，均小于 1e−10 m 数值对照预算的量级，连续首触均 UNKNOWN。独立重建共享库 SHA 一致，6 项回归与同序列复核通过。根处物理门与驻留仍未建立，原实际配对仍为 TIMEOUT；仅接受该有界计算和否定证据。见[方法](CONTACT_DYNAMIC_JOINT_FIRST_TOUCH_WITNESS.md)及[验收摘要](CONTACT_DYNAMIC_JOINT_FIRST_TOUCH_WITNESS_ACCEPTANCE_20261201.json)。

## 2026-12-01 原截止下的解析首触数值见证（有限独立验收）

两臂各仅一次解析末段推力修正，保留原 63 个其他控制量、原初态与物理门。固定 seed 0 已知解析运动，Tc=1001 s、deadline=1002 s；连续预接触数值根括号均为 [1001.7999011230469, 1001.7999017333984] s（约 0.610 µs），首触脚分别为 0、1，根区间重叠不比较先后。独立复算、原约束门、6 项回归、30 件证据校验通过。原实际采用配对仍为 TIMEOUT，100 ms/1 s 驻留未观测。此结果不是已采用闭环、触后支撑、实际冲击力或在线 NMPC 资格，不增加 8 项最终证据验收数。参见[理论和结果](CONTACT_DYNAMIC_SIGNED_CROSSING.md)、[验收摘要](CONTACT_DYNAMIC_SIGNED_CROSSING_ACCEPTANCE_20261201.json)。

## 2026-12-01 固定命令实际采用与动态首触后配对（有限独立验收）

唯一登记的 seed 0 合成配对中，每臂从原实际 Tc 状态出发，采用 16 条封存控制及四条原捕获反馈，一直记录到原绝对截止 1002 s。原评价器报告的实际首触为 1001.7999013725895 和 1001.7999013989250 s，脚 0、1 均与冻结预测一致且在预测根括号内。两臂在 1001.830 s 首次采样到全足离面及反弹，直至截止未观测到再载或四足支撑。100 ms quiet 均为 NOT_MET，1 s 均为 NOT_OBSERVED。原配对的 TIMEOUT 保留。当前独立科研资格仍为 2/8；不构成在线 NMPC 优势、实机着陆或物理窗口资格。参见[封存接触事件、支撑和配对证据](CONTACT_DYNAMIC_CAUSAL_PAIR.md)、[独立验收](CONTACT_DYNAMIC_CAUSAL_PAIR_ACCEPTANCE_20261201.json)、[事件近景矢量图](figures/dynamic-causal-contact-pair-detail-20261201.pdf)。

## 2026-11-18 仓库与闭环证据核验

毕设目标为**面向移动船舶的无人机自主降落，采用预测不确定性感知的 6DoF 动态着陆窗口与面向接触点相对状态的冲击约束终端 NMPC**。目标链为甲板估计与预测 → 动态窗口 → WAIT/COMMIT/RECOVER/ABORT → Terminal NMPC → PX4/Plant 执行 → 安全接触 → 连续驻留或恢复。Rule-based、Relative MPC、PIRMPC 保留为冻结对照。当前执行入口见[下一步计划](../plans/NEXT_DEVELOPMENT_PLAN.md)。

### 最新完整运行与封口

- 本次核验的分支为 `feature/predictive-landing-window`，HEAD 为 `c7a385be83a7782c6bfab0e73c3b3b12cad17f59`。打开仓库时有 45 个未暂存已跟踪文件及 86 条未跟踪状态项，暂存区为空。下述运行结果绑定其原冻结二进制与 Reader。
- 尝试账本末条仍是第 11 次 STATIC diagnostic，2026-11-10 15:35:35（北京时间）登记。仓库及已知证据根未发现后续正式完整结果。原后续检查在 2026-11-11 10:40 停于 `FAILED_CANONICAL_PREPARATION`，集成退出 1，未启动 full/strict，未追加账本。集成要求独立 I/O 审查提供 `integration_ready=true`，现有审查只确认只读代码与原始身份的检查范围，未提供该字段。另有第 12 次目录名的 I/O 探针与固定 Source 的反事实后缀，均无正式登记或完整验收。反事实后缀到达 `Tc+1 s` 并记录首触，其连续驻留证书为 false。参见[尝试账本](../../build/contact_observed_static_20261028/attempts.jsonl)、[集成进程结果](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/normal_slew_actual_failure_20261111/canonical_checks_service_revision1/result.json)。
- 第 11 次在 tick 489/490 对同一接触时刻 `1025.00 s` 连续产生两次 Bound，经反馈确认后 COMMIT，并在诊断 plant 实际施加 489 条 native 接近命令和 10 条 TERMINAL 命令。运行记录有 501 次 Source 请求，严格与 qualified 命令采用均为 0。模型相对时间 `25.00 s` 标记捕获转换，`25.02 s`（绝对 `1025.02 s`，tick 500）停止。外层为 `POSTCAPTURE_FEEDBACK_REJECTED`，续控内部为 `NO_EXPLICIT_REACHABLE_WINDOW`。续控命令 0，首触 `NOT_REACHED`，连续驻留 `NOT_REACHED`。C++ 主进程、proof worker 均退出 0，证据状态为 `COMPLETE_PREFIX`。参见[运行摘要](../../build/contact_observed_static_20261028/diagnostic_11/run_summary.json)、[进程结果](../../build/contact_observed_static_20261028/diagnostic_11/process_result.json)、[接触摘要](../../build/contact_observed_static_20261028/diagnostic_11/method_3_scene_0_contact_summary.json)。
- 冻结独立评价于 2026-11-11 10:39:55（北京时间）自然退出 0，输出 SHA-256 为 `8c92d242d15370c54d43f7c3cfc9528b41c8209c4db9d848aaadc170294f38c6`，与进程封口记录一致。Source 数学阶段 PASS（501 观测、310 发布），组合 Source gate false，Source 消费与接近策略分别被 `FORECAST_CONTINUITY_POLICY_REQUIRED`、`ENTRY_INFORMATION_POLICY_REQUIRED` 拒绝。独立链以 `FIRST_ACK_MUST_USE_ORIGINAL_POINT_FOUR_SUFFIX` 拒绝当前 ACK 证据，physical FAIL，NMPC/capture/continuous UNRESOLVED。原任务上游 FAIL，`offline_static_functional_pass=false`、`full_offline_goal_pass=false`、`landing_success=null`。该诊断按零模型计算延迟推进，同版 actual-strict 为 `NOT_RUN`。参见[独立验收](../../build/contact_observed_static_20261028/diagnostic_11/functional_acceptance.json)、[评价进程封口](../../build/contact_observed_static_20261028/diagnostic_11/functional_evaluation_process.json)。

### 首个阻塞的分类

原事件 4242 记录固定 `Tc` 耗尽且无触地资格，4249–4253 记录恢复请求后的 position feedback 与首个 ACK。4254–4256 记录在 `Tc+20 ms` 使用通过核验的 Source tick 499（观测与起点 `1024.95 s`，5 ms dense index 14，使用时模型年龄 70 ms），当帧 tick 500 为 `WAITING_CURRENT_OBSERVATION`。当前输入为实测 NED COM 与姿态/IMU 反馈，绝对时间与原 Source 域同时受检。上一条实际采用推力 `25.872036 N` 在首个 30 ms 网格仅可下降 `1.8 N`，当时 NED `v_z=-0.14417 m/s`，即仍在上升。16 个候选 `Tc+0.15…0.90 s` 对应 `N=3…18`。参见[原事件](../../build/contact_observed_static_20261028/diagnostic_11/method_3_scene_0_events.jsonl)。

| 分类 | 已核实的结论 |
| --- | --- |
| 候选构造实现 | 原法向续控以等式 KKT 和最大降推力前缀构造请求。该构造未同时满足原推力盒、变化率及中间非穿透不等式。N=3…13 因请求触发 `ACTUATOR_REJECTED`，N=14…18 经 governor 后失去端点见证，记 `NO_SUFFICIENT_ENDPOINT_WITNESS`。实际 16 项均未进入连续审计。 |
| 数学与物理可行性 | 原 `3N+2` 行含推力、变化率、四足非穿透、锁足零间隙、法向速度和预载约束。保存的独立同 ACK 求解在 N=17/18 给出原行数值可行候选，N=3…16 的严格不可行性为 UNKNOWN。连续名义见证有独立局部证据。带现场反馈、误差和最新 Source 的递推可行性与完整物理功能为 UNKNOWN，原运行没有首触或驻留。 |
| 状态与模型失配 | 上升速度、上一条高推力和首步 slew 共同限制剩余可达域。独立隔离后缀记录了名义法向模型退出与后续控制问题，适用绑定 Source 与保存的起点。实际全序列上的模型失配量与安全接触结果为 UNKNOWN。 |
| 交接、时序及评价接口 | 实际恢复 ACK、上一条命令缓存和旧 Source 后缀均已进入调用。现有事件支持续控候选拒绝，未见当次时钟/Source/ownership 入口拒绝。冻结 Reader 从 contact summary 读取两个策略字段，生产端把它们写在 mission summary，导致真实 Source-use 未建立，首 ACK 走旧 point-four 校验；实际来源为 point 14。独立 capture 与 dwell 判定因此未封为通过。strict 50 ms 为 NOT_RUN。 |

实现与证据入口见[法向续控](../../src/aruco_precision_landing_cpp/test/contact_observed_static_offline/observed_normal_slew.cpp)、[独立根因审查](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/normal_slew_actual_failure_20261111/independent_review/root_cause_review.md)、[连续名义见证核验](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/normal_slew_actual_failure_20261111/candidate_reader_actual_qp_check.json)、[固定 Source 反事实后缀](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/normal_slew_actual_failure_20261111/cache_tail_canonical_counterfactual_physics_revision2/result.json)。

### 第 11 次同 ACK 离线回归

- 用原 Source 499 receipt 和冻结 ACK 重跑旧二进制，复现 `NO_EXPLICIT_REACHABLE_WINDOW` 及原 16 项拒绝，回放与旧存档逐字节一致。现行续控在原等式候选全部拒绝后调用已有完整不等式 QP，并逐项保留两次搜索证据。选中 N=17、53 行，首条 governed 推力为 `24.072036 N`，原名义最早根位于 `1025.85 s`。独立 Reader 重建原矩阵、governor 与名义连续根，并拒绝矩阵或求解记录缺失、原拒绝被改写等负例。参见[旧版复现](../../build/contact_ack11_fresh.9KEwXe/old_ack_reproduction_process.json)与[独立控制器回归](../../build/contact_ack11_fresh.9KEwXe/normal_reference_audit.json)。
- 固定原 Source 499，用原 13D plant 局部推进。仅恢复 QP 时，实际首触在 `1025.778670 s`，下一次反馈在 `1025.80 s` 触发 `NOMINAL_HISTORY_MISMATCH`。现行续控用原实测状态与 IMU、原 Source 格点及误差包络核自由飞行模型退出，随后请求已有 PRELOAD。回放施加 19 条命令、经过 930 个 plant 步，独立核对请求与施加的控制、previous 和状态。原前缀接一条局部执行 hold 的派生夹具通过首条采用绑定，Reader 在固定结束时刻尚未到达处拒绝。参见[局部运行](../../build/contact_ack11_model_exit_replay.AuBWcn/physical/result.json)、[独立绑定](../../build/contact_ack11_model_exit_replay.AuBWcn/independent_local_audit.json)与[首条采用回归](../../build/contact_ack11_model_exit_replay.AuBWcn/first_hold_causal_reader.json)。
- 该局部回放在原 Source 覆盖末端 `1025.95 s` 结束。实际首触后的反弹使最长采样 quiet 只有 `5 ms`，结束时四足支撑为 `0 N`。已有原输入推力 cap 探针未取得 489 的 Bound，原 ACK 缓存保持探针在 `NO_SETTLED_PRELOAD_HISTORY` 关闭，连续驻留资格仍待取得。参见[原 quiet 门独立重算](../../build/contact_ack11_model_exit_replay.AuBWcn/quiet.json)与[489 推力交接复核](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/normal_slew_actual_failure_20261111/terminal_handover_cap_actual489_process.json)。
- 独立评价从同一 case 中已绑定到清单的 mission summary 读取两项策略。Window 的请求前和请求后 generation 分别写入。使用原收据与仅补 generation 的派生夹具复核，首 ACK 的 Source 499、dense point 14、`1025.02 s` 与实际 previous 绑定通过，双 Bound 到 COMMIT 的因果审计也通过。Reader 独立核算原 Source 端点越界或垂向速度足以排除 held rollout 的延后记录，要求全部候选均无信息资格。已锁定的 COMMIT 使用经 Source-use 验证的原端点池与唯一 `Tc`，并保持原搜索游标。原独立报告仍为 FAIL，完整运行账本共有 11 条。参见[冻结证据派生回放](../../build/static11_binding_20261118.8wblXA/frozen_source_binding_final.log)、[592 项 Python 测试](../../build/static11_binding_20261118.8wblXA/python_discovery_final.log)与[213 项 GTest](../../build/contact_ack11_fresh.9KEwXe/gtest_evidence/results.json)。

### 2026-11-19 驻留与末段覆盖复核

- 当前传感器逐值重现第 11 次的 501 条存档观测。对两组机体输入复算固定 seed 的后续可见性，tick 500–546 均丢帧。保持原 `Tc=1025.00 s` 时，Source 499 的原 H=1 只覆盖至 `1025.95 s`，固定终点 `1026.00 s` 前不会有新观测接替。参见[传感器复算](../../build/contact_ack11_hold_audit.NGzVhQ/source_horizon.json)。
- 独立 Reader 按实际采用序号限制各普通续控 hold 的起止时刻，允许原反馈区间内分段。将同 ACK 的首条 30 ms hold 延至 `1026.00 s` 的派生负例，旧版通过因果子审计，修订后拒绝 `POSTCAPTURE_HOLD_OUTSIDE_ADOPTED_FEEDBACK`。完整 observed STATIC Python 发现测试 594 项通过。参见[派生负例](../../build/contact_ack11_hold_audit.NGzVhQ/hold_binding_green.json)与[测试日志](../../build/contact_ack11_hold_audit.NGzVhQ/python_discovery.log)。
- 固定 Source 的隔离对照中，`23.25 N` 末推力 cap 保持原窗口的两次 Bound 与 10 条控制权确认后的终端命令，改变 ACK 到达状态。原阻尼后在 `Tc+0.90 s` 改用原 PRELOAD、末段继续同一命令的反事实 plant 回放，独立重算约 119 ms 采样驻留。原能量定理在尾部起点给出 `ENERGY_BOOTSTRAP_NOT_CLOSED`。这一结果使用已保存 Source 和派生 ACK，末 50 ms 属于隔离的物理敏感性试验。参见[控制权与交接回放](../../build/contact_ack11_thrust_sweep.Liv9el/receding_sweep_refined.json)、[采样重放](../../build/contact_ack11_thrust_sweep.Liv9el/cap23.25_preload090_cache_sensitivity/independent_last100_sampled_replay.json)与[原能量门](../../build/contact_ack11_thrust_sweep.Liv9el/conditional_energy_screen_from_23p25_trace.json)。
- 旧归档的更早、较低末推力反事实在 `Tc+0.159 s` 首触，末尾 101 步的初态和命令条件通过原能量定理局部筛查。该筛查以保存的尾部状态及原 `2e-9` 和 `1e-10 s` 半径为条件，仍待证明整段轨迹对尾部初态的包含，并在真实观测任务取得可用的交接。参见[归档反事实条件复核](../../build/contact_ack11_reachability.QUTCIG/retested_archived_counterfactual_energy_tail.json)。
- 归档反事实的原连续核验在 `1025.3714 s` 的足 1 重接触处返回 `INHERITED_ROOT_EXCEEDS_ORIGINAL_ACCEPTANCE_WIDTH`。保存包络内两个独立点轨迹的根已相隔约 `8.56e-11 s`，超过原 `1e-11 s` 接受宽度。缩小首触后约 `2 ms` 的积分步长后，隔离版在再接触二分中点未定时补查严格异号的四分点，用 `5.96e-12 s` 的根区间完成原事件桥，核到本步结束 `1025.3715 s`。同一隔离核仍拒绝原宽包络。参见[原核验结果](../../build/contact_ack11_reachability.QUTCIG/archive_suffix_continuous/result.json)与[隔离单步红绿复核](../../build/contact_ack11_reachability.QUTCIG/root_reactivation_diagnostics/report.json)。
- 隔离回放复用了归档的接近参考与 `14.715 N` 交接上限。在保存的 Source 数学结果下，tick 489/490 对原 `Tc` 两次 Bound，经原 owner 流程实际施加 10 条终端命令，收到 `1025.02 s` ACK。独立复算两组真实传感器输入后发现，低推力分支从 tick 402 起改变机体输入，旧收据在 `SAME_ACTUAL_HARNESS_BODY_INPUT` 处失去绑定。tick 402 已可发布，C++ Source 与独立收据读者均无持久状态恢复入口，现有重建从 tick 0 开始。参见[两分支观测与窗口审计](../../build/contact_ack11_release_prefix.3mCrj8/independent_sensor_and_gate_audit.json)与[Source-only 重放驱动](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/fresh_source_prefix_driver_20261109/v3_staged_storage/source_replay_main.cpp)。
- 隔离版把低推力 ACK 接入归档有限阻尼、原 PRELOAD 和已采用命令缓存保持。局部 plant 施加 19 条续控并通过一次缓存保持到达 `1026.00 s`，独立数值回放取得约 `573 ms` 的采样 quiet，末尾状态条件通过原能量筛查。独立连续前缀从原初态和已施加命令复算首触，`1025.158470 s` 的根区间计入原时钟误差后仍落在原窗口内。相同实现用原冻结 ACK 在 `1025.95 s` 返回 `NO_SETTLED_PRELOAD_HISTORY`。低推力分支仍待绑定新 Source 和贯通固定终点的连续资格。参见[双 ACK 对照](../../build/contact_ack11_cache_integration.g1HHvB/paired_local_runtime_regression.json)、[数值重放](../../build/contact_ack11_cache_integration.g1HHvB/release_prefix_suffix/independent_numerical_replay_verified.json)与[首触前缀 proof](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/first_touch_prefix_result.json)。
- 使用保存数学输入，独立复算低推力分支 11 次求解、10 个采用候选及接近参考，开启低推力策略时旧分支的 11 次求解均因缺少原释放上限行被拒。隔离 Reader 原先可接受末段拒绝和成功保持并存的记录，修订后要求两者互斥，并将拒绝同最后采用、实际保持、plant 停止时刻与摘要绑定。607 项 Python 测试和 12 项选定 CTest 通过。参见[求解与参考审计](../../build/contact_ack11_release_integration.TVsRMz/reader_audit/audit_saved_release_prefix_reader.json)、[Python 日志](../../build/contact_ack11_release_integration.TVsRMz/reader_audit/cache_hold_rejection_discovery.log)与[CTest 日志](../../build/contact_ack11_release_integration.TVsRMz/release_cpp_selected.log)。
- 低推力分支的原固定终点核验接受了 2787 段，在 `1025.3653 s` 的足 0 重接触处返回 `INHERITED_ROOT_EXCEEDS_ORIGINAL_ACCEPTANCE_WIDTH`。独立复算保存包络内两个点轨迹的根，间隔至少 `2.17e-10 s`，超过原 `1e-11 s`。局部小步复核保留同一实际命令与原接受宽度。参见[原固定终点核验](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/result.json)与[两点轨迹根见证](../../build/contact_ack11_reachability.QUTCIG/root_reactivation_diagnostics/cap_on_two_root_witnesses.json)。
- 低推力分支首触后用 `25 µs` 步长推进 `6 ms`，仍在同一重接触处拒绝，两个点轨迹的根至少相隔 `5.86e-11 s`。从同一 `6 ms` QR 帧再推进 `2 ms`，使用 `25 µs` 将同一终点的最大宽度从 `1.15e-12` 缩至 `2.60e-15`。从该 8 ms 前缀按原 `100 µs` 续算，足 0 重接触根区间为 `5.96e-12 s`，原核确证到旧失败步末 `1025.3654 s`。参见[6 ms 回放结果](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/refined_bound_25us/result.json)与[8 ms 旧拒绝步闭合结果](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/refinement_8ms_handoff/result.json)。
- 从已核验末帧续算，原核又确证足 2 接触，在 `1025.37209734205 s` 的足 1 接触步因同一宽度门停止。对该保存包络独立检查，严格根区间约为 `10.032 ps`。隔离复算用严格端点符号收紧前两次足端事件，足 1 再执行同一判号搜索后，`8.941 ps` 的严格桥通过原 `10 ps` 门，并覆盖到该步原终点 `1025.37219734205 s`。到原驻留尾部起点 `1025.899 s` 的包含仍待证明。参见[后续原核结果](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/tail_100us_reuse_after_8ms/result.json)、[足 1 单步诊断](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/tail_100us_reuse_after_8ms/root_diagnostic/result.json)与[隔离红绿结果](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/tail_100us_reuse_after_8ms/root_diagnostic/two_prior_bridges/foot1_red_green/result.json)。
- 从足 1 接触步末再用原核推进 8 段，足 3 根在 `1025.37299734205 s` 起的下一步重现同一拒绝。保存 QR 状态的独立严格判号可达 `8.380 ps`。隔离搜索以 `8.941 ps` 通过原门并传播事件时刻误差，覆盖至原步末 `1025.37309734205 s`，末帧四足均活动。参见[足 3 拒绝](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/tail_100us_from_foot1_green/result.json)与[足 3 单步红绿](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/tail_100us_from_foot1_green/root_diagnostic/foot3_red_green/result.json)。
- 原 Reader 能逐行核对低推力分支首触及此前 706 段，随后因固定按 `100 µs` 查找而拒绝已验证的 `25 µs` 包含段。隔离 Reader 按已绑定的低推力策略从独立首触桥右端启用细分，保留精确 `6 ms`、`8 ms` 分界，逐行复算原命令边界 `1025.20 s` 前的 1375 段。原求解门、根宽门、资源上限和固定终点仍由现有核验器检查。隔离版 612 项 Python 测试通过，12 个原生 GTest 报告含 215 个独立用例。参见[原 Reader 拒绝](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/refinement_8ms_handoff/stock_reader_partition_audit.json)、[真实前缀重算](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/refinement_reader/real_partition_with_checkpoint_result.json)、[Python 日志](../../build/contact_ack11_release_refinement.Jw8ULk/refinement_reader_python_discovery.log)与[GTest 证据](../../build/contact_ack11_local_gtest_evidence.rm44c_a5/gtest_process_evidence.json)。
- 新隔离 Reader 在首触后 `8 ms` 细分分界之后，对未定中点按固定顺序补查严格端点。从足 0 之前的保存帧，沿同一实际命令推进 361 段至原命令边界 `1025.40 s`。足 0、2、1、3 的根区间分别约 `2.980`、`2.515`、`6.706`、`8.941 ps`，各段均按原 `10 ps` 门传播事件时刻误差。真实保存帧回归覆盖原误拒、已接受括区收紧及真实超宽负例，外部证明也须匹配 case 的细分策略。全量 616 项 Python 测试通过。参见[连续四足局部复算](../../build/contact_ack11_directional_reader.3obo7Z/recontact_hold_result.json)与[Python 回归](../../build/contact_ack11_directional_reader.3obo7Z/python_discovery_bound_policy.log)。
- 先前逐事件隔离帧续接到 `1025.4273 s` 时，原核在足 1 的又一次接触前拒绝。独立检查该保存包络中的两点轨迹，根相隔至少 `8.071 ns`；本步需要从前序推导更紧的状态包络。实际累计 3665 段、195,702,180 B，最先触发根宽检查。参见[终态结果](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/tail_100us_from_foot3_green/result.json)与[单步根宽诊断](../../build/contact_ack11_cache_integration.g1HHvB/release_continuous/tail_100us_from_foot3_green/root_diagnostic/result.json)。
- 新隔离 Reader 从原初态和原保持命令完整复算到 `1025.4273 s` 的首次拒绝，3662 段与按保存帧续算逐字节一致，累计 195,488,228 B。保存包络内两点的足 1 根至少相隔 `7.314 ns`。逐行比较显示，原 QR 换基反复放大区间，中心力切换短桥的宽度贡献很小。全程采用经同一逆矩阵核验的非正交 `midpoint(A_end)` 建议，在四足受力阶段放大了缺陷传播，晚接触步因无法证明所有点均已触地而拒绝。只在全足零力证书成立时采用这一建议的隔离对照已推进至 `1025.29 s`，晚根仍待该对照覆盖。参见[原初态逐段比对](../../build/contact_ack11_directional_reader.3obo7Z/initial_checkpoint_row_comparison.json)、[晚根诊断](../../build/contact_ack11_directional_reader.3obo7Z/next_original_hold/root_diagnostic/result.json)、[全非正交换基对照](../../build/contact_ack11_qr_foot3_to_hold_end.ty32msam/result.json)与[零力对照进度](../../build/contact_ack11_zero_force_midpoint.xfwfyho6/progress.jsonl)。
- 用原 Source 库从低推力分支保存的实际机体输入重建 `0..499`，producer 自然退出 0，500 条原始观测逐值匹配，310 帧达到数值发布条件。前 403 帧与第一次隔离重建在统一输出路径并排除计时字段后逐字段一致。新第 499 帧达到数值发布条件，物理细化完成，核到了 14,723 个闭 bin 和 180,790 次查询。它与旧 ACK 引用的第 499 帧有不同原始证据身份。首个独立 `ReceiptSession` 封存了第 359 帧，认可 360 次观测、187 次发布、51,425 个完整问题及 37,400 个连续单元。工具会话在请求第 380 帧时停止，该帧无独立回执或数学拒绝。已用同一原独立读者对新归档从零启动一次本地读验，同一持久进程依次请求第 359 和第 499 帧。最终第 499 帧仍待封存。参见[新独立读验启动记录](/var/tmp/ack11_cap_on_source499.RinF2D/independent499.dxjmUS/started.json)。另从原物理参考复算第 489、490、499 帧的 201 个名义节点，原节点与原回执匹配，新参考均值最大差 `1.081e-12`，三帧的 200 个连续单元时钟及两类原适用标志均一致，数值区间仍有差异。参见[新旧关键帧投影对照](/var/tmp/ack11_cap_on_source499.RinF2D/cap_on_selected_source_input_delta.json)。参见[第 402 帧新旧对照](../../build/contact_ack11_cap_on_source402.KgrVBl/new_old_frame402_audit.json)、[已封存独立回执](../../build/contact_ack11_cap_on_source402.KgrVBl/raw_source_only/source/frame_359/cap_on_local_diagnostic_receipt.json)、[独立读验进度](../../build/contact_ack11_cap_on_source402.KgrVBl/independent_receipt_progress.jsonl)、[生成器退出](/var/tmp/ack11_cap_on_source499.RinF2D/producer_exit.json)与[独立原始谱系审计](/var/tmp/ack11_cap_on_source499.RinF2D/terminal_source499_audit.json)。
- 仅在全足零力时换基的对照自然结束于 `1025.4273 s`。较早四足再次接触的原严格括号均小于 `0.56 ps`。晚足 1 的严格括号为 `102.881 ps`，继承包络中两点轨迹的根至少相隔 `90.625 ps`，仍超过原 `10 ps` 上限。首触后 `8–12 ms` 占先前第一受力段逐步缺陷幅值和的约 `97.4%`，正在按原命令做更细步的同钟对照。参见[终态](../../build/contact_ack11_zero_force_midpoint.xfwfyho6/result.json)、[晚根诊断](../../build/contact_ack11_zero_force_midpoint.xfwfyho6/root_diagnostic/result.json)与[受力段缺陷分布](../../build/contact_ack11_zero_force_midpoint.xfwfyho6/first_force_phase_residual_attribution.json)。
- 用当前隔离版的原法向续控读者重跑第 11 次所引用的 13 个控制器夹具，静态与运动 ACK 的原矩阵和区间要求均通过，18 项损坏和一项错误 PRELOAD 被拒绝。以原路径与上限进行的只读存储快照通过当前记录和 scratch 检查。参见[控制器组件复验](../../build/contact_ack11_controller_applicability.d1mKOs/process_result.json)与[存储快照](../../build/contact_ack11_controller_applicability.d1mKOs/storage_snapshot.json)。
- 从同一已验证 `8 ms` 帧承接原命令，将 `25 µs` 细步分别延长至首触后 `12 ms`、`16 ms`，两路均覆盖原命令边界 `1025.20 s`。该处足 1 间隙包络宽度分别为 `3.169e-17 m`、`2.474e-17 m`，约是原零力换基 `8 ms` 路径的 `12.8%` 和 `10.0%`。`16 ms` 路径的原 80 个粗步分界均精确保留，较 `12 ms` 多计 120 段、9,646,024 B。已核验 `16 ms` 路径前 1615 段的命令、时钟与坐标帧衔接，从 `1025.20 s` 开始按原验收门向固定 `1026 s` 续证。参见[12 ms 对照及前沿绑定](../../build/contact_ack11_refine_8_to_12ms.9DeRgm/ancestry_audit.json)、[16 ms 对照](../../build/contact_ack11_refine_8_to_16ms.g85wxg4b/result.json)与[固定终点续证](../../build/contact_ack11_refine16_to_fixed_end.lxgmmamn/progress.jsonl)。
- 独立读者从同一已核验 `8 ms` 帧重算 `16 ms` 细分及其后至 `1025.2101 s` 的 685 段，逐段重建的规范 JSON 与保存记录字节一致。305 段的换基建议还逐项匹配由零力模式及端点流矩阵重建的精确中点。随后按各自保存前驱与原命令网格逐字节重算足 0、2、1、3 的四次重新接触桥，严格根宽分别为 `0.0175`、`0.0175`、`0.0524`、`0.0698 ps`，均低于原 `10 ps`。参见[前缀复算](../../build/contact_ack11_refine16_reader_replay.sItIsI/result.json)与[根桥复算](../../build/contact_ack11_refine16_reader_replay.sItIsI/first_four_recontact_bridges.json)。
- `16 ms` 路径自然停止在 `1025.4273 s`，累计 3,902 段、234,608,392 B。独立重算足 1 的严格根区间约 `12.398 ps`，保存包络内两条轨迹的严格首根至少相隔 `10.923 ps`，均超过原 `10 ps` 门。已细分的首触后 `8–12 ms` 的局部缺陷幅值和约为 `8.18e-18`，粗步越过首轮力松弛的 `16–22 ms` 约为 `1.78e-16`。参见[终态](../../build/contact_ack11_refine16_to_fixed_end.lxgmmamn/result.json)、[晚根诊断](../../build/contact_ack11_refine16_to_fixed_end.lxgmmamn/root_diagnostic/result.json)与[实际段缺陷分布](../../build/contact_ack11_refine_16_to_22ms.x0wjpty4/residual_attribution.json)。
- 首触后 `8–12 ms` 减半步长，仅使 `1025.20 s` 的足 1 间隙包络收窄 `1.95%`。从保存的 `16 ms` 帧沿同一命令把 `25 µs` 细分延至 `22 ms`，60 个原粗步分界均精确保留，`1025.20 s` 的足 1 间隙宽度为 `1.877e-17 m`，比 `16 ms` 路径窄 `24.1%`。独立读者逐字节复算这次新增的 444 段及终帧，其中重验 228 次零力换基。后者重算通过足 0、2、1、3 的四次早期再接触，随后在 `1025.4273 s` 的晚足 1 重现原根宽拒绝，累计 4,082 段。参见[更早段对照](../../build/contact_ack11_refine_mixed_8_12_16.Jqav3ghe/result.json)、[力松弛段对照](../../build/contact_ack11_refine_16_to_22ms.x0wjpty4/result.json)、[独立重算](../../build/contact_ack11_refine_16_to_22ms.x0wjpty4/independent_replay.json)与[22 ms 路径终态](../../build/contact_ack11_refine22_to_fixed_end.225ik7dd/result.json)。
- 晚足 1 的整盒严格括区为 `10.624 ps`。沿保存仿射包络的一个坐标四等分，各子盒用原固定模式 Taylor 核独立证明左右端异号，完整覆盖得 `9.879 ps`。沿用原接触事件桥和事件时间漂移传播，覆盖至 `1025.4274 s`。下一步足 3 的原搜索在 `10.058 ps` 拒绝，原核在该步更近端点处可证严格括区 `9.531 ps`，同一桥传播到 `1025.4275 s`。隔离后续从两桥的绑定记录续算，原根宽门保持 `10 ps`。四分箱与端点证据仍需接入同版独立评价。参见[晚足 1 分箱](../../build/contact_ack11_refine22_to_fixed_end.225ik7dd/root_diagnostic/affine_cover_result.json)、[晚足 1 桥](../../build/contact_ack11_refine22_to_fixed_end.225ik7dd/root_diagnostic/bridge_result.json)、[晚足 3 桥](../../build/contact_ack11_from_affine_cover._bpuo75u/next_bridge_result.json)与[两桥续证](../../build/contact_ack11_from_second_late_bridge.pa7sh3ew/progress.jsonl)。
- 两桥后按同一原命令新增 203 段，推进至 `1025.4478 s`。足 0 的下一步严格括区约 `31.602 ps`，继承仿射包络内的两条轨迹根至少相隔 `28.117 ps`。保存帧显示，足 1 和足 3 的事件桥后，状态最大分量宽度依次从 `5.79e-13` 增至 `2.75e-12`、`5.79e-12`。在后续正力阶段结束时，足 0 间隙的仿射投影宽度已达 `7.41e-14 m`。该帧超过原门，需从前序事件传播收紧。参见[真实续证终态](../../build/contact_ack11_from_second_late_bridge.pa7sh3ew/result.json)、[足 0 晚根](../../build/contact_ack11_from_second_late_bridge.pa7sh3ew/next_root_result.json)与[两桥前后包络](../../build/contact_ack11_from_second_late_bridge.pa7sh3ew/late_foot0_frame_attribution.json)。
- 从同一 `1025.4273 s` 仿射帧分别传播四个封闭分箱，原 Taylor 核和原漂移传播在足 3 得到全域 `9.004 ps`，在足 0 则为 `23.946 ps`，四箱仍全部拒绝。另从这份早帧选取两个包含角点，各用原区间核严格推进 209 段，两条足 0 根的分离下界为 `4.945 ps`。该下界仅为这两个点的证据，全早帧上界须由连续包含证明。参见[分箱独立复核](../../build/contact_ack11_four_cells_to_hold507.Wl4acHay/cold_audit.json)与[早帧两点核验](../../build/contact_ack11_saved_frame_point_witness.ykRJGG/result.json)。
- 将事件时差作为独立共享坐标的三种单帧对照均在足 0 门失败。另一隔离方法用同一旧模式延拓的足间隙与严格负法向速度界重建事件时差，使用原固定模式 Taylor、全部原 Picard 分支、原逆矩阵验证和事件漂移界。足 3 后，在固定力模式段采用经同核验证的端点流 dyadic 中点换基。该组合沿原命令通过足 1、3、0、2，严格根宽依次为 `9.507`、`9.797`、`9.086`、`8.887 ps`。至原 hold 507 终点 `1025.45 s` 四足均活动，累计 4,317 段、270,134,120 B。从核对过的末帧继续向原固定 `1026 s` 推进。该事件桥与换基策略仍在隔离诊断，须接入最终独立读者并完成同版封存。参见[不保留固定力换基的对照](../../build/contact_ack11_shared_event_drift.b2s8ffmv/causal_affine/result.json)、[通过四次晚根的结果](../../build/contact_ack11_shared_event_drift.b2s8ffmv/causal_no_qr/result.json)与[固定终点续证](../../build/contact_ack11_causal_mode_to_fixed_end.nrg4hzj5/progress.jsonl)。
- 单次搜索对照使用原 `128` 查询上限，四根实际查询数为 `103/103/100/103`。去掉新增计数字段后，235 段数学记录与首轮通过结果逐段一致，衔接同一在跑的 `1025.45 s` 末帧。冷审复核所有仿射帧的连续性并核对 226 段实际端点中点换基。隔离桥行 `endpoint` 仍保存原轴对齐对照值，下一段采用经验证的新仿射帧。最终独立读者需明确区分这两个端点，并重算承接帧。参见[235 段帧链核验](../../build/contact_ack11_shared_event_drift.b2s8ffmv/causal_no_qr/cold_chain_audit.json)与[查询上限和末帧绑定](../../build/contact_ack11_causal_mode_to_fixed_end.nrg4hzj5/bounded_checkpoint_binding.json)。
- 新隔离读者按已绑定的低推力 case 启用单足仿射再触。原核接收精确根端点和有界查询计数，旧轴向结果单列，主端点绑定到下一段真实承接的仿射投影。生产 API 从同一 `1025.4273 s` 帧复算至 `1025.45 s`，235 段数学记录一致，四根查询计数和末帧均精确复现。原始行仅 7 行增加桥证据关联或改变端点表达。同一读者关闭策略重现原拒绝。同一原生命令入口从原初态到此保持边界重算 4,317 段，逐段数学记录、四根查询计数和末帧均匹配，局部固定时间为 `1025.45 s`。参见[原初态重算](../../build/contact_ack11_causal_bound_reader.ycb_muvj/causal_prefix_result.json)。参见[生产 API 实段回归](../../build/contact_ack11_causal_bound_reader.ycb_muvj/actual_slice_regression/green_exact/integration.json)、[逐段对照](../../build/contact_ack11_causal_bound_reader.ycb_muvj/actual_slice_regression/green_exact/comparison.json)与[版本成员核对](../../build/contact_ack11_causal_bound_reader.ycb_muvj/staged_runtime_member_audit.json)。
- 固定力中点换基一直延用的隔离路径在 `1025.571 s` 触发原坐标 Picard 拒绝，保存 5,527 段。实际最后帧的四足模式均为正力，物理管通过，原轴逆范数约 `2.65e5`，重算的坐标系数范数乘原步长为 `2.32`。从同一 `1025.45 s` 末帧切回原 QR 后，生产 API 的下一保持段前 11 行与续证逐字节一致。独立复算确认原 QR 在同一命令和原步长下通过先前拒绝的 `1025.5710–1025.5711 s`，坐标系数范数乘步长降至 `5.82e-6`，Picard 一次迭代即包含。该原 QR 路径自然停止在 `1025.7828 s`，拒绝原因为 `BLOCKED_PROOF_RESOURCE_CAP`。同一命令和原 `100 µs` 步长独立复算下一步，原物理与坐标证明均通过。原格式将累计至 `536,874,344 B`，超出 `536,870,912 B` 上限 `3,432 B`。参见[实际拒绝与独立复算](../../build/contact_ack11_proof_integer_codec_measurement.d1nd0ao7/original_capacity_refusal.json)。参见[原拒绝重现](../../build/contact_ack11_fixed_end_original_qr.trv5g5zc/original_coordinate_picard_red.json)、[下一保持段生产回归](../../build/contact_ack11_causal_bound_reader.ycb_muvj/actual_qr_hold_entry.json)、[同一失败钟的独立复验](../../build/contact_ack11_fixed_end_original_qr.trv5g5zc/original_qr_exact_gate_green.json)与[原 QR 续证](../../build/contact_ack11_fixed_end_original_qr.trv5g5zc/progress.jsonl)。
- 在隔离评价中复现两项外部证明绑定问题。保留原哈希并将 `hold_index` 从整数换成同值浮点时，原字典比较仍接受。带窗口内伪造根的候选在独立轨迹复算失败后，原评价仍可能把首触字段标为通过。修订版对照原重算哈希核对规范候选内容，首触字段须取得独立轨迹通过。原独立轨迹有效而驻留失败时仍保留首触判定。三项定向负例先红后绿，修订版 627 项 Python 测试通过，实际晚根 235 段和 `1025.45 s` 末帧再次匹配。参见[绑定回归](../../build/contact_ack11_case_proof_reader.4i_2201p/case_binding_green.log)、[全量测试](../../build/contact_ack11_case_proof_reader.4i_2201p/python_discovery.log)和[修订版实际片段回归](../../build/contact_ack11_case_proof_reader.4i_2201p/actual_slice_regression/green/comparison.json)。
- 隔离读者由已绑定的低推力策略选择首触后 `6/8/16/22 ms` 四个分界。从 `8 ms` 起，四足模式重算为零力时核对保存帧是否等于精确端点中点。原 QR 写出有力帧。619 项 Python 测试通过，保存实际命令从初态至 `1025.20 s` 的 1,795 段逐字节一致。原完整固定夹具也用上一隔离读者完成 5,447 段独立逐字节重算，公共固定终点 `1015.55 s`。两项各自绑定读者 SHA，正式冻结须用最终读者封存。参见[新读者实际命令前缀](../../build/contact_ack11_zero_force_bound_reader.ixavicx0/actual_prefix_result.json)、[Python 回归](../../build/contact_ack11_zero_force_bound_reader.ixavicx0/python_discovery_final.log)与[原夹具封口](../../build/contact_ack11_pinned_continuous_replay.qXgPpP/result.json)。
- 新增隔离证据格式只在绑定的低推力仿射策略写入，原默认读写继续使用 gzip。对 6,550 段实际前缀的原证书逐包解码，规范 JSON 字节与 SHA 全部一致，计数由 `449,363,264 B` 降为 `276,419,220 B`。原 `1 MiB` 单证书和 `512 MiB` 总 Base64 门仍应用。当前隔离读者的 634 项 Python 测试通过，晚再触 235 行、238 个证书的原字节一致，原拒绝步在同一时钟 `1025.7829 s` 通过，原点查询结果一致。使用原 QR 的隔离续证自然退出并到达原固定终点 `1026 s`，累计 9,819 段、`434,555,092 B`，原上限余量 `102,315,820 B`。独立冷审核对原命令网格、证据 SHA 和末帧，当前隔离解码器另解出切换格式后的 3,269 份证书。参见[局部固定终点证据](../../build/contact_ack11_compact_qr_tail_to_fixed_end.bevl8GPo/result.json)、[独立冷审](../../build/contact_ack11_compact_qr_tail_to_fixed_end.bevl8GPo/cold_audit.json)与[当前解码器复核](../../build/contact_ack11_compact_qr_tail_to_fixed_end.bevl8GPo/native_cross_codec.json)。随后隔离回归复现旧 GZIP 记录在读取单条压缩输入前缺少长度检查，以及超载段仍报告未封存再触事件。修订后两种格式共用长度门，候选解码前核对原累计载荷，再触事件随通过容量检查的记录一同封存。三项定向负例先红后绿，637 项全量 Python 测试通过，原拒绝步再次通过。用此版从同一保存原初态启动 `1026 s` 全证书生成和原驻留独立复算，以及原默认 5,447 段夹具回归。参见[负例日志](../../build/contact_ack11_bounded_replay.T8Lv9JqI/bounded_replay_red.log)、[当前全量测试](../../build/contact_ack11_bounded_replay.T8Lv9JqI/python_discovery.log)与[当前运行闭包枚举](../../build/contact_ack11_bounded_replay.T8Lv9JqI/bounded_version_members.json)。参见[实际前缀全量计量](../../build/contact_ack11_proof_integer_codec_measurement.d1nd0ao7/prefix_result.json)、[原拒绝步回归](../../build/contact_ack11_compact_evidence_reader.ozx4xqxx/actual_resource_step_green.json)、[晚根证书回归](../../build/contact_ack11_compact_evidence_reader.ozx4xqxx/affine_slice_codec_roundtrip.json)、[全量测试](../../build/contact_ack11_compact_evidence_reader.ozx4xqxx/python_discovery_final.log)、[续证进度](../../build/contact_ack11_compact_qr_tail_to_fixed_end.bevl8GPo/progress.jsonl)、[当前同版重算](../../build/contact_ack11_bounded_replay.T8Lv9JqI/native_full/started.json)与[默认夹具同版重算](../../build/contact_ack11_bounded_replay.T8Lv9JqI/legacy_replay/started.json)。
- 用新格式保存的实际原 QR 段覆盖驻留起点 `1025.899 s` 前后各 `100 ps`。原时钟读者复算的状态半径需求约 `2.9751e-10`，原 `2e-9` 半径已足够。原 101 步与实际保持逐样本一致，原条件能量定理通过，计入时钟后的驻留下界约 `101 ms`。该局部结果仍需与同版全程证据合取。参见[实际驻留起点时钟与能量](../../build/contact_ack11_compact_qr_tail_to_fixed_end.bevl8GPo/tail_clock_energy.json)。
- 原准入的只读运行闭包枚举纳入隔离二进制、独立评价及矩阵核等 4597 个成员。隔离副本位于本仓库忽略的 `build/` 下，原 Git 审查入口只发现两份固定支持核文件，未列出隔离变更的评价代码。当前隔离版运行闭包枚举 4,600 项。对照现有 checkout 的 33 项包内差异已分为原生、证明核和证据读者独立审阅，其中 31 项属于运行闭包。最终冻结的原审查门仍待封口。参见[运行身份核对](../../build/contact_ack11_runtime_identity.w235fwvk/runtime_identity_result.json)、[送审源码差异清单](../../build/contact_ack11_bounded_replay.T8Lv9JqI/source_review_inventory.json)及[当前测试夹具身份](../../build/contact_ack11_reader_gate_review.rYCoB0rI/unit_test_fixture_inventory.json)。
- 按当前隔离版本闭包重新执行 12 个原生成的 GTest 进程和 637 项 Python 用例。对照原隔离构建，698 个 C++ 和构建文件及生成入口逐字节一致。215 个原生用例全部通过，其中 12 个为原 strict plant 单元测试。原 13 个续控夹具及 18 项损坏证据负例通过预期判定，错误 PRELOAD 仍被拒。前次第 410 帧资格的原路径与 5,282 个保留成员重新核对通过，33 个 Reader 依赖中 29 个字节一致，另外 4 个保留了实际资格的原字节，数学 SourceVerifier 类语法树一致。历史资格和当前组件均单独记录，正式第 12 次未登记。参见[原生测试](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/gtest.json)、[Python 测试](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/python.json)、[续控夹具](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/controller.json)和[第 410 帧原资格核对](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/source_existing_qualification_recheck.json)。
- 使用原运行 gzip 写法对低推力分支保存的 500 帧、6,390 份 Source 文件只读计量。先用第 11 次实际归档验证两份编解码样本逐字节相同。新前缀实测压缩码流 `4,815,185,691 B`，较原同帧多 `263,381 B`。原根实测可用约 `13.08 GB`，历史完整预留需 `19.30 GB`。保留原各项预留后，实测形态推算在 tick 520 结束时余约 `1.00 GB`，覆盖 tick 600 的场景仍差约 `0.96 GB`。两项均为经验估计，正式资源条件仍待验证。参见[归档计量](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/source_archive_measurement_result.json)和[单次 diagnostic 存储复核](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/standalone_capacity_sensitivity.json)。
- 新增只读日历复核逐条匹配该分支保存的 500 帧可见性、yaw 重捕与发布状态。沿同一 seed 和规则，tick 501–600 中最多 47 帧可发布，余 53 帧无发布。用该日历替换上一笔 54 帧估计，保留原历史各项预留，则完整 30 s 实测形态仍差 `704,355,018 B`。原登记入口的当前单次写入空间门只读核算通过，要求 `2,214,592,512 B`。原运行守门仍为双根 `112 GiB` 持久上限、`2 GiB` scratch 和 `2 GiB` 可用空间及实际写入预留。历史额外容量是规划项。另逐行复核已保存的 9,819 段，压缩载荷之外的行和事件元数据共 `57,712,478 B`。相同局部形态的固定轨迹文件在外层头字段之外，经原 gzip 上界计算约 `561.5 MB`。这些数值用于重新计量单次任务，尚未给出所有未来证据的绝对大小界。参见[固定 seed 日历及空间快照](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/standalone_observation_calendar_capacity.json)和[轨迹证据体积测量](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/terminal_proof_size_measurement.json)。
- 同版长时复算的三条原 systemd 调用均已按 InvocationID、主 PID 和启动时间绑定退出观测。已用短时本地成功进程验证正常退出码的读取，用原 5,447 段已封存正例验证 gzip、证明内部、完整规范 JSON 三种散列及精确首触窗口和驻留下界，用历史第 359 帧封存回执验证 360 个原始 Source 日志及两个前缀散列。当前候选的原完整夹具已在同版 Reader 和连续核上自然退出 0，5,447 段数学记录与原档逐段一致，原精确固定终点 `1015.55 s`。实际退出、原 packet、证明内层散列、gzip 文件散列和 4,600 项版本闭包已核对。原运行根下通过同文件系统硬链接保存了已封存证明和日志。低推力全程驻留与新第 499 帧独立读验继续运行。参见[同版原连续组件封口](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/continuous.json)。参见[原夹具终态核验](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/historical_sidecar_validation.json)和[旧本地 Source 检查点核验](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/historical_source_checkpoint_validation.json)。
- 在原运行根只读执行原 `verify_prerequisites`，用已过期且已用过的第 11 次回执测试同版组件结构。原 Source 路由、版本闭包、原生及 Python 测试、控制器与完整连续夹具检查均抵达显式待审查门，预期返回 `UNRESOLVED_OR_WRONG_VERSION_REVIEW`。把证明内部散列误填为完整 gzip 文件散列的负例在连续组件门返回 `CONTINUOUS_INDEPENDENT_REPLAY_FAILED`。两笔复核保持原账本 11 条，均未调用运行器。参见[准入组件只读复核](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/original_component_gate_rehearsal/result.json)。
- 并行独立审查用保存的 `1025.25 s` 阻尼请求复现独立读者遗漏原四足门。沿同一甲板平移后保持法向反馈，原读者接受足端横坐标 `1.874253 m`，超过原 `1.2 m`。另复现 `−1 mm` 之外的实测 PRELOAD、缺失 `25.948 s` 的拒绝轨迹和复算拒绝后仍保存外部证明。新隔离读者复用原甲板投影、边界及间隙门，核对从原起点连续至拒绝时刻的原始宏步，外部证明须经独立复算后才保存为证明。四个针对性检查先红后绿，49 项定向测试、639 项完整发现、19 条保存续控及独立复审通过。原 12 个 C++ 测试进程的 215 个用例和原 13 个续控夹具再次通过。新闭包与前一版相比只有四个 Python 成员内容变化。原连续证明和能量核逐字节相同，原同版夹具封存文件按其实际数学依赖核对后关联到新闭包。参见[复现日志](../../build/contact_ack11_reader_gate_review.rYCoB0rI/reader_gate_red.log)、[完整测试](../../build/contact_ack11_reader_gate_review.rYCoB0rI/python_discovery.log)和[新闭包下的原连续组件](../../build/contact_observed_static_20261028/ack11_reader_gate_components.fBX5Rxty/continuous.json)。
- 新隔离闭包摘要为 `b57c13e7156d4c03c82a90de3a8fee66bd69e6f915554df1545b09d437b956f0`。最终源码差异清单有 34 项，其中 31 项属于运行闭包，新增一项实测阻尼测试夹具。同一原准入函数复查了新闭包的组件，抵达待审查门。散列层次负例仍在原连续组件门拒绝。账本仍为 11 条，正式运行器未启动。参见[最终源码差异清单](../../build/contact_ack11_reader_gate_review.rYCoB0rI/source_review_inventory.json)和[新闭包准入组件复核](../../build/contact_observed_static_20261028/ack11_reader_gate_components.fBX5Rxty/original_component_gate_rehearsal/result.json)。
- 原生独立复核发现，若末步低推力上限和原限速区间无交集，通用窗口接口会按输入无效处理并可能提前恢复。保存前缀 WAIT 的 1,349 次垂向预筛和 11 个锁定实际请求均有交集，实际锁定请求的最小余量为 `0.003000643 N`。两次 COMMIT 辅助预筛的空交集为原命令再保持一步的假设，未应用末段策略。对应实际请求均通过并采用。结论适用于保存机体输入，重新由 Source 驱动后的实际反馈仍待验证。参见[实际窗口与请求日志](../../build/contact_ack11_release_prefix.3mCrj8/cap_on/method_3_scene_0_events.jsonl)及[末次实际请求](../../build/contact_ack11_release_prefix.3mCrj8/cap_on/method_3_scene_0_tick_499_attempt_0_request.json)。
- 独立复审从保存的 `1025.4273 s` 仿射帧原样重算至 hold 507 末端 `1025.45 s`，235 段、四个桥的严格根、端点投影和下一段帧逐一匹配。另用实际压缩策略截取首座桥及后续段走生产候选复算入口，正确候选通过，轴对齐端点替换和重编码后伪造的严格左端符号均以 `DEFECT_TRAJECTORY_RECOMPUTATION_MISMATCH` 拒绝。四个证明模块在新闭包的散列相同。生产唯一的求根回调使用同一旧模式包络证明端点异号。参见[235 段独立复算](../../build/hold507_proof_review.JtzHvmgj/review.json)与[实段压缩候选正反例](../../build/hold507_proof_review.JtzHvmgj/compact_candidate_review.json)。
- 同一原生命令回放从保存原初态生成至精确 `1026 s` 的完整轨迹包含证明。实际生成耗时 `4374.59 s`，共 9,819 段和 `434,555,092 B` Base64 载荷。证明已写盘，外层 gzip 为 `349,300,934 B`。独立逐段读取验证了文件及内层散列、段间时钟与原 packet/tail 绑定，记录的足 1 首触约在 `Tc+158.469510 ms`。计入原时钟半径后，距离首触窗两端分别至少 `138.469509 ms`、`741.530490 ms`。写盘后进入同一作业的原驻留核独立复算。按最新隔离闭包逐项核对，作业使用的六个连续与驻留模块字节相同。参见[轨迹证明写盘和驻留复算起点](../../build/contact_ack11_bounded_replay.T8Lv9JqI/native_full/verification_started.json)及[写盘证明独立核验](../../build/native_sidecar_identity_review.MW9b8jnh/result.json)。
- 以实际落盘后的可用空间 `12,001,525,760 B` 重新核算原路由。先停止 Source worker 再启动独立评价，按此顺序计入原 Source 归档瞬时预留和独立报告峰值。固定 600 tick 的实测形态中，保留原报告、审查、自由空间和封口预留，余 `299,655,252 B`。连同旧 Source 瞬时预留一起计入评价峰值时余 `20,505,910 B`。原登记单次写入门和原外部 scratch 守门均通过。两笔余量依赖已观测大小，后续实际 Source 帧及同 case 终端报告大小仍待验证。参见[落盘后双根容量核对](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/diagnostic_measured_sidecar_capacity.json)。
- 当前待封口审查证据绑定 31 个有差异的运行成员和 2 个原强制支持核成员，另列运行闭包之外的 3 个差异测试夹具。独立检查两份支持核源文件与原审查及历史实际运行的 16 项测试所用成员字节相符。本次审查仍保留末段空交集的适用范围问题。替入完整待封口清单后，原准入只读复核仍返回 `UNRESOLVED_OR_WRONG_VERSION_REVIEW`。参见[待封口审查证据](../../build/contact_observed_static_20261028/ack11_reader_gate_components.fBX5Rxty/independent_review_evidence_PENDING.json)及[原准入复核结果](../../build/contact_observed_static_20261028/ack11_reader_gate_components.fBX5Rxty/original_component_gate_rehearsal/full_local_review_evidence_result.json)。
- 现版准入再次用第 11 次历史回执核对原 Source 410 的独立数学资格和原外部 `SOURCE_ONLY` 路由。实际账本前 7、9、10 条与各原回执散列相符，当前 11 条完整。后续明确授权可按原追加关系绑定同一历史数学资格，正式诊断仍须产生本次实际 Source 回执并在独立评价中逐帧复算。现版运行器复核全部 4,600 个冻结成员通过。原运行第 11 次至首拒绝的实际运行、独立评价分别耗时 `39221.9975 s`、`29437.4531 s`。现版普通恢复时钟支持一次经明确授权的新 48 小时窗口。按历史单次诊断、评价与封口的保守计划 `145668 s`，再叠加已实测的本地轨迹生成 `4374.59 s` 后，时间敏感性余 `22757.41 s`。同版驻留复算终态和新 case 的实际总耗时尚待验证。参见[单次诊断时钟与 Source 资格复核](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/diagnostic_single_attempt_time_and_source_ancestry.json)。
- 从原 ACK 拒绝与低推力前缀的事件反查到两次 Bound、COMMIT 及恢复 ACK。25,020 个前缀物理步与 503 个实际保持、499 条采用逐一相符。980 个后缀探针步逐条绑定 19 条续控请求和末 50 步 PRELOAD 缓存。首请求用保持结束前的 13D 状态，随后才按原触前理想角速度逻辑置入新命令角速度。两段按实际时钟和命令归并后精确重建连续输入的 518 个保持区间，最后 101 步逐字段重建原驻留输入。现存局部 packet 中的派生原始记录标识与两段原始字节直接拼接的散列不同，生成该标识的规范字节仍未查到。后缀探针以 `confirmed=true` 施加数值命令，正式 case 仍须独立记录 ACK 后 owner、采用序号和实际 Source。参见[从冻结 ACK 至连续证明的命令谱系核验](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/saved_command_tail_lineage.json)。
- 新低推力 Source 独立复算于北京时间 11 月 19 日 06:34:13 封存第 359 帧检查点，实际耗时 `8412.67 s`。重新核对了 360 条原始输入和 360 个原始期刊的文件散列。回执覆盖 187 次发布、51,425 个完整当前问题、205,700 份端点证书和 37,400 个连续单元，九项数学字段与之前封存的第 359 帧一致。随后同一进程开始第 499 帧复算。参见[第 359 帧独立核验](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/fresh_source359_checkpoint_validation.json)。
- 同一个 Source 进程已实际打开第 403 帧原始 Source journal。原读者逐帧同步返回，现已越过旧第 380 帧请求中断点及上一份原始对照的第 402 帧端点。第 499 帧请求仍在运行，最后封存的回执仍为第 359 帧。参见[第 403 帧实时观测](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/fresh_source_transition_after_402.json)。
- 后续实时打开第 404、405、406 帧原始 journal。两组相邻观测的进程 CPU 增量为 `209.97 s`、`214.92 s`，采样间隔 5 s。保存的前 500 帧有 84 帧完成每帧 180,790 次查询的物理细化。若固定日历剩余 47 个可能发布帧也都细化，计 131 帧，历史时间规划按 134 帧估算。样本只用于核对工作量，完整 Source 和正式个案的耗时待验证。参见[晚段 Source 进程观测](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/late_source_live_frame_observations.json)。
- 保存命令的完整原生轨迹与原驻留核合取于北京时间 11 月 19 日 06:47:34 正常退出 0。封存检查器重验实际进程身份、证明文件、原输入、精确首触窗和驻留合取，确认从原末 101 个宏步取得连续驻留下界约 `100.999999800 ms`，通过原 `100 ms` 门，状态半径 `2e-9`、时钟半径 `100 ps`。本地生成、写盘、独立复算和驻留合计实耗 `9113.18 s`。保持旧单次诊断保守计划全部预留并另加本地全证明实耗后，普通 48 小时钟的敏感性余约 5 小时。当前原登记写入门与 scratch 门通过，按实测形态的 600 tick 分阶段存储余约 `299 MB`。结论覆盖保存命令的点初态模型，正式 case 的实际 Source、采用事件、独立评价和封口仍待取得。参见[连续驻留封存核验](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/native_full_sidecar_validation.json)及[终态资源复核](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/diagnostic_native_composition_resource_snapshot.json)。
- 固定观测 STATIC 范围的同版独立代码审查已封存为 `PASS`，保留通用短窗空交集误分类的适用范围。保存的 1,349 次 WAIT 预筛和 11 个真实终端请求无该拒绝，两次辅助预筛均未成为实际终端请求。代码若在新工况触发会撤销见证并恢复，原首触和驻留验收门继续要求同一实际轨迹。原 `verify_prerequisites` 用已过期且已消费的第 11 次历史回执重新核对完整组件，返回新闭包与二进制一致。账本仍为 11 条。参见[范围明确的同版审查](../../build/contact_observed_static_20261028/ack11_reader_gate_components.fBX5Rxty/independent_review_scoped.json)及[原组件门只读结果](../../build/contact_observed_static_20261028/ack11_reader_gate_components.fBX5Rxty/original_component_gate_rehearsal/all_components_historical_scope_result.json)。
- 后续复核用保存的 PRELOAD 在 `−1.5 mm` 复现独立读者的普通实测请求误拒。普通 C++ 请求使用原 `−2 mm` 穿透门，末段缓存使用原 `−1 mm` 门。新隔离版分别传给共享四足投影。两项定向例、51 项关联测试、641 项完整 Python 测试及归档 19 条续控与缓存通过。冻结闭包仅两个 Python 成员内容变化，原生 ELF 和连续数学核逐字节相同。原 215 项实际 C++ 结果按相同构建输入复核，13 个控制器夹具与 18 个破坏负例重新执行。新闭包摘要 `4681c1990bd75464407417529868ffddf6726a8366cdcafceea08008fd236196` 的独立审查和原组件准入只读复核通过。参见[误拒复现](../../build/contact_ack11_reader_original_gap.mNHu2Dg3/reader_gap_red.log)、[新范围审查](../../build/contact_observed_static_20261028/ack11_reader_gap_components.kDdr4vgj/independent_review_scoped_final.json)和[新同版组件复核](../../build/contact_observed_static_20261028/ack11_reader_gap_components.kDdr4vgj/original_component_gate_rehearsal/result.json)。
- 新低推力 Source 于北京时间 11 月 19 日 12:35:22 封存至第 499 帧。主进程以 `0` 退出，保留服务呈 `active/exited`。按实际服务生命周期核对原进程标识，重验 500 条原始输入和 500 个原始 journal。回执覆盖 310 次发布、85,250 个完整当前问题、341,000 份端点证书和 62,000 个连续单元，第 499 帧原时域止于 `1025.95 s`。将新回执接入保存 ACK 的原状态、时钟和 previous，局部探针实际施加 19 条续控及一个末段缓存，980 个宏步独立重算通过，首触仍在 `1025.15846951 s`。新推力与旧轨迹最大差约 `3.62e−12 N`，完整轨迹与驻留重新绑定这组实际命令。参见[Source 终态核验](../../build/contact_observed_static_20261028/ack11_local_component_checks.f8vT24xN/fresh_source499_validation.json)、[请求与缓存独立审计](../../build/contact_ack11_fresh_source_suffix.fxmB8NRC/independent_request_review.json)和[13D 数值复算](../../build/contact_ack11_fresh_source_suffix.fxmB8NRC/independent_numerical_replay.json)。

- 接入新回执后的连续复算于北京时间 11 月 19 日 12:58 启动。在 `1025.02 s` 对齐原 ACK 全状态和 previous，26,000 个原始宏步重建为覆盖 `1000–1026 s` 的 518 个命令保持区间。原连续证明确切覆盖到 `1026 s`，含 9,819 段，载荷 `434,330,532 B` 低于原 `512 MiB` 上限。独立核对唯一首触根，计入原 `100 ps` 后距原窗两端 `138.470 ms` 和 `741.530 ms`。同一进程于 15:28:53 自然退出 `0`，生成、写盘和独立复算实耗 `9010.13 s`。末 101 步的连续驻留下界为 `100.999999800 ms`，通过原 `100 ms` 门，保留原 `2e-9` 状态半径。结论覆盖固定实际命令的点初态模型。正式运行仍待明确授权，账本为 11 条。参见[新输入与版本绑定](/var/tmp/contact_ack11_fresh_source_continuous.au2Mc3uq/input_binding.json)和[首触及驻留封存核验](/var/tmp/contact_ack11_fresh_source_continuous.au2Mc3uq/sealed_validation.json)。
- 本地复算封口后，原准入闭包再次核对实际 ELF 和 4,600 个成员，均匹配已封存的同版审查。原登记写入和外部 scratch 两项空间检查通过。用新证明实测的 `349,125,283 B` 估算 600 tick，原归档与独立评价按运行顺序约余 `219.6 MB`。同时预留全部旧归档瞬时峰值的敏感性差约 `59.5 MB`。48 小时按原计划再计两次本地证明实耗中较高者，余约 `5.0 h`。这些估计使用保存轨迹和原日历，正式耗时与证据体积留待同次实测。参见[封口后资源只读复核](/var/tmp/contact_ack11_fresh_source_continuous.au2Mc3uq/resource_recheck_after_seal.json)和[同版审查](../../build/contact_observed_static_20261028/ack11_reader_gap_components.kDdr4vgj/independent_review_scoped_final.json)。

- 第 12 次单次诊断经明确授权后，于北京时间 11 月 19 日 16:36:19 启动，账本登记 12 条。正式入口通过原资源检查和同版组件核验，实际启动使用同一个冻结 ELF 及 4,600 项运行闭包。生产与独立评价的共同截止为北京时间 11 月 21 日 16:36:19，按服务实际启动时间起算。当前已启动原 ROS-free plant 和 Source worker，正式结果以同次验收和退出记录为准。参见[启动及时间绑定](../../build/contact_observed_static_20261028/attempt_12_authorization_20261119/launch_identity.json)和[正式运行命令](../../build/contact_observed_static_20261028/diagnostic_12/command.json)。
- 第 12 次生产与 Source worker 于北京时间 11 月 20 日 03:24:17 封口，均自然退出 `0`，运行闭包检查通过。两帧原窗口确认 `Tc=1025.00 s`。逐步核对 26,000 个实际 plant 宏步与 523 个 hold，确认 489 条原生位置、10 条捕获前终端 NMPC 和 19 条 ACK 后续控命令均实际采用，最后 50 步保持末条已采用缓存。唯一数值首触为足 1，时间 `1025.1584695097488 s`，落入原首触窗。末 101 个宏步持续记录接触，固定终点 `1026 s`。独立评价已用同一截止时刻启动，连续驻留和正式功能结论待该进程封口。参见[生产终态](../../build/contact_observed_static_20261028/diagnostic_12/process_result.json)、[实际控制记录](../../build/contact_observed_static_20261028/diagnostic_12/method_3_scene_0_events.jsonl)和[原物理摘要](../../build/contact_observed_static_20261028/diagnostic_12/method_3_scene_0_contact_summary.json)。
- 第 12 次独立功能评价于北京时间 11 月 20 日 14:10:11 封口，Source、Source 使用、接近策略、NMPC、捕获、物理、连续证明及上游八个阶段均同案通过。原连续证明含 9,819 段，精确覆盖至 `1026 s`。首触根计入原 `100 ps` 后，距原窗口两端 `138.469510 ms` 和 `741.530490 ms`，末 101 步的连续驻留下界 `100.999999800 ms`，通过原 `100 ms` 门。正式服务同一进程于 14:10:41 自然退出 `0`，实耗 `77662.348124 s`，账本仅登记一次第 12 次。终态重跑原功能准入核对且通过，4,600 项冻结闭包与同版审查一致。参见[独立验收报告](../../build/contact_observed_static_20261028/diagnostic_12/functional_acceptance.json)、[连续轨迹证明](../../build/contact_observed_static_20261028/diagnostic_12/functional_acceptance.trajectory.json.gz)和[服务退出记录](../../build/contact_observed_static_20261028/attempt_12_authorization_20261119/observed-static-diagnostic-12-20261119.service.exit_observed.json)。

### 算法模块与证据层级

模块测试与合成验证列记录历史证据的原适用范围。“完整闭环”指 proposed 的观测驱动全任务。“动态接触”指 proposed 在动态甲板上实际安全首触及驻留。“实时性”指该模块所属链的实际完整调度资格。

| 模块 | 已实现 | 已保存模块测试 | 已保存合成仿真 | 完整闭环 | 动态接触 | 实时性 |
| --- | --- | --- | --- | --- | --- | --- |
| `deck_motion_estimator` | 6DoF 估计及预测 shadow | 11/11 历史通过 | 五类观察预测轨迹，Marine shadow 回放 | 估计/来源有组件证据 | NOT_RUN | 全链未资格化 |
| Prediction uncertainty | 误差集合、Source 证书与收紧 | 12 项收紧及独立 39/42 代数通过 | Singer 495 校准/500 测试，最小未来位置半径 49.232 mm，原注册 Source H=0 | STATIC Source 数学 PASS，消费 gate FAIL | NOT_RUN | 全链未资格化 |
| `predictive_landing_window` | 生产 shadow 及离线四态消费 | 既有 window/protocol 回归通过 | Marine 12 条 shadow 安全观察，离线五类有限演练 | STATIC 确认及 COMMIT 已发生，整链 FAIL | NOT_RUN | 历史演练有超期，同版 strict NOT_RUN |
| `contact_relative_state` | 接触点刚体位置/速度/姿态映射 | 37/37 历史通过 | 解析与模型夹具通过 | 仅前缀，首触未到达 | NOT_RUN | 全链未资格化 |
| `contact_terminal_candidate` | 终端请求、独立约束审核及私有 Bound | 23/23 历史通过 | 五类 KnownSynthetic Bound | 489/490 Bound，完整任务 FAIL | NOT_RUN | 模块采样 max 26.807 ms，同版 strict NOT_RUN |
| `terminal_nmpc_solver` | ROS-free 模型、约束与 acados 求解 | 模型 16/16、工具链 smoke；历史求解器回归 | 五类名义 precontact 用例 | STATIC 有实际命令采用，独立 NMPC 元数据 UNRESOLVED | NOT_RUN | 名义 167 次完整请求 max 270.373 ms，同版 strict NOT_RUN |
| `terminal_nmpc_closed_loop` | 名义 runner 与观测 STATIC plant 链 | 历史闭环与负例有回归 | 五类一秒任务到 precontact | 第 11 次 FAIL，10 条 TERMINAL 实际采用 | NOT_RUN | actual-strict NOT_RUN |
| Runtime ownership / handover | ROS-free 状态机、请求/反馈及首命令守卫 | 70 个 standalone、434 个包测试历史通过 | 已知合成有模式 ACK/ADOPT | STATIC 终端与恢复反馈已出现，独立 ACK 契约 FAIL | NOT_RUN | actual-strict NOT_RUN |
| PX4 command interface | 旧 TrajectorySetpoint 与终端离线映射/资格合同 | 旧链运行与离线合同测试 | 旧 baseline 有独立 SITL 工况证据 | Proposed body-rate/thrust PX4 接管 NOT_RUN | NOT_RUN | 目标平台 NOT_RUN |
| Contact / touchdown / dwell evaluator | 13D 重放、足端事件与连续驻留独立评价 | 4 项评价器及 12 项 plant 历史测试通过 | 27 条合成轨迹/18 个首事件，历史 KnownSynthetic STATIC 有条件性首触与连续证明 | STATIC observed 独立 physical FAIL，capture/dwell UNRESOLVED | 合成接触夹具已测，动态着陆任务 NOT_RUN | actual-strict NOT_RUN |

历史模块证据见[状态与求解器准入](../results/TERMINAL_NMPC_IMPLEMENTATION_READINESS.md)、[终端候选](../results/CONTACT_TERMINAL_CANDIDATE_VALIDATION.md)、[合成闭环](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)、[窗口协议](../results/CONTACT_WINDOW_OFFLINE_PROTOCOL_VALIDATION.md)、[不确定性收紧](../results/CONTACT_UNCERTAINTY_TIGHTENING_VALIDATION.md)、[Singer 校准](../results/CONTACT_SINGER_JOINT_CALIBRATION_VALIDATION.md)、[控制权](../results/RUNTIME_CONTROL_OWNERSHIP_VALIDATION.md)、[接触评价器](../results/CONTACT_POSTCAPTURE_EVALUATOR_VALIDATION.md)。

## 历史执行快照

以下结论按其记录日期、冻结版本及原验证范围阅读。各段内的“当前”“运行中”和计划入口均指当时的状态。2026-11-18 核验结果与执行入口见上文。

当前执行更新（北京时间11月11日07:59）：原359帧参考点质量恢复及同序0—410完整Source数学核验已通过；第11次真实运行也已独立即时核验Source至499。实际489/490两次终端Bound、COMMIT及10条TERMINAL命令采用已经发生；原运行在捕获后的模型25.02秒因NO_EXPLICIT_REACHABLE_WINDOW停止，未到达实际首触或驻留。原独立完整评价仍在原冻结版本运行，4594成员刚重新逐SHA核同，最终报告尚未封口。当前隔离修复包括完整不等式QP恢复、推力交接及接近参考、测得模型退出后的有限阻尼、终端JSON双分区布局及末50ms已采用缓存保持；后者显式不刷新采用时间、不扩展Source域。最终隔离版623项Python、18项normal C++、21对象/2归档的编译链接及分项独审已通过；局部反事实后缀到Tc+1不能替代真实降落。持久检查服务已实际启动等待旧评价自然封口，然后才核原冻结、集成及执行当前主线全套检查；当前尚未集成或登记第12次。新完整运行还须实际双FS、完整功能/strict/评价/视频预算与原起点192h时钟准入。完整功能、原50ms严格运行和最终视频均未完成；原初态、seed、30秒、Source1e-9、39/42及全部物理门保持。以下旧记录按原时间与版本保留。


## 本次最新组件与待验收结果（2026-11-09）

最新执行事实：第三个独立读者已于2026-11-09 09:27 UTC从零启动，同一原ReceiptSession顺序请求359/400/410；本次0—359阶段现已独立核验通过：360观测、187发布、51425完整当前P、205700端点证书及37400连续cell；实际核验8392.953650529991秒，回执SHA36530cd3a3f43b585705b067175464f93db7a9546405a5067e8b014651e3c41e。该进程随后于12:23:29 UTC被监督器中止，Root实际14299 exit1、reader−15，400未完成且无数学拒绝。实际HOME free32066088960B低于完整未来预算加原scratch需求32075910361B约9.82MB；此前正确预检后又发生额外HOME占用增长，未定位118MB突增的唯一写入方。359真实通过回执及全部三次失败均保留。正在实现显式授权的EXT实际scratch布局：总2GiB scratch和112GiB/两FS各2GiB floor及全部F/S/eval/video预算保持，旧Root scratch历史纳入同一scratch总cap；资源组件现已实际通过556项Python及六文件独审，Source库d05与数学Verifier原字节保持。第四次独立读者已于2026-11-09 13:21:36 UTC实际从零启动（Root工具76280，child775553），顺序请求359/400/410；其后执行工具host generation失效，原会话76280无法续接，主机已无child775553或匹配controller；目录仅started和BEGIN359，未生成process/result/failure记录及新数学回执。退出码和信号未知，不能记自然0、已知exit1或数学拒绝。已新增不可覆盖的基础设施中断记录；第五次独立读者现已于北京时间2026-11-09 22:55由用户级systemd临时持久服务实际启动，固定InvocationID与实际controller/child PID已记录；本次持久读者0—359已实际独立通过：360观测、187发布、51425完整P、205700全局端点、37400连续cell，8511.421471922979秒；新回执SHAbeefd4bb0be33af360376fefe30fe44c7fd77765f025600b8f2aa87450fe4de8，Root封口/28依赖核对一致。同进程0—400也已实际独立通过：401观测、226发布、62150完整P、248600全局端点、45200连续cell及33228485物理行，增量核验2834.7223342260113秒；新回执SHA6ef43ae9a58878a3f533ceeb3d89a1eb14e7f5dce39691b99f0ae1144180eacb，Root封口及32项当前依赖核对一致。同一原ReceiptSession已于北京时间11月10日02:34完成0—410：411观测、234发布、64350完整P、35053743物理行、257400全局端点及46800连续cell，另117784闭bin、1446320严格upper、1600物理cell与1608实际姿态节点；最后阶段1760.1695560489898秒，最终回执2459473B/SHAe8d7303acc776d8efedc99f9c99b57b2495ae32d3086772dc798323b3cf55452。读者自然0、同一服务真实CLD_EXITED/0，Root重核三个阶段封口/当前依赖及原始OS查询后创建退出观察和同字节规范别名。全程未冻结或重启。完整Source数学前缀已通过；完整降落与50ms资格仍未完成。首次实际Full10准入因完整四阶段需273534秒、旧72h授权只剩197275秒而拒绝；测得每个完整case预算29669166052B，正在依据实际可用空间核布局和追加有限墙钟授权，不能以只改数字宣称准入。启动前真正两FS检查除全部未来预算、原floor及EXT未消耗scratch后，HOME余1746760894B、EXT余2607555398B。HOME额外规划目标按Source3实测增长外推至6h并乘1.5后约1.413GB，Root选择至少1.5GiB额外HOME、2GiB额外EXT；此额外策略与原2GiB free_floor和总scratch分别记录，原门未减。Source/Reader/Storage/Admission保持原字节，前两次中止完整保留。另已复现并修复运行器旧48h常数拒绝本次哈希72h时钟的冲突：仅新增严格核原授权时钟的恢复分支，旧6/24/48h规则保持；实际34项runner、当前全套538项Python均自然0、无跳过，独立复审及新准入候选代码检查已通过；完整准入仍待真实Source回执与实际资源预检。这些组件结果不授予完整降落或50ms资格。

认证预测消费者已实现：全部原201/21节点、观测/origin/首次收发时刻和原H保持；两次真正fresh Bound及实际首个TERMINAL ADOPT之后，COMMIT固定第二证书，用当前状态/cache/IMU逐次重新求解。缺图不续期；新证明失败、generation变化或过期仍拒绝。入口新增原缓存.1秒门及current/next/global接触时刻逐bit一致的必要筛查，原Window/Owner时间门不变。独立完整读者新增必需的SOURCE_USE合取，触后状态还须绑定独立13D物理回放；39/42、5mm、Source1e-9与原50ms门保持。

组件结果：39项nominal/rollout、9项入口、10项消费者、7项生成器及slot回归通过；新clockpair独立核验160个C++导出机会，85项受影响及后续534项Python测试通过。消费者ELF的21对象/2归档已重新构建（SHA e27d4f6eb064abd937f4d714a063b7112f2dd803cce8caf10405240ff992012f）；Source库仍为d05a7edb5a6d9fd72d8f9fb89391eaa1ee0e3206e9ac82ac828a7274978c1248。新公共请求字段后的本次仓库构建/测试已完成，官方三包47+712+33=792项全过；默认全build树结果仍包含保留的历史299次失败与26个跳过，未清理或改判。Root另独立重跑70项当前GTest及20个缓存检查全过；最终整体验证仍待完成。已验证组件不授予实际新终端采用或降落资格。

新的同序0—410前缀生产器自然0，411请求、234数值ready及8次新物理分支均保存。独立读者于2026-11-09 04:44:42 UTC被监督器中止：storage_inspection_failed，reader为−15、外层实际exit1；没有新的完整数学PASS。具体OSError路径未被旧监督器记录，不能当数学失败，也不能冒称已确定某个消失文件。同期证据目录内CMake构建的临时活动已确认；后续构建移到监视根外，存储和数学门保持。原生产器、4857份无损gzip、ready/manifest、失败进程及账本全保留；只重启原独立读者从零核验的恢复计划已通过实际身份/空间检查和两次独审，2026-11-09 05:17:54 UTC已实际启动；新读者尚未封口，不继承中止前的部分数学状态。

证据：[消费者构建](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/fresh_consumer_build_20261109/build_manifest_v1.json)、[读者独审](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/certified_forecast_continuity_20261109/reader_independent_review/review.json)、[时钟配对审计](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/entry_first_confirmation_audit_20261109/report.json)、[前缀实际失败观察](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/fresh_source_qualification_20261109/observed_controller_failure.json)、[只读恢复合同](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/source_reader_recovery_20261109/RECOVERY_CONTRACT.md)。第二次读者于2026-11-09 08:34:54 UTC因ORIGINAL_SCRATCH_HEADROOM_REQUIRED被监督器中止，外层实际8467 exit1；未产生数学receipt。该检查把未来视频512MiB预留在HOME，而最新完整任务计划的视频/QA在EXT；实际HOME32.558GB低于旧完整未来预算加2GiB scratch门几MB，EXT仍约35.51GB。正在新独占恢复计划中保持完整预算总量、112GiB cap及全部floor/scratch不变，把视频归EXT，并在原72h授权内另存足够SourceOnly壁钟窗；不修改旧失败或Source/Reader数学。新读者将调用原未改ReceiptSession，从零按359/400/410三个完整前缀顺序核验并真实保存阶段回执，最终仍须411帧全部通过及自然退出。中间回执不能提前准入完整任务。

完整第10次、严格时序及本次真实视频均未运行；下节Source PASS仅指保留的第9次版本，不代表新前缀。


## 当前实际结果：Source通过，第9次完整降落FAIL（2026-11-09）

以2026-11-08 22:20:54 UTC实际观察为准：第9次原独立评价自然exit0，耗时11159.300729405019秒；root实际工具session96539自然EXIT1（chunk d5dfa5）。完整功能false，原停止RECOVERED_NO_TOUCHDOWN；strict为NOT_RUN。原Cpp与proof worker均自然0只说明完整失败前缀封口，不能当降落成功。所有旧失败、原账本及未提交内容保留，账本当前9条。

本次Source为PASS：411观测、234发布、64350完整当前P、35053743物理行、257400全局端点证书、46800连续cell；proposed为PASS。359及390均由本次真实控制轨迹的独立receipt通过。实际首次ENTRY401/模型20.05秒，但CMake将reservation构建为OFF，而harness请求increment extrapolation；因此在原终端solver调用之前拒绝，实际终端命令0、捕获/首触/驻留未到达，不能归因于未执行的终端数值优化。

原完整评价另以UNDECLARED_ACTUAL_CONTROL_PRODUCER: RECOVERY_GOVERNOR拒绝恢复控制链，physical为FAIL、nmpc为UNRESOLVED、capture/continuous为NOT_REACHED。读取修复v2已独立复审并集成：逐请求绑定失败PLAN、唯一初始ACK、原native行、实际inward-nextafter governor、previous/cache及ADOPT；合法后续phase和单ACK后的九段控制保留。独审52项有限方法通过，root本次live44项单元测试通过；不以标签白名单代替审计，不重写第9次旧判定。后续真实ON小回归已发现原宽误差球造成42项收紧子问题矛盾；这不证明真实物理无解。

root已在第9次实际闭合后保存88个现有dirty源码/文档文件，再整合已审查的observed STATIC reservation必需检查、原根receipt路由、CLI同case哈希存储预算和future SOURCE_ONLY无损gzip读取组件。原共用terminal默认OFF保持，observed STATIC配置必须显式ON。当前主线137项受影响Python测试全过，实际配置OFF按预期FATAL、ON成功；首次遗漏原NORMAL_SLEW_FROZEN_INPUT的两次无效配置失败也保留。此处仅组件整合检查，新数学/新完整ELF的fresh构建、资格和完整任务尚待完成。实际第9次运行时主监督/Source授权112GiB、额外CLI仍96GiB的历史配置不改判；修正后的CLI只供后续版本读取原哈希授权，不自行扩大cap。

严格physical-frequency上界、同一C2参考与ZXY旋转路径球目前仅为build目录数学原型。新增.45/.55位置支持与连续v2现已完整独审：69,656个新增严格上界、17,408个完整矩阵身份、400个连续cell及402个实际qhat均核验通过；保留原完整P、原4组1e-9门及全部物理条件。24/28秒明确synthetic信息集只显示.55→.5必要条件对，尚非实际候选可行或两次确认。[生产理论合同](PHYSICAL_FORECAST_REFINEMENT.md)与[构建合同](../guides/PHYSICAL_FORECAST_REFINEMENT_BUILD.md)已先于生产实现写出，仍待严审及实际原Candidate/Window回归。尚无本机制接入后的新Source、候选命令、完整功能或50ms资格。新Source若改变，必须重新完成真实保存输入前缀与独立全数学核验，再按最终实测证据规模和两分区剩余空间预检；不能只更新旧证明SHA或以局部结果宣布降落。功能PASS后仍需同ELF实际strict，再从最终保存状态生成并全解码核验视频。

证据：[第9次原完整评价](../../build/contact_observed_static_20261028/diagnostic_9/functional_acceptance.json)、[实际外层观察](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_support_acceptance_20261108/observed_launcher_exit_diagnostic9.json)、[修改前dirty快照](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/pre_precision_snapshot_20261108T222330Z/manifest.json)、[本次9文件整合](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/prerequisite_build_storage_integration_20261109/integration_applied.json)、[137测试与配置检查](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/prerequisite_build_storage_integration_20261109/verification.json)。

后续组件证据：[连续v2独审](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/entry_information_gate_20261109/source6_review/confirmation_anchors_review/manifest.json)、[恢复读取v2独审](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/recovery_governor_reader_20261109/v2/independent_review/review.json)、[实际集成](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/recovery_governor_reader_20261109/v2/live_integration/integration.json)、[live44项测试](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/recovery_governor_reader_20261109/v2/live_integration/live_units_process.json)。

原Candidate的明确KnownSynthetic模块回归现已实际执行：24/28秒信息集的.55候选均因提交的42项收紧下界严格矛盾而拒绝，未产生命令；28秒的.5候选取得私有Bound，但保持实际previous推进50ms后，剩余.45被原必要可达性筛查排除4.763mm，未继续盲跑Window。同支持参考居中最多回收约17.22µm，不能消除.55最坏约115.13µm的dp缺口。当前仅在build目录对原28信息集升沉.5/.55两已有位置锚做64闭bin严格上界，保留其余32bin证据、同一C2、原状态/控制/物理门；新结果仍待核验。证据见[实际模块清单](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/source_position_refinement_20261109/synthetic_window_regression/completion_manifest.json)及[独立空约束/参考偏差核验](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/entry_information_gate_20261109/source6_review/actual_h055_empty_and_bias_review/manifest.json)。此处不赋予Source、连续确认、实际采用或降落资格。

本轮后续组件现已实现并fresh验证：按需物理预测保留原完整P和四组1e-9认证，增加32闭bin物理上界及平移.5/.55的64闭bin上界；独立reader逐项核非负稀疏证书、完整行规则、同一C2/200cells/world舍入，并只生成一次实际201个qhat，核ZXY路径及原Eigen矩阵缺陷后封receipt。完整实际C++保存样本的14,723个bin、180,790个严格上界和全部world cell/实际qhat已由当前读取实现独立核验，耗时126.226742373秒；这是保存样本的组件核验，不是新的真实Source前缀。原359严格参考恢复与390 POINT修复均保留，没有把数值提案当可行下界。

当前隔离fresh构建及受影响回归为106项C++、7项数学CTest、465项Python全过，仓库三包791项构建/测试/结果检查全过。新增entry测试目标初次漏链接原snapshot.cpp导致的build2已保留，补唯一依赖行后通过。构建和真实Source资格分别记录；新增交接真实反馈日志及独立握手审计仍须完成本轮受影响复核。原四个Source LP容差及全局端点门为1e-9，原NMPC四个NLP容差实为1e-8/100迭代，求解器设置没有修改。

完整原Candidate/Window的KnownSynthetic组件已实际形成两次私有Bound，经原mode请求/ACK及下一20Hz反馈后产生一次真实模块ADOPT；其独审257个引用通过。但该结果没有运行实际Source、13D plant、接触或完整任务。新ENTRY信息策略只用于选择搜索机会，不能充当可行见证；独审已发现完整reader还缺交接握手因果合取，正在补原API的实际反馈日志与严格读取，完整功能必须在此门接入后重新实际验证。

新SourceOnly生产器、无损codec、顺序存储峰值核算与0.5GiB视频预算已完成组件审查。视频预算的36.9秒合成编码/全解码只是编码器空间证据，不是飞行视频。两分区当前实际余量和Source原型完整尺寸已经核算；尚须新的真实0—410 Source前缀（含已实际floor提交后的请求分支）自然封口及完整独立读取，再依整帧实测规模/耗时重新准入完整任务。旧第9次完整FAIL、账本9条和全部证据不改；新完整降落、sameELF strict及本次实际轨迹视频尚未完成。

证据：[当前读取实现完整保存样本核验](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/physical_reader_implementation_20261109/integrated_cpp_audit/report_v2.json)、[读取独审](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/physical_reader_implementation_20261109/independent_review/review.json)、[fresh受影响检查](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/final_acceptance_20261109/whole_observed_python_process.json)、[三包结果](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/final_acceptance_20261109/workspace_processes.json)、[入口信息独审](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/entry_quality_audit_20261109/independent_review/review.json)、[原Window实际模块采用独审](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/source_position_refinement_20261109/synthetic_window_z64_retry/early_handover_pipeline/independent_review/review.json)。

以下完整保留先前文档及历史快照；其中旧的“当前”、运行中、预算、次数或暂停状态只适用记录当时，不覆盖本节。


## 当前验证：391前缀独立数学封口，第9次STATIC实际运行中（2026-11-08）

本次授权允许必要离线修复和有依据重试；旧7次上限仅保留原作用域。每份新预检只授一次完整diagnostic，同版本完整功能PASS后才可登记唯一strict；原所有输入、数学、控制及物理门保持。

359决定叶完整606行加14盒的原反例已精确复核：raw在row382越界约 `3.964e-18`，旧center余量约 `1.543e-16`，即使精确同线段仍损失约 `7.619e-7`。按需原phase严格参考恢复后gap为 `1.939073901446875e-13`，phase最小余量 `0.001115724586768696`；原行/盒、上界和1e-9门保持。机制与新增候选边界见[严格见证恢复](WITNESS_REFERENCE_RECOVERY.md)。

第8次版本已接入[proposed许可](LIVE_PROPOSED_APPROACH_PERMISSION.md)、[同P已认证速度交集](CERTIFIED_VELOCITY_INTERSECTION.md)及显式双根存储；原`.5m`参考floor和采用后提交保持。87项C++、346项Python及三包791项（47+711+33）是此第8次版本既有检查，保留第8次原身份；本轮POINT/routing整合后的fresh结果另列。

旧witness版0—359 reader数学PASS及外层143/缺档仍保留。新velocity保存输入0—359已实际封口：Source producer0、reader PID241250自然0（8420.464671秒）、worker0及root实际外层session66518 exit0。数学receipt SHA `3fb008959bbf58299884750392a3d56d3efed9e315cdb5d7879d0e2de17661fc`，outer observed-exit SHA `68332bb3a9afa2d00025b6a9386430c752ad985bb5a537a09dece639c28ad257`；counts为360观测、187发布、51425完整当前P、205700端点证书、37400连续cell。1472源成员和747编译闭包的封口核验已完成。

原layout在group.math_ms的CBOR编码宽度变化失败、exit1及五份失败记录均保留。全部3726个CPJ/420473条记录的非Clock内容逐bit/type同一，仅93条明确Clock成本路径变化；随后新reader独立完成新速度cell/四球的完整数学核验，而非以身份比较替代证明。

第8次实际STATIC已运行，真实新轨迹359的receipt已verified/validated/deterministic通过。390的完整664行原P及严格POINT在原全局门给出 `U=0.0078470598557167041`、`L=0.0078470587632832791`、gap `1.0924334249706735e-9`，因 `GLOBAL_ENDPOINT_NOT_TIGHT` 停止，未到ENTRY、终端NMPC或接触。第8次原独立评价PID353102现已自然exit0，root实际外层session55882已观察到自然EXIT1（tool chunk e33adb；观察文件SHA `6e2f5fc246b95222e4d62834ce4f1a259b79bfb445ad0f037b1d7a687c13a269`）。最终report SHA `2078ff245ac9d4773e3da29a0ae6fd6c928a9e105714d0f6836f6195e0a113c0` 明确完整功能FAIL，Source390/proposed/upstream为FAIL，NMPC/capture/continuous未到达。物理19,500步记录重算局部PASS，但 `sampled_physical_contract_accepted=false`，最小足端净空 `0.3393734999798726m`；终端命令0、无捕获/首触/驻留，strict为NOT_RUN。评价exit0表示完成核验，不表示降落成功。

一次POINT q-ray修正v2此前在build目录完成真实RED→GREEN、44项公有/旧C++及6项补充内部测试。实际C++16条记录经独立Fraction核原完整P/盒、严格POINT或精确MIX及非负上界；其中11条保存回归/近边界记录通过原gap门，4条analytic及1条可选溢出记录刻意保持non-tight，不赋全局准入；114/131/148/262、完整359与近边界、390均保留通过，其中390新gap `9.534385485981955e-10`。可选重证目标中间溢出反例已先真实RED后GREEN；只捕明确unbounded并复核deadline/FENV后保留旧POINT，原路径错误仍失败锁存。root现已应用POINT v2和路由v2两份已审补丁；`integration_applied.json` SHA `1f968bb438da0ebe43b9ff5d73b4af9c2cb7dbea592e3751d60cb5b815d305e4` 记录22个预期live成员全部匹配，并已通过前缀管理器的原第8次保存case核验。本轮NewP fresh构建、局部检查、Python及工作区四流程现已实际自然exit0（root sessions86098/75366/17317/95956）。当前87项observed C++全部无failure/error/skipped/disabled；7项数学CTest全0，其中44项demand C++、本次实际10条point与6条recovery记录的Fraction均通过。whole Python实际370项用时57.095秒、OK，actual PROPOSED reference另exit0；三包791项（47+711+33）错误/失败/跳过均0。本轮actual CodeReview现已PASS/findings[]（SHA `76fda3c4ef1049228fc88c3e23d64c42c594980d00f09309ef76a75fc4fb8cb8`，root实核152个已封成员一致）；代码与已封成员现冻结。修复版0—390（391观测）Source已由producer、完整独立reader及worker/supervisor自然0封口，root也已实际观察工具session61868自然EXIT0并封存observer。reader实际10122.189秒，独立核验391观测、216发布、59400完整当前P、237600端点证书及43200连续cell；receipt SHA `86871ad62f9a9a1b1167b58608d9f6b0c5df2893dafd85679d7da085ebcf9f61`，observer SHA `aecbe148e7d519f51b5a8f8ad87b05c7e5fc857a6f863eee611f3f01152f9b49`。这只授新Source前缀的数学结论，不替代完整任务或50ms资格。新preflight及assembly已实际通过，唯一Full9已在原账本登记第9次并真实运行（root工具session96539）。截至2026-11-08 17:25:25 UTC的只读快照，接近已实际ADOPT/commit至tick305/模型15.25秒，Source记录到tick307；ENTRY、PLAN及终端ADOPT均0。完整功能仍在运行且未经最终独立验收，strict及本次视频尚未执行。

| 事实范围 | 证据 |
| --- | --- |
| 新velocity完整前缀、receipt/outer0与旧失败保留 | [独立封口审计](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/evidence/new_source_seal_audit_20261108/report.json) |
| 第8次87 C++/346 Python/791工作区检查 | [代码审查](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/velocity_acceptance/code_review.json)、[正确workspace成员61f0](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/velocity_acceptance/evidence/workspace_checks.json) |
| 实际359通过与390完整原P阻塞 | [本次359 receipt](/var/tmp/contact_observed_static_evidence_20261108_endpoint_recovery/diagnostic_8/source/frame_359/receipt.json)、[390精确复核](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/evidence/frame390_fraction_readonly_20261108/report.json) |
| POINT v2真实RED/GREEN、实际输出与独立审查 | [v2整合清单](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_ray_prototype_v2_20261108/integration_v2_manifest.json)、[独立最终审查](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_ray_prototype_v2_20261108/code_review.json) |
| 112GiB反向路由已实际预检/准入，harness额外96GiB门当前未触限 | [路由v2清单](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point390_resources_20261108/routing_candidate_v2/manifest_v2.json)、[独立静态审查](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point390_resources_20261108/routing_candidate_v2_review.json) |
| 新consumer fresh build/87observed+44demand/370Python/791workspace通过，actual review已PASS | [actual build](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_support_acceptance_20261108/build_processes.json)、[local与实际Fraction](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_support_acceptance_20261108/local_checks.json)、[Python](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_support_acceptance_20261108/python_processes.json)、[workspace](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_support_acceptance_20261108/workspace_processes.json) |
| 第8次最终功能FAIL与实际外层EXIT1 | [最终独立report](/var/tmp/contact_observed_static_evidence_20261108_endpoint_recovery/diagnostic_8/functional_acceptance.json)、[root实际观察](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/velocity_acceptance/observed_launcher_exit_diagnostic8.json) |
| 两份补丁实际整合及22成员身份 | [实际整合记录](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_support_acceptance_20261108/integration_applied.json) |
| 本轮actual CodeReview PASS、152封存成员冻结 | [实际代码审查](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_support_acceptance_20261108/code_review.json) |
| 新391前缀完整独立数学PASS及自然outer0 | [数学结果](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point390_source_prefix/result.json)、[生命周期封口](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point390_source_prefix/lifecycle_result.json)、[root实际观察](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point390_source_prefix/observed_supervisor_exit.json) |
| Full9实际准入/运行中，完整结果未验收 | [实际预检](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_support_acceptance_20261108/preflight_point_support.json)、[实际assembly](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_support_acceptance_20261108/assembly_point_support_result.json)、[运行快照](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/docs_final_staging/v7/full9_progress_snapshot.json) |
| 视频仅readiness，尚未生成本次视频 | [video v3独立readiness](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/video_v3/independent_readiness_review.json) |

第8次实际scope仍为96GiB；第9次新112GiB反向路由已由实际哈希预检及assembly准入，预检SHA `a4c89ebe627314f0320ecb456f08acc41b9aaf3171ee615d84df3593d4d58012`，新48h截止为2026-11-10 15:44:06.365226 UTC。本次哈希预检授权112GiB，主监督及Source/receipt使用授权的112GiB配置；harness另有逐周期storage_budget.py CLI检查，仍采用默认96GiB，当前已见检查均PASS且未触限。因此不能称全链所有guard均为112GiB；当前96GiB检查未构成实际容量阻塞，112GiB准入与该额外门的差异保持记录。完整容量规划为EXT上的prefix7GiB、R上的full32GiB与build/report0.5GiB、EXT上的complete strict32292975200B、R上的视频/QA2GiB；原scratch及各FS free floor均2GiB，96MiB inflight/16MiB seal另计。以上是依据新391前缀实测重算的规划估计，不是未来字节上界；完整strict尚未准入，现有预算不能替代实际strict预检。29.3/29.206GiB仅为历史基线，早期7GiB固定layout失败不能改判或移作新授权。剩余工作只列在[NEXT](../plans/NEXT_DEVELOPMENT_PLAN.md)。

以下为原历史记录；旧预算、尝试上限和当时的“当前”不覆盖本节。

## 当前结果：第7次在359帧数值认证停止（2026-11-07）

第359帧失败机制已按原620约束精确复核：row382的候选越界约3.96e-18，但同帧既有参考点余量仅1.54e-16，导致MIX退缩2.83%。沿同一参考点即使精确计算，目标损失仍约7.62e-7，超过1e-9；旧262的残差紧化不能单独解决本例。原生单见证回放与独立Fraction核算一致；仅分析，未修改算法或新增闭环。详见[失败机制复核](../results/STORAGE_EXPANDED_STATIC_RUN.md#第359帧失败机制复核2026-11-07)。

用户明确要求扩大证据预算并重跑。新预检持久64GiB、scratch2GiB/free2GiB，固定24h截止北京时间11月8日11:24:59；原6条记录保留，账本7/7；本次在tick359/模型17.95秒因GLOBAL_ENDPOINT_NOT_TIGHT自然停止，独立评价已于北京时间15:56:10自然封口。按600候选/双倍帧大小及2GiB评价额外空间估算总62.69GiB；固定seed候选362时约44.95GiB。新完整隔离构建、67项C++、214项离线Python、三包791项和独立代码审查通过，完整数学证据经身份复核绑定到当前ELF，冻结版本ad3853ab。独立评价确认源/上游FAIL，17950步实际命令驱动物理回放PASS仅说明记录可重算；终端NMPC命令0、捕获/接触/驻留未到达，最终支脚离板2.952m。功能false、strict NOT_RUN；24.87秒新轨迹视频经关键帧、全段解码和数据SHA核验完成，4547冻结成员及原6条账本身份不变；原1e-9/50ms/物理门保持。详见[本次运行与视频](../results/STORAGE_EXPANDED_STATIC_RUN.md)，下方为历史记录。

## 当前结果：修复版第6次 STATIC 因存储预算停止（2026-11-07）

修复版已越过旧tick262故障，但本次在tick356、模型17.80秒触发16GiB总证据预算而自然停止（BLOCKED_STORAGE）。357次请求、183次发布经即时独立核验、356条native接近命令，终端NMPC命令0；最终支脚离板2.955m，捕获/首触/驻留未到达。完整独立评价在identity阶段被相同预算门阻塞，未执行物理重放；功能false、strict NOT_RUN。原五条FAIL保留、账本6/6，4,547冻结依赖身份不变；未追加运行。新24.7秒轨迹视频及全段解码/来源SHA检查完成，详见[本次结果与视频](../results/REPAIRED_STATIC_RUN.md)。67项C++、207项离线Python及三包791项检查通过。完整降落和真实50ms资格仍未验证；下方为历史记录。

## 当前事实：第262帧见证残差修复与Source前缀验证（2026-11-06）

用户明确批准局部复现、必要最小修复及针对性验证；新资源预检UTC10:01:18.568117，截止13:01:18.568117（北京时间21:01:18），原run root总12GiB、scratch2GiB和free2GiB保持，不启动第6次完整STATIC或actual-strict。原单见证精确复现第5次262帧失败：row406外向残差保守量与近边界center使MIX过度收缩，非148帧退化问题。仅witness.cpp内部残差取原区间与从-b开始的向外FMA区间交集，非有限回退原分支；全部原约束、入池、1e-9、tau公式、HPIPM和控制器保持。

固定完整438行反例原gap1.5714773171984775e-9，新gap4.799786817999419e-10，原U及raw/center不变；独立Fraction验证完整P、精确MIX、目标下界与原六行非负上界证书。3个primitive CTest（31 GTest及1 Python）通过，相关fresh入口及三包791项工作区测试通过；独立代码/边界审查PASS。初始新增测试的共享构建影响已修复并重验，旧失败日志保留。

新真实Source closure已隔离构建并确认生产补丁实际入ELF；0—262同序重放263观测/96发布、观测全同、无失败，第262帧六轴24组最大生产gap4.799786817999419e-10。完整独立reader已自然exit0，3318.162秒：263观测/96发布、26400个当前P、246580份支持证书、105600份端点证书及19200个连续cell通过，回执VERIFIED_DYNAMIC_SOURCE；UTC11:29:20后置身份封口PASS。总run root约10.79GiB、可用磁盘约6.49GiB，本轮约88分钟完成数学封口，原3小时/12GiB门未触及。旧case2547成员/2354467492B、原终审封口、旧ELF及5条账本身份不变；本轮当前witness源码获授权改变，旧全源码冻结不再作为当前版本不变声明。第5次功能FAIL、strict NOT_RUN、source_gate/qualified/full_offline_goal_pass仍false，尚未完整降落。详见[局部修复报告](../results/OBSERVED_STATIC_WITNESS_REPAIR.md)及[理论与构建](WITNESS_RESIDUAL_CERTIFICATION.md)；下方为历史事实，未来工作只见NEXT顶部。

## 上一轮事实：第5次在262帧失败，独立评价已封口（2026-11-05）

随后只读分析原262帧记录发现：决定失败的model93/global leaf91采用MIX严格下界，保存收缩比例1.576205600258499e-5；精确代数核对其目标损失占报告gap约99.99324%，保存混合点对完整438行可行。生产比例的决定行及外向残差尚未重放，未验证修复；该表现不能沿用148帧换基根因。已独立审查代码与记录，未启动新试验。另按用户要求生成20秒实际保存轨迹回放，停止时支脚离板约3.66m，未触板；证据与限制见[验收记录](../results/OBSERVED_STATIC_FIFTH_ACCEPTANCE.md)。

用户已明确批准追加第5次STATIC，功能通过后同版本actual-strict；新资源预检UTC2026-11-04 16:56:52.327790通过，6小时截止UTC22:56:52.327790（北京时间2026-11-05 06:56:52）。持久12GiB、scratch2GiB及磁盘余量2GiB保持，预检可容纳原5GiB后续规划与封口预留。

提交2cfc575仅增加第五scope及原4行SHA、149观测/38发布/10450问题/7600cell绑定，保留第四scope及原1e-9/物理合同；第6次与未通过功能的strict仍拒绝。新增边界先RED后GREEN，47项runner/admission及156项相关Python、63项新C++和三包791项全部通过；独立六文件审查PASS。原完整连续fixture和控制适用性证据的所有数学源码未变，经身份核对复用，不重新运行；已对当前完整依赖实际封存，版本摘要d516099f。

实际准入检查PASS后，原账本追加唯一第5次，现5/5。diagnostic_5实际越过114/131/148及观测缺失后重捕获，但在tick262/model1013.1首次GLOBAL_ENDPOINT_NOT_TIGHT自然停止：axis2/group3/τ0.16的U−L=1.5714773171984775e-9超过原1e-9。263次Source请求、95次发布通过即时独立核验、262条诊断命令，0计划/终端命令/NMPC请求；捕获/首触/驻留未到达，qualified命令0。binary与proof worker正常退出、冻结未变，只证明失败前缀正常保存。原runner的独立完整评价于UTC18:59:06自然exit0，实算3237.856731310021s；source/upstream FAIL，NMPC/capture/continuous未到达。physical阶段PASS仅表示13,100个原命令驱动步的数学回放成立，最小足端间隙3.626018894024939m，首次接触窗与驻留均false。完整功能false、diagnostic_complete=true；总驱动exit1，actual-strict NOT_RUN。最终重核4,543冻结依赖与2,547个原始case成员（2,354,467,492B）身份一致，case摘要21ed9904；旧4行账本逐字节保持，持久约8.66GiB，未触发时间/存储门。本轮按失败停止，不追加第6次或自动修复。见[验收记录](../results/OBSERVED_STATIC_FIFTH_ACCEPTANCE.md)。下方旧4/4与待授权说明为历史，未来工作只见NEXT顶部。

## 上一轮事实：第148帧局部数值修复（2026-11-04）

本轮“继续完成MPC项目”已恢复有根因的局部修复。原149请求六轴Source回放精确复现第148帧失败；进入候选行211是两条保留基行的精确对称中点，右端更宽5/2^53，却因方向舍入误差误入并使基秩7→6。共享重优化仅追加精确同值/相反数中点证明，保留全部原P、1e-9、100次换基和HPIPM设置；实际8行回归先RED后GREEN，更强/相差一ulp反例保留原数值后端路径。

绿色同序回放149观测精确一致、38ready、0失败，原148目标gap=2.6480987541654954e-14；114/131/148生产端最大gap均低于2.3e-13。独立完整前缀数学重建自然exit0：149观测/38发布、10450个当前问题、97416支持证书及7600连续cell通过，回执VERIFIED_DYNAMIC_SOURCE。相关新隔离入口4/4与10/10 CTest通过；三个ROS包本次构建/测试791项均通过，根目录历史实验聚合另含323个保留失败。完整程序已用原固定依赖隔离重建，4组32项局部集成GTest通过，尚未执行完整任务。独立代码审查无阻断finding；证据与准确适用范围见[修复报告](../results/OBSERVED_STATIC_MIDPOINT_REPAIR.md)。

原完整账本仍4/4且SHA不变，四次功能FAIL保持；actual-strict仍NOT_RUN，局部回放无plant/NMPC，source_gate/qualified/full_offline_goal_pass仍false。用户此前完整尝试上限及6小时预算不自动重置，阶段Goal未完成。未来工作只见[NEXT](../plans/NEXT_DEVELOPMENT_PLAN.md)。

## 上一轮事实：第四次在148帧数值失败，独立评价已封口（2026-10-31）

用户已明确批准12GiB持久证据cap及新资源预检起最多6小时。新预检UTC2026-10-30 22:58:01.501745通过，截止UTC2026-10-31 04:58:01.501745（北京时间今天12:58:01）；2GiB scratch与2GiB磁盘余量保持。原Source阶段及旧完整fixture均已结束，不重跑；原3次完整FAIL保持；UTC23:05:21.701142已在原账本登记唯一第4次，现4/4，actual-strict仍未运行。HPIPM、1e-9、误差集合、种子/初态、丢帧、30秒模型预算和全部验收门保持。

提交7459e5f修复共享重优化冗余面误入：仅跳过与保留基行完全同A且b不更强的阻挡候选，全部原P及更强面原路径保持。实际8行反例先RED后GREEN，52项受影响GTest通过。同一Source实例0—131绿色回放保留132观测逐位一致、5775个P语义；21次发布的完整独立数学重建通过，114/131最坏gap分别3.52815e-14/3.39642e-14，原FAIL不覆盖。见[Source局部修复](../results/OBSERVED_STATIC_SOURCE_PREFIX_REPAIR.md)。

提交20823f5交付六轴连续预测续控、同样本实际IMU换点、完整独立评价、真实steady-clock物理线程与准入证据门。复用未受影响normal/body/receipt46项同ELF局部GTest，新strict8项通过；连续内核72项通过，最终受影响strict reader34项与admission23项通过，原source-bound45项中未受影响runner/proof-I/O结果复用。独立审查38个源成员及生成物，没有剩余代码finding；这些提交时的主ELF dd365b7仅构建通过；本次12GiB更新后的最终冻结与实际运行见下文。

旧完整轨迹002已在17:51:06Z自然exit0：1000至1015.55、311个原实际holds的5447段完整生成、保存候选独立重算及原末101宏步初值包含/连续能量驻留复合全部通过，总4436.257s。最大端点分量宽1.113989208058489e-14；所需tail状态半径约3.35718e-11，保留原2e-9球与1e-10时钟半径。305920822B无损gzip的存储SHA、内部proof身份、packet及全部时间覆盖均已核。原box方案FAIL和新方案001的未触侧域缺口FAIL完整保留。此结论严格限固定实际命令、冻结点初值与原13D模型，不包含整个Source误差集合上的反馈重执行，不能代替本轮observed功能。见[完整旧fixture结果](../results/OBSERVED_STATIC_CONTINUOUS_DEFECT_FULL_FIXTURE.md)。

用户澄清的100ms仅用于首次新窗口，固定Tc后的原最后50ms尾段保留。最终审查实测旧strict新cache前移26.974us，已修复为真实采用点状态未证时明确拒绝；reader对accepted精确核adoption.time、actual.time、gate_wall_time相等。当前调度通常无法合法采用，须在实际strict结果中如实报告，不把局部合成同刻正例称为实测。见[回溯修复](../results/OBSERVED_STATIC_STRICT_WALL_ADOPTION_REPAIR.md)。完成与实时PASS分离，所有旧RED与中间测试失败均保留。

原8GiB/旧预算资源阻塞由本次明确授权更新。新12GiB预检实际满足5GiB后续、32MiB inflight与16MiB封口预留；write/fsync/readback通过，实际分区约14.41GB可用。生产改动仅Python和C++两处持久容量常量8→12，2GiB约束及数学保持；容量12项、Source8项真实GREEN通过，主ELF f833a23构建通过并用于本次实际任务。最终冻结已实际采样4543个运行依赖，摘要5995fe71；正式41成员审核及原只读准入已PASS；manifest SHA5824ca45绑定新预检、原3行账本与冻结版本。所有新授权/构建/测试/冻结在原renewal的acceptance_renewal_20261031_065801子目录，账本仍原run_root/attempts.jsonl，不换根目录计次。历史311帧参考两遍Source约178.43min、本次旧轨迹连续证明约73.94min；新6小时仍是停止预算，不是完成承诺，不删除旧证据。

第3次原任务仍是tick131数值FAIL、131native/0NMPC/未捕获，局部修复不改判。唯一第4次在新case中实际越过114和131并取得各自独立VERIFIED回执，但在tick148/model1007.4首次GLOBAL_ENDPOINT_NOT_TIGHT自然停止：149次Source请求、37次ready、148条native诊断命令，0计划/0终端命令/0 NMPC请求，捕获/首次接触/驻留均NOT_REACHED。raw GTest exit0、proof worker exit0与版本不变只证明完整失败前缀按约退出，不能赋功能资格。axis5/group1/τ0/model187的U−L=1.1801160907862207e-9超过原1e-9；旧131为不同group/model，不据同名失败认定同一实现根因。独立reader已于UTC23:41:28自然exit0封口，实算1084.977s，source/upstream FAIL，捕获/首触/驻留均false；physical阶段PASS仅为前缀物理检查，首次接触门仍false。1111原始成员共803783897B绑定case身份cbe85f44，完整功能false、诊断complete=true、strict NOT_RUN；运行总入口exit1正确反映功能失败，代码全程保持冻结；见[第4次实际失败](../results/OBSERVED_STATIC_FOURTH_FUNCTIONAL_FAILURE.md)。

原账本现4/4，全部旧FAIL保留；第4次功能已失败，actual-strict未获准入，不启动第5次或自动追加局部修复/数学重跑。source_gate/qualified/full_offline_goal_pass保持false，阶段Goal未完成。后续如另获授权，最窄起点是148的现存状态/查询顺序与失败原始CPJ，须先独立复现并证明根因，不能放宽数值门。性能候选1/2、全部历史证据与原dirty保持。

### 首次资源阻塞历史

用户已采用新的观测闭环与同版本严格时序 Goal，最小接线、因果传感器适配和 test-only 零计算时延诊断已获授权；旧 BLOCKED_ALGORITHM_DECISION 不阻止这些工作，性能候选仍已用1/2、剩余1。首次只读预检核同 feature/predictive-landing-window / bab6dbb95546d6cec0108e232dea0f9b84f342a8，保留全部既有 dirty、原型、CSV及失败。当前 /home 仅约66.5 MiB、根分区约28.7 MiB，无其他可用持久数据分区，结论 **BLOCKED_STORAGE**。未启动新构建、STATIC任务或严格时序运行，8小时预算与0/3功能尝试尚未起计。详细实测容量、规划估算与未运行字段见[资源预检](../results/OBSERVATION_DRIVEN_STATIC_STORAGE_PREFLIGHT.md)。

本次仅更新执行入口和预检记录，没有新增算法/轨迹/控制资格。offline_static_diagnostic_complete=false、offline_static_functional_pass=null、strict_timing_run_complete=false、static_realtime_gate_pass=null，capture/first_contact/continuous_dwell均null/NOT_RUN；full_offline_goal_pass=false。下面2026-10-26及更早的停止记录保留历史作用域，不覆盖本次授权；剩余工作见NEXT顶部。

本文档是当前实现与验证边界的唯一事实源。未来工作见[下一步计划](../plans/NEXT_DEVELOPMENT_PLAN.md)，控制与几何推导见[控制理论](LANDING_CONTROL_THEORY.md)。

当前状态（2026-10-26）为BLOCKED_ALGORITHM_DECISION：已有有限工作集候选复核失败，已用1/2，第二候选尚未准入；见下节。当前运行安排已于2026-10-25按用户暂停后的指令改为有界离线闭环任务，唯一执行入口见NEXT开头。已验证事实：固定输入完整数学窗110→160 ms，但该方案完整core85.295005 ms成本门失败（§14.182）；同次所属叶行集的新候选窗口0 ms并STOP（§14.187）。旧完整因果源诊断仍超50 ms，真实采用/可达性与完整观测闭环未验收。已有名义precontact闭环和静态接触/连续驻留的条件性证据分别保留原适用范围（§14.56–14.65），不能称完整Goal通过。旧静态native60门不限制已获授权的新完整源计数；原数值门和完整50 ms要求保持。source/adoptable/fullgoal仍false。

## 有界候选1复核与停止（2026-10-26）

从用户已提交的`bab6dbb`继续，复用既有未提交`contact_working_set_native_offline`及其原193必要开发实验，将其记为本轮候选1，**已用1/2、剩余1**。本轮未重跑该数值实验，未修改算法或原数值/物理合同。

已有输出记录1516个查询和4503次native；运行退出-9、缺最终summary，实际总数及inflight数量未知。保存读者报告记1516最终/4503子问题证书合法，但12分区中9个已完成顺序支持计算前缀超50 ms，owner10至少60.147797 ms；188个已完成收缩检查中模型97的product弱化约1.2335519828e-9，超过原1e-9门。故停止该候选推广；信号原因未证明，不能将退出归为OOM/超时，也不能将这一实测前缀称未来算法下界或物理不可能证明。

本轮核同原输入/probe ELF/7动态库、两个已存读者报告及相关最终冻结C++身份；当前源码的证明读者/真实失败夹具回归 **10/10通过、0失败/错误/跳过（0.121 s）**。这是负例和证书规则回归，不是新完整来源/控制实验。完整来源耗时、实际消费窗口、可达性、命令采用、接触/驻留仍为null/NOT_RUN，source/adoptable/fullgoal=false。详细记录与SHA见[验证报告](../results/CONTACT_WORKING_SET_NATIVE_VALIDATION.md)及[证据索引](../results/CONTACT_WORKING_SET_NATIVE_EVIDENCE_INDEX.json)。

定点核对已有方向/基/同问题复用和共同参考路线后，尚无完整收益可说明的不同第二机制准入。本阶段按有界停止规则记 **BLOCKED_ALGORITHM_DECISION / [[GOAL:BLOCKED]]**；不会为消耗剩余额度而再开审计或调参。既有未提交原型、CSV及全部原始失败保留；没有新建全仓副本、启动完整源/控制器或真实控制。

## 本轮Goal重定向与模块回归（2026-10-25）

用户暂停旧Goal后，本轮已将NEXT、HANDOFF、根/包README及OPERATIONS统一到有界联合验收入口；未修改控制算法、模型、物理阈值或原失败证据。起点为`8b4c224`。该次入口文档当时记账为 **0/2**（尚未纳入既有未提交原型的实验，2026-10-26补记后的当前累计见上节），联合来源/窗口/实际采用验收 **NOT_RUN**；入口纠偏不赋予完整Goal资格。

首次查看旧`build/aruco_precision_landing_cpp/runtime_control_ownership_state_machine_test`只列4例，未将旧缓存当作当前源码验收。随后使用仓库现有独立CMake入口从当前源码新建小范围ROS-free构建：

```bash
cmake -S src/aruco_precision_landing_cpp/test/runtime_control_ownership \
  -B build/offline_goal_reorientation_20261025_8b4c224/ownership \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build/offline_goal_reorientation_20261025_8b4c224/ownership -j2
ctest --test-dir build/offline_goal_reorientation_20261025_8b4c224/ownership --output-on-failure
```

GCC11.4/GTest1.11下构建成功，1/1 CTest包装通过，XML明确记录**70 GTest、0失败/错误/禁用/跳过**（17+33+20）。报告：`build/offline_goal_reorientation_20261025_8b4c224/ownership/runtime_control_ownership_state_machine_test.xml`，SHA256=`f3544df435977a911b66644209c489ca3afae461a2f8194e040607f7ef66944b`。这是交接、首命令连续性、陈旧输入与恢复的软件合同回归；没有启动ROS节点/仿真或执行新完整来源/控制任务，不等于50 ms时效、实际着陆或完整离线通过。未重新执行已STOP的历史数值实验。

本轮保留暂停后出现的`contact_working_set_native_offline`及配套未提交文档和原`stream_predictions.csv`，没有将其计入本轮候选通过。检查时/home与根分区仅有约410/324MB空闲，采用小范围独立构建，未清理或覆盖历史档案。此容量观察不属于算法失败或永久资源限制。

## 1. 系统目标

系统在 PX4 SITL、Gazebo Harmonic 和 ROS 2 Humble 中完成：

```text
船舶 GNSS 粗引导
→ 移动甲板上方会合
→ ArUco 捕获与视觉接管
→ 甲板状态估计和预测
→ 水平相对跟踪
→ 着陆窗口判断
→ 相对高度下降
→ 终端接触与触地确认
→ 接触后保持或安全恢复
```

默认配置只保持安全高度，不下降、不发送 `NAV_LAND`、不自动 Disarm。

## 2. 软件组成

| 包 | 当前职责 |
| --- | --- |
| `aruco_detector` | 读取图像与相机内参；legacy 保留 frozen 非共面远距 PnP，Marine 使用独立共面 Board IPPE 双解消歧 + 全可见角点 `solvePnPRefineLM`、多/单 Marker deck-center fallback、ID0/1/2/3 MarkerSelector 和逐帧位姿来源诊断。 |
| `aruco_precision_landing_cpp` | PX4 Offboard、GNSS 会合、视觉接管、估计、预测、跟踪、下降、触地检测和接触保持。 |
| `moving_deck_sim` | 生成 legacy 甲板或 marine vessel 刚体运动、deck-center Ground Truth，并提供船舶 GNSS 传感器模型。 |

仓库根目录脚本负责 SITL 编排、单轮/批量实验、离线评测、聚合和论文统计。

## 3. 仿真与传感器

### 3.1 甲板运动

`moving_deck_sim` 支持：

- 静止。
- 水平匀速和 XY 正弦运动。
- 升沉。
- 固定正负 `2°` roll 或 pitch。
- 低频动态 `rollpitch`。
- 同时包含水平运动、升沉和姿态运动的 `combined`。
- 在 `combined` 基础上增加小幅周期 yaw 的 `rigid_body_motion`。

运动控制器支持确定性 reset、固定更新频率和固定随机种子。Ground Truth 发布完整位置、姿态、线速度和角速度，只能供传感器仿真与离线评测使用。

Marine 的独立 `aruco_marine_vessel.sdf` 已切换到 `vrx_wamv_landing`。world 仍名为 `aruco`，保持 ENU、球面坐标和 250 Hz 物理更新；场景包含官方 VRX WAM-V base mesh/PBR visual、VRX `waterlow.dae + WaveVisual + Gerstner shader` 动态 visual-only ocean、独立静态 UAV launch platform，以及 WAM-V 上新增的 `2.4×2.4 m` UAV landing platform。动态海面顶点和 bump-map UV 随 Gazebo simulation time 更新，但没有 collision 或波浪力。legacy `aruco_moving_deck.sdf` 和 `models/moving_deck` 保持独立且仍是默认环境。

marine 中同一 `MotionProfile` 驱动与官方 `wamv/base_link` 对齐的 canonical `vessel_body`，neutral reference 为 world z≈0.2 m；固定 `T_vessel_deck` 使用 `r_VD=[0,0,1.8] m`、`R_V_D=I`，把 raw vessel state 转为 landing deck center，neutral deck center 仍为 z≈2.0 m。`rigid_body_kinematics` 显式加入 `R(ω×r)` lever-arm 线速度，因此 roll/pitch 同时改变 deck orientation 与 deck-center position/velocity。`/simulation/deck/ground_truth_raw` 在 marine 表示 vessel raw state，最终 `/simulation/deck/ground_truth` 仍表示 deck center。

WAM-V / ocean 单模型通过 `gz sdf -k`，完整 marine world 在 `gz sdf -k` 中会触发 sdformat CLI 缺少 `model://` find callback 的已知限制；实际 `gz sim` server smoke 已成功解析 include，加载 `vrx::WaveVisual`、`vrx_wamv_landing` 的 VelocityControl / OdometryPublisher，并正确读取 CWR `amplitude=0.06 m`、`period=4.0 s` 等参数，未出现 missing plugin/mesh/shader/texture。当前全仓构建与测试为 `400 tests, 0 errors, 0 failures, 0 skipped`。

Marine Planar Board 初版 IPPE-only 改造后的 2026-08-11 headless smoke 与 2026-08-13 正式矩阵保留为修复前证据；它们确认 static current-normal 跨 seed 持续失败，并用于后续离线根因诊断。2026-08-15 在保持同一 Board geometry、SUBPIX、候选连续性权重、shadow 参数与 hard gate 不变的前提下，detector 在合法最佳 IPPE 候选之后加入全可见 Board corners 的 `solvePnPRefineLM`，并在 refined pose 非有限、点落到相机后方、deck normal 翻面、超过既有 reprojection gate 或 RMSE 变差时安全回退原 IPPE pose。修复后的 `static seed1` 与 `rollpitch seed1` headless smoke 均完成 GNSS rendezvous、Planar Board 捕获并达到 `WAIT_LANDING_WINDOW`；两轮 Safety/Planar Board gate 均通过，static current-normal 为 `0.176°/0.361° RMSE/P95`，rollpitch 为 `0.149°/0.249°`，且 descent/contact/penetration/`NAV_LAND`/Disarm/nonfinite 均为 0、`touchdown_confirmed=false`、terminal stabilization 未应用。Future Twist/0.5 s 完整 shadow hard gate 仍失败，不属于本次修复验收。当前 shell 的 `DISPLAY` 与 `WAYLAND_DISPLAY` 都为空，所以 ID4/5/6/7 实际 GUI 视觉布置仍标记为 `GUI visual verification pending`。

### 3.2 船舶 GNSS

传感器节点发布：

```text
/deck/gps/fix       sensor_msgs/msg/NavSatFix
/deck/gps/velocity  geometry_msgs/msg/Vector3Stamped
```

支持理想/含噪配置、采样频率、固定延迟、丢包、固定种子和 reset 后确定性复现。速度语义为 world ENU；控制器统一转换到 local NED。

### 3.3 ArUco

检测器发布：

```text
/aruco/pose
/aruco/visible
/aruco/pose_source
/aruco/board_marker_count
/aruco/board_reprojection_rmse_px
/aruco/debug_image
```

四尺度 ID0/1/2/3 Marker 继续使用原有有状态选择，entry threshold、hold hysteresis、border margin、stable challenger 和 missing grace 均未重写。PnP 位姿统一补偿到 `deck_landing_up` 后再进入控制坐标链；失效帧发布 `visible=false / pose_source=NONE`，不复用陈旧 pose。

legacy/default 保留 frozen ID0/4/5/6 非共面板：ID0 为 `0.50 m`，ID4/5/6 为 `0.75 m` 且采用历史 ±45° 倾斜标定，继续走 legacy `noncoplanar` estimator 与 primary-Marker 触发语义。

Marine 不再复制该几何。远距目标为 ID4/5/6/7 四个 `0.50 m` 共面 Marker，中心分别为 `(0.78,0.78,0.002)`、`(0.78,-0.78,0.002)`、`(-0.78,0.78,0.002)`、`(-0.78,-0.78,0.002) m`，全部 `rpy=(0,0,0)`、平贴 `landing_deck`。`>=2` 个有效 Board Marker 时先使用 `solvePnPGeneric(..., SOLVEPNP_IPPE)` 按正深度、deck normal 物理方向、reprojection RMSE 和上一帧视觉连续性消歧，再以已选 IPPE pose 为初值对同一帧全部可见 Board corners 执行 `solvePnPRefineLM`；refined pose 只有重新通过全部物理约束、既有 reprojection hard gate 且 RMSE 不变差时才采用，否则回退原 IPPE。1 个远距 Marker 时用已知 `T_marker_deck` 转回统一 deck center (`FAR_SINGLE`)；0 个远距 Marker 时才回到 ID0/1/2/3 `MarkerSelector` (`NEAR_SINGLE`)。OpenCV IPPE 只在内部把真实 `z=0.002 m` 平面临时平移到 `z=0`，输出再严格恢复到 deck origin。完整理论与根因证据见 [`PLANAR_ARUCO_BOARD.md`](PLANAR_ARUCO_BOARD.md) 和 [`PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md`](PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md)。

## 4. 坐标和时间

统一坐标：

- `camera_optical`：右、下、前。
- `base_link_frd`：前、右、下。
- `local_ned`：北、东、下。
- `deck_landing_up`：x 甲板前、y 甲板左、z 甲板上。
- `vessel_body`：marine WAM-V canonical 船体运动参考系，与官方 `wamv/base_link` 轴语义对齐，neutral world z≈0.2 m。
- `landing_deck`：marine 固定 UAV 着陆平面中心 frame，相对 `vessel_body` z=+1.8 m。
- Gazebo world：ENU。

视觉位姿使用完整刚体链：

```text
T_local_ned_deck_landing_up
= T_local_ned_body_frd
* T_body_frd_camera_optical
* T_camera_optical_marker
* T_marker_deck_landing_up
```

控制器检查 PX4 odometry `pose_frame`，使用 `VehicleLocalPosition.ref_lat/ref_lon/ref_alt` 建立 WGS84/local NED 参考。图像时间与 PX4 时间先映射到统一 ROS 时间域，再从 `VehiclePoseHistory` 插值图像采样时刻的机体位姿，避免把当前姿态错误用于历史图像。

## 5. 引导和视觉接管

GNSS 会合路径会：

- 校验 WGS84 输入、年龄、跳变和速度。
- 将船舶位置转换为 PX4 local NED。
- 限制位置目标变化率和搜索半径。
- 以实时船舶位置为 ArUco 搜索中心。

视觉接管会：

- 校验完整外参、消息 frame、观测顺序和测量跳变。
- 比较 GNSS 与视觉甲板位置一致性。
- 对 GNSS 目标和视觉目标做有限时间线性混合。
- 短时丢帧保持并衰减前馈，长时丢失恢复到 GNSS。

## 6. 状态估计和预测

三维常速度 Kalman Filter 使用视觉采样时间更新甲板位置、速度和协方差，处理：

- 重复或倒退时间。
- 异常时间间隔。
- Mahalanobis 离群点。
- 短时预测和长时重初始化。

主要输出：

```text
/landing/estimated_deck_odometry
/landing/predicted_deck_pose
/landing/vertical_state
/landing/raw_relative_height
/landing/relative_vertical_velocity
```

受限预测器限制预测时域和最大位置偏移。垂直估计独立处理低高度甲板 z、相对高度和相对垂直速度；下视相机 FRD 外参为 `[0, 0, 0.14] m`。

节点还实现独立的甲板 6-DoF shadow 误差状态估计器。当前平移是
`uav_centered_ned` 中的 `deck-uav` 相对位移，线速度/加速度是甲板自身
NED 导数；姿态状态为 `R/ω/α`。输入只使用完成图像时间对齐和 Marker
坐标统一后的 ArUco 甲板中心相对位姿，以及同时刻 PX4 NED 速度用于补偿
无人机观测原点移动；不使用 PX4 绝对位置、甲板 GNSS 或 Ground Truth。

名义平移使用白噪声 jerk 常加速度模型，接受观测的最近 `0.30 s` 滤波
位置另做局部常加速度拟合以发布线导数；姿态创新使用 SO(3) 旋转对数，
预测使用中点角速度积分。误差状态和拟合导数都发布有限、半正定协方差。

Shadow 输出为：

```text
/landing/deck_motion_shadow/state              nav_msgs/msg/Odometry
/landing/deck_motion_shadow/trajectory         trajectory_msgs/msg/MultiDOFJointTrajectory
/landing/deck_motion_shadow/status             std_msgs/msg/String
/landing/deck_motion_shadow/trusted_horizon_s  std_msgs/msg/Float64
```

轨迹在每条消息发布时把无人机原点冻结为 `uav_origin_ned`，以 `0.05 s`
采样到最后视觉样本后的 `1.0 s`；累计外推不超过 `0.5 s` 的区间由独立
可信时域话题标记。非法输入、时间倒退、离群、翻转姿态和长期丢失不会刷新可信
时域。该 shadow 在 `TrajectorySetpoint` 发布后运行，未接入 MPC、生产位置估计、
着陆窗口、下降参考、触地或状态机。

2026-08-30 已完成 replay provenance closure。只读 shadow diagnostic 记录：

```text
odometry_timing:
  production callback sequence
  callback receipt / PX4 sample+sync timestamp
  mapped sample time / filtered offset / history reset+insert
  Px4RosTimeMapper update 前 checkpoint state

update_input:
  unified estimator event sequence
  callback receipt / image sample time
  relative pose / image-time UAV velocity / marker id

trajectory_origin:
  unified estimator event sequence
  trajectory publish time / production estimator sample time
```

`update_input` 与 `trajectory_origin` 使用同一单线程 production event sequence；离线 strict replay 不再用 rosbag 跨 topic write timestamp 决定 `INPUT/PREDICT` 先后。新的 Marine safe-altitude `static_s1 + combined_s1` provenance-complete smoke 已达到 `621/621 + 622/622 = 1243/1243` trajectory origin 配对，timing provenance 分别 `4654/4654`、`4709/4709`，mapped sample time、filtered offset、mapper pre-state/history-reset mismatch、event sequence gap/duplicate 与全部 estimator origin state error 均为 0。两轮 Safety Gate 与 Planar Board Gate 均 PASS；下降、接触、穿透、`NAV_LAND`、自动 Disarm 和 terminal stabilization 均未发生。

## 7. 水平跟踪

### 7.1 默认规则式控制

默认模式使用预测甲板位置、甲板速度前馈、位置反馈和相对速度阻尼。相对速度增益根据估计甲板加速度连续调度，以兼顾匀速与换向场景。

控制器对位置目标、速度前馈、加速度前馈和目标变化率分别限幅。观测变旧时前馈平滑衰减，严重失效时进入恢复路径。

### 7.2 可选相对 MPC

显式选择 `tracking.mode=RELATIVE_MPC` 后启用四状态二维相对 MPC：

- 状态为水平位置误差和相对速度。
- 输出为 `TrajectorySetpoint.acceleration[x,y]` 前馈。
- 固定稀疏 QP 使用 OSQP `v1.0.0` 与 OsqpEigen `v0.11.2`。
- 支持输入、速度和控制增量约束、warm start、求解耗时与状态诊断。

任一输入非法、求解失败、超时或输出非有限时，本周期使用并行维护的完整规则式输出。进入接触敏感终端阶段后主动切换为 `TERMINAL_RULE_BASED_TRACKING`，该切换不是 solver failure。

### 7.3 Prediction-informed reference / MPC

当前还实现两个显式 safe-altitude tracking mode：

```text
PREDICTION_INFORMED_REFERENCE_FF
PREDICTION_INFORMED_REFERENCE_MPC
```

两者都只使用已经冻结的 future horizontal-position prediction。固定 `tau_ref=0.45 s` 的 6-DoF future deck-center candidate 只替换水平 position reference；future horizontal velocity/acceleration 仍未获授权进入 production。prediction missing/stale/invalid 时自动回退已验证的当前-state reference path，既有 position/velocity/acceleration 限幅继续生效。

`PREDICTION_INFORMED_REFERENCE_MPC` 在上述 position reference 上叠加 Relative MPC acceleration layer。当前 formal Marine safe-altitude 最优配置冻结为：

```text
prediction lookahead = 0.45 s
velocity_feedforward_gain = 0.25
relative_mpc.velocity_state_weight_scale = 1.0
relative_mpc.maximum_acceleration_mps2 = 1.5
relative_mpc.maximum_acceleration_increment_mps2 = 0.25
relative_mpc.acceleration_feedforward_scale = 1.0
relative_mpc.use_deck_acceleration_disturbance = true
```

2026-08-31 `static/rollpitch/combined/rigid_body_motion × seed1/2/3` safe-altitude 正式矩阵保持 Safety=`12/12 PASS`；动态 `combined/rigid_body_motion` 的 Planar Gate=`6/6 PASS`、GT false-open gate=`6/6 PASS`。动态六轮 Relative MPC `fallback/non-solved/deadline miss=0`，solve-time P95=`0.216–0.259 ms`。相比先前同模式 `velocity_feedforward_gain=1.0`，combined mean horizontal RMSE `0.273→0.179 m`、relative-speed RMSE `0.399→0.290 m/s`；rigid-body 分别 `0.267→0.170 m`、`0.395→0.292 m/s`。

该改善仍不足以授权动态下降：6 个 dynamic episode 的 online Landing Window 均未打开；按统一冻结脚本仅用 Ground Truth 替换 horizontal error / relative-speed 两个 reject bit、同时保留其余 online 安全 gate 后，各 episode 最长连续满足时间为 `0.30–0.65 s`，仍全部低于冻结的 `1.00 s` dwell。readiness-local 因果链已经排除 memoryless direction governor、current-cycle half-space 和单周期 current-input oracle；sequential oracle replay 则证明正确 current relative velocity 若连续作用 `0.40 s` 可达到 `91.3%` improving。两级完全因果 estimator-history 候选随后给出上下界：C1 单次 accepted KF velocity correction 将 worst-episode relative-velocity P95 `0.3056→0.2835 m/s`，但 command-level mean reduction 仅 `0.002646 m/s`，冻结为 `INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED`；固定 `0.40 s` unit-weight accepted-innovation sum 把 mean reduction 提高到 `0.01087 m/s`、5/5 qualifying episode 为正，却只有 `67.4%` improving、`15.22%` worsening，并使 worst-episode relative-velocity P95 恶化到 `0.3504 m/s` (`1.1467×`)。因此又冻结 `INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED`。随后按预注册 split 仅用 `combined_s1 + rigid_body_motion_s1` 识别 two-bin causal fixed-lag reconstruction，得到 `w_recent=1.08410`、`w_old=-0.24124`、`rank(X)=2`、`κ2=3.153`；四个 held-out seed2-3 episode 上 candidate availability=`100%`、worst relative-velocity P95 `0.2988→0.2211 m/s` (`0.7398×`)，8/8 qualifying events 全部可用，last-0.20 s command replay 为 `76.47%` improving、`0%` worsening、mean one-step true-speed reduction=`0.01027 m/s`，且 4/4 episode mean effect 为正。因此冻结 `FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN`。default-off、MPC-only production shadow 的理论与构建说明随后已冻结：online history 使用 estimator callback `receipt_time_s` 作为 causal event time，固定 `0.40 s` two-bin history 与上述两个系数，仅允许独立 shadow Relative-MPC solve，唯一新运行参数为 `fixed_lag_innovation_mpc_shadow.enabled=false`。implementation-only 阶段已先在同一六个冻结 Bag 上完成 receipt-time compatibility gate：receipt 语义下 diagnostic refit 为 `w_recent=1.05965`、`w_old=-0.23684`、`rank=2`、`κ2=3.157`，但 online/appplied coefficients 继续严格使用原冻结 `1.0841008128249028/-0.24123558180605872`；held-out worst relative-velocity P95 ratio=`0.7424`，`76.47%` improving、`0%` worsening、mean one-step reduction=`0.01027 m/s`、4/4 episode mean effect 为正，solve/command-contract failure=`0/0`，因此 compatibility gate 通过。随后已实现 ROS-free fixed-lag history/reconstruction、与 estimator replay 共 sequence 的 receipt-time history update、独立 shadow Relative-MPC solver/previous-control、固定 31-field numeric replay telemetry、human status topic 与严格 replay evaluator；默认关闭时不创建第二 solver，shadow 输出从不写 production estimator/MPC/setpoint/Landing Window/state machine/safety path。implementation 回归为 `482 tests, 0 errors, 0 failures, 0 skipped`。clean commit `f2fd5f8` 上随后执行了预注册 safe-altitude smoke：`static/rollpitch seed1 × baseline/shadow` 四轮 Safety/Planar 均 PASS、无下降/接触；两份 shadow Bag 的 31-field strict replay 均为 `600/600` candidate exact、shadow first-control max error=`0`、solve/nonfinite/contract failure=`0`，runtime Ground Truth/future-horizontal-twist usage=`0`。但预注册的跨独立闭环 A/B command-value exact-isolation gate 未建立：static/rollpitch 两组 formal window 的 baseline/shadow PX4 setpoint 起始 sim timestamp 分别错开 `1.060 s / 0.332 s`，400-cycle 窗内共同 timestamp 均为 0，按索引比较则 setpoint `400/400` mismatch，且 ±5 cycle 诊断平移仍无法形成 exact same-input pairing。因此按计划冻结 `FIXED_LAG_INNOVATION_MPC_SHADOW_CROSS_RUN_COMMAND_ISOLATION_NOT_ESTABLISHED` 并停止 dynamic seed 扩展；这不是 runtime shadow 数值写入 production path 的证据，而是独立 SITL 闭环无法提供无歧义同输入数值对照。随后单独冻结并执行 deterministic same-input isolation：复用两份 shadow Bag 的 `600+600` production input cycle，独立维护 production-only、production+shadow 两条 production solver/previous-control 链，所有 success/status/active-constraint/reset mismatch=`0`，production first-control 与 propagated previous-control max error 均为 `0.0`；在 static index=`200` 注入 shadow-only NaN 后仅 shadow reset 1 次、下一周期恢复，production normal-vs-injected mismatch 仍为 `0`。因此冻结 `FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS`；fresh 回归为 `483 tests, 0 errors, 0 failures, 0 skipped`。随后从 clean commit `9539a7b` 恢复 dynamic safe-altitude baseline prerequisite 时，`combined_s1_baseline` 通过 Safety/Planar/GT-false-open，但未启用 shadow 的 `rigid_body_motion_s1_baseline` 出现 1 次 Ground-Truth false-open：1.00 s dwell 内最大水平误差=`0.14925 m`、最大水平相对速度=`0.20873 m/s > 0.15 m/s`。按预注册计划立即停止，未运行任何 dynamic shadow 或 seed2-3。冻结 `DYNAMIC_SAFE_ALTITUDE_SHADOW_VALIDATION_BLOCKED_BY_BASELINE_FALSE_OPEN_REPRODUCIBILITY`。baseline false-open reproducibility diagnosis 随后仅用新旧 rigid seed1 frozen Bag 完成：NEW first false-open 前 1.00 s 的 online/GT horizontal-error max=`0.12598/0.14851 m` 均在 `0.15 m` 内，而 online relative-speed max=`0.13525 m/s`、GT max=`0.20873 m/s`；critical dwell 的 relative-velocity direction cosine mean=`0.133`、median=`-0.021`，TargetStateEstimator deck-velocity vector error mean=`0.205 m/s`，PX4 UAV-velocity error mean=`0.0676 m/s`。两轮 estimator 均连续 update、无 reject/reset，NEW observation age 还更低（约 `12 ms` vs OLD `24 ms`）。因此冻结 `ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE`。first WAIT sim phase 另有 `1.12 s` 差异且 NEW 同相位物理轨迹更接近 readiness，这解释触发条件但不改变直接 false-safe 机制。随后完成 frozen fixed-lag Landing Window relative-speed veto offline qualification：NEW first false-open dwell candidate `20/20` available、7 个周期可打断原 speed false-safe，但 augmented replay 随后又出现 1 次 GT horizontal-error false-open；四个 held-out dynamic episode availability 均为 `100%`、speed P95 error worst ratio=`0.8037`，physically-safe cohort direct-veto false-reject 却为 `134/281=47.69%`，因此冻结 `FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED`。fixed-lag reconstruction 继续只保留在 default-off MPC shadow，不能直接用于 Landing Window safety threshold。随后 multi-channel causal diagnosis 冻结为 `TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR`：NEW rigid velocity false-safe 中 deck/UAV velocity-error median=`0.18695/0.04473 m/s` 且 `100%` 样本 deck error 更大，四个 held-out dynamic episode 的 velocity false-safe 也全部为 `DECK`；position false-safe 则在 NEW rigid 与四个 held-out dynamic episode 中均为 `MIXED`，NEW rigid 最长连续 position false-safe=`3.20 s`，held-out dynamic=`1.20–1.45 s`。position covariance 在 false-safe cohort 的 1/2/3σ coverage=`3.6%/18.8%/45.2%` 且 Spearman(error,sigma)=`0.0525`，不支持直接 uncertainty margin；velocity covariance同样缺少 error-discriminative ordering。随后 split-channel causal safety qualification 得到部分正结果：velocity persistent guard 在 design-only 选择中冻结 `T_v=0.20 s`，六个 held-out episode availability=`100%`、augmented false-open=`0`、true-safe false-veto=`2/1050=0.1905%`、rollpitch GT-valid open retention=`100%`，因此冻结 `LANDING_WINDOW_VELOCITY_PERSISTENT_CAUSAL_GUARD_SUPPORTED_FOR_LATER_SHADOW_DESIGN`。position direct-raw control-cycle guard 失败后，又按独立计划完成 accepted-marker causal max-envelope qualification：固定 `W_env=0.10 s` 后 design 五个 `T_p` 全部命中 frozen horizontal false-open 且 design true-safe false-veto=`0`，按最大 passing rule 选出 diagnostic `T_p=0.30 s`；六个 held-out position candidate availability=`100%`、position true-safe false-veto=`0/1050`，但 position-only hard gate 因 static 仍有 1 次 GT speed false-open而失败。与 frozen velocity `T_v=0.20 s` 组合后，六个 held-out augmented false-open=`0`、GT-valid open retention=`100%`、combined true-safe false-veto=`2/1050=0.1905%`，然而 PRIMARY NEW rigid 后续仍出现 2 次 false-open，分别为 GT horizontal-error `0.18557 m` 与 GT relative-speed `0.19437 m/s` 超限。因此冻结 `LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED`；`T_p=0.30 s` 仅保留为 design diagnostic evidence，不具运行授权。combined residual false-open causal diagnosis 随后冻结 `COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR`：position residual 中 deck/UAV position-error median=`0.10396/0.05018 m`、20/20 样本 deck error 更大，velocity residual 中 deck/UAV velocity-error median=`0.20406/0.03457 m/s`、20/20 deck error 更大；两次 residual 的 candidate availability 均=`100%`、estimator status/timing 均正常，但 unsafe evidence 只有 `30%/10%`，不支持 persistence-dropout 解释。relative-state reconstruction error median仅 `0.00510 m / 0.00309 m/s`，因此 bottleneck 进一步收敛到 upstream TargetStateEstimator state accuracy。当前下一任务改为 TargetStateEstimator state-error causal correction qualification；dynamic shadow 扩展、command authority、dynamic descent/contact 仍未授权。完整结果见 [`READINESS_SEQUENTIAL_ORACLE_COMMAND_HISTORY.md`](../results/READINESS_SEQUENTIAL_ORACLE_COMMAND_HISTORY.md)、[`CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md`](../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md)、[`CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md`](../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md)、[`CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md`](../results/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md)、[`FIXED_LAG_INNOVATION_MPC_SHADOW_SAFE_ALTITUDE_VALIDATION.md`](../results/FIXED_LAG_INNOVATION_MPC_SHADOW_SAFE_ALTITUDE_VALIDATION.md)、[`FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION.md`](../results/FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION.md)、[`FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_QUALIFICATION.md`](../results/FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_QUALIFICATION.md) 与 [`LANDING_WINDOW_MULTI_CHANNEL_FALSE_SAFE_CAUSAL_DIAGNOSIS.md`](../results/LANDING_WINDOW_MULTI_CHANNEL_FALSE_SAFE_CAUSAL_DIAGNOSIS.md) 与 [`LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_QUALIFICATION.md`](../results/LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_QUALIFICATION.md)。

TargetStateEstimator joint fixed-lag innovation state reconstruction qualification 随后仅使用 frozen Bag 完成。9 个 Bag 的 production CV-KF replay 均达到 status mismatch=`0`、posterior position/velocity max replay error `<=7.78e-15`；position coefficients 只在 `combined_s1 + rigid_body_motion_s1` 上识别，得到 `w_p_recent=0.2412413368420786`、`w_p_old=-0.09532652847865214`、`rank=2`、`condition=3.1613`。四个 held-out seed2-3 episode candidate availability=`100%`，position P95 ratio=`0.808–0.847`、aggregate position RMSE ratio=`0.8111`、mean 4/4 改善，继承 velocity P95 ratio=`0.820–0.886`；PRIMARY/static/rollpitch joint-state replay 也均 GT false-open=`0`，rollpitch GT-valid open retention=`100%`。但 historical held-out true-safe false-reject=`138/285=48.42%`，四轮均 `>25%`；其中 velocity channel 参与 `135` 个、position channel仅 `10` 个。因此冻结 `TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED`。该负结论否定的是 reconstructed joint state 直接进入 Landing Window hard threshold；position innovation reconstruction 的 state-accuracy 正证据保留，但尚未获得 runtime shadow 授权。完整结果见 [`TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION.md`](../results/TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION.md)。

后续 fixed-lag velocity safety-confidence discrimination diagnosis 初始阶段严格只读取 `combined_s1 + rigid_body_motion_s1 + PRIMARY`，并冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DIAGNOSIS_INSUFFICIENT_COHORT`：`HAZARD_FALSE_SAFE=101`，但 `TRUE_SAFE_RECON_FALSE_REJECT=12 < 20`，因此没有执行 feature scoring。随后按已提交的 cohort-expansion 计划仅新增 `combined_s2 + rigid_body_motion_s2`，继续未读取 `combined_s3 + rigid_s3 + static_s1_shadow + rollpitch_s1_shadow`。expanded cohort 达到 sufficiency gate：hazard=`159`、覆盖 `5/5` episode；true-safe reconstruction false-reject=`24`、覆盖 `4/5` episode。九个预注册 online-only scalar feature 均为 `100%` coverage、5/5 LOEO evaluable，但没有任何 feature 达到 pooled `AUC_sep>=0.80` 与 worst-LOEO `>=0.75`；最佳 `direction_disagreement` 也只有 pooled=`0.7212`、worst-LOEO=`0.6934`。因此正式冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED`：禁止用这九个单特征在同一 diagnosis 数据上继续选 runtime threshold/dwell，也继续禁止 reconstructed velocity 直接进入 Landing Window hard threshold。fixed-lag reconstruction 的 state-accuracy、receipt-time compatibility、same-input shadow isolation 和 sequential command-leverage 正证据仍保留，所以后续只允许在约 `5 m` safe altitude 研究其 Relative-MPC control-state 价值，Landing Window/state machine 保持 production estimator path，dynamic descent/contact 继续锁止。完整结果见 [`FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DISCRIMINATION_DIAGNOSIS.md`](../results/FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DISCRIMINATION_DIAGNOSIS.md) 与 [`FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_COHORT_EXPANSION_DIAGNOSIS.md`](../results/FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_COHORT_EXPANSION_DIAGNOSIS.md)。

fixed-lag Innovation MPC safe-altitude control-authority 已完成 default-off implementation，但尚未获得 active closed-loop 结论。新增唯一运行参数 `fixed_lag_innovation_mpc_control_authority.enabled=false`；启动互锁限定 `marine + PREDICTION_INFORMED_REFERENCE_MPC + rendezvous_altitude_m>=7.0`，并禁止 relative/final descent、terminal contact、`NAV_LAND`。候选继续复用冻结 two-bin reconstruction 和独立 Relative-MPC solver，只替换 candidate MPC 的 current horizontal relative velocity；每周期 production MPC 仍先求解，candidate slew 约束严格相对上一周期实际选中的 acceleration command。reconstruction invalid/stale、candidate solve failure/nonfinite 或 `1.5 m/s²` acceleration / `0.25 m/s²/cycle` increment contract 不满足时，同周期保持 production MPC command。Landing Window 的 horizontal error / relative speed 仍只来自 production `TargetStateEstimator` 与 PX4 UAV state。新增 27-field active-control provenance 和 Ground-Truth-free contract evaluator；static/runtime-free contract `19/19 PASS`，全工作区回归 `491 tests, 0 errors, 0 failures, 0 skipped`。当前状态已继续推进到 clean-commit design A/B。`deb7818` 上 `combined_s1/rigid_body_motion_s1 × baseline/control` 四轮均保持 no descent/contact/NAV_LAND/Disarm；两个 control Bag 的 27-field contract 均为 `600/600` candidate active、contract/selection mismatch=`0`、runtime Ground Truth/future-horizontal-twist usage=`0`，candidate solve P95=`0.257/0.255 ms`。velocity-only candidate 将 combined/rigid horizontal-position RMSE `0.12890→0.11188 m / 0.13252→0.11453 m`，relative-velocity RMSE `0.18154→0.17787 m/s / 0.19077→0.18172 m/s`；formal GT readiness 分别 `0.69989→0.70031 s` 与 `0.50018→0.80029 s`。但 `rigid_body_motion_s1_control` 的 Planar gate 因 `diagnostic_frames_paired=false` FAIL（`1425` 个 diagnostic frame 中 `1` 个 pose-source frame 未配对；其余 planar sub-gates PASS），因此预注册 Design Gate B overall FAIL，冻结 `FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_DESIGN_GATE_REJECTED`，held-out seed2/3 未授权且不得 rerun/tuning rescue。后续只读 diagnosis 已依次冻结 `FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED` 与 `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED`，因此 fixed-lag current-input control-authority 分支已关闭。完整证据见 [`FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_IMPLEMENTATION.md`](../results/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_IMPLEMENTATION.md) 与 [`FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_DESIGN_AB.md`](../results/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_DESIGN_AB.md)。

## 8. 着陆窗口与相对下降

着陆窗口联合检查：

- Marker 可见性和观测年龄。
- 水平误差和水平相对速度。
- 甲板倾角。
- 状态估计与预测有效性。
- 相对高度。

窗口包含进入/退出迟滞和连续满足时间，并发布拒绝原因。相对下降使用甲板相对高度而不是固定世界高度；高、中、低三段下降速率独立限幅，甲板垂直速度默认作为前馈。

当前还实现了独立的 `PredictiveLandingWindow` shadow-only future veto。它不能比 Reactive Window 更早授权：只有现有 Reactive Window 已完成全部 current-state 阈值和 `1.00 s` 连续满足后，才扫描 production `DeckMotionEstimator` 预测轨迹。frozen replay-observable Marine 4×3 horizon 分析把第一版 production future-normal/tilt trusted horizon 冻结为 `0.70 s`；future vertical velocity=`0.25 s`、future angular velocity=`0.20 s` 继续保留为诊断，不进入第一版窗口。为避免把 P95 prediction accuracy 误当作零误差安全保证，future tilt 使用由 frozen 12-episode normal-error 最大 episode P95 上包络预先定义的线性 guard margin：`0.5°` at `τ=0` 线性增长到 `2.0°` at `τ=0.70 s`，并要求 `predicted_tilt + margin(τ) <= 5°`。prediction missing/stale、trajectory coverage 不足、非法四元数、时间顺序错误或 angular-motion tail alarm 均 fail closed。该结果只发布 shadow decision/provenance，不进入状态机、下降参考或 setpoint。

2026-08-31 的新 Marine `static/rollpitch/combined/rigid_body_motion × seed 1/2/3` production-shadow 复验中 Safety Gate 为 `12/12 PASS`。static 3/3 的 Predictive safe-window retention 均为 `100%`，false-safe=`0`；rollpitch 3/3 false-safe=`0`、unsafe-window rejection=`100%`，safe-window retention 分别约 `11.9% / 18.3% / 14.5%`，true-veto 合计 `528`，unsafe phase 的 Ground Truth lead P95=`0.65 s`。combined 与 rigid_body_motion 共 6 轮 Reactive Window 自身没有形成可评分开窗，拒绝原因集中在 current horizontal error 与 relative horizontal speed，因此该结果不归因为 Predictive Window failure。完整证据见 [`PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md`](../results/PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md)。

窗口短时关闭时暂停下降；严重失效时恢复到更高相对高度。恢复后锁止再次下降，必须重新完成视觉接管或重启任务才能解除。

## 9. 最终下降与触地

最终下降必须显式启用，并要求相对下降已启用且测试高度严格为 `0.50 m`。下降参考分为接近、近接触和安全终端段，最低命令相对高度为 `0.05 m`。

`TouchdownDetector` 联合：

- PX4 land detector。
- 视觉相对高度。
- 垂直相对速度。
- 动态平台水平相对速度。
- 在线视觉甲板平面给出的滑橇间隙证据。

视觉高度不能单独确认触地。候选必须连续满足并带迟滞；候选期间冻结下降参考，确认后进入 `TOUCHDOWN_HOLD` 并锁存。

升沉甲板接触后保持甲板相对高度和相对垂直速度。固定正 `+2° roll/pitch` 还可显式启用终端接触稳定化：

- 甲板法向到有限水平加速度偏置的平滑映射。
- 接触锚点和中心顺应。
- 切向速度阻尼。
- 候选/保持阶段的受限参考预压与向下加速度预压。
- 姿态与角速度安全监视器。

该功能继续使用 PX4 Offboard position setpoint，不发送 attitude setpoint。

## 10. 状态机与恢复

主路径：

```text
INIT
→ WAIT_FOR_PX4
→ OFFBOARD_PRE_STREAM
→ ARM_AND_TAKEOFF
→ WAIT_DECK_GNSS
→ RENDEZVOUS_GNSS
→ ACQUIRE_ARUCO
→ VISUAL_HANDOVER
→ TRACK_TARGET
→ WAIT_LANDING_WINDOW
→ DESCEND
→ FINAL_DESCENT
→ TOUCHDOWN_CANDIDATE_HOLD
→ TOUCHDOWN_HOLD
→ DONE
```

恢复路径包括 `RECOVER_TO_GNSS`、`RECOVER_CLIMB` 和 `ABORT`。终端触地开始后发生恢复视为本轮失败，不能用再次下降覆盖首次失败。

## 11. 实验与结果

实验工具支持单轮、顺序批量、seed 展开、resume、失败分类、轻量/诊断 Bag、参数快照、离线重评测和聚合。

6-DoF shadow 另有专用 evaluator 与冻结的
`static/rollpitch/combined/rigid_body_motion × seed 1/2/3` 顺序运行脚本。
相对方案约 `5 m` 正式矩阵见
[`results/deck_motion_shadow_relative_5m_20260809`](../../results/deck_motion_shadow_relative_5m_20260809/manifest.json)，
实际相对高度 RMSE 为 `5.175–5.346 m`：

- `12/12` 均保持 `DESCEND/contact/penetration/NAV_LAND/Disarm = 0`；时间同步错误、
  Ground Truth 无效样本和非有限输出也均为 `0`。
- 有效覆盖率全部为 `100%`。当前法向 RMSE/P95 范围为
  `0.122°–0.249° / 0.200°–0.403°`，对应门为 `12/12`。
- `0.5 s` 预测水平/垂直位置 P95 为 `0.029–0.142 m / 0.037–0.045 m`，
  法向 P95 为 `0.457°–1.145°`，三项门均为 `12/12`；wrapped yaw 为 `11/12`。
- `0.5 s` 水平速度、垂直速度和角速度 P95 范围为
  `0.081–0.364 m/s`、`0.088–0.124 m/s`、`0.856°/s–2.930°/s`，门通过数分别为
  `6/12`、`2/12`、`3/12`。
- 全部硬门总结果为 `2/12`（static seed1/3）。失败集中在未来 twist，而不是
  约 `5 m` 的当前位姿或未来位置，因此本轮未触发约 `3 m` 像素分辨率对照。
  结果不授权 NMPC、动态姿态下降或真实接触。

Marine Planar Board 的 IPPE-only 修复前正式矩阵保留在
[`results/deck_motion_shadow_planar_marine_local7m_20260813`](../../results/deck_motion_shadow_planar_marine_local7m_20260813/manifest.json)。
固定 `static/rollpitch/combined/rigid_body_motion × seed 1/2/3` 下，安全门为 `12/12`、
Planar Board 门为 `9/12`、完整 shadow 硬门为 `0/12`。失败只集中在 static current normal：
`RMSE=1.186–1.421°`、`P95=2.010–2.455°`。离线 A/B/C 分解、tilt bins 与 PX4 timing
见 [`PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md`](PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md)。

加入 IPPE 后 `solvePnPRefineLM` 的正式复验位于
[`results/deck_motion_shadow_planar_marine_refinelm_local7m_20260815`](../../results/deck_motion_shadow_planar_marine_refinelm_local7m_20260815/manifest.json)。
该目录是新结果，不覆盖 20260813 历史数据；仍使用完全相同的 4 场景 × 3 seed、
`rendezvous_altitude=7.0 m`、safe-altitude runner 和既有 hard gates：

- 安全门 `12/12`；Planar Board 门 `12/12`；完整 shadow 硬门仍为 `0/12`。
- 12 轮都没有进入下降/接触路径，也没有 `NAV_LAND`、Disarm、touchdown confirmation、
  terminal stabilization、时间同步错误或非有限输出。
- static seed1/2/3 current-normal `RMSE/P95` 分别由修复前
  `1.186°/2.010°`、`1.421°/2.455°`、`1.284°/2.303°` 降到
  `0.151°/0.291°`、`0.134°/0.252°`、`0.145°/0.288°`。
- 其余 9 个动态轮次 current-normal RMSE 为 `0.148–0.249°`，P95 为
  `0.247–0.449°`；没有为了 static 改善牺牲动态 Board gate。
- 全矩阵观察到 2/3/4 Marker；14 个单 Marker 帧全部路由到 `FAR_SINGLE`。
- Future Twist/0.5 s 完整 shadow hard gate 仍未通过；本轮没有修改或调参这些通道。

随后基于同一固定 12 Bag 新增 `scripts/analyze_future_twist_causality.py` 做严格 publish-time
`0.5 s` causal diagnosis。重新计算确认 future horizontal/vertical position、normal、yaw
均为 `12/12`，真正阻塞项为 horizontal velocity `0/12`、vertical velocity `5/12`、angular
velocity `3/12`。7333 个可评分 origin 的 observation age median/P95/max 约为
`0.032/0.052/0.128 s`，与三类 future twist error 的相关性均接近 0；误差分解 closure
在数值精度内闭合。全局 horizontal/vertical 的 `h * acceleration estimation error` P95
约为 `0.170/0.070 m/s`，angular-vector 为 `1.340 deg/s`，且与最终误差高度相关；CA model
residual 分别约为 `0.077/0.019 m/s` 与 `0.489 deg/s`。static 中 CV 明显优于 CA，而
combined/rigid-body horizontal 又明显依赖 acceleration，因此全局永久切换 CV 已被固定 Bag
证伪。当前结论是 acceleration estimate 缺少 causal confidence 时会把误差满幅外推到
`0.5 s`；translation 与 rotation 共享 failure mechanism，但 acceleration 分别来自 quadratic
fit 与 SO(3) error-state，不应先假设共享同一参数修复。完整证据见
[`FUTURE_TWIST_CAUSAL_DIAGNOSIS.md`](FUTURE_TWIST_CAUSAL_DIAGNOSIS.md)。本轮未修改 production
estimator，也未运行新的 SITL。

随后对同一固定 12 Bag 实现 production-math offline replay：C++ harness 直接复用
`DeckMotionEstimator`、`VehiclePoseHistory` 与 `transform_marker_to_uav_centered_ned()`，Python 只做
Bag 读取、causal event 编排和 origin equivalence 评分。全部 `7464/7464` trajectory origin
均可配对，sample time 全矩阵精确一致；但 linear velocity/acceleration 的 worst-episode P95
仍为约 `0.0193 m/s / 0.0715 m/s²`，angular velocity/angular acceleration 为约
`0.00217 / 0.00310 rad/s`，未达到预注册 `1e-6` P95 equivalence gate。固定 Bag 还证明
20 Hz shadow state header 不能完整编码 30 Hz estimator update history；补回 visual-state 中间
ArUco 后，剩余分叉主要来自 Bag 未记录 `vehicle_odometry_callback()` 内部 ROS receipt time，
该量进入 PX4→ROS filtered clock offset 和 `VehiclePoseHistory` 插值。统一毫秒级 timing shift
能显著降低四类 replay error，但不能达到冻结门，因此没有合法放宽 tolerance，也没有读取/
解释 covariance 或进行 GT confidence correlation。详见
[`FUTURE_TWIST_ESTIMATOR_CONFIDENCE.md`](FUTURE_TWIST_ESTIMATOR_CONFIDENCE.md)。

为闭合这条数据链，当前实现已增加 shadow-only replay provenance：production 与 replay
共用纯 C++ `Px4RosTimeMapper`，并发布
`/landing/deck_motion_shadow/replay_provenance/odometry_timing`、
`/landing/deck_motion_shadow/replay_provenance/update_input` 与
`/landing/deck_motion_shadow/replay_provenance/trajectory_origin`。这些诊断记录 mapper checkpoint、
实际 estimator update input 与统一 production event sequence，只用于 Bag/offline replay，不进入
controller、landing window 或 estimator 数学。

Replay-observable Marine 正式 4×3 已冻结在
`results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07`，generation commit 为
`a0399b965addcdab7d1e709c20f5cca95ac8a2a9`，generation dirty state=false。12/12 Safety、
Planar Board、timing provenance、estimator event ordering 和 strict equivalence 全部 PASS；
`7464/7464` trajectory origins 配对，matrix worst mapped sample time、filtered offset 和 sample-time
error 均为 0，六项 estimator field 的 matrix worst P95 均为 0。最大非零 strict replay 差值仅为
relative position `1.1831170202396055e-14 m`、linear velocity `1.647749061773549e-14 m/s`、
angular velocity `5.416401477237875e-16 rad/s`，均出现在 `rigid_body_motion_s1`。rosbag write rank
与 production sequence 的 disagreement 仅 `static_s2=2`、`combined_s3=2`，total=4；production
sequence 无 gap/duplicate。Planar diagnostic 四 topic 12/12 严格配对。

因此 Planar Board static 法向与 replay provenance/equivalence 都已完成正式验收。随后只在 frozen `_07` strict replay 上加入 read-only `COVARIANCE <trajectory_index>` 与 `REGIME <trajectory_index>` query，并由 `scripts/analyze_estimator_confidence.py`、`scripts/analyze_estimator_confidence_regimes.py` 复用既有 GT interpolation、derivative、quaternion/normal/yaw 和 production event ordering 完成 confidence validation 与唯一允许的 source/age/channel extension。两轮均保持 `7464/7464` origin strict-equivalent；最终 `7384` 个 origin 可做固定 `0.5 s` future scoring，仅 `80` 个因 future GT 超出 Bag 边界排除，covariance invalid、strict/regime pairing missing、GT interpolation failure 均为 0。

Translation primary uncertainty 继续固定为 `sqrt(trace(translation_covariance[6:9,6:9]))`。source extension 发现 `7347/7384=99.50%` 样本已经使用 `QUADRATIC_FIT`，仅 `37` 个为 `KALMAN`；translation Q5 的 `1476/1476` 样本全部为 `QUADRATIC_FIT`。因此 pooled Pearson=`0.449` 不能归因于 source switching：在 `QUADRATIC_FIT` 内 direct acceleration Pearson/Spearman 仍为 `0.482/-0.045`，P90/P95 tail lift=`0.946/1.114`；`KALMAN` 样本过少且同样没有稳定排序。observation-age 与 uncertainty 的 Pearson/Spearman 仅 `-0.0135/-0.00475`，A1～A5 uncertainty median 均约 `13.240 m/s²`，也不是 staleness proxy。x/y/z secondary axis 均未通过 scenario-stable gate；z 虽有 pooled P90/P95 lift=`1.326/1.568`，但 Spearman 仅 `0.047`。因此 Translation 最终冻结为 `DIAGNOSTIC_ONLY`，不再继续 confidence diagnostic extension。

Rotation primary uncertainty 继续固定为 `sqrt(trace(rotation_covariance[6:9,6:9]))`。Q5 对 direct angular-acceleration P90/P95 tail lift=`1.752/2.392`，对 future angular-velocity vector 为 `1.624/2.135`；两个 channel 在 `rollpitch/combined/rigid_body_motion` 三个 dynamic scenario 均通过预先固定的 tail gate，episode 级分别有 `10/12`、`9/12` 同时达到 P90/P95 lift `>=1.1`。但 rank correlation 仍弱，normal pooled P90 lift 仅 `1.171` 且只在 2/3 dynamic scenario 通过，yaw pooled P90/P95 lift 仅 `0.582/0.622`，只有 1/3 dynamic scenario 通过；三个 rotation per-axis secondary 也都未形成稳定 confidence。因此 Rotation 最终冻结为 `ANGULAR_MOTION_TAIL_ALARM_ONLY`，明确不是 normal/yaw/full-rotation calibrated confidence。translation/rotation shared confidence law=`NOT_SUPPORTED`。confidence semantics 随后用于 quantity-specific horizon freeze：future horizontal position=`0.55 s`、future vertical position=`0.90 s`、future normal/tilt=`0.70 s`；future vertical/angular velocity 仍只作为诊断量。Predictive Landing Window shadow 与 prediction-informed reference/MPC safe-altitude 阶段均已于 2026-08-31 完成正式验证；当前下一授权任务为 dynamic landing readiness closure，dynamic descent/contact 仍未授权。confidence 原始证据见 [`ESTIMATOR_CONFIDENCE_REGIME_MARINE_4X3_20260830.md`](../results/ESTIMATOR_CONFIDENCE_REGIME_MARINE_4X3_20260830.md)。

冻结数据的主要结论：

- smoke：`20/27`，7 个失败均为 `SAFETY_GATE_FAILURE`。
- static/constant02 正式基线：`40/40`。
- 正式消融：`60/60`。
- 关闭组合：`30 NOT_APPLICABLE`，不进入失败分母。
- 正式总体观测成功率：`100/100`，Wilson 95% CI `[0.963, 1.000]`。

完整论文统计和哈希见[论文结果](../results/PAPER_RESULTS.md)与[数据来源](../results/DATA_PROVENANCE.md)。

## 12. 已验证范围

- 静止、`0.2 m/s`、`0.4 m/s` 和 XY 正弦安全高度跟踪。
- 静止、水平匀速和升沉相对下降及真实接触。
- 四状态相对 MPC 的安全高度、下降、接触与规则式回退。
- 固定正 `+2° roll/pitch` 的终端接触稳定化和 10 秒保持。
- 全工作区冻结前基线记录为 `400 tests, 0 errors, 0 failures, 0 skipped`；Predictive Landing Window guard 接入后为 `426 tests`；causal accepted-innovation-history evaluator 接入后为 `471 tests`；two-bin causal fixed-lag evaluator/test 接入后的 fresh 回归为 `472 tests, 0 errors, 0 failures, 0 skipped`。旧非共面 Board 相对 shadow 正式 12 轮的安全隔离为 `12/12`、全性能硬门为 `2/12`。Marine Planar Board RefineLM 正式 4×3 为安全门 `12/12`、Board 门 `12/12`、完整 shadow 硬门 `0/12`。Replay-observable Marine 正式 4×3 `_07` 已完成 12/12 Safety/Planar/timing/event-ordering/strict-equivalence freeze；confidence semantics 已闭合为 Translation=`DIAGNOSTIC_ONLY`、Rotation=`ANGULAR_MOTION_TAIL_ALARM_ONLY`。Predictive Landing Window 新 Marine 4×3 production-shadow Safety=`12/12`，static 3/3 retention=`100%`，rollpitch 3/3 false-safe=`0`、unsafe-window rejection=`100%`。Prediction-informed Relative MPC 最新正式 safe-altitude 4×3 Safety=`12/12`，dynamic GT false-open=`0`，formal GT-counterfactual readiness 最大仅 `0.650 s < 1.00 s`。sequential S1 oracle 在固定 `0.40 s` history 中证明 current relative velocity 具有多周期 causal leverage；C1 single correction 太弱，而 unit-weight `0.40 s` innovation history 又以 `67.4%` improving / `15.22%` worsening 和 `1.1467×` worst-P95 ratio 失败，分别冻结 `INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED` 与 `INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED`。two-bin causal fixed-lag reconstruction 已通过预注册 held-out gate并冻结为 `FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN`；default-off MPC-only production shadow 理论/构建与 implementation 已完成。receipt-time frozen-bag compatibility、static/rollpitch runtime strict replay 和 deterministic same-input isolation 均已通过；same-input 1200 cycle production A/B first-control/previous-control max error=`0.0`，shadow-only failure 注入不改变 production。same-input 阶段 fresh 回归为 `483 tests, 0 errors, 0 failures, 0 skipped`；baseline false-open diagnosis evaluator 接入后为 `484 tests`，fixed-lag Landing Window veto qualification evaluator 接入后为 `485 tests`，multi-channel false-safe causal diagnosis evaluator 接入后为 `486 tests`，split-channel causal safety qualification evaluator 接入后为 `487 tests`；accepted-marker position-envelope evaluator 接入后为 `488 tests`；combined residual false-open diagnosis evaluator 接入后为 `489 tests`；joint fixed-lag estimator-state reconstruction evaluator 接入后为 `490 tests`；velocity safety-confidence discrimination evaluator 接入后的最新 fresh 回归为 `491 tests, 0 errors, 0 failures, 0 skipped`。dynamic baseline false-open 已收敛为 `ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE`；direct fixed-lag speed-veto 冻结 `FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED`；multi-channel diagnosis 冻结 `TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR`；split-channel velocity guard 仅获 later-shadow-design evidence，而 position envelope 又因 PRIMARY residual horizontal/speed false-open 冻结 `LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED`。combined residual diagnosis 已冻结 `COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR`；joint estimator-state reconstruction 因 velocity-threshold true-safe false-reject 过高冻结 `NOT_SUPPORTED`；velocity safety-confidence diagnosis 初始因 false-reject design cohort 仅 `12<20` 冻结 `INSUFFICIENT_COHORT`；随后 expanded 5-Bag cohort 达到 `159` hazard / `24` true-safe false-reject，但九个预注册单特征没有任何一个通过 pooled/LOEO separation gate，因此进一步冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED`。cohort-expansion evaluator/test 接入后 fresh 全工作区回归仍为 `491 tests, 0 errors, 0 failures, 0 skipped`；safe-altitude control-authority implementation 与 19 项静态/runtime-free contract 接入后，全工作区仍为 `491 tests, 0 errors, 0 failures, 0 skipped`。clean-commit `combined_s1 + rigid_body_motion_s1` baseline/control design A/B 已完成并因 rigid control Planar diagnostic pairing hard gate 冻结为 REJECTED；随后只读 residual-readiness diagnosis 使用同一 4 个 design Bag，在两个 control Bag 上得到 `122/122` frozen position reconstruction availability、helper provenance/solve/command-contract 全 PASS，但 position increment aggregate mean one-step horizontal-error reduction 仅 `2.4412e-05 m`、material improving fraction=`0%`，因此冻结 `FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED`。residual event 仍以 speed-only 为主（combined `10/13`、rigid `11/13`）；bag-time/query-time regression test 接入后的 fresh 全工作区回归为 `492 tests, 0 errors, 0 failures, 0 skipped`。后续 residual speed-headroom oracle decomposition 在两个 control Bag 共 `122` samples 上进一步冻结 `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED`：O1/O2/O3 aggregate mean one-step true-speed reduction=`0.0024265/0.0014776/0.0024521 m/s`，material improving=`20.49%/15.57%/25.41%`，O3 binding=`63.93%`；分类 regression test 接入后的 fresh 全工作区回归为 `493 tests, 0 errors, 0 failures, 0 skipped`。因此 fixed-lag current-input control-authority 分支关闭。随后 1 s constrained oracle feasibility 在冻结 `1.5/0.25` acceleration/slew limits 下证明两个 design episode 都存在真实圆约束的充分可达 headroom：combined OUTER/INNER feasible=`306/581 (52.67%)/127/581 (21.86%)`，rigid=`299/581 (51.46%)/114/581 (19.62%)`，冻结 `DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS`；LP correctness regression 接入后的 fresh 全工作区回归为 `494 tests, 0 errors, 0 failures, 0 skipped`。minimum-preview diagnosis 随后精确复现 full-future INNER cohort（combined `127`、rigid `114`），`H=1.00 s` recovery 两场景均=`100%`；`H=0` current-GT-acceleration ZOH 已恢复 combined `126/127=99.21%`、rigid `114/114=100%`，因此 `H50=H80=0.00 s`，冻结 `DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT`；preview semantics/classification regression 接入后的 fresh 全工作区回归为 `495 tests, 0 errors, 0 failures, 0 skipped`。causal-ZOH shared-sequence feasibility 随后精确复现 full-future INNER cohort `127/114` 与 H=0 ZOH-only feasible `126/114`；要求 actual-future 与 current-ZOH 两套 trajectory 共享同一 legal `u[0..19]` 后，combined shared=`83/127=65.35%`、rigid=`75/114=65.79%`，冻结 `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL`；shared-LP correctness/classification regression 接入后的 fresh 全工作区回归为 `496 tests, 0 errors, 0 failures, 0 skipped`。shared-sequence preview robustness 随后精确复现 H=0 `83/75` 与 H=1.00 `127/114` provenance；H=0.10 s shared/full-future=`77.17%/78.07%`，H=0.20 s 已达到 combined `126/127=99.21%`、rigid `114/114=100%`，冻结 `SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT`，`SH50=0.00 s`、`SH80=SH90=0.20 s`；preview-robustness regression 接入后的 fresh 全工作区回归为 `497 tests, 0 errors, 0 failures, 0 skipped`。随后 causal runtime `/landing/deck_motion_shadow/trajectory` 的 0.20 s horizontal-acceleration qualification 精确复现 full-future cohort `127/114`，forecast availability=`100%`、future-published usage=`0`、nonfinite=`0`，但 qualifying trajectory 的 0–150 ms acceleration 始终常值；combined/rigid pooled acceleration-vector RMSE=`0.9861/1.0272 m/s²`、P95=`1.3358/1.4089 m/s²`，actual-vs-online shared/full-future 仅 `3/127=2.36% / 1/114=0.88%`，冻结 `ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED`；causal-selection/forecast regression 接入后的 fresh 全工作区回归为 `498 tests, 0 errors, 0 failures, 0 skipped`。固定 0.20 s backward-jerk causal evolution 随后精确复现 full-future cohort `127/114` 与 E0 shared `3/1`，E1 availability=`99.21%/100%`，但 combined/rigid pooled acceleration RMSE 从 E0 `0.9861/1.0272` 恶化到 `1.2141/1.3185 m/s²`，shared/full-future 仅 `5/127=3.94% / 1/114=0.88%`，冻结 `CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED`；causal-history/jerk regression 接入后的 fresh 全工作区回归为 `499 tests, 0 errors, 0 failures, 0 skipped`。随后 DeckMotionEstimator acceleration-source architecture diagnosis 在同一两个 control Bag 上通过 exact production replay：两场景均 `622/622` trajectory origins strict-equivalent、full-future cohort 精确 `127/114`、F0 shared 精确复现 `3/1`，read-only K0 availability 与 fit-valid 均为 `100%`。underlying CA-KF K0 horizontal acceleration RMSE 为 combined `0.39717 m/s²`、rigid `0.37237 m/s²`，仅为 production quadratic-fit F0 `0.96665/1.01012 m/s²` 的 `0.41087×/0.36864×`；current-ZOH shared count 同时从 `3→10`、`1→15`，因此冻结 `QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR`。read-only source accessor/replay query、diagnostic scorer 与 regression 接入后的 fresh 全工作区回归为 `501 tests, 0 errors, 0 failures, 0 skipped`。随后预注册 K0 causal 0.20 s forecast diagnosis 精确复现 `127/114` cohort、current K0 RMSE=`0.39717/0.37237 m/s²` 与 KZ0 shared=`10/15`；KJ1 anchored-jerk availability=`100%`、future usage/nonfinite/anchor mismatch=`0`，但 combined/rigid pooled forecast RMSE 从 KZ0 `0.42540/0.39863` 恶化到 `0.46753/0.43718 m/s²`，ratio=`1.09904/1.09669`，shared/full-future 仅 `17/127=13.39% / 11/114=9.65%`。因此冻结 `KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED`：不允许继续调 K0 history/window/gain/filter/clipping，也不进入 sequence-controller shadow。K0 forecast scorer/regression 接入后的 fresh 全工作区回归为 `502 tests, 0 errors, 0 failures, 0 skipped`。随后 fixed lag-grid temporal diagnosis 在两个场景都冻结 `KF_ACCELERATION_TEMPORAL_LAG_DOMINANT`：K0 zero-lag RMSE=`0.39717/0.37237 m/s²`，到预注册 grid 上界 `0.30 s` 降为 `0.28414/0.26923 m/s²`，ratio=`0.71543/0.72303`，direction cosine median=`0.92434/0.94207`；RMSE 在 grid 内单调下降，因此只能说明存在至少约 `0.30 s` 量级的稳定 lag-dominant 成分，不能把 0.30 s 当精确 delay。temporal-structure scorer/regression 接入后的 fresh 全工作区回归为 `503 tests, 0 errors, 0 failures, 0 skipped`。VA0 velocity-assisted `[v,a]` acceleration observer design 随后在同一两个 control Bag 上冻结 `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED`：availability=`100%/100%`、future/sample/fit mismatch=`0`，但 current acceleration RMSE=`0.41481/0.38789 m/s²`，相对 K0=`1.04442×/1.04167×`，best lag 仍为 `0.30 s`；current-ZOH shared=`11/127=8.66% / 8/114=7.02%`。fitted velocity variance median 约 `0.972 (m/s)^2` 且 observer mean NIS 仅 N=`0.038/0.042`、E=`0.0066/0.0078`；VA0 read-only provenance/scorer/regression 接入后的 fresh 全工作区回归为 `504 tests, 0 errors, 0 failures, 0 skipped`。随后 fitted-velocity measurement semantics diagnosis 冻结 `FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED`：source availability=`100%/100%`、future usage/invalid variance=`0`，current velocity RMSE=`0.24780/0.24053 m/s`、best lag=`0.15/0.10 s`，均未达到 `0.10 m/s` source-quality 门；同时 reported covariance 确实明显 over-conservative，两场景两轴 2σ coverage=`100%`，MSE/reported-variance ratio N=`0.0556/0.0482`、E=`0.00465/0.00830`。fitted-velocity measurement-semantics scorer/regression 接入后的 fresh 全工作区回归为 `505 tests, 0 errors, 0 failures, 0 skipped`。velocity-source architecture scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `506 tests, 0 errors, 0 failures, 0 skipped`。随后 velocity source architecture diagnosis 在同一两个 control Bag 上通过 exact production replay：两场景 strict replay=`622/622`、full-future INNER cohort=`127/114`、Kv/Fv source availability=`100%`、future usage/invalid variance=`0`，Fv baseline 精确复现。underlying CA-KF velocity Kv current RMSE=`0.19697/0.19519 m/s`、P95=`0.30368/0.30824 m/s`、Kv/Fv=`0.79489/0.81148`、best lag=`0.15/0.15 s`，两场景均未达到预注册 `<=0.75×Fv` 与 `<=0.15 m/s` dominance gate，因此冻结 `UNDERLYING_KF_VELOCITY_NOT_SUPPORTED`。manual R-scale、Fv/Kv runtime source switch 与基于现有 DeckMotionEstimator velocity source 的 observer route 全部关闭。position-innovation acceleration information diagnosis 随后继续只读取相同两个 design Bag，并通过 replay-only `FILTER_STATE` query 在 production timing 下重建 accepted position innovation；strict replay=`622/622` exact、full-future INNER=`127/114` exact、innovation availability=`100%`、future usage=`0`、median query age约 `0.028 s`。但 directional-improving=`39.37%/47.37%`，即使每样本使用 GT nonnegative projection oracle，current RMSE/K0 也仅=`0.89088/0.85507`，两场景均未通过预注册 `>=70%` 与 `<=0.70` information gate，因此冻结 `POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED`。current-position-innovation direct correction 路线关闭；position-information scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `507 tests, 0 errors, 0 failures, 0 skipped`。随后 Singer / first-order Gauss-Markov acceleration model diagnosis 仅在相同两个 design Bag 上完成固定共享 `tau=0.25/0.50/1.00/2.00/4.00 s` 的离线 model-class 对照，保持 production accepted measurement sequence、同一 white-jerk driving intensity、measurement/initial covariance 与 UAV-origin compensation。所有 10 个 episode×tau 的 best lag 均仍为 `0.30 s`；combined 最小 current RMSE=`0.35150 m/s²=0.885×K0`，rigid 最小=`0.33857 m/s²=0.909×K0`，current-ZOH shared 最多=`18/127`、`18/114`，未通过预注册 RMSE/lag/shared gate，因此冻结 `SINGER_ACCELERATION_MODEL_NOT_SUPPORTED`。历史 harmonic/spectral oracle-frequency upper bound 也已是不支持结论，Singer/harmonic 路线均关闭；Singer scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `508 tests, 0 errors, 0 failures, 0 skipped`。随后 ideal relative-position information upper-bound diagnosis 继续只读同一两个 design Bag，Python recorded-input CA replay 对 C++ K0 的 622 个 source 达到 sample-time max error=`0`、acceleration-vector max error=`1.55e-14/7.23e-15 m/s²`，GT ideal horizontal input coverage=`100%`。O1（ideal value + production R）将 combined/rigid current acceleration RMSE 降到 `0.24767/0.22928 m/s²`、shared 提到 `26/127`、`30/114`，但 best lag 仍 `0.30 s`；O2（ideal value + offline `1e-6 m` horizontal std）best lag=`0.00 s`、shared=`46/127`、`45/114`，却产生 acceleration spikes，RMSE 恶化到 `1.15360/0.48343 m/s²`。因此冻结 `POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT`：当前 measurement value、UAV-origin input consistency 与 CA bandwidth 存在耦合 trade-off，禁止直接缩小 production R。ideal-position scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `509 tests, 0 errors, 0 failures, 0 skipped`。随后 UAV-origin input-consistency upper bound 在同一两个 design Bag 上继续保持 strict replay、Python CA↔C++ K0 与 O1/O2 cross-stage provenance 全 PASS。recorded UAV horizontal velocity 相对 physical oracle RMSE=`0.08271/0.07920 m/s`，accepted-interval origin-displacement RMSE=`2.760/2.629 mm`；ideal UAV velocity 将 displacement mismatch 降到 `0.215/0.103 mm`。但 U0 current acceleration RMSE=`0.37232/0.35111 m/s²`、best lag=`0.30/0.30 s`、shared=`14/16`；U1 ideal-position+ideal-UAV RMSE=`0.21603/0.20034 m/s²`、RMSE/K0=`0.54392/0.53801`、shared=`30/34`，best lag仍 `0.30/0.30 s`；U2 near-exact position trust lag=`0.00/0.05 s`、shared=`58/61`，但 spike使 RMSE=`1.12990/0.41098 m/s²`。因此冻结 `POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT`，关闭 origin-only、near-zero-R 和 position-only CA local rescue；UAV-origin scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `510 tests, 0 errors, 0 failures, 0 skipped`。随后 ideal deck-velocity observation information upper bound 在相同两个 design Bag 上保持 cross-stage U1/U2 provenance、GT deck-velocity coverage=`100%`，仅对 production accepted sample 追加同 sample-time 2D deck-velocity Joseph update。V0 使用 recorded position/UAV-origin input 与固定 `σ_v=0.10 m/s`，combined/rigid current acceleration RMSE=`0.08253/0.08587 m/s²`、RMSE/K0=`0.20779/0.23060`、best lag=`0.15/0.15 s`、current-ZOH shared=`63/127`、`54/114`，两场景均通过预注册 material-recovery gate，因此冻结 `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`。该结论证明及时 deck first-derivative information 足以解除主要 acceleration lag，但 Ground Truth 只用于 offline oracle；Fv/Kv 与既有 GNSS velocity 负结论继续有效，production source 仍未切换。velocity-observation scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `511 tests, 0 errors, 0 failures, 0 skipped`。随后 raw deck-GNSS velocity qualification 使用同一两个 clean design Bag，manifest 均为 `gnss_profile=ideal`，raw horizontal velocity value相对 physical GT误差为 `0`、causal availability=`100%`、future receipt usage=`0`；但5 Hz source在 visual INPUT上的 sample-age P95=`0.176 s`。单一 GNSS measurement只允许 update一次时，combined/rigid G0 acceleration RMSE=`0.15737/0.16745 m/s²`、RMSE/K0=`0.39623/0.44970`、shared=`51/127`、`46/114`，best lag仍=`0.25/0.30 s`，因此冻结 `RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT`。这排除了 value quality，瓶颈收敛到5 Hz arrival-time update的 timing/rate；raw-GNSS scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `512 tests, 0 errors, 0 failures, 0 skipped`。随后 causal fixed-lag/OOS DeckMotion CA replay 将截至最近 production-accepted visual event 已 release 的5 Hz GNSS按 header/sample time插回历史，保持完整 visual-to-visual UAV-origin compensation；future release/sample usage、duplicate identity、replay/nonfinite failure均为0。OOS0 combined/rigid current acceleration RMSE=`0.17180/0.16845 m/s²`、RMSE/K0=`0.43256/0.45237`、current-ZOH shared=`48/127`、`46/114`，但 best lag均=`0.30 s`，两场景 material gate均失败，因此冻结 `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED`并关闭当前5 Hz GNSS route。OOS scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `513 tests, 0 errors, 0 failures, 0 skipped`。随后 visual first-derivative evidence coverage audit 冻结 `VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_NOT_YET_COVERED`；随后固定历史 `0.20 s` trailing-quadratic derivative与 `sigma_v=0.10 m/s` 完成真正的 9-state CA `H_v` qualification。combined/rigid visual deck-velocity coverage=`99.46%/99.47%`、best lag=`0.00/0.00 s`，但 RMSE=`0.15631/0.16588 m/s`、P95=`0.25401/0.27725 m/s`，source-quality均失败；D0 acceleration RMSE=`0.75707/0.80470 m/s²`（`1.906×/2.161×K0`）、best lag=`0.30/0.30 s`、current-ZOH shared=`4/1`，冻结 `VISUAL_FIRST_DERIVATIVE_SOURCE_QUALITY_INSUFFICIENT`并关闭 simple polynomial visual-derivative route。formal control Bag topic audit确认无 raw image/marker-corner coordinates。项目现有 `--record-camera-debug` 已能录制 raw image/camera_info/debug image；新增 `validate_raw_visual_evidence_capture.py` 固定验证 header 单调性、raw image >=20 Hz、image↔camera_info coverage>=99%、image↔debug coverage>=95%，纯时间/配对 regression=`12/12 PASS`，旧 formal Bag被正确判为 `RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL`。visual first-derivative scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `514 tests, 0 errors, 0 failures, 0 skipped`；raw-visual contract 最终 full-workspace regression=`515 tests, 0 errors, 0 failures, 0 skipped`，`git diff --check=PASS`。matrix runner 已新增仅用于采集的 `--record-camera-debug` 透传并写入 manifest；`test_deck_motion_shadow.py=51/51 PASS`。随后 combined seed1 从 clean commit `4904237` 正式采集，episode Safety/Planar/GT false-open PASS、raw image=`1426 @30.3037 Hz`、image↔camera_info=`100%`，但 debug image=`694 @14.7887 Hz`、image↔debug=`86.4656%<95%`，因此冻结 `RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED` 并停止，rigid未运行。随后 raw visual evidence semantics audit 只读代码、配置和该 failed combined capture，确认 raw image + camera_info 为 image-space reconstruction 的底层 sensor evidence，detector/Planar Board geometry 与 camera-to-body extrinsic 为 static config，PX4 vehicle odometry 为 sample-time/local-NED runtime state，而 `/aruco/debug_image`、`/aruco/pose`、marker count/reprojection 等均为可从底层输入重算的 derived diagnostics；combined capture 同时保存 `1426` raw images、`1426` camera_info、`4679` vehicle-odometry records，episode detector/controller config 与 repo 一致，因此冻结 `RAW_VISUAL_SENSOR_INPUT_SUFFICIENT_WITHOUT_DEBUG_OUTPUT`。该新结论不改变旧 capture contract 的 FAIL。独立 raw-sensor-input contract 随后已按新脚本/结论命名实现：旧 validator 保持不变，新 validator 只门控 raw image/camera_info、vehicle odometry、config snapshot、clean manifest、Safety/Planar/GT false-open 和 no descent/contact/NAV_LAND/disarm；纯 regression=`13/13 PASS`，全工作区=`516 tests, 0 errors, 0 failures, 0 skipped`。同一 combined Bag 在旧 contract 下继续 `FAIL`（debug pairing=`86.4656%`），在新 contract 下为 `RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS`。held-out 随后严格从 clean commit `0c3cad49b38b318d3f434a2c8c1a839f96198a81` 只运行 `rigid_body_motion seed1`：episode success/evaluation/Safety/Planar/GT false-open 全 PASS，raw image=`982 @26.9505 Hz`、camera_info=`979 @26.8947 Hz`、image↔camera_info=`100%`、vehicle_odometry=`3207`，新 contract=`RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS`；旧 contract 仍因 debug pairing=`88.0855%<95%` FAIL。runner 顶层因单 episode 未覆盖跨矩阵 marker-count `{2,3,4}` aggregate gate 而 exit 1，该结果保留且未 rerun，不改变 episode/new-contract PASS。design combined + held-out rigid 的 raw sensor/runtime/config prerequisite 因而闭合。下一授权工作是先冻结 image-space multi-frame ArUco corner/pose-twist estimator 的 plan/reference/build，再仅做 offline implementation/qualification；不运行 seed2/3，Landing Window hard threshold、future horizontal twist production use、sequence-controller shadow、dynamic descent/contact仍禁止。

- Raw-image multi-frame Planar Board velocity offline qualification 已冻结 `RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED`。design `combined_s1` 重新处理 `1426` raw images，得到 `984` 个合法 multi-board pose；四个预注册 trailing window 的 velocity coverage 均为 `99.80%`、best lag 均为 `0.00 s`，但最优 `W=0.20 s` 的 horizontal velocity RMSE/P95=`0.15154/0.24537 m/s`，未通过 `0.10/0.20 m/s` 冻结 gate。design 失败后 held-out `rigid_body_motion_s1` 未被读取；production detector/estimator/controller 均未修改。
- Joint image-space Planar Board pose/twist offline qualification 随后冻结 `JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED`。预注册 `W=0.10/0.15/0.20 s` 在 design `combined_s1` 上 coverage 均=`99.80%`，solver/nonfinite failure=`0`，best lag均=`0.00 s`，reprojection P95=`0.622/0.640/0.712 px`；但 horizontal velocity RMSE/P95 最优仍只有 `0.15157/0.24528 m/s`，与 framewise route 基本相同，因此 velocity accuracy gate 失败。design 失败后 held-out 未访问；production code/config 未修改。
- Joint visual-twist GT-offline error-source decomposition 随后冻结 `JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT`。B0 精确复现 joint `W=0.20 s` 的 `0.15157/0.24528 m/s`；O1 real corners + GT camera motion 为 `0.03959/0.06006 m/s`，O2 ideal corners + recorded PX4 camera motion 为 `0.22198/0.25446 m/s`，O3 ideal corners + GT camera motion 为 `0.03904/0.05723 m/s`。O1/O3 的 best lag 均=`0.10 s=W/2`；O3 因未通过预注册 `RMSE<=0.02/P95<=0.04/best-lag<=0.05` numerical sanity gate，正式四分类未生效，尽管 O1/O2 对 camera-motion contribution 提供强 directional evidence。rigid held-out 未访问，GT 仅用于 offline oracle。
- Constant-twist endpoint-time semantics diagnosis 已冻结 `CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED`。固定 O3 ideal corners + GT camera、`W=0.20 s` 时，joint constant-twist 输出对 current GT velocity 的 RMSE/P95=`0.03904/0.05723 m/s`，对 midpoint `t-0.10 s` 为 `0.01401/0.02218 m/s`，对 exact trailing-window average velocity 仅 `0.001832/0.001541 m/s`；同 cohort 的 causal GT quadratic endpoint fit coverage=`99.80%`、current-velocity RMSE/P95=`0.01322/0.02114 m/s`。因此 O3 `W/2` 偏差已定位为 constant-twist 的 trailing-window average/midpoint 时间语义，且 constant-acceleration endpoint 模型具有充分 model-class headroom。production source 未改变，rigid held-out 未访问。
- Constant-acceleration joint image-space endpoint-velocity offline qualification 随后冻结 `CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED`。design `combined_s1` 的 `W=0.15/0.20 s` 都得到 `980/984=99.59%` coverage、solver/nonfinite failure=`0`、best lag=`0.00 s`，说明 endpoint-time lag 已消失；reprojection P95 仅=`0.61081/0.61964 px`，但 horizontal endpoint-velocity RMSE/P95=`0.17588/0.28717` 与 `0.18045/0.29543 m/s`，均未通过冻结 `0.10/0.20 m/s` gate。按预注册规则 design 未选出 window，`held_out_accessed_for_promotion=false`，rigid held-out 未访问；production code/config 未改变。evaluator/test 接入并同步文档后的 fresh 全工作区回归=`521 tests, 0 errors, 0 failures, 0 skipped`。该结果关闭继续调 CA window/loss/regularization 的路线。
- Runtime camera-motion compensation consistency diagnosis 随后只读取 `combined_s1` 并冻结 `TIMING_NOT_DOMINANT`。固定 `H=0.20 s` 与九点 offset grid `[-0.10,+0.10] s` 后，zero-offset camera horizontal motion-equivalent RMSE=`0.115961 m/s`，最佳 `-0.025 s` 仅降到 `0.112199 m/s`，ratio=`0.967554`，远未通过预注册 `<=0.70` material gate；held-out 未访问。zero-offset body/camera motion-equivalent RMSE=`0.115880/0.115961 m/s`，relative-rotation RMSE均=`0.004385 rad`，说明 short-window horizontal error 已存在于 PX4 body translational-motion path，camera lever-arm/extrinsic propagation几乎未增加该误差，固定 timing offset也不是主因。绝对 position error约 `12 m` 属 local-origin/frame offset，未用于 motion classification。evaluator/test 接入并同步文档后的 fresh 全工作区回归=`522 tests, 0 errors, 0 failures, 0 skipped`。
- VehicleOdometry translational-motion source consistency diagnosis 随后只读取 `combined_s1` 并冻结 `VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION`。P0 position interval-average 在 `984/984` cohort 精确复现 previous body motion RMSE/P95=`0.1158798/0.1983115 m/s`；V0 直接对 mapped `VELOCITY_FRAME_NED` 做固定 `H=0.20 s` piecewise-linear trapezoidal integration，coverage=`100%`、RMSE/P95=`0.0804354/0.1282892 m/s`、V0/P0 RMSE ratio=`0.694128`，全部通过预注册 material gate。`4679/4679` raw odometry 的 pose/velocity frame均为 NED、nonfinite=`0`，`4659` 条 velocity record具有有效 mapped timing；GT 仅在 P0/V0 source 完整生成后评分，rigid held-out 未访问。evaluator/test 接入并同步文档后的 fresh 全工作区回归=`523 tests, 0 errors, 0 failures, 0 skipped`。该结果只授权另行预注册 velocity-assisted camera-motion held-out qualification，不授权 production source switch。
- Velocity-assisted camera-motion qualification 随后仍只读取 `combined_s1` design 并冻结 `VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED`。固定 `H=0.20 s` motion layer 的 production baseline精确复现 RMSE=`0.1159612 m/s`，assisted historical translation在 `984/984` origins上达到 RMSE/P95=`0.0814194/0.1304948 m/s`、ratio=`0.702126`、coverage=`100%`，motion gate全 PASS；但 frozen CA `W=0.15/0.20 s` 的 endpoint velocity RMSE/P95仍为 `0.167836/0.283222` 与 `0.172543/0.291003 m/s`，两窗 accuracy gate均 FAIL，尽管 coverage=`99.59%`、best lag=`0`、reprojection P95约 `0.611/0.619 px`。因此 `selected_window_s=null`、rigid held-out未访问，production source未切换。evaluator/test 接入并同步文档后的 fresh 全工作区回归=`524 tests, 0 errors, 0 failures, 0 skipped`。
- Velocity-assisted CA endpoint residual oracle decomposition 随后按 plan/reference/build checkpoint `b14dc3e` 只读取相同 `combined_s1`，并冻结 `VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT`。B0 `980/984` candidates 精确复现 endpoint RMSE/P95=`0.167836/0.283222 m/s`；common cohort=`980/980`、GT support missing=`0`。A1 只替换 physical GT camera attitude/history 后 RMSE/P95=`0.086700/0.147286 m/s`、best lag=`0`、reprojection P95=`0.613 px`，全部 source-quality gate PASS；I1 ideal corners 仍=`0.166608/0.281383 m/s`、FAIL；P1 GT pose initialization 仅 `512/980` solve且 RMSE=`2.694 m/s`、FAIL；S0 full physical sanity=`0.013176/0.021097 m/s`、PASS，排除了 CA solver/model residual 为主因。rigid held-out未访问，GT仍仅作 offline oracle，production camera attitude/source、estimator、Landing Window 与控制器均未改变；fresh 全工作区回归=`525 tests, 0 errors, 0 failures, 0 skipped`。
- VehicleOdometry angular-rate-assisted camera-attitude-history qualification 随后按 plan/reference/build checkpoint `45dfdda` 仍只读取 `combined_s1`，并冻结 `VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED`。R0 以 production current body/camera attitude 为精确 endpoint anchor，仅用 causal mapped `VehicleOdometry.angular_velocity`（body-FRD）按固定 `W=0.15 s` 右乘 SO(3) midpoint rule 反向重建历史姿态；`980/980` origins 可用、support failure=`0`、nonfinite=`0`、current-anchor mismatch=`0 rad`。但 production P0 pooled/oldest relative-rotation RMSE=`0.0020593/0.0029826 rad`，R0 反而为 `0.0025310/0.0036602 rad`，R0/P0 ratio=`1.2291/1.2272`，P95 也从 `0.0039100/0.0047981 rad` 恶化到 `0.0049655/0.0059560 rad`；因此三个 material source-quality gate 全 FAIL。P0 CA 仍精确复现 endpoint RMSE/P95=`0.167836/0.283222 m/s`，按预注册规则 source gate 失败后 R0 CA 未运行、rigid held-out 未访问。该结果排除“直接积分现有 PX4 body angular rate即可恢复 A1”的路线，不授权 gain/bias/timing/horizon 调参或 production source switch；下一因果问题收敛到 current absolute attitude anchor、历史 relative attitude 与二者 interaction 的 oracle 分解。实现与文档同步后的 fresh 全工作区回归=`526 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`VEHICLE_ODOMETRY_ANGULAR_RATE_ASSISTED_CAMERA_ATTITUDE_HISTORY_QUALIFICATION.md`](../results/VEHICLE_ODOMETRY_ANGULAR_RATE_ASSISTED_CAMERA_ATTITUDE_HISTORY_QUALIFICATION.md)。
- Velocity-assisted CA attitude anchor/history oracle decomposition 随后按 plan/reference/build checkpoint `3a2ff98` 仍只读取 `combined_s1`，冻结 `VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT`。共同 cohort=`980/980`，所有 branch construction invariant 与 GT support gate PASS。`H1` 保持 production current camera-attitude anchor，只替换 GT historical relative rotation，endpoint RMSE/P95 从 B0 `0.167836/0.283222 m/s` 降到 `0.087603/0.146596 m/s`，best lag=`0`、reprojection P95=`0.61313 px`，全部 frozen source-quality gate PASS；互补的 `C1` 只纠正 current absolute attitude、完整保留 production relative history，仍为 `0.167769/0.285369 m/s`、FAIL。A1 full GT positive control 精确复现 `0.086700/0.147286 m/s`、PASS。因此 material camera-attitude mechanism 已定位为 trailing-window **historical relative attitude**，而不是 current absolute anchor。结合前一 angular-rate candidate 的负结果，下一步只允许先审计/预注册其他 already-recorded causal rotational source/timing；不得回头调 angular-rate gain/bias/timing/horizon。rigid held-out未访问、production未改。targeted regression=`15/15 PASS`；同步文档后的 fresh 全工作区回归=`527 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_ORACLE_DECOMPOSITION.md`](../results/VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_ORACLE_DECOMPOSITION.md)。
- Runtime historical-relative-attitude source inventory audit 随后按 plan/reference/build checkpoint `95d33bf` 只读取相同 `combined_s1`，冻结 `RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED`。当前 `start_sitl.sh` recorder rotational contract 只包含 `/fmu/out/vehicle_odometry`；frozen Bag 共 `115` topics，实际 rotational discovery 同样只发现该 topic，`VehicleAttitude`、`VehicleAngularVelocity`、`SensorCombined` 均未录制。VehicleOdometry 自身 `4679` records 的 sample timestamp coverage=`100%`、monotonic violation=`0`、P50/P95 period=`8/16 ms`、约 `125 Hz`、nonfinite quaternion/rate=`0/0`，但它属于已评估 source family，不计 alternate candidate。因此现有 Bag 上没有可继续 qualification 的独立 historical-relative-attitude source；下一步必须先扩展**只读录制合同**并重新生成 safe-altitude design capture，而不能继续在同一数据上挖掘或调已失败 angular-rate route。GT/held-out均未访问，production未改。targeted regression=`20/20 PASS`；同步文档后的 fresh 全工作区回归=`528 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_INVENTORY_AUDIT.md`](../results/RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_INVENTORY_AUDIT.md)。
- Runtime attitude-source recording contract 已完成 recorder-only implementation：`scripts/start_sitl.sh` static rosbag topic list 新增 `/fmu/out/vehicle_attitude` 与 `/fmu/out/sensor_combined`，原 `/fmu/out/vehicle_odometry` 和 camera-debug/raw-sensor topics保持不变；未新增任何 production `VehicleAttitude`/`SensorCombined` subscription、参数或 control data flow。`VehicleAngularVelocity` 因当前本机 PX4 DDS export config 为 commented，不进入本 capture mandatory contract。targeted contract regression=`8/8 PASS`，预注册 `combined seed1` dry-run只生成 marine safe-altitude PIRMPC + camera-debug 命令且无 fixed-lag authority/descent/contact flag；fresh 全工作区回归=`529 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。正式 clean-commit capture 已随后从 commit `b4925f15bad82f5a3b5e2c5e2316deaeff08339c` 生成 `results/runtime_attitude_source_capture_20260902/combined_s1`，manifest `git_dirty=false`。episode success/evaluation/Safety/Planar/GT-false-open 全 PASS，raw sensor-input contract PASS；raw image=`1430 @30.3037 Hz`、camera_info pairing=`100%`、no descent/contact/NAV_LAND/Disarm。新 `VehicleAttitude`=`2346 @50 Hz`，timestamp/quaternion coverage=`100%`、monotonic violation=`0`、reset counter=`{1:2346}`；`SensorCombined`=`11731 @250 Hz`、gyro clipping=`0/11731`。inventory evaluator 已返回 `RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION`，因此 recorder/capture blocker 已闭合。runner 顶层仅因单 episode marker-count diversity `{2,4}` 未覆盖矩阵级 `{2,3,4}` 返回 1，episode hard gates 不受影响且未重跑。结果/文档同步后的 fresh 全工作区回归=`529 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。见 [`RUNTIME_ATTITUDE_SOURCE_DESIGN_CAPTURE.md`](../results/RUNTIME_ATTITUDE_SOURCE_DESIGN_CAPTURE.md)。
- VehicleAttitude historical-relative-attitude design qualification 随后按 plan/reference/build checkpoint `da306c3` 只读取该新 `combined_s1`，冻结 `VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`。`VehicleAttitude.timestamp_sample` 仅用 latest-prior odometry timing anchor + PX4 microsecond delta 做 causal time mapping，`2346` raw records 中 `2310` 条落在 timing support内；P0/V1 runtime windows=`981/981`、coverage=`100%`、reset crossing/support failure=`0/0`、current-anchor mismatch=`0`，non-attitude/PnP-init mutation=`0`。但 physical historical-relative-rotation pooled RMSE仅 `0.00208260 -> 0.00208095 rad`（V1/P0=`0.999207`），oldest-frame `0.00301347 -> 0.00301176 rad`（`0.999433`），虽 P95微弱非劣但两个 `<=0.75×` material gate均 FAIL。因此 V1 CA 按规则未运行，rigid held-out未访问，`SensorCombined`未作为同阶段 rescue branch；直接 VehicleAttitude message route关闭。下一方向只允许另行预注册已录制 `SensorCombined.gyro_rad` high-rate relative-attitude source qualification。targeted regression=`21/21 PASS`；结果/文档同步后的 fresh 全工作区回归=`530 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_CA_DESIGN_QUALIFICATION.md`](../results/VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_CA_DESIGN_QUALIFICATION.md)。
- SensorCombined gyro historical-relative-attitude source qualification 随后按 plan/reference/build checkpoint `31ef83f` 仍只读取同一新 `combined_s1`，冻结 `SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH`。raw `SensorCombined`=`11731`，timestamp/finite gyro coverage=`100%`、gyro clipping=`0`、calibration count恒为 `1`、`gyro_integral_dt=4 ms`；映射后的 gyro endpoint period P50/P95=`4.000/4.110 ms`、max=`8 ms`。但 frozen latest-prior odometry-timing mapping 后，P0 `W=0.15 s` windows=`981` 中 G1 accepted=`0`、support-gap rejected=`981`、coverage=`0%`。因此 provenance gate 在任何 physical GT score 与 CA solve 前早停；这不是 gyro value accuracy 负结论，而是当前 PX4-native gyro interval 与 ROS/image-time interval construction 尚未闭合。首次 evaluator 调用暴露同样 `981/981` gap，但旧实现错误落入空 source score；已按预注册分类修正为 provenance early-stop，未改变 Bag、mapping、integration、gap tolerance 或任何 source threshold。下一步只允许先诊断 PX4-native gyro clock 与 image query clock 的 causal consistency，禁止直接放宽 gap tolerance、做 timing-offset search或进入 CA。targeted regression=`20/20 PASS`；结果/文档同步后的 fresh 全工作区回归=`531 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_QUALIFICATION.md`](../results/SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_QUALIFICATION.md)。
- SensorCombined gyro PX4-native-time / image-time consistency diagnosis 随后按 plan/reference/build checkpoint `00d5fc7` 仍只读取同一新 `combined_s1`，冻结 `SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED`。4600 个 timing anchor 的 PX4/mapped time 均严格单调，但 local clock-offset delta RMSE=`0.10697 ms`、P95=`+0.11481 ms`、max abs=`0.30514 ms`。native SensorCombined `11730` 个相邻 interval 中 `11729` 个在 2 us 容差内连续，仅 1 个真实 `4 ms` gap；而逐 endpoint 映射到 ROS/image time 后出现 `2245` 个正 gap 与 `2355` 个 overlap，其中 `2244/2245=99.9555%` 正 gap 由 timing-anchor jump 产生。将 P0 frame query 因果映射回 PX4 native time 后，`4904/4904` query 可映射，native continuous windows=`977/981=99.5923%`，超过冻结 `99%` gate；仅 4 个 window 跨过那一个真实 native gap。该阶段不读 GT、不积分姿态、不运行 CA。下一步只允许另行预注册 native-time SensorCombined gyro physical relative-attitude qualification；禁止自由 timing offset、gap tolerance 扩张或 source blend。targeted regression=`23/23 PASS`；结果/文档同步后的 fresh 全工作区回归=`532 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`SENSOR_COMBINED_GYRO_IMAGE_TIME_CONSISTENCY_DIAGNOSIS.md`](../results/SENSOR_COMBINED_GYRO_IMAGE_TIME_CONSISTENCY_DIAGNOSIS.md)。
- SensorCombined native-time gyro historical-relative-attitude qualification 随后按 plan/reference/build checkpoint `6f8ad03` 仍只读取同一新 `combined_s1`，冻结 `SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`。G2 按 frozen query->PX4-native mapping 与 raw native gyro interval right-multiplicative backward integration 构造；P0/G2 common windows=`977/981=99.5923%`、frame-query mapping=`4904/4904=100%`、4 个 window 因唯一真实 native 4 ms gap fail closed，其余 mapping/calibration/nonfinite failure=`0`，current anchor/non-attitude/PnP-init invariant全 PASS。physical pooled relative-rotation RMSE从 P0 `0.00208063` 降到 G2 `0.00178387 rad`（ratio=`0.85737`），oldest从 `0.00301092` 降到 `0.00257522 rad`（`0.85529`），P95也改善，但两个冻结 `<=0.75×` material gate均 FAIL。因此 source gate失败，CA未运行、rigid held-out未访问；SensorCombined route在当前 capture 上关闭。完整证据见 [`SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_QUALIFICATION.md`](../results/SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_QUALIFICATION.md)。
- `VehicleAngularVelocity` upstream provenance / information-independence audit 随后按 plan/reference/build checkpoint `4a90cea` 对 `/home/j/PX4-Autopilot` commit `6f5be87b4cb764d7d2d7956ac4d052e4e4e94fa2` 做只读源码审计，冻结 `VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN`。源码确认该 topic 直接订阅 `sensor_gyro/sensor_gyro_fifo`，有独立 notch/low-pass filter state，执行 `_calibration.Correct(...) - estimator_sensor_bias`，并保留 direct gyro `timestamp_sample`；`SensorCombined.gyro_rad` 则来自 calibrated `vehicle_imu.delta_angle/dt`，`VehicleOdometry.angular_velocity` 来自 EKF bias-corrected delta-angle accumulator，因此三者并非简单重发关系。审计未修改 PX4，pre-existing 四个 dirty submodule 状态和 HEAD 前后不变，GT/rigid held-out/SITL/new Bag均未访问或运行。完整证据见 [`VEHICLE_ANGULAR_VELOCITY_UPSTREAM_PROVENANCE_INFORMATION_INDEPENDENCE_AUDIT.md`](../results/VEHICLE_ANGULAR_VELOCITY_UPSTREAM_PROVENANCE_INFORMATION_INDEPENDENCE_AUDIT.md)。
- `VehicleAngularVelocity` minimal DDS export + recorder acquisition checkpoint 已按 plan/reference/build `76d1d7a` 实现。PX4 仅将既有 uXRCE-DDS `/fmu/out/vehicle_angular_velocity` entry 从 commented 改为 active，并在 commit `2ba5840a19ab00f92ce66ee5c09060745d3c6725` 单独提交；`modules__uxrce_dds_client` 与 `px4` target 均构建 PASS，generated `dds_topics.h` 已含 serializer/publication entry。baseline `start_sitl.sh` static recorder 同步新增 `/fmu/out/vehicle_angular_velocity`，保留 VehicleOdometry/VehicleAttitude/SensorCombined；recorder targeted regression=`8/8 PASS`，`combined seed1` dry-run仍为 marine 7 m safe-altitude PIRMPC、fixed-lag authority/relative/final descent/contact全部关闭，production node没有新增该 topic subscription。见 [`VEHICLE_ANGULAR_VELOCITY_EXPORT_RECORDER_IMPLEMENTATION.md`](../results/VEHICLE_ANGULAR_VELOCITY_EXPORT_RECORDER_IMPLEMENTATION.md)。
- `VehicleAngularVelocity` clean capture/source qualification 随后按 frozen plan 执行。首次 clean attempt 因 `/home` ENOSPC 在 rosbag SQLite 写入阶段失败，未形成 design sample；该基础设施失败先按独立 storage-recovery plan `41c36bb`/`63e43a8` 冻结，失败 partial Bag 不评分。随后保持全部实验参数/门槛不变，在 `/tmp` 进行唯一授权的 infrastructure retry：episode success/evaluation/Safety/Planar/GT-false-open/raw-input 全 PASS，git clean，raw image=`1387 @30.217 Hz`、camera_info pairing=`100%`、no descent/contact/NAV_LAND/Disarm。`VehicleAngularVelocity`=`11426 @250 Hz`、timestamp/xyz/xyz_derivative coverage=`100%`、monotonic violation=`0`、P50/P95 period=`4/4 ms`，但 max period=`1.016 s`，且 `>20 ms` gaps=`3`，违反预注册 capture source contract `max period<=20 ms`。runtime-only candidate 仍有 `938/939=99.8935%` coverage、query mapping=`4694/4694=100%`，仅 1 个 origin因 gap fail closed；但 source-contract gate 优先级更高，因此 physical GT relative-attitude score、CA、rigid held-out均未运行/访问，正式冻结 `VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED`。按预注册 stop rule，现有 PX4 rotational-topic 枚举到此关闭；下一研究方向必须转向 higher-level historical attitude / visual-inertial relative-rotation architecture。见 [`VEHICLE_ANGULAR_VELOCITY_SOURCE_CAPTURE_QUALIFICATION.md`](../results/VEHICLE_ANGULAR_VELOCITY_SOURCE_CAPTURE_QUALIFICATION.md)。
- Visual-inertial historical camera relative-rotation design qualification 随后按 plan/reference/build checkpoint `74fb514` 仍只读取 clean `results/runtime_attitude_source_capture_20260902/combined_s1`，冻结 `VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SOURCE_NOT_SUPPORTED`。`VI0` 将 raw Planar-Board PnP 的 `R_CD` 与已冻结的 SensorCombined PX4-native G2 relative camera propagation 组合，在固定 `W=0.15 s` 内仅拟合一个 constant deck angular-rate nuisance state，并保持 production current camera-attitude anchor、camera positions、raw pixels 与 camera-relative PnP initialization 不变。runtime coverage=`977/981=99.5923%`、query mapping=`100%`、construction/optimizer/nonfinite/anchor failure=`0`，但 physical pooled relative-rotation RMSE 从 P0 `0.00208063 rad` 恶化到 VI0 `0.00423212 rad`（ratio=`2.03406`），oldest-frame RMSE 从 `0.00301092` 恶化到 `0.00406114 rad`（ratio=`1.34880`），P95 同样退化，故全部 source-quality material gate FAIL。按预注册 stop rule CA endpoint solver 未运行、rigid held-out 未访问、production 未切换。该结果排除当前“raw Board orientation + G2 inertial factor + single constant deck-rate fit”的精确结构，且不能通过 window/weight/loss/gyro gain-bias/timing/threshold 调参救援；下一步只允许先做离线 one-factor-at-a-time oracle decomposition，区分 G2 残余误差、raw visual orientation noise 与 constant-rate deck model mismatch。targeted regression=`16/16 PASS`。完整证据见 [`VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_QUALIFICATION.md`](../results/VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_QUALIFICATION.md)。
- Visual-inertial relative-rotation error-source oracle decomposition 随后按 plan-only checkpoint `f49de2a` 仍只读取同一 `combined_s1`，冻结 `VISUAL_INERTIAL_RAW_BOARD_ORIENTATION_ERROR_DOMINANT`。B0 精确复现 failed VI0 pooled/oldest RMSE=`0.00423212/0.00406114 rad`；S0 exact physical deck-trajectory sanity 为 `0 rad`、PASS，M0 ideal camera-motion + ideal Board orientation + unchanged constant-rate deck model 的 pooled/oldest RMSE 仅=`6.8449e-05/8.0229e-05 rad`，M0/P0=`0.03290/0.02665`，证明坐标重建与 constant-rate model 都有充分 headroom。G0 只替换 G2 为 physical GT camera relative motion 后 pooled/oldest RMSE=`0.00384310/0.00311681 rad`，相对 B0 ratio=`0.90808/0.76747`，未通过继承的 `0.75×B0` material gate；V0 只把 raw per-frame Board orientation 替换为 ideal physical orientation 后降到 `0.00177374/0.00258874 rad`，ratio=`0.41911/0.63744`、material gate PASS。全部 `977` origins GT support / construction PASS，anchor/non-attitude mutation=`0`，CA与held-out均未访问。该结果把 VI0 失败进一步收敛到 raw Board-orientation channel。targeted regression=`16/16 PASS`。完整证据见 [`VISUAL_INERTIAL_RELATIVE_ROTATION_ERROR_SOURCE_ORACLE_DECOMPOSITION.md`](../results/VISUAL_INERTIAL_RELATIVE_ROTATION_ERROR_SOURCE_ORACLE_DECOMPOSITION.md)。
- Raw Board orientation current-vs-history oracle decomposition 随后按 plan-only checkpoint `c4cf014` 仍只读取同一 `combined_s1`，冻结 `RAW_BOARD_ORIENTATION_HISTORICAL_SAMPLE_ERROR_DOMINANT`。B0 继续精确复现 pooled/oldest RMSE=`0.00423212/0.00406114 rad`，A0 all-ideal-Board positive control 精确复现上一阶段 V0=`0.00177374/0.00258874 rad`。C0 只纠正 current-frame Board orientation 后 pooled/oldest RMSE=`0.00399000/0.00386477 rad`，ratio=`0.94279/0.95165`、material FAIL；H0 只纠正 historical Board samples 后降到 `0.00253706/0.00297723 rad`，ratio=`0.59948/0.73310`，pooled P95=`0.00452190 rad`，全部 material gate PASS。977 个 origins 的 GT support/construction/invariant 全 PASS，CA/held-out均未访问。该结果排除 current visual endpoint 为主因。targeted regression=`15/15 PASS`；同步文档后的 fresh 全工作区回归=`538 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`RAW_BOARD_ORIENTATION_CURRENT_HISTORY_ORACLE_DECOMPOSITION.md`](../results/RAW_BOARD_ORIENTATION_CURRENT_HISTORY_ORACLE_DECOMPOSITION.md)。
- Historical raw Board orientation temporal/error-structure diagnosis 随后按 plan-only checkpoint `1a4d275` 仍只读取同一 `combined_s1`，冻结 `HISTORICAL_RAW_BOARD_ORIENTATION_FRAMEWISE_DIFFERENTIAL_ERROR_DOMINANT`。3907 个历史样本的 residual magnitude RMSE/P95=`0.00446975/0.00728029 rad`，与 frame age 的 Pearson 仅=`0.00145`；oldest 与 most-recent historical RMSE 几乎相同（`0.00448145/0.00446345 rad`）。window common-energy fraction median=`0.2160`，相邻 residual component lag-1 correlation x/y/z=`0.0486/0.3305/-0.0439`，vector cosine median=`0.1242`。零超参数 OCB common-bias oracle 仅得到 pooled/oldest ratio=`0.99553/0.99311`，OLD linear-drift oracle=`0.89251/0.92170`，二者 material gate均 FAIL；H0 精确复现并保持 `0.59948/0.73310`、PASS。因此 static bias/slow drift 不是主要结构，剩余主导误差属于 framewise/higher-frequency differential component。CA与held-out均未访问，production未改。targeted regression=`18/18 PASS`；同步文档后的 fresh 全工作区回归=`539 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`HISTORICAL_RAW_BOARD_ORIENTATION_TEMPORAL_ERROR_STRUCTURE_DIAGNOSIS.md`](../results/HISTORICAL_RAW_BOARD_ORIENTATION_TEMPORAL_ERROR_STRUCTURE_DIAGNOSIS.md)。
- Framewise Board-orientation runtime-quality discrimination diagnosis 随后按 plan-only `27cbe2e` 执行；duplicate-frame bitwise check 首次因 camera-relative PnP position 的 `1.776e-15 m` 浮点重构舍入 fail closed，随后先按独立 correction plan `b769a98` 复用既有 `1e-12 m / 1e-7 rad` PnP-init invariant contract，再正式评分，未从当前结果挑新阈值。3907 historical occurrences 去重为 `982` unique frames，2925 duplicates 的 corrected invariant mismatch=`0`，expanded frozen physical error P95 精确复现 `0.007280286890194448 rad`。F0 reprojection / F1 fronto-parallel / F2 IPPE ambiguity / F3 inverse corner spread / F4 marker scarcity 均为 `100%` coverage；pooled AUC分别=`0.2823/0.7084/0.3987/0.8036/0.7100`，但 worst 5-block AUC仅=`0.1044/0.3862/0.2548/0.6202/0.5000`。最强 F3 虽 pooled AUC 过 `0.80`，仍未通过 frozen worst-block `>=0.75` 稳定性门，因此冻结 `FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_SIGNAL_NOT_SUPPORTED`，禁止基于这些 scalar feature 在同一 design episode 上继续挑 reject/downweight threshold 或组合特征 rescue；下一方向转向真正 causal multi-frame raw-image Board-orientation estimator design。held-out/CA/production均未访问或修改。targeted regression=`26/26 PASS`；同步文档后的 fresh 全工作区回归=`540 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_DISCRIMINATION_DIAGNOSIS.md`](../results/FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_DISCRIMINATION_DIAGNOSIS.md)。
- Causal multi-frame raw-image Board-orientation estimator 随后按 theory/build/design plan checkpoint `902bef5` 实现固定 `W=0.15 s`、仅 3 维 `omega_NED`、raw current Board endpoint anchor、same-frame raw translation、production/P0 camera history 与 linear pixel reprojection LSQ，G2 不进入 optimizer。`combined_s1` design 中 raw-image candidate coverage=`982/984=99.7967%`、solver failure=`0`；historical Board RMSE/P95 从 `0.00446975/0.00728029 rad` 降到 `0.00322967/0.00512933 rad`，RMSE ratio=`0.72256`，source gate PASS。将该 sequence 输入 unchanged frozen G2/VI0 后 pooled/oldest RMSE=`0.00178452/0.00255825 rad`，相对 B0 ratio=`0.42166/0.62993`，pooled P95=`0.00347235 rad`；5 个 chronological block ratio=`0.3476/0.4067/0.4108/0.4627/0.4494`，worst=`0.4627`，design 三门全 PASS，冻结 design=`SUPPORTED_FOR_HELDOUT`。首次且唯一预注册旧 held-out `raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1` 只完成 runtime source check：candidate coverage=`540/546=98.9011%<99%`，且 Bag 缺 `/fmu/out/sensor_combined`，无法构造冻结 G2/VI0 baseline，因此 GT/downstream score未运行，promotion 冻结为 `CAUSAL_MULTIFRAME_BOARD_ORIENTATION_HELDOUT_NOT_SUPPORTED`；该结论是 source-contract/coverage 不足，不等价于 held-out accuracy FAIL。production/CA/Landing Window/下降权限均未改。targeted regression=`17/17 PASS`；同步文档后的 fresh 全工作区回归=`541 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`CAUSAL_MULTIFRAME_BOARD_ORIENTATION_ESTIMATOR_DESIGN_HELDOUT_QUALIFICATION.md`](../results/CAUSAL_MULTIFRAME_BOARD_ORIENTATION_ESTIMATOR_DESIGN_HELDOUT_QUALIFICATION.md)。
- Source-complete rigid held-out acquisition 随后按 commit `529733f` 的 frozen qualification plan 执行；因 `/home` 仅余 4.9 GB，正式采集前按 storage-only correction `54f360c` 将输出移到 `/var/tmp`，实验参数不变。首个 formal invocation 在 Bag 创建前被 pre-existing PX4 process safety gate 拒绝，output root 仍不存在；按独立 recovery plan `839face` 清理 stale process group 后只重试一次并形成唯一 usable Bag。该 episode manifest clean，success/Safety/Planar/GT-false-open/new raw-sensor-input contract 全 PASS，raw image=`959 @29.8071 Hz`、camera_info pairing=`100%`、VehicleOdometry=`3148`、descent/contact/NAV_LAND/Disarm=`0/0/0/0`。SensorCombined source-complete blocker 已闭合：`7867 @250 Hz`、timestamp/finite gyro coverage=`100%`、clipping=`0`，G2 runtime coverage=`501/504=99.4048%`、query mapping=`100%`。但 frozen causal multi-frame Board source 仅 `508/514=98.8327%` candidate coverage，低于预注册 `99%`，solver failure=`0`；因此按 gate precedence 在 source gate 早停，held-out Board/VI0/5-block promotion 不用于 rescue，最终冻结 `CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_NOT_SUPPORTED`。没有重采、换 seed、调 estimator、切 production source、进入 CA/Landing Window 或解锁下降/contact。targeted regression=`17/17 PASS`；同步文档后的 fresh 全工作区回归=`541 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_QUALIFICATION.md`](../results/CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_QUALIFICATION.md)。
- Dynamic Landing Readiness remaining-route audit 随后按 plan `37c8259` 只读复核全部冻结证据，结论为 `NO_ADMISSIBLE_EXISTING_RUNTIME_ROUTE_FOUND`。fixed-lag hard-guard/control、position-only CA、Singer、quadratic/K0 causal forecast、raw 5 Hz GNSS/OOS、simple visual derivative、framewise/joint image-space twist、VehicleOdometry/VehicleAttitude/SensorCombined/VI0/causal multi-frame Board 等现有路线均已 CLOSED_NEGATIVE 或 BLOCKED_BY_CONTRACT；VehicleAngularVelocity 虽有独立 upstream/source-export 证据，但当前 capture source contract 失败且只针对 attitude history，不直接提供 deck first derivative。最强 remaining positive evidence 是 constrained-oracle control headroom + `0.20 s` short-preview shared-sequence recovery，以及 ideal same-sample deck-velocity observation 的 material recovery；因此瓶颈重新冻结为“缺少及时、runtime-observable 的 deck velocity measurement”，而不是控制 authority 不足。下一阶段只允许先做 temporally persistent raw-visual deck-velocity measurement architecture 的 theory/build，不得重新打开已冻结 estimator-local rescue、放宽 readiness threshold/dwell 或解锁下降/contact。完整证据见 [`DYNAMIC_LANDING_READINESS_REMAINING_ROUTE_AUDIT.md`](../results/DYNAMIC_LANDING_READINESS_REMAINING_ROUTE_AUDIT.md)。
- Temporally persistent visual deck-velocity architecture theory/build 随后按 plan `7661666` 完成并冻结 `TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新 source 的唯一新 temporal primitive 是相邻 raw frame 同一物理 far-Board corner 的 forward/backward KLT correspondence；current Planar Board PnP 只提供 fixed metric plane/scale，不做 pose differentiation，历史 pose/twist 也不进入 multi-frame nonlinear trajectory solve。previous/current mapped VehicleOdometry camera pose 用于直接消除 ego motion，current tracked pixel 先经 `undistortPoints` 与 calibrated Board plane 相交得到 metric point，再按一阶 rigid motion 构造 `A_i=J_pi R_CpN[-dt I,dt[r]_x]`，仅执行一次 unregularized `numpy.linalg.lstsq` 6-state twist solve。自然 measurement sample time 冻结为 frame-pair midpoint、release time=current image；`dt=[0.020,0.050] s`、LK `(21x21, level3, FB<=1 px)`、>=8 tracks/2 markers、`rank=6`、column-scaled condition `<=1e3` 全在实现前冻结。source design/held-out gates同样提前固定为 coverage>=95%、RMSE/P95<=`0.10/0.20 m/s`、`|best lag|<=0.05 s`、pixel residual P95<=2 px、5/5 blocks 且 worst-block RMSE<=0.12 m/s。当前只授权 offline evaluator/test；production source、SITL、Landing Window与下降/contact继续不变。见 [`TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT.md`](TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT.md)、[`TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_BUILD.md`](TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_BUILD.md) 与 [`TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE.md`](../results/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE.md)。
- Tracked Board optical-flow deck-velocity design qualification 随后冻结 `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`：`combined_s1` runtime-only candidate=`983/984=99.8984%`、pixel residual P95=`0.22319 px`，但 horizontal velocity RMSE/P95=`0.172329/0.299951 m/s`、best lag=`+0.10 s`、worst-block RMSE=`0.185425 m/s`，accuracy/timing/stability gate FAIL，rigid held-out 未访问。error-source oracle decomposition 随后按 plan `69a4626` 精确重放 B0 (`983` origins, time/velocity max mismatch=`0/0`)；M0 physical positive control=`0.013319/0.021359 m/s`, best lag=`0`，T0/P0 分别=`0.265412/0.282341 m/s` RMSE 且均不恢复，只有 C0 physical camera-motion oracle 达到 RMSE/P95=`0.036964/0.052177 m/s`、B0 ratio=`0.21449`、best lag=`0`、worst-block=`0.052569 m/s` 并过全部 material gate，冻结 `TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_ERROR_DOMINANT`。首次 P0 因混合 Gazebo/PX4 local-NED absolute origin 被拒绝并先补回归，正式 P0 仅使用 camera-relative physical geometry re-anchor。下一诊断只允许拆分 runtime camera translation vs attitude/relative-rotation subchannel；production/held-out/下降权限仍不变。targeted regression=`6/6 PASS`，tracked-velocity predecessor=`12/12 PASS`；fresh 全工作区回归=`543 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_ERROR_SOURCE_ORACLE_DECOMPOSITION.md`](../results/TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_ERROR_SOURCE_ORACLE_DECOMPOSITION.md)。
- Camera-motion subchannel oracle decomposition 随后按 plan `683a8c4` 仅用 relative frame-pair invariant 拆分 C0，冻结 `TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_INTERACTION_DOMINANT`。CT0 physical translation displacement-only 得到 RMSE/P95=`0.121012/0.195992 m/s`、B0 ratio=`0.702217`、best lag=`0`、worst block=`0.132997 m/s`；CR0 physical relative-rotation-only 得到 `0.128911/0.223509 m/s`、ratio=`0.748050`、best lag=`+0.10 s`、worst block=`0.171126 m/s`，二者均未过 frozen material gate；full C0 继续 `0.036964/0.052177 m/s`、lag=`0` 强 PASS。983 origins coverage=`100%`、construction/support failure=`0`，rigid held-out 未访问。结论要求下一架构一致重建 camera SE(3) relative motion，不能只替换 translation 或 attitude 单支。完整证据见 [`TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_SUBCHANNEL_ORACLE_DECOMPOSITION.md`](../results/TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_SUBCHANNEL_ORACLE_DECOMPOSITION.md)。targeted regression=`5/5 PASS`，predecessor oracle=`6/6 PASS`，tracked-velocity=`12/12 PASS`；fresh 全工作区回归=`544 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。
- Coherent runtime camera relative-motion source theory/build 随后按 plan `0a7448e` 冻结 `COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。候选使用同一 VehicleOdometry record 的 NED velocity + body-FRD angular rate、同一 timing/reset/release contract，以 B0 current pose 为唯一 anchor，联合积分 body SE(3) 后统一 compose frozen camera extrinsic；source gap `<=24 ms`、future receipt/sample-time usage禁止。design 预注册 camera-motion-equivalent RMSE/P95<=`0.08/0.14 m/s`、B0 ratio<=0.70，并保留原 tracked deck-velocity gates。完整文档见 [`COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE.md`](COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE.md)、[`COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_BUILD.md`](COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_BUILD.md)、[`COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_ARCHITECTURE.md`](../results/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_ARCHITECTURE.md)。
- Coherent runtime camera relative-motion design qualification 随后按 implementation plan `0a097ab` 完成并冻结 `COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_DESIGN_NOT_SUPPORTED`。`combined_s1` 中 B0 `983/983` origins exact replay，coherent runtime source coverage=`100%`、future image/odometry/receipt/sample-time usage=`0/0/0/0`、reset/support-gap/integration/anchor failure=`0`；但 camera-motion RMSE/P95=`0.218933/0.369085 m/s`，相对 B0 camera-motion RMSE=`0.171686 m/s` 的 ratio=`1.27519`，三项 accuracy gate全部失败。通过 unchanged tracked optical-flow deck-velocity solve 后 RMSE/P95=`0.217277/0.361743 m/s`、best lag=`0`、worst-block=`0.235633 m/s`，同样未通过 `0.10/0.20/0.12 m/s` gate。按 stop rule reserved rigid held-out 未访问；该 exact interval-integration architecture关闭，禁止同 design Bag 上继续调 24 ms support、integration/gain/bias/timing。targeted regression=`10/10 PASS`，tracked-velocity predecessor=`12/12 PASS`；同步后的 fresh 全工作区回归=`545 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。下一 admissible direction 必须避免 reconstruct historical camera pose。完整证据见 [`COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_QUALIFICATION.md`](../results/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_QUALIFICATION.md)。
- Instantaneous camera-twist compensated visual deck-velocity architecture theory/build 随后按 plan `b4bf46e` 完成并冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新 formulation 保留 adjacent same-corner KLT 与 current PnP metric Board geometry，但完全取消 previous camera pose reconstruction。latest-prior同一 VehicleOdometry sample提供 `R_NB/v_B^N/omega_B^B`；通过 frozen extrinsic 得到 `omega_C^C=R_CB omega_B^B` 和含 lever-arm 的 `v_C^N=v_B^N+R_NB(omega_B^B×t_BC^B)`。image-motion equation直接求 camera-frame relative deck translation/angular twist，再由 `v_D^N=v_C^N+R_NC u^C` 恢复 deck velocity。sample/release time=current image，motion sample age<=24 ms、future receipt/sample usage=0，rank/condition与 `0.10/0.20 m/s`、lag/block gates均已在实现前冻结。完整文档见 [`INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY.md`](INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY.md)、[`INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY_BUILD.md`](INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY_BUILD.md)、[`INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY_ARCHITECTURE.md`](../results/INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY_ARCHITECTURE.md)。
- Instantaneous camera-twist visual deck-velocity design qualification 随后按 implementation plan `1e91654` 完成并冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。`combined_s1` eligible/candidate=`983/983=100%`，future-use=`0`，motion age P95/max=`13.942/14.597 ms`、construction/solve/nonfinite failure=`0`；horizontal RMSE/P95=`0.105894/0.190690 m/s`、best lag=`0`、pixel residual P95=`0.223767 px`、5-block RMSE=`0.121140/0.113997/0.089162/0.105921/0.096011 m/s`。coverage/P95/lag/pixel/block-count 全 PASS，但 RMSE=`0.105894>0.10`、worst-block=`0.121140>0.12` 两项 FAIL，因此 reserved rigid held-out 未访问且 production 未切换。相较原 tracked source `0.172329 m/s` 和 coherent interval source `0.217277 m/s` 已显著改善并消除 `+0.10 s` lag，但冻结门不得放宽。targeted regression=`10/10 PASS`、tracked predecessor=`12/12 PASS`；fresh 全工作区回归=`546 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_QUALIFICATION.md`](../results/INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_QUALIFICATION.md)。
- Instantaneous camera-twist residual oracle decomposition 随后按 plan `9ab8264` 与 physical-oracle construction freeze `1de47a7` 只读 `combined_s1`，冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_MODEL_INCONSISTENT`。B0 `983/983` exact replay，time/velocity max mismatch=`0/0`。physical current-time camera twist 要求 query 两侧 GT camera pose bracket span<=25 ms，但仅 `782/983=79.5524%` origins可构造；L0 physical linear-only 在该子集 RMSE/P95=`0.070974/0.141744 m/s`、ratio=`0.67024`，但 coverage gate FAIL，不能宣称 linear dominant。A0 physical angular-only=`0.263134/0.472245 m/s`，F0 exact physical same-corner flow-only=`0.114158/0.213551 m/s`，I0 all-ideal current-time twist+flow=`0.275372/0.497369 m/s` 且 sanity FAIL。read-only angular consistency check 显示 runtime/physical magnitude近似、direction cosine median=`0.9986`，未发现简单 frame/sign flip；更符合 current-endpoint angular twist 与 frame-pair trailing optical flow 的时间语义不一致。reserved rigid held-out 未访问。targeted regression=`6/6 PASS`、instantaneous predecessor=`10/10 PASS`；fresh 全工作区回归=`547 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_RESIDUAL_ORACLE_DECOMPOSITION.md`](../results/INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_RESIDUAL_ORACLE_DECOMPOSITION.md)。
- Frame-pair interval camera-twist visual deck-velocity theory/build 随后按 plan `5be51f5` 冻结 `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新 source 不重建 previous camera pose，而是在与 adjacent KLT 完全相同的 `[t_prev,t_cur]` 上，对已 release 的 VehicleOdometry same-record `R_NB/v_B^N/omega_B^B` 先通过 frozen lever arm得到 `v_C^N/omega_C^N`，再在 NED 中做 trapezoidal interval average。start boundary允许 current-image release 前已存在的 bracket interpolation；current boundary只能 latest-prior hold；support gap/current hold age均<=24 ms且 future receipt/sample use=0。平均 angular twist 由 current `R_NC` 转到 current camera frame直接进入 existing 6-state image-motion solve；measurement/release time冻结为 frame midpoint/current image。完整文档见 [`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY.md`](FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY.md)、[`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_BUILD.md`](FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_BUILD.md)、[`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE.md`](../results/FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE.md)。
- Frame-pair interval camera-twist design qualification 随后按 implementation plan `d0103f9` 完成并冻结 `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。`combined_s1` candidate=`983/983=100%`、future receipt/sample use=`0/0`，current hold age max=`14.597 ms`、support gap max=`15.962 ms`，start/support/reset/average/solve failure均=`0`。但 horizontal RMSE/P95=`0.219169/0.364987 m/s`、worst-block=`0.237541 m/s`，相对 current-time instantaneous source `0.105894 m/s` 明显恶化；best lag=`0`、pixel P95=`0.223767 px`仍 PASS。因此整个 interval-average camera twist 与 current-geometry first-order image model不兼容，reserved rigid held-out未访问，禁止在同 design Bag 上调 support/integration/timestamp/gain/bias/KLT/PnP或 smoothing。targeted regression=`11/11 + 10/10 PASS`；fresh 全工作区回归=`548 tests, 0 errors, 0 failures, 0 skipped`。完整证据见 [`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_QUALIFICATION.md`](../results/FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_QUALIFICATION.md)。
- Current-vs-interval camera-twist subchannel ablation 随后按 plan `7c670e8`、rotation-anchor freeze `9ae329a` 与 single-I/O provenance amendment `36f1f90` 只读 `combined_s1`，冻结 `CURRENT_INTERVAL_CAMERA_TWIST_ANGULAR_AVERAGING_DOMINANT`。B0/T0/R1/L1/A1/I1 均 `983/983`、runtime/branch failure=`0`，B0/I1 committed RMSE/P95/lag 在 `1e-9` 内复现。六分支 RMSE=`0.105894/0.105563/0.105642/0.106951/0.206629/0.219169 m/s`；timestamp、rotation anchor、linear averaging 的预注册 material degradation 全 FAIL，只有 angular averaging A1/R1 ratio=`1.95593`、delta=`+0.100987 m/s` PASS，full interval I1/T0 ratio=`2.07618`。因此 interval angular averaging 是 frame-pair source崩溃的主要负贡献；current angular treatment保留，T0/R1/L1仍未过 `0.10 m/s` source gate，rigid held-out继续锁止。targeted regression=`8/8 + 11/11 + 10/10 PASS`；fresh 全工作区回归=`549 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`CURRENT_INTERVAL_CAMERA_TWIST_SUBCHANNEL_ABLATION.md`](../results/CURRENT_INTERVAL_CAMERA_TWIST_SUBCHANNEL_ABLATION.md)。
- Causal current-image camera linear-velocity source audit 随后按 plan `1c08655` 与 mapping freeze `40cab23` 只读 `combined_s1`，冻结 `CURRENT_CAMERA_LINEAR_VELOCITY_PHYSICAL_ORACLE_INSUFFICIENT`。UAV GT topic=`/simulation/uav/ground_truth_pose` 有 `2362` 条、约 `50 Hz` pose，visual-origin pose coverage=`983/983=100%`，但 recorded linear/angular twist均 `2362/2362` 全零；central pose finite-difference 对 body/world linear hypothesis RMSE均=`0.913642 m/s`，body angular RMSE=`0.402708 rad/s`，physical twist frame/validity gate强 FAIL。final evaluator 在该 gate 后提前停止，明确 `runtime_source_accuracy_scored=false`，VehicleOdometry/VLP score均为 `null`。VLP message contract确认 `vx/vy/vz` 为 local NED 且 validity/reset字段完整，但 causal mapper coverage=`2310/2347=98.4235%<99%`，仅作为次级 provenance 事实保留。targeted regression=`9/9 + 8/8 PASS`；fresh 全工作区回归=`550 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。rigid held-out未访问。完整证据见 [`CAUSAL_CURRENT_CAMERA_LINEAR_VELOCITY_SOURCE_AUDIT.md`](../results/CAUSAL_CURRENT_CAMERA_LINEAR_VELOCITY_SOURCE_AUDIT.md)。
- Pose-derived physical camera linear-velocity oracle theory/build 随后按 plan `640554a` 冻结 `POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。oracle 不使用全零 GT twist，而先由 physical UAV pose + frozen `T_BC` compose `p_NC(t)`，再在每个 visual current-image query 上固定选择 5 个 GT camera-position sample（>=2 before/2 after、full span<=100 ms、query distance<=60 ms）做 centered unregularized quadratic fit，线性系数作为 current-time `v_NC`。<=25 ms nearest bracketing position chord仅作 independent local derivative sanity。预注册 gate为 oracle coverage>=99%、fit residual P95/max<=`5/15 mm`、quad-vs-chord RMSE/P95<=`0.10/0.20 m/s`、chord common coverage>=95%、5/5 blocks、worst-block<=0.12 m/s。该架构只授权 offline oracle qualification，不评分 runtime source、不访问 held-out。完整文档见 [`POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE.md`](POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE.md)、[`POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_BUILD.md`](POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_BUILD.md) 与 [`POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_ARCHITECTURE.md`](../results/POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_ARCHITECTURE.md)。
- Pose-derived physical camera linear-velocity oracle formal qualification 随后按 implementation plan `693808d` 只读 `combined_s1`，冻结 `POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED`。固定 5-pose quadratic oracle candidate=`983/983=100%`、finite=`100%`、support P95/max=`80/84 ms`、fit residual P95/max=`0.0359/3.264 mm`；在可构造的 strict <=25 ms nearest-bracketing chord cohort 上 quad-vs-chord horizontal RMSE/P95=`0.028317/0.014561 m/s`、5/5 blocks、worst block=`0.057316 m/s`，全部 accuracy/stability gate PASS。但 chord common coverage 只有 `782/983=79.5524%<95%`，唯一 mandatory gate FAIL，因此不能事后放宽 sanity coverage，也不得据此评分 VehicleOdometry/VLP。targeted regression=`11/11 + 9/9 PASS`；fresh 全工作区回归=`551 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。rigid held-out未访问。完整证据见 [`POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_QUALIFICATION.md`](../results/POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_QUALIFICATION.md)。
- Explicit simulator GT velocity capture contract theory/build 随后按 plan `e3bed21` 冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_READY_FOR_IMPLEMENTATION`。审计确认 `/simulation/uav/ground_truth_pose` 的 zero twist 是因为 `moving_deck_controller.cpp::on_world_pose()` 仅从 Gazebo pose/info 填写 pose；本机 Gazebo Sim 8 已安装 native `OdometryPublisher`，Humble `ros_gz_bridge` 支持标准 `gz.msgs.Odometry -> nav_msgs/msg/Odometry`。冻结方向是不修改外部 PX4，而由 project-owned opt-in `x500_mono_cam_down` overlay 只增加 3D、100 Hz、noise=0 native odometry plugin；normal runs 不启用。首个 safe-altitude `combined seed1` capture 必须实证验证 header/frame/time 与 twist frame：latest/bracket visual-origin coverage>=99%，linear/angular derivative agreement RMSE/P95<=`0.05/0.10`，worst-block linear RMSE<=`0.08 m/s`；GT topic仍只允许 offline evaluator读取。完整文档见 [`EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT.md`](EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT.md)、[`EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_BUILD.md`](EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_BUILD.md) 与 [`EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_ARCHITECTURE.md`](../results/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_ARCHITECTURE.md)。
- Explicit simulator GT velocity capture implementation 随后按 plan `f6662ae` 与 runner-provenance amendment `c79f11c` 完成并冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_IMPLEMENTATION_READY_FOR_DESIGN_CAPTURE`。`moving_deck_sim` 安装 project-owned opt-in `x500_mono_cam_down` overlay；`start_sitl.sh` 新增 default-off `--record-uav-gt-velocity`，仅在 opt-in 时 prepend overlay、启动 `/simulation/uav/ground_truth_odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry` one-way bridge并加入 rosbag。matrix runner只透传 flag + manifest boolean；production landing C++没有新 GT subscription。validator test-first 初始因 module missing失败，完成后新 contract/旧 recorder targeted=`8/8 + 8/8 PASS`；fresh workspace=`552 tests, 0 errors, 0 failures, 0 skipped`，安装树 overlay存在，marine combined safe-altitude dry-run保持 fixed-lag authority/relative descent/final descent/contact全部关闭。完整证据见 [`EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_IMPLEMENTATION.md`](../results/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_IMPLEMENTATION.md)。
- Explicit simulator GT velocity formal capture 随后先因 `/home` ENOSPC 发生 rosbag SQLite infrastructure failure，partial Bag 不评分；storage recovery plan `f3f3c18` 提交后，在不改变 scenario/seed/controller/flags/gates 的前提下只允许一次 `/tmp/simulator_gt_velocity_capture_20260903_retry/combined_s1` retry。该 retry manifest 为 commit `f3f3c183f8bf815a1862b812d39ebca0417e99f0`、`git_dirty=false`，episode success、Safety、Planar、GT false-open 与 raw-sensor-input contract 全 PASS，raw image=`1399 @30.0438 Hz`、camera_info pairing=`100%`、VehicleOdometry=`4460`，descent/contact/NAV_LAND/Disarm=`0/0/0/0`。但 `/simulation/uav/ground_truth_odometry` 虽被 bridge 创建并由 rosbag 订阅，Bag 中 Count=`0`；frozen validator 因 `GT odometry topic contains no samples` 在任何 frame/time/derivative/accuracy gate 前停止。因此正式冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED`，其含义仅为 simulator-native source existence/capture contract 失败，不是 GT twist accuracy FAIL；runtime source scoring与 rigid held-out均未访问，production/下降权限未改。完整证据见 [`EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_QUALIFICATION.md`](../results/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_QUALIFICATION.md)。
- Zero-sample publisher-chain diagnosis 随后按 plan `6ca4828` 只读 PX4 startup/model-resolution、project install tree与唯一 formal retry log，冻结 `SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_ROOT_CAUSE_IDENTIFIED`。`start_sitl.sh` source 的 PX4 `gz_env.sh` 固定 `PX4_GZ_MODELS=/home/j/PX4-Autopilot/Tools/simulation/gz/models`；opt-in 旧实现只把 project `models_gt_velocity` prepend 到 `GZ_SIM_RESOURCE_PATH`，但 PX4 `px4-rc.gzsim` standalone spawn 明确构造 `file://${PX4_GZ_MODELS}/${MODEL_NAME}/model.sdf`，因此顶层 `x500_mono_cam_down` 始终从 PX4 upstream SDF加载。该 upstream top-level及其 x500/x500_base/project mono_cam runtime includes均没有 `/simulation/uav/ground_truth_odometry` OdometryPublisher；project source/install overlay虽一致且 plugin library存在，但从未被 top-level spawn实例化。该机制完整解释 bridge/recorder存在而 Count=`0`。working deck/vessel models使用相同 plugin filename/name，故 plugin基本格式/library不是本次第一根因；`robot_base_frame` fully-scoped 差异只保留为真正加载 overlay 后需验证的次级风险。本诊断未生成新 Bag、未访问 rigid held-out、未修改 PX4/production。完整证据见 [`SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_PUBLISHER_DIAGNOSIS.md`](../results/SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_PUBLISHER_DIAGNOSIS.md)。
- Minimal PX4 top-level model-resolution repair 随后按 plan `e60b3ed` 完成并冻结 `SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR_READY_FOR_CLEAN_CAPTURE_PLAN`。`start_sitl.sh` 在 source PX4 `gz_env.sh` 后保存 upstream model root；default path继续保持 upstream `PX4_GZ_MODELS`。仅在 `--record-uav-gt-velocity` opt-in 时导出 `PX4_GZ_MODELS=$gt_velocity_models_dir`，使 PX4 standalone 顶层 `file://${PX4_GZ_MODELS}/${MODEL_NAME}/model.sdf` 指向 project installed overlay，同时 `GZ_SIM_RESOURCE_PATH` 继续保留 upstream `x500` 与 project close-range `mono_cam` nested resolution。test-first 新断言在实现前为 `9 tests / 1 failure`；修复后 simulator-GT contract=`9/9 PASS`、attitude recorder=`8/8 PASS`、experiment/runner=`55/55 PASS`、shell syntax PASS；marine combined safe-altitude dry-run仍为 fixed-lag control authority=false、relative/final descent=false、contact disabled。fresh full workspace=`552 tests, 0 errors, 0 failures, 0 skipped`。未生成新 Bag、未访问 rigid held-out、未修改外部 PX4或 production subscription。完整证据见 [`SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR.md`](../results/SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR.md)。
- Clean simulator GT velocity re-qualification 随后按 plan `5bc2d89` 执行唯一新 `marine/combined/seed1` safe-altitude capture，正式冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING`。capture commit=`5bc2d893546bc0ad721d69422e3787dadc43885c`、`git_dirty=false`，episode success/Safety/Planar/GT false-open PASS；native `/simulation/uav/ground_truth_odometry` Count=`3959`、source rate=`83.33 Hz`、period P95=`12 ms`、visual-origin latest/bracket coverage均=`99.9306%`。frozen central-derivative validator确定 twist frame=`body`，linear RMSE/P95=`0.03234/0.05469 m/s`、angular RMSE/P95=`0.04151/0.07865 rad/s`、worst 5-block linear RMSE=`0.03765 m/s`，全部 mandatory gate PASS。单 episode runner 顶层 exit 1 只来自 matrix aggregate marker-count `{2,3,4}` 未被本轮 `{2,4}` 覆盖，episode evaluation本身 PASS；不属于 GT contract gate。rigid held-out与 runtime source score仍未访问，production/下降权限未改。完整证据见 [`SIMULATOR_GT_VELOCITY_CLEAN_CAPTURE_REQUALIFICATION.md`](../results/SIMULATOR_GT_VELOCITY_CLEAN_CAPTURE_REQUALIFICATION.md)。
- Runtime camera linear-velocity source scoring 随后按 plan `1328fbc` 只读上述 qualified `combined_s1`，冻结 `CURRENT_CAMERA_LINEAR_VELOCITY_RECORDED_SOURCES_LIMITED`。existing audit evaluator仅新增显式 `--gt-topic` 且 legacy GT default保持不变；test-first=`10 tests / 1 failure`，实现后=`10/10 PASS`。native GT physical validation在 982/982 visual origins 上独立 PASS：body/world horizontal RMSE=`0.02848/0.08851 m/s`、ratio=`0.3218`、angular RMSE=`0.04151 rad/s`。VehicleOdometry 与 VehicleLocalPosition 都有 `100%` causal coverage、best lag=`0`，但 camera-horizontal RMSE/P95分别=`0.13044/0.20163` 与 `0.13059/0.20305 m/s`，worst-block=`0.14057/0.14078 m/s`，均未通过预注册 `0.10/0.20/0.12 m/s` absolute gates；VLP mapper coverage=`100%`，但相对 Odom RMSE ratio约=`1.0012`、material rescue FAIL。reserved rigid held-out未访问，production source/下降权限未改。完整证据见 [`RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_SCORING_AGAINST_NATIVE_GT.md`](../results/RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_SCORING_AGAINST_NATIVE_GT.md)。
- Full-coverage native-GT current-image linear-motion oracle 随后按 plan `0728475` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_NOT_DOMINANT`。diagnostic 先对 existing instantaneous evaluator exact replay B0：982/982 origins、per-origin time/velocity mismatch=`0/0`、aggregate RMSE/P95/best-lag mismatch=`0/0/0`；B0 RMSE/P95=`0.10572/0.20998 m/s`、best lag=`-0.05 s`、worst-block=`0.12400 m/s`。GTL0 仅将 body-origin linear velocity替换为 current-image-time native GT，保留同一 runtime attitude/angular lever-arm、flow、Board geometry与 solve；GT support=`100%`、bracket max=`12 ms`，但 RMSE/P95=`0.13217/0.21416 m/s`、worst-block=`0.14980 m/s`、GTL0/B0=`1.2502`，material/absolute gates均 FAIL。该结果关闭 exact current-image GTL0 branch，但由于 GT linear 与 latest-prior runtime attitude/angular并非同一 sample time，下一步先做 sample-time-coherent oracle而不是直接开发 production body-linear source。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_ORACLE.md`](../results/INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_ORACLE.md)。
- Sample-time-coherent native-GT body-linear oracle 随后按 plan `3ed40f7` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENCE_NOT_MATERIAL`。ST0 对每个 B0 origin使用同一 latest-prior VehicleOdometry record 的 mapped `sample_time_s` 查询 native-GT body linear，并保留该 record 的 runtime attitude/angular lever-arm；GT support=`100%`、bracket max=`12 ms`，runtime motion age P50/P95/max=`6.0/13.9/14.4 ms`。B0 exact replay继续 982/982、per-origin mismatch=`0`；但 ST0 RMSE/P95=`0.13608/0.22552 m/s`、best lag=`-0.05 s`、worst-block=`0.15443 m/s`、ST0/B0=`1.2873`，相对 current-image GTL0 ratio=`1.0296`。absolute/material/mixed-time gates均 FAIL，因此 simple current-image-vs-motion-sample coherence不是 material blocker，body-linear-only route关闭；下一步转向 full current-camera-twist interaction decomposition。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENT_NATIVE_GT_LINEAR_ORACLE.md`](../results/INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENT_NATIVE_GT_LINEAR_ORACLE.md)。
- Native-GT current camera-twist interaction decomposition 随后按 plan `51f8063` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_NOT_SUFFICIENT_VISUAL_INTERACTION_REMAINS`。B0 exact replay=`982/982`、per-origin/aggregate mismatch=`0`，native-GT frame validation与四分支 support均 PASS/100%。L0/A0/LA0/C0 RMSE=`0.13217/0.10447/0.12795/0.12824 m/s`；只有 A0 P95改善到 `0.17433 m/s`，但 RMSE只下降 `0.00124 m/s`、worst-block仍=`0.12237 m/s`，未达到 material gate；L0/LA0/C0 均明显恶化，完整 physical C0 ratio=`1.2131`。因此 camera-motion source accuracy本身不足以解释剩余误差，runtime B0优于 physical C0更符合 camera-motion 与 measured visual-flow/current-geometry 间的误差抵消或 model interaction。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_INTERACTION_DECOMPOSITION.md`](../results/INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_INTERACTION_DECOMPOSITION.md)。
- Coherent physical camera twist 下的 visual-flow/current-geometry interaction decomposition 随后按 plan `6c1b11e` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_MEASURED_VISUAL_FLOW_ERROR_DOMINANT`。B0/C0 exact replay均 PASS；C0/F0/G0/FG0 coverage=`100%`、physical geometry/projection与 branch solve failure全为0。C0 measured-flow+runtime-geometry RMSE/P95/worst=`0.12824/0.20231/0.14544 m/s`；F0 只替换 physical same-corner flow、runtime geometry不变即恢复到 `0.07322/0.12083/0.08787 m/s`，F0/C0=`0.5710`、decrease=`0.05502 m/s`，absolute/material gates全 PASS；G0只替换 physical current geometry反而恶化到 RMSE=`0.14654 m/s`；FG0 full-physical positive control=`0.05943/0.10541/0.06817 m/s`，全部 absolute gate PASS。因此 first-order formulation本身有足够 headroom，主 blocker明确落在 measured/hybrid normalized visual-flow endpoint 构造而非 camera twist/current geometry。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_PHYSICAL_CAMERA_VISUAL_INTERACTION_DECOMPOSITION.md`](../results/INSTANTANEOUS_PHYSICAL_CAMERA_VISUAL_INTERACTION_DECOMPOSITION.md)。
- Visual-flow previous/current endpoint decomposition 随后按 plan `f4b9ae3` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_INTERACTION_SUPPORTED`。C0/F0 predecessor各 982 candidates exact replay，time/velocity mismatch=`0/0`、committed metric check均 PASS；C0/P0/Q0/F0 coverage=`100%`，physical geometry/projection及四分支 solve failure全0。P0仅替换 physical previous endpoint 后 RMSE/P95/worst=`1.00468/1.67159/1.09237 m/s`、P0/C0=`7.8343`；Q0仅替换 physical current endpoint 后=`0.91768/1.53180/1.05300 m/s`、Q0/C0=`7.1559`，两者 absolute/material gate均 FAIL；F0两端同时 physical 时保持 `0.07322/0.12083/0.08787 m/s`、F0/C0=`0.5710`、decrease=`0.05502 m/s` 并 PASS。后续 semantic audit 已确认 runtime current normalized endpoint 本身就是 current KLT measured ray，因此该阶段数值结论保留，但 P0/Q0 被重新解释为 measured/physical absolute-anchor mixing，而不是 previous/current 两个独立错误源。targeted regression=`2/2 + 4/4 + 4/4 PASS`；fresh workspace=`557 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_DECOMPOSITION.md`](../results/INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_DECOMPOSITION.md)。
- Endpoint semantics + differential-error diagnosis 随后按 plan `4ae3c8f` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED`。15536 对 runtime previous endpoint 与 previous KLT seed diff=`0`；runtime current endpoint 与 current KLT undistort max/RMS diff=`1.14e-16/1.40e-17`，证明 C0 已是 coherent measured KLT pair。C0/F0 982 candidates exact replay，Acur/Aprev 在保留 measured current/previous absolute anchor、只注入 physical `dq` 时与 F0 max velocity mismatch=`1.03e-14/5.04e-15 m/s`、aggregate RMSE/P95/lag mismatch均为 `<=1.35e-15`，anchor invariance PASS。absolute endpoint error RMS≈`7.52/7.50 px`，common-mode RMS=`7.51 px`、endpoint-error cosine mean=`0.99364`，而真正 `dq_measured-dq_physical` 仅 `0.49995 px RMS / 0.77310 px P95`、differential/common RMS ratio=`0.06658`。因此当前 blocker正式收敛为 two-frame differential-flow error。targeted regression=`4/4 + 2/2 + 4/4 + 12/12 PASS`；fresh workspace=`558 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_SEMANTICS_DIFFERENTIAL_ERROR_DIAGNOSIS.md`](../results/INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_SEMANTICS_DIFFERENTIAL_ERROR_DIAGNOSIS.md)。
- Detector-vs-KLT differential-flow diagnosis 随后按 plan `4da68cb` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_NOT_MATERIAL`。982/982 origins、15536/15536 accepted tracks完成 exact marker/corner identity match，missing/duplicate/undistort/solve failure全0；C0/F0 exact replay且 F0 positive control仍 PASS。C0 seed-to-KLT measured-vs-physical differential=`0.49995/0.77310 px RMS/P95`，D0 detector-to-detector反而恶化到 `0.56038/0.92302 px`、ratio=`1.12088`。D0 deck-velocity RMSE/P95/worst=`0.13250/0.20755/0.14864 m/s`，相对 C0 `0.12824/0.20231/0.14544 m/s`同样恶化，absolute/material gates均 FAIL。因此 KLT propagation不是主 blocker，current KLT endpoint保留。targeted regression=`5/5 + 6/6 + 4/4 + 2/2 PASS`；fresh workspace=`559 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_FLOW_DETECTOR_VS_KLT_DIFFERENTIAL_FLOW_DIAGNOSIS.md`](../results/INSTANTANEOUS_VISUAL_FLOW_DETECTOR_VS_KLT_DIFFERENTIAL_FLOW_DIAGNOSIS.md)。
- Current-anchor relative-motion re-anchoring diagnosis 随后按 plan `172daa1` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_MATERIAL`。C0/F0 predecessor exact replay，15536 endpoint pairs、current KLT anchor max mismatch=`1.14e-16`，C0/F0/R0 coverage=`100%`且 transform/projection/solve failure全0。absolute F0 measured discrepancy=`0.49995/0.77310 px RMS/P95`；R0 以 current measured KLT + runtime PnP 3D点为严格 anchor，仅导入 native-GT frame-pair deck/camera relative motion后降到 `0.39291/0.61624 px`，R0/F0 ratio=`0.78591`、decrease=`0.10703 px`，frozen differential material gates均 PASS。R0 deck-velocity RMSE/P95/worst=`0.06361/0.10839/0.07239 m/s`，优于 F0 `0.07322/0.12083/0.08787 m/s` 且 absolute/material gates全部 PASS。因此 absolute physical endpoint oracle 的 alignment bias 对此前 differential diagnosis 有 material 污染；在定位 offline camera/deck/Board absolute projection alignment 前，不应据 absolute endpoint residual选择 production visual-flow architecture。targeted regression=`5/5 + 5/5 + 4/4 + 4/4 PASS`；fresh workspace=`560 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_FLOW_CURRENT_ANCHOR_RELATIVE_MOTION_REANCHOR_DIAGNOSIS.md`](../results/INSTANTANEOUS_VISUAL_FLOW_CURRENT_ANCHOR_RELATIVE_MOTION_REANCHOR_DIAGNOSIS.md)。
- Absolute projection deck-camera relative-pose decomposition 随后按 plan `d799f0e` 只读同一 qualified `combined_s1`，冻结 `ABSOLUTE_PROJECTION_RELATIVE_TRANSLATION_DOMINANT`。982 origins与15536 identities全覆盖，current endpoint semantic max mismatch=`1.14e-16`，native-GT frame gate与 G0 KLT predecessor `7.5012799095 px RMS`均 PASS。G0 detector RMS/P95=`7.50152/13.05737 px`；R0只换 runtime PnP relative rotation仍=`7.52137/13.09965 px`、material FAIL；T0只换 runtime PnP relative translation即降到 `0.40894/0.60768 px`、T0/G0=`0.05451`、decrease=`7.09259 px`、material PASS；P0 full runtime=`0.39350/0.59070 px`且 positive control PASS。GT-vs-PnP relative translation norm RMS=`0.245844 m`，其中 z=`0.245740 m`、x/y仅约`5 mm`，故 absolute alignment blocker明确收敛为 deck-camera relative-z origin contract而非 rotation。targeted regression=`5/5 + 5/5 + 5/5 + 4/4 PASS`；fresh workspace=`561 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved held-out未访问、production/下降权限未改。完整证据见 [`ABSOLUTE_PROJECTION_DECK_CAMERA_RELATIVE_POSE_DECOMPOSITION.md`](../results/ABSOLUTE_PROJECTION_DECK_CAMERA_RELATIVE_POSE_DECOMPOSITION.md)。
- Deck-camera relative-z origin contract audit 随后按 plan `a234c9e` 只读同一 qualified `combined_s1` 与已提交 source/config/model，冻结 `DECK_CAMERA_RELATIVE_Z_UAV_BODY_ORIGIN_MISMATCH_DOMINANT`。982/982 origins全覆盖，native relative-z predecessor=`0.2457403324 m RMS` exact replay，camera extrinsic `0.14 m`、legacy `uav_body_offset_model=0.24 m`、marine deck offset `1.8 m` 与 Board plane `0.002 m` 静态契约均 PASS。native-vs-legacy UAV body z difference RMS/P95/max=`0.238169/0.239928/0.239999 m`，orientation RMS仅=`0.000155 rad`；相同 camera extrinsic 后 camera-origin z difference仍=`0.238168 m RMS`。native pose relative-z 对 PnP误差=`0.245740 m RMS`，legacy project body pose后仅=`0.006296 m RMS`，UAV-origin material attribution PASS；Board-plane contribution仅=`0.001978 m RMS`、material FAIL。因此当前 absolute physical oracle 的 pose-origin语义错误已定位到 native GT odometry pose-origin 与项目 body/base_link contract不一致；native GT velocity/twist资格化本身不因此失效。targeted regression=`5/5 + 5/5 + 9/9 PASS`；fresh workspace=`562 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved held-out未访问、production/下降权限未改。完整证据见 [`DECK_CAMERA_RELATIVE_Z_ORIGIN_CONTRACT_AUDIT.md`](../results/DECK_CAMERA_RELATIVE_Z_ORIGIN_CONTRACT_AUDIT.md)。
- Offline GT pose-origin alignment + oracle re-qualification 随后按 plan `757876d` 只读同一 qualified `combined_s1`，冻结 `OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ABSOLUTE_ORACLE_SUPPORTED_DOWNSTREAM_REQUALIFICATION_LIMITED`。固定 model-derived `r_OB^B=[0,0,-0.24] m` 后，aligned-native vs legacy body pose norm RMS=`0.000186 m`、z RMS=`6.74e-6 m`、orientation RMS=`0.000155 rad`、coverage=`100%`，alignment contract PASS；aligned absolute detector projection=`0.78862/1.16248/0.79309 px RMS/P95/worst` 且 runtime-PnP positive control=`0.39350/0.59070/0.40223 px`，aligned-vs-PnP translation norm RMS=`0.00955 m`，故 corrected absolute physical pose oracle已重新资格化。与此同时 predecessor F0/R0 exact replay后，aligned frame-pair F0/R0 在 982/982 coverage、zero failure、lag=`0` 下分别退化到 `0.12921/0.20528/0.14736` 与 `0.12946/0.20528/0.14758 m/s RMSE/P95/worst`，均未通过冻结 `0.10/0.20/0.12 m/s` gate。因此 native pose-origin绝对语义问题已解决，但 corrected pose geometry 与 camera-twist/velocity reference-point consistency 仍未闭合；native GT velocity/twist资格化结论保持独立，不得把 unaligned pose继续当绝对物理真值。targeted regression=`5/5 + 5/5 + 5/5 + 5/5 PASS`；fresh workspace=`563 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved held-out未访问、production/下降权限未改。完整证据见 [`OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ORACLE_REQUALIFICATION.md`](../results/OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ORACLE_REQUALIFICATION.md)。
- Corrected pose-origin × camera-twist reference-point consistency diagnosis 随后按 plan `3a40acc` 只读同一 qualified `combined_s1`，冻结 `CORRECTED_POSE_TWIST_REFERENCE_POINT_MISMATCH_DOMINANT_AND_REPAIRED_OFFLINE_ORACLE`。native pose FD vs decoded native linear velocity RMSE/P95=`0.02848/0.05103 m/s`，确认 native linear twist对应 model origin `O`；aligned body FD错误沿用 `v_O` 时=`0.09942/0.17883 m/s`，补固定 `R(ω×r_OB)` 后降到 `0.02043/0.03762 m/s`，aligned camera corrected=`0.02497/0.04554 m/s`，Q0 physical/material gates全 PASS。body-origin cross-term RMS/P95=`0.09600/0.17233 m/s`；O->B->C 与 direct O->C camera velocity max mismatch=`4.45e-16 m/s`，solved B0/C0 candidate max mismatch=`4.48e-16 m/s`。982/982 coverage、zero branch failure、lag=`0` 下，aligned F0/R0 从 U0 `0.12921/0.20528/0.14736` 与 `0.12946/0.20528/0.14758` 恢复到 corrected `0.05945/0.10558/0.06822` 与 `0.05943/0.10518/0.06816 m/s RMSE/P95/worst`，全部 frozen quality/material gates PASS。因此 authoritative offline oracle必须同时使用 corrected pose O->B 与 corrected point velocity O->B->C；旧 unaligned F0/R0仅保留历史解释。targeted regression=`5/5 + 5/5 + 4/4 + 5/5 PASS`；fresh workspace=`564 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved held-out未访问、production/下降权限未改。完整证据见 [`CORRECTED_POSE_CAMERA_TWIST_REFERENCE_POINT_CONSISTENCY.md`](../results/CORRECTED_POSE_CAMERA_TWIST_REFERENCE_POINT_CONSISTENCY.md)。
- Corrected physical-flow measured differential re-baseline 随后按 plan `6b59656` 冻结 `CORRECTED_PHYSICAL_FLOW_KLT_MEASUREMENT_NOT_DOMINANT`。corrected P0/R0、aligned detector与 runtime B0 provenance均 replay；KLT-minus-corrected-physical differential=`0.11009/0.23559 px RMS/P95`，detector=`0.28115/0.49267 px`。P0=`0.05945/0.10558/0.06822 m/s`，M0 measured KLT+corrected camera twist=`0.06111/0.10432/0.06839 m/s`，只增加`0.00166 m/s` RMSE，frozen visual material gate FAIL；D0 detector=`0.06732/0.11460/0.07243 m/s`也更差。runtime B0=`0.10572/0.20998/0.12400 m/s, lag=-0.05 s`，RD0=`0.10927/0.21327/0.12994 m/s`且不满足 absolute gate。因此旧 measured-KLT-dominant结论已被 corrected oracle推翻，当前主要差距转为 runtime camera twist/ego-motion 与 corrected physical camera twist之间的约`0.0446 m/s` RMSE gap；detector replacement关闭。reserved held-out未访问、production/下降权限未改。完整证据见 [`CORRECTED_PHYSICAL_FLOW_MEASURED_DIFFERENTIAL_REBASELINE.md`](../results/CORRECTED_PHYSICAL_FLOW_MEASURED_DIFFERENTIAL_REBASELINE.md)。
- Corrected-oracle runtime camera-twist decomposition 随后按 plan `398d87b` 冻结 `CORRECTED_CAMERA_TWIST_LINEAR_DOMINANT`。固定 measured KLT + runtime PnP geometry 后，B0=`0.10572/0.20998/0.12400 m/s`；L0 corrected linear-only=`0.06316/0.13490/0.07019 m/s` 且 absolute/material PASS，A0 angular-only=`0.10447/0.17433/0.12237`、R0 rotation-only=`0.10445/0.20786/0.12117 m/s`均不 material；LA0/LR0的通过来自已 dominant 的 linear 子通道，AR0 FAIL，C0 full corrected=`0.06111/0.10432/0.06839 m/s`。direct runtime-vs-corrected camera linear horizontal error RMS/P95=`0.08300/0.12899 m/s`，明显大于 angular `0.01158/0.02272 rad/s`与 rotation `0.01902/0.03360 rad`。因此剩余 blocker明确为 runtime current camera linear-velocity source。reserved held-out未访问、production/下降权限未改。完整证据见 [`CORRECTED_ORACLE_RUNTIME_CAMERA_TWIST_DECOMPOSITION.md`](../results/CORRECTED_ORACLE_RUNTIME_CAMERA_TWIST_DECOMPOSITION.md)。
- Corrected-oracle runtime camera linear-velocity source re-qualification 随后按 plan `130a349` 冻结 `CORRECTED_CAMERA_LINEAR_RECORDED_RUNTIME_SOURCES_LIMITED`。VO0/VLP0 corrected source RMSE/P95分别=`0.08300/0.12899` 与 `0.08319/0.12713 m/s`，coverage=`100%`、future-use=`0`，两者都仅因 source RMSE > `0.08 m/s` gate而 FAIL；measured-KLT deck branch VO0=`0.10572/0.20998/0.12400 m/s, lag=-0.05 s`、VLP0=`0.10598/0.20998/0.12365 m/s`，同样 FAIL，且 VLP无 material improvement。L0 corrected physical linear positive control继续强 PASS=`0.06316/0.13490/0.07019 m/s, lag=0`。因此不能通过简单 VO→VLP source switch解锁 held-out，下一步必须设计最小 runtime-only causal camera linear-velocity estimator。reserved held-out未访问、production/下降权限未改。完整证据见 [`CORRECTED_ORACLE_RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_REQUALIFICATION.md`](../results/CORRECTED_ORACLE_RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_REQUALIFICATION.md)。
- Tracked Board optical-flow deck-velocity offline evaluator 随后按 plan `0cb75f4` 实现并在 frozen `combined_s1` design 上正式冻结 `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。runtime-only candidate=`983/984=99.8984%`，future image/odometry usage=`0/0`，KLT/plane/rank/condition/solve failure=`0/0/0/0/0`；FB error P95/max=`0.00803/0.02026 px`、scaled condition P95/max=`3.779/12.927`、source age P95=`18 ms`、exact previous-pixel residual P95=`0.22319 px`。但 GT 后置 scoring 的 horizontal velocity RMSE/P95=`0.172329/0.299951 m/s`、best lag=`+0.10 s`、worst 5-block RMSE=`0.185425 m/s`，因此 accuracy/timing/stability gate FAIL。首个 scoring invocation 仅暴露 percentile API probability-scale bug（`95.0` 应为 `0.95`），已用 regression 锁定并更正，未改变任何 candidate/gate。design FAIL 后 held-out 未访问；production source、DeckMotion、Landing Window、SITL 与下降/contact均未修改。targeted regression=`12/12 PASS`；同步后的 fresh 全工作区回归=`542 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_QUALIFICATION.md`](../results/TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_QUALIFICATION.md)。

固定正倾角的成功不能外推到负倾角、动态 `rollpitch` 或 `combined`。

因果 VehicleOdometry 线速度外推已按 plan `2b4b1f2` 完成并冻结 `CAUSAL_VEHICLE_ODOMETRY_LINEAR_EXTRAPOLATOR_NOT_SUPPORTED`。固定 E3/E5/E9 均为 100% coverage、future-use=0，但 corrected camera source RMSE 为 `0.08360/0.08375/0.08423 m/s`，均高于 H0 `0.08300 m/s` 及 `0.08 m/s` 门。甲板速度 P95 虽降至约 `0.199 m/s`、best lag恢复为 0，RMSE和worst-block仍超过 `0.10/0.12 m/s`；selected candidate为空。仅使用已冻结 combined design Bag，未访问 rigid held-out、未修改 production。补齐非法角速度拒绝与独立 N 样本历史选择后，完整评分 JSON 与原评分逐字段一致；全新 build/install 隔离构建和全仓测试为 `568 tests, 0 errors, 0 failures, 0 skipped`。完整证据见 [外推资格化结果](../results/CAUSAL_VEHICLE_ODOMETRY_LINEAR_VELOCITY_EXTRAPOLATOR_QUALIFICATION.md)。

因果相机线速度平滑/融合资格化已按计划 `34cd261` 完成：M3/M5/M9/F0 coverage均100%，source RMSE分别为 `0.08317/0.08505/0.09359/0.08294 m/s`，均未通过 `0.08 m/s` 门；VO/VLP误差相关约 `0.991/0.993`。冻结 `CAUSAL_CAMERA_LINEAR_SMOOTHING_FUSION_NOT_SUPPORTED`，四个候选下游按规则未运行，未访问rigid held-out、未修改production。H0/L0与corrected reference-point replay通过；全新隔离构建及全仓测试 `569 tests, 0 errors, 0 failures, 0 skipped`。见 [资格化结果](../results/CAUSAL_CAMERA_LINEAR_VELOCITY_SMOOTHING_FUSION_QUALIFICATION.md)。

瞬时视觉相对速度R0已按plan `5a5f9f9` 通过固定combined design资格化：982/982 origins，relative RMSE/P95/worst-block=`0.06397/0.13773/0.07118 m/s`、best lag=0，candidate failure/future-use=0。R0直接使用measured-KLT瞬时相对twist及相机杆臂，不输入绝对VO/VLP线速度；R0与B0减同源body velocity的消去误差max=`4.48e-16 m/s`，B0/L0及corrected reference-point回放PASS。冻结 `INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_DESIGN_SUPPORTED`；尚未held-out或production，不能外推成readiness或下降能力。image-receipt端到端延迟因时钟未对齐明确NOT_MEASURED；同数据诊断修正复核后所有精度不变。隔离构建及全仓测试570项通过。见 [结果](../results/INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_QUALIFICATION.md)。

瞬时视觉relative evaluator新增显式default-off `--held-out`入口，要求rigid_body_motion seed1、clean marine manifest及raw/native-GT采集门通过后才评分；上游retention>=99%、accepted origins>=500，保留原relative精度门。R0恢复函数与design提交逐字一致，既有design JSON分类回归通过，新增manifest/支持率/早停检查。该变化仅用于离线独立数据资格化，不新增production订阅或控制输出。

瞬时视觉relative source完成一次prospective rigid-body held-out：clean generation/evaluation commit `23325f5`，marine rigid_body_motion seed1、7 m安全高度、30 s追踪记录。原始传感器/native-GT及episode Safety/Planar/false-open均PASS，descent/contact/NAV_LAND/Disarm全0。994/994 origins及upstream retention=100%，R0 relative RMSE/P95/worst-block=`0.06894/0.14736/0.07980 m/s`、best lag=0、failure/future-use=0；corrected reference-point及逐origin消去通过。冻结 `INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_SUPPORTED`。该结果未接管控制，online window仍0 open；端到端延迟NOT_MEASURED。隔离构建与全仓570 tests通过。见 [独立资格化](../results/INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_QUALIFICATION.md)。

瞬时视觉relative twist的ROS-free C++核心随后按plan `ffcbf12` 完成：复用OpenCV SVD，在detector求零gyro相机旋转系twist，再用原角速度/杆臂恢复R0。固定design982与prospective rigid994个origin全部有效；C++对Python水平差异max分别`8.53e-15/1.06e-14 m/s`，relative精度及best lag=0均保持，冻结 `VISUAL_RELATIVE_TWIST_CPP_STAGING_PARITY_PASS`。隔离三包构建与575 tests通过。没有改动PnP/KLT前端、ROS回调、MPC或安全门；端到端时序与在线source覆盖仍未验证。见 [C++等价性结果](../results/VISUAL_RELATIVE_TWIST_CPP_STAGING_PARITY.md)。

## 13. Runtime Control Ownership Contract

2026-09-18 已在主目录验证 ROS-free `RuntimeControlOwnershipStateMachine`，它是唯一 ownership 状态真源，仅产生离线状态、意图和资格结果，不携带可发布命令。结论为 **OFFLINE_RUNTIME_CONTRACT_PASS**，同时 **RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED**。该模块未接入 production 节点，不发送 PX4 rate/thrust command，不切换 PX4 mode，不实现 NMPC。

已冻结的状态契约：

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

接口约束：

- ownership/requested/observed/local request-result 类型独立；本地 ACCEPTED 不是 PX4 body-rate ACK。反馈解码依据本机固定 VehicleStatus v4 / VehicleControlMode v0，OFFBOARD 本身不能证明 body-rate 激活。
- handover 确认需要请求后严格新鲜的 status/control 双快照；确认后仍无 terminal eligibility，首命令必须通过完整守卫才能 active。
- 旧 normalized thrust/FRD rate 与独立同语义 attitude reference 成对冻结；数值、四元数 q/-q、跳变、时间间隔、epoch/事件顺序和各来源年龄分别验证。全部阈值来自显式 synthetic fixture，不是飞行资格化值。
- evaluate 在没有新命令时检查 deadline/source/command/state/feedback/owner；任何状态的过期 observed 缓存都退为 UNKNOWN。安全故障撤销资格、锁存 ABORT；普通非法事件按契约同态拒绝并留原因，不能概括为每次失败都切 ABORT。
- 独立恢复意图不依赖 terminal solver，POSITION feedback 只置 recovery_confirmed，随后显式确认才返回 APPROACH；EXIT 仅本地关闭，不证明飞行器已恢复。

新隔离目录 `build/runtime_contract_20260918_resume1454/`：继承的 66 case 重跑通过；新增 4 case 先复现失败，再修复；最终 70 case 在普通和 ASan/UBSan 构建通过。包级离线回归为 434 GTest case / 27 CTest target；colcon 原始汇总 461 tests，0 errors/failures/skipped，不能把 461 当作 GTest case 数。Python 实验测试和实时链路均未运行。

[契约与构建入口](RUNTIME_CONTROL_OWNERSHIP_CONTRACT.md)及[本轮验证报告](../results/RUNTIME_CONTROL_OWNERSHIP_VALIDATION.md)记录版本、来源与证据。真实唯一 owner、旧下游输出与 reference 来源、timestamp transport、请求后的真实模式反馈、切换空窗及独立 position recovery 均未验证；本轮不解锁 Q1、终端接管或动态下降/contact。当前 `TrajectorySetpoint` baseline 控制链保持不变。

## 14. Terminal NMPC Offline Implementation Readiness

2026-09-22，A 路线 nominal/offline 准入已冻结为 **`OFFLINE_NMPC_IMPLEMENTATION_READY`**。主 checkout 已登记并验证 ROS-free `ContactRelativeState` 与 `TerminalNominalModel`：状态固定为 10D COM `[p_G^N,v_G^N,q_NB]`，输入为物理 thrust + body-FRD rate，采用 Hamilton quaternion、NED gravity `+z`、FRD thrust `-z`、classical RK4 (`dt=0.05 s`, `N=20`)；G↔B 转换显式保留 `omega × r_BG`，contact/support-point 与单等效接触 impact/capture surrogate 均与冻结问题定义闭合。

同一冻结数学已由 CasADi 3.6.7 生成 C：`w∈R70 -> y∈R186` 及 dense `186×70` Jacobian，并由独立 C++ generated-model test 与 nominal reference 比较、以 central finite difference 验证导数。真实 acados v0.4.0 commit `43354449192aa51557abda37d1bc17d907077354` 已完成 `DISCRETE + SQP + GAUSS_NEWTON + PARTIAL_CONDENSING_HPIPM + MERIT_BACKTRACKING` codegen/build 和 C++ solver smoke；cold/warm/repeated/perturbed solve、nonfinite pre-solver rejection 与 deliberately contradictory terminal constraints 均已覆盖。smoke solve time 只证明工具链可运行，不构成 production realtime qualification。

当前参数证据仍为 **`SYNTHETIC_DEVELOPMENT`**，真实组合机继续保持 `COMPOSITE_VEHICLE_DYNAMICS_NOT_QUALIFIED`。A PASS 不推导 B/C PASS，以下状态保持不变：

```text
RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED
TERMINAL_PX4_INTERFACE_NOT_QUALIFIED
DYNAMIC_DESCENT_CONTACT_NOT_AUTHORIZED
U_terminal^qual = EMPTY
```

以上是 2026-09-22 的数学/工具链实现准入，不等于完整 landing solver 已通过闭环验收。详细历史准入证据见 [TERMINAL_NMPC_IMPLEMENTATION_READINESS](../results/TERMINAL_NMPC_IMPLEMENTATION_READINESS.md)；当前未完成任务只在 [NEXT_DEVELOPMENT_PLAN](../plans/NEXT_DEVELOPMENT_PLAN.md#10-当前授权下一任务) 维护。

### 14.1 Terminal NMPC synthetic closed loop：2026-10-11 实测状态

该冻结N20轮单一配置为 **`TERMINAL_NMPC_CURVATURE_GUARD_NUMERIC_QUALIFIED`**：EXACT/cond_ric0/标准PROJECT backing/tol1e-8，加统一的每SQP可行方向曲率guard，已同时通过原ROLLPITCH、冻结HEAVE、六场景、消融和history门。guard ON全部16/16 CTest通过（14/14 landing门，另legacy/scalar）；默认GN配置和guard默认OFF保持，默认构建仍不能宣称完整闭环合格。

本轮42/42 GTest、48/48 Python；新安全包级487/487 GTest、29/29 CTest，独立ownership70/70。独立NumPy核验331条事件记录通过，包含两次24-case数学fixture、零solve样本和35个记录的实际solve中的282次callback，不能把callback当QP次数或把重复fixture当独立实验。

该轮结束时为 **`TERMINAL_NMPC_FULL_DURATION_CLOSED_LOOP_NOT_VERIFIED`**：五个可行reference只运行3周期/.15s，消融2周期/.10s；实际gap仍约.023–.024m，尚未实际触地。下一任务是固定绝对终端时刻的完整离线演练与独立连续plant评价。证据根为`build/terminal_nmpc_curvature_guard_qualification_20261011/`。真实PX4、校准预测、接触/反弹和完整baseline对照仍未验收，既有禁令和`U_terminal^qual=EMPTY`保持；未stage/commit/push。

每个capsule保留native PROJECT opts/memory并独立安装/恢复callback，无全局map/TLS。每次callback读取当次原H+LM/A/B，固定delta-z0构造80维TᵀHT；lambda_min>rho时不写QP，其余分支调用native PROJECT并核验修改后曲率。rho=64*eps*80*max(1,||TᵀHT||inf)是预注册数值不确定性预算，不能宣称严格总误差界。异常不穿越C栈，即使真实backend raw0也语义拒绝、清history、无candidate；外部诊断异常也按同合同退出。

同库guard OFF对照为30/32 GTest、48/48 Python、11/13 landing CTest；原ROLL prefix1 raw4/target未到达，完整CTest exit8。guard ON为42/42、48/48、14/14，完整16/16 exit0，不能使用对照失败替代或拼接ON结果。已验证的初始39路径绑定、生成数学、Hessian和cond0不重写；旧condensing三臂结果见[历史报告E节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)。

35个记录的实际solve完整请求mean=19.406ms、P95=27.193ms、P99=29.440ms、max=30.356ms，含guard和candidate validation；只满足原1s离线开发门，不构成50ms最坏执行时间或生产实时资格。缓存Hessian明确是post-regularization+LM，原H只在callback before/独立zero evaluation中核验。冲击代理由实际推进状态计算，仍不是实测碰撞/反弹。

完整命令、配置、exit、PID、SHA和保护索引见[报告F节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)、[指南§11](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)和[NEXT §10](../plans/NEXT_DEVELOPMENT_PLAN.md#10-当前授权下一任务)。A的数值资格不推导B/C准入；真实执行模型/ownership/interface、uncertainty校准及动态下降限制保持。

### 14.2 固定终端时刻完整名义precontact闭环：2026-10-11

当前离线状态为 **`TERMINAL_NMPC_FIXED_T_PRECONTACT_CLOSED_LOOP_QUALIFIED`**：固定绝对终端时刻、N20→1的五个原可行场景均完成20次控制和完整1秒，独立连续plant的实际path39、terminal42、raw gap与数值区间包络通过。沿用EXACT/cond_ric0/PROJECT backing/tol1e-8及统一曲率guard；默认GN、guard默认OFF和BL0/BL1/BL2冻结基线保持。

本轮原42/42与新增22/22 GTest、48/48原Python门通过；22个不同CTest包装在原回归/plant/完整场景三个阶段全部通过，其中新增22包含21例主阶段与3call模式/T失效补充门1例。安全包级487/487 GTest、29/29 CTest，独立ownership70/70、1/1通过。allN零solve数学162/162、故障1029/1029；177条实际backend记录的2100有效曲率事件通过独立NumPy复核，7个注入失败事件单列。

完整四消融实际3/4到达precontact包络；A-CP在0.25秒raw2/NOT_CONVERGED，无失败命令或plant推进。所有完整场景请求含失败的max=270.373ms，只满足1秒离线开发门。当前证据根为`build/terminal_nmpc_full_duration_20261011/`；真实触地/碰撞/反弹、预测校准与窗口任务链、真实PX4和完整冻结baseline对照仍未完成，下一任务为独立接触可行窗口与四态离线模块。`U_terminal^qual=EMPTY`及既有运行禁令保持，未stage/commit/push。

新request可选固定绝对T；原21输入节点全部验证，仅有效前N+1进入问题。每次N变化另建capsule/guard，cond_N=min(N,5)、每步仍.05；固定T的warm精确移位旧u[k+1]并从实际x0 reroll，dual不跨新capsule。模式/T变化无需显式reset即cold；N20原binary/JSON完整身份门保留，fixed模式拒绝旧binary编码以免丢字段。

独立C++连续plant采用.005反馈小步，.0025 replay及long-double解析ZOH作对照，完整场景共有1825实际samples/1650interval。独立Python不导入repo代码，重算deck/contact/path39/terminal42/区间界与两种积分参考；最大geometry/margin差3.5527e-15、interval差2.2204e-16。实际五场景末端最小support gap=2.718–4.163mm，最小数值区间界≥2.656mm；只有PRECONTACT_ENVELOPE_REACHED，仍未碰撞。区间包络明确未有形式化roundoff证明，不是校准安全概率。

完整场景167requests（含证书和失败）、166backend、165commands；whole-request mean/P95/P99/max=14.406/69.537/227.756/270.373ms，backend单列。A-CP只保留.25秒actual prefix，actual_terminal=null；不能以消融wrapper通过说四消融都成功。相关命令、源码/链接SHA、XML、失败和保护索引见[报告G节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)与[指南§12](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。

## 14.3 接触不确定集合点检查的已验证实现

2026-10-11，`CONTACT_UNCERTAINTY_POINTWISE_IMPLEMENTATION_VERIFIED`。新增ROS-free ContactUncertaintyTightening，通用NED位置/速度、SO(3)姿态、本体系角速度球与显式时间/运动界收紧原path39/terminal42，覆盖四足、杆臂/材料速度、控制历史slew、有效质量及冲击代理。物理参数仍SYNTHETIC_DEVELOPMENT，真实来源/联合覆盖/执行残差未获资格；函数不返回控制，不产生COMMIT。mean单位范数追加64epsilon门，原solver门未改；负或未数值分辨margin拒绝，下界不裁剪。

新12/12 GTest、独立200+20组mean/11,000扰动/1,440单调/200零集合通过，最大公式差1.4211e-13；新隔离3/3 CTest与包级499/499 GTest、30/30 CTest通过（package含相同12例，不叠加）。只读旧完整时段1,935候选节点/1,825actual点，共11,280集合行；三条原不可行envelope INVALID保留，其余逐项最大差7.55e-15。五个原可行场景actual点零/小集合通过，大集合全部拒绝。A-CP原.25s失败保留；A-PRED原物理成功仍保留，但零/小集合的新数值分辨门拒绝精确控制边界，不能冒称全消融robust成功。

该结果是点集合实现与只读集成，未证明连续robust路径、窗口、实际触地或安全概率。新solve/command/plant advance均0；原名义fixed-T全1秒与solver数值事实仍见§14.2。新RUN=`build/contact_uncertainty_tightening_20261011`，真实命令/失败/保护详见[报告](../results/CONTACT_UNCERTAINTY_TIGHTENING_VALIDATION.md)、[理论](CONTACT_UNCERTAINTY_TIGHTENING.md)和[指南§13](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。下一步为trusted-source/连续tube/可达性与validated witness/四态任务离线链；校准H=0、PX4/接触和既有禁令保持。

## 14.4 接触预测输入守门与区间时间传播的已验证实现

2026-10-11，`CONTACT_PREDICTION_INPUT_AND_TIME_TUBE_VERIFIED`。新增ROS-free ContactPredictionGuard复用DeckMotionPredictionPoint和已验point tightening；位置显式local NED或预测t0冻结body-origin B，后者仅加p_B及其位置半径，deck自身NED velocity不加UAV velocity。NED omega转各自deck坐标球时加入`2sin(theta/2)||omega_N||`；不使用旧heuristic trusted作为资格。完整packet校验四required渠道、全部suffix、mean/bounds/envelope、source traceability、age/时序/clock/epoch/sequence；深复制缓存，reset递增generation，source/witness必须同generation/sequence。失败无输入payload及NaN margins；clock异常latch到显式reset，不能沿用旧预测。

请求整个[a,b]连同clock/contact-time残差须位于每个H和实际points coverage内，拒绝stale和H=0，不用正容差扩大H。实际时间差连同匹配预算内的anchor差额完整传入旧core，deck placeholder被替换。Accepted只表示显式offline known-synthetic输入及数学合法，负/未分辨margin仍拒绝；所有runtime与empirical marginal资格均拒绝，runtime_qualified=false，真实joint/execution scope=EMPTY。没有production adapter/控制发布，真实时钟映射/PX4未验证。

25/25新GTest（含162组purpose/channel组合）、原tightening12/12；独立240mean/7,200联合扰动/720单调/18拒绝参考通过，mapping最大差0、point公式差6.8212e-13。隔离4/4 CTest、包级524/524 GTest与31/31 CTest通过（colcon555=524+31，重复用例不累加）。只读旧六场景/四消融含1,935候选与1,825actual点、2个null/证书记录，共11,280集合行：66个candidate endpoint严格超H、原25m/s deck超过5m/s envelope的1点均无payload，剩余11,079行逐项独立复核最大差7.5495e-15。超H余差2.2760e-14或4.5519e-14s保持拒绝，未扩大H或改旧输入。

五原可行场景及A-FULL/A-ATT actual零/小集合点门通过、大集合拒绝；candidate各8点超H，不能据此宣称完整窗口通过。A-CP保留原.25s/raw2失败，actual prefix不是terminal；A-PRED原名义成功保留，新余量门仍拒绝边界。单个envelope/actual采样点并非整段连续robust证明；packet历史时间资格由新显式synthetic构造，未验证production校准/延迟。新增solve/command/plant advance=0，未重跑旧acados，旧资格由七RUN/hash保护保持。新RUN=`build/contact_prediction_contract_20261011`，理论/构建/首次失败/真实日志见[报告](../results/CONTACT_PREDICTION_CONTRACT_VALIDATION.md)、[理论](CONTACT_PREDICTION_CONTRACT.md)与[指南§14](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。下一步是连续coverage、必要可达性与same-T validated witness、四态完整任务及冻结baseline公平对照；校准H=0/PX4/接触及既有禁令保持。

## 14.5 连续接触前路径覆盖的已验证数值实现

2026-10-11，`CONTACT_APPROACH_NUMERICAL_COVERAGE_VERIFIED`。新增ROS-free ContactApproachCoverage，消费已验guard的完整同source ZOH plan，严格≤256 cells/每cell≤0.05s，绑定entry/previous、hold序列/两侧控制、state/source连续性及最后hold内的terminal anchor/球/完整接触时域。RK4均值端点沿原1e-10对照门；每足geometry用端点集合减M*h²/(8scale)，SO3用最近端点Lipschitz，完整terminal由guard实际传播。新h/M正项outward及下界downward，固定数值分辨门不改。输出valid与path/terminal feasible分离；失败NaN/无partial，runtime/formal两资格均false，不返回控制或COMMIT。适用显式known-synthetic共同phase/ZOH schedule，不覆盖任意clock drift/真实PX4执行。

23/23新GTest、原guard25/25/point12/12；独立160计划/9,600内部joint样本/1,008单调/10拒绝，通过3,504新scalar Decimal严格h/M包络。最终隔离5/5 CTest；包级547/547 GTest、32/32 CTest（raw579=547+32，同例不累加）。开发/历史公式最大差3.5527e-14/5.4401e-15；90位Decimal检查仅新scalar算术，旧SO3/Eigen/libm/ODE无总roundoff证明，不能声明formal安全或校准概率。

只读原六场景/四消融495组candidate+27 actual计划，共522；51可合法评价、471因原absolute-double cell=0.05000000000006821s超严格0.05s拒绝，无payload，源时间未改。剩余24组N1候选path全部不可行，无联合正余量前瞻witness；原66个严格H拒绝保持。actual有1,650个原记录正时长cells×三集合，新显式whole-origin synthetic packet只扩大wire映射/数值输入球，不是live预测资格。五原可行场景及A-FULL/A-ATT完整1秒actual零/小集合path与terminal通过、大集合拒绝；A-CP原.25s/raw2失败前缀terminal不通过，A-PRED原名义成功保留但新path数值余量拒绝，INFEASIBLE仍零command证书。全部4,974个历史cell通过独立formula/Decimal核验；actual只读包络不是prospective witness或新闭环。

新solve/command/plant advance均0，没有重跑旧acados；八个旧RUN及默认配置/冻结基线/全部范围外dirty和index不变。新RUN=`build/contact_approach_coverage_20261011`，前置合同、首次PASS归档、精确日志/退出码/SHA、保护和资格见[报告](../results/CONTACT_APPROACH_COVERAGE_VALIDATION.md)、[理论](CONTACT_APPROACH_COVERAGE.md)与[指南§15](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。下一步为前瞻候选细分/一致时间、必要reachability与same-T/source正余量witness，再到四态完整离线链/冻结baseline评价；runtime joint/execution仍EMPTY、真实H=0，PX4/正式采集/接触禁令保持，最终GOAL未完成。

## 14.6 前瞻候选控制rollout与联合球传播的数值证据

2026-10-11，`CONTACT_CANDIDATE_ROLLOUT_NUMERICAL_WITNESSES_VERIFIED`。新增ROS-free ContactCandidateRollout从当前COM state连续RK4积分held controls，SO3/body-rate/推力误差产生区间加速度误差并累计p/v球，不在coarse节点reset/缩球。actual previous/其球及切换两侧完整绑定；显式dense forecast网格≤256points、cell≤0.01s、≤20holds，覆盖原guard/连续/terminal全部门才暴露plan。负余量保留、失败无partial；无solver/history/command/plant或COMMIT，runtime/formal资格均false。适用known-synthetic ideal held-control/共同phase模型，数值eta1e-10/步不是formal ODE证明。

18/18新GTest、原coverage23/guard25/point12回归、最终隔离6/6 CTest、包级565/565 GTest及33/33 CTest（raw598，同例不重复累加）。独立100开发请求含20完整1s、9,920 joint端点draw、300单调/8拒绝；Decimal严格半径/h/M与解析ZOH5,140开发steps/53,100历史steps通过。新历史解析p/v/theta最大差6.7630e-14/1.9080e-14/9.4403e-17，全部在已提供数值球内；旧point/libm/global ODE资格仍无formal证明，不声称概率。

只读345历史源文件：165原成功candidate controls×三球产生495个新前瞻rollout，全部合法计算；原两个null/证书无rollout，原471严格cell与66严格H拒绝保留。新source协议保持原wire切换时刻/u/x0/physical/previous，十等分future forecast在wire时间独立解析生成、tau=wire-origin、H1/原epoch/request_sequence，fresh guard每row G1，未使用actual未来state。原initial/dynamics/history沿1e-8独立核对，新与原coarse mean最大差6.4285e-10实际记录；原request/z/source不修改，旧拒绝不改写PASS。

五原可行场景及A-FULL/A-ATT各20个request的新完整后缀零/小球path+terminal正余量通过，大球全部拒绝；A-CP五个原成功candidate全部不获新full-contact资格，原request5 .25s/raw2/null失败不变。A-PRED新零/小球只有11/8个后缀通过，原actual名义成功保留；INFEASIBLE仍零command证书。151/148/0为重复/条件记录，不能当独立着陆成功率或四态任务成功率。新solve/command/plant advance=0、未新闭环；原NMPC实际资格见§14.2，真实触地/反弹/稳定性未证。

新RUN=`build/contact_candidate_rollout_20261011`；前置合同、首次注册失败/首次PASS、强化原动态/history与source关联后最终复现、真实日志/退出码/SHA、九个旧RUN/index/范围外dirty保护见[报告](../results/CONTACT_CANDIDATE_ROLLOUT_VALIDATION.md)、[理论](CONTACT_CANDIDATE_ROLLOUT.md)与[指南§16](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。本节rollout不单独证明same-result/T/source/generation绑定；该实例绑定和必要reachability的后续实现见§14.7，window/four-state/full新offline链/冻结baseline公平对照仍未完成，runtime joint/execution=EMPTY、真实H=0，PX4/接触/正式采集禁令保持。

### 14.7 同请求终端候选绑定与必要可达性（2026-10-11）

当前 **CONTACT_TERMINAL_REQUEST_BOUND_WITNESSES_VERIFIED**，仅known-synthetic ideal-rate offline。新增单线程ContactTerminalCandidate独占solver/guard，deep-copy同request/packet，原实际VALIDATED/raw0、同N/fixedT、重验原candidate及完整rollout path39/terminal42正余量后才保存私有witness；外部result无晋升接口，失败clear history/witness，公开diagnostics无candidate。coarse source严格同值/同绝对时间，source sequence与request sequence分离，完整不可变packet可复用不同请求/T；同seq payload变更/回退拒绝。view精确绑定全部当前state/previous/误差球/physics/whole界/phase/time/request/source/generation/T；任何物理now推进即撤销，不证明延迟采用/PX4唯一控制权。

必要筛选以原30N box/0.01m gap上界和支持点杆臂推导capture可达球，严格分离才排除，不能单独COMMIT。23/23新GTest（22主入口+1相邻history补充）、6/6 standalone主门及最终独立参考补充，独立400 Decimal/8,000解析draw/1,600单调通过；原NMPC22门（固定ROLL/冻结HEAVE/warm-cold-reset/六场景/消融/完整名义precontact）及安全包565/33回归通过。五scene small完整1s正witness、同source T1/.95双请求通过；原保守ROLL两拒绝、COMBINED large球coverage拒绝、short实际失败/infeasible无backend保留。首次三失败及view变化五反例先复现再修复，原失败输入不改成PASS。

13保存evaluate mean/P95/max 17.140/25.518/26.807ms，包括12实际solve；仅1s离线门，非50ms/WCET。binder command/plant=0；旧名义回归actual不代表新窗口任务。无真实joint/执行/时域资格，H0、runtime/formal=false，禁令不变。见[报告](../results/CONTACT_TERMINAL_CANDIDATE_VALIDATION.md)、[理论](CONTACT_TERMINAL_CANDIDATE.md)与[指南§17](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，新RUN build/contact_terminal_binding_20261011。


### 14.8 有限接触机会、四态任务与完整离线precontact（2026-10-11）

当前 **CONTACT_WINDOW_TASK_OFFLINE_PRECONTACT_VERIFIED**，仅明确known-synthetic/冻结计算物理clock/ideal-rate。ContactWindowTask复用§14.7独占binder实际顺序搜索最多20个精确T，首个正witness停止、不同tick同T迟滞、COMMIT锁T/N递减重求解；无窗口有限WAIT，硬失效清history/无命令→RECOVER，独立恢复意图/反馈/显式ack，manual/clock/mission锁存ABORT。规划与owner资格分开，真实u0及独立reference经原首/后续连续性门；固定owner对象，更换撤销两者，新task接用已有active拒绝。这是串行对象软件契约，不证明实际publisher/PX4唯一权或命令采用。

新22/22 GTest、10/10 standalone（193 GTest及2 Python）、原NMPC22门/65 GTest含legacy1、预检6门与固定ROLL/冻结HEAVE原输入replay、AGENTS symlink/compile_commands安全包565/33回归通过。原5可行场景新完整1.0s各20周期（2独立保持+18真实terminal commands），共90终端命令、10保持、1,000actual samples；原infeasible零command/plant。独立原request/result/source/控权归属/完整plant重放和实际39/42、p/v/R/omega/impact核对最大误差8.116e-12；5例实际precontact足端gap约2.950–5.783mm、采样违反0，未发生碰撞/触地/反弹/settle。恢复控制动作与多机会/错失/公平baseline和新消融尚未集成验收。

101完整API调用mean/P95/max 8.218/21.691/50.289ms；50ms错期1/101，只有原1s离线开发门通过，不称realtime/WCET。首次fixture epoch错配、owner两反例、独立JSON/固定点速度比较失败均保留并先登记修复；原输入/门及已有模块未改。13文件scope、11旧RUN/dirty/index/HEAD/baseline保护一致。runtime/formal=false、真实joint EMPTY/H0，禁令不变。见[报告](../results/CONTACT_WINDOW_TASK_VALIDATION.md)、[理论](CONTACT_WINDOW_TASK.md)、[指南§18](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，新RUN build/contact_window_task_20261011。

### 14.9 多机会、有限等待与独立恢复检查点协议（2026-10-11）

当前 **CONTACT_WINDOW_MULTI_OPPORTUNITY_OFFLINE_PROTOCOL_VERIFIED**，仅明确known-synthetic/冻结计算物理clock/ideal-rate。复用§14.8 task及全部已验依赖，只新增离线protocol/独立参考和standalone登记，算法、默认配置/库、冻结baseline未改。原五场景每完整1s/20周期，WAIT每次真实短T拒绝后绑定1001、两tick迟滞，COMMIT换候选列表仍固定T/N递减。EMPTY/候选漏列负例均0.5s预算退出，独立missed audit正witness不回注task；人工/OOD/固定T耗尽共5stop事件0命令/0推进，positive gap不宣称DONE。

新7/7 GTest、12/12完整门（200 GTest+3独立Python）、原NMPC22/22及AGENTS symlink包565/33实际通过。新协议168实际区间/1,680小步=112terminal+36独立approach+20独立恢复；1,096候选状态独立对照，最大误差8.11624e-12，原预算不变。五主场景实际terminal42正、gap2.950–5.783mm（五主场景的总范围），已模拟区间sampled path违反0；ZOH几何数值区间下界最小2.887861mm正，不是全部39维formal连续资格或真实概率。

恢复源请求/post-request POSITION/显式ack事件已真实记录。SOURCE失败停止状态从1000.22 post-feedback检查点执行独立vertical PD完整1s，实际上升88.122mm/path门通过；**1000.2→1000.22切换空窗未模拟**，恢复capture terminal42最小-10.1611保留，不能宣称完整连续任务恢复/PX4 position响应。实际landing/inside-outside contact/false-safe/rebound/settle均未测量（actual touch0）。

153次完整API mean/P95/P99/max=7.550/22.732/29.652/52.576ms，50ms miss1/153；之前通过phase56.582ms miss/首导出失败均保留，1s开发门不等于实时/WCET。10文件范围、12历史树/范围外dirty/index/HEAD保护，runtime/formal=false、真实H0/registry EMPTY及全部禁令保持。[理论](CONTACT_WINDOW_OFFLINE_PROTOCOL.md)、[报告](../results/CONTACT_WINDOW_OFFLINE_PROTOCOL_VALIDATION.md)、[构建§19](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)和RUN actual_facts/qualification_decision为证据。公平baseline、新消融、恢复切换/再规划和真实执行/contact仍未最终验收。

## 15. 安全边界

- 默认 `descent.enabled=false`、final descent disabled。
- `NAV_LAND / Automatic Disarm = 0 / 0`。
- 负固定倾角、动态姿态、combined 和 rigid_body_motion 禁止下降与接触。
- Ground Truth 不得进入控制器、窗口、估计器或状态机。
- `--environment legacy` 仍是默认路径；`--environment marine` 必须显式选择。
- Marine 只允许 GNSS rendezvous、Planar Board/near Marker 视觉捕获、安全高度跟踪和 deck-motion shadow；相对下降、最终下降和任意 terminal-contact stabilization 会在启动前拒绝。Planar Board 实现与诊断本身不构成下降授权。
- Marine 已引入固定版本的 VRX WAM-V visual，并启用 visual-only `WaveVisual` 动态 Gerstner 海面；仍没有 wave-driven vessel dynamics、JONSWAP/PM 船体响应、RAO、Buoyancy、Hydrodynamics、wind、current 或 CFD。`MotionProfile` 仍是唯一 vessel motion source，视觉海浪不能进入控制器或 Ground Truth。
- 非有限 setpoint、非法四元数、无效 PX4 frame 和过期观测必须拒绝。
- 实机自动解锁不属于默认配置；所有自动动作仅面向 SITL 并需显式授权。


### 14.10 原生PX4执行适配的离线草案与未通过参考门

2026-10-11审批通道恢复后，原13文件补丁应用到实际仓库；新增独立float32参考及其前置协议后，共14文件落点。未修改可写目录设置，仓库操作仍通过审批；未stage/commit/push。新证据为build/contact_native_execution_20261011，原/tmp证据只读。只读PX4 PositionControl/ControlMath/AttitudeControl、同源码DTO/default YAML独立host编译，standalone_repository重现原9/9与double FAIL；随后空standalone_float中9/9 GTest和新增float32参考334条通过，最大各字段绝对差2.384185791e-7，未调用native库或使用actual内部输出作为expected输入。原double门5e-5/23条rate/max2.314115334e-4保持FAIL，完整CTest2/3、exit8，整体资格仍未通过。float软件参考通过不能消除原double差异或证明完整误差域。

四段完整2s/160实际区间/1,600小步复现，independent plant max2.220446049e-16低于原1e-10。前三tracking末误差7.017/8.796/14.019mm，recovery上升114.917mm；terminal42均有负margin，landing/contact等未测量。默认参数不等于历史冻结运行参数；physical29.43/COM/ideal-rate是显式synthetic假设，旧task30不改。本轮实际仓库新目录窗口12/12（200 GTest）、NMPC22/22、预检6/6、原ROLL/HEAVE及AGENTS symlink包565/33全部通过；14文件范围外dirty/index/HEAD、13旧树32,556文件、原/tmp4,248 artifacts与PX4状态保护PASS。并行回归负载下完整API max102.090ms、6/153超过50ms，P95=47.223ms；旧52.576/56.582ms失败保留，实时/WCET未qualified。详见[报告](../results/CONTACT_NATIVE_EXECUTION_VALIDATION.md)。正式冻结baseline公平比较/消融、实际PX4采用、联合校准H、50ms/WCET、连续恢复空窗/实际触地仍未验；runtime/formal=false，真实H0，禁令不变。


### 14.11 冻结源码基线桥接与刚体参考点：完整执行参考通过，冷实例门失败

2026-10-11，FROZEN_BASELINE_SOURCE_WIRING_VERIFIED_WITH_COLD_GATE_RETAINED_FAIL，整体acceptance=false。新增test/contact_baseline_offline仅复用原Rule/Relative/PIRMPC classes及native adapter，当前YAML42字段+历史vff=.25生成source profiles，未改冻结算法/参数/默认GN/guard OFF；不是历史完整参数快照。central coordinate_transform新增p/v/a固定杆臂转换，6新用例/原coordinate18、六相关math106全部PASS。180手工原类接线周期、future position/twist边界、bad prediction回退、27 invalid/0 advance验证通过。

15段完整2s=三profile×五scene，600 native调用/6000实际小步；B点反馈正确转换自COM及左极限held omega/alpha0，不把desired q写入actual。独立point/native float/plant最大差1.110e-16/1.490e-8/2.498e-16，各原预算保持；sampled path违规0、terminal6000样本拒绝，未触地。phase schedule是适配tracking/terminal停用测试，不是完整着陆任务。bridge+native P95 .186ms/max3.182ms/miss0，不是NMPC时耗或WCET。

新bridge7/8：真实speed10 QP primal infeasible回退及warm=false通过，但reset后与新实例首命令差1.029164343e-6>原预登记1e-9，门/输入/日志保持FAIL。直接原类相同序列得到完全相同差异、与bridge误差0，原reset保留workspace；未证明具体内部数值原因，未改冻结实现。首次误把dt .025当非法的新增oracle已按独立原类审计更正，保留该输入/改前source与失败，model仍.05。原native9/9及float334 PASS；原double23/max2.314e-4继续FAIL。正常完整CTest8/11、2 FAIL/1依赖Not Run/exit8；直接独立Python复算真实15段exit0，分别报告。

本轮新隔离window12/12（200 GTest）、NMPC22/22、预检6/6、原ROLL/HEAVE及AGENTS symlink包571/33/raw604全部PASS。并行负载下window完整API max53.651ms/2次50ms miss，旧102.090/52.576/56.582ms失败保留。16文件范围外dirty/index/HEAD/PX4、14历史树保护核对见[报告](../results/CONTACT_FROZEN_BASELINE_BRIDGE_VALIDATION.md)及RUN build/contact_baseline_bridge_20261011。整体cold/native资格、完整原任务公平比较/消融、连续恢复handover、实际接口/校准/接触仍未验；runtime/formal=false、真实H0，禁令保持。


### 14.12 校准评分前的数据分离守门

2026-10-11，PREDICTION_DATASET_SEPARATION_GUARD_VERIFIED。现有evaluator formal design/heldout CLI显式registry必填；role/seed/identity/usage及raw db3 SHA在评分前核对，改名跨split/同split复制、已用formal、缺原design evidence、artifact/dataset/registry损坏拒绝；评分中源数据变化不生成calibration。v2设计artifact携带完整design dataset/SHA及使用receipt，旧v1/报告只读，development原诊断入口保留。43既有函数/类与数值门不变，CMake仅登记新Python入口。

新15+原10 Python单测、包内2/2 CTest及AGENTS隔离symlink-build/compile_commands包571 GTest/33target/raw604实际PASS；缺registry实进程退出2、复制raw实进程退出1，两个拒绝output均未创建。仅假opaque元数据与mock残差，真实Bag/heldout未读，新真实校准未进行；mock H=.1不构成真实资格。证据RUN build/prediction_dataset_separation_20261011及[报告](../results/PREDICTION_DATASET_SEPARATION_VALIDATION.md)。

登记声明/重新编码或裁剪/未声明共同来源/虚报UNUSED无法由SHA独自证明独立，外部usage登记与跨运行one-shot仍未资格化；真实联合registry EMPTY/H0。15历史树/范围外dirty/index/HEAD/PX4保护按本RUN核对；冷实例、double与50ms旧FAIL保留。恢复空窗执行语义待用户回复，未推进plant；公平完整任务/消融、真实校准/接口/接触和全部运行禁令保持。


### 14.13 连续恢复空窗已核验，实际重新COMMIT仍FAIL：2026-10-12

新增ROS-free test/contact_recovery_offline复用全部已验模块与native默认内核。用户授权的20ms空窗重放1000.15已采用terminal命令，1000.2 OOD失败自身仍0命令/0直接推进；请求1000.202/独立反馈1000.21/native采用1000.22分开记录。实际持续1.45s/304积分子区间/25native+2原terminal，空窗下移0.745323mm，旧控制采用年龄70ms。首nativeΔT1.01956N/rate最大1.135e-4rad/s/reference跳3.056e-5rad，原连续性门通过。1000.9实际爬升51.867722mm、1000.949才ack到WAIT，原恢复/WAIT/mission预算保持。实际path39违反0/min0.108464、几何数值下界0.0216297，ZOH差2.743e-14、独立plant/metric3.553e-15、point5.551e-17、nativefloat25条0差；均只在synthetic ideal域。

新generation的10次T1001.95重规划全部数值收敛，但robust coverage status4拒绝（path lower -0.000333…-0.000667、terminal lower -0.134627…-0.057918），诊断candidate清空，无新terminal采用；1001.45按有限WAIT进入RECOVER。新增成功重新COMMIT验收FAIL：4/5 GTest，完整17 CTest14 PASS/2 FAIL/1 NotRun、exit8；直接独立Python仅核验连续恢复math/lineage PASS，recommit=false，不能称完整恢复链qualified。原native double23条FAIL保持。原window12/NMPC22/预检6/ROLL/HEAVE及隔离symlink包571/33/raw604 PASS。新协议APImax43.838ms/0miss，但原task53.833ms/1miss及protocol51.206ms/1miss，全接口50ms门仍未通过。实际末态gap约.121634m，无touchdown/landing success/反弹/settle统计。状态CONTINUOUS_RECOVERY_VERIFIED_RECOMMIT_RETAINED_FAIL，real H0/runtime/formal=false；全部运行禁令保持。理论、构建/复现、错误修正与SHA保护见[报告](../results/CONTACT_RECOVERY_HANDOVER_VALIDATION.md)。


### 14.14 显式候选余量预留及完整连续恢复重新COMMIT

2026-10-12，**CONTACT_CANDIDATE_RESERVATION_FIXED_T_PRECONTACT_VERIFIED**。原10个连续恢复失败请求及201节点source逐值不变，原名义策略仍拒绝，显式proposed策略在原path39/terminal42/coverage及数值门上10/10 Bound。新增非负下界入口、最多4次顺序扣量构造与同请求私有已验证primal重积分/零dual；生成数学、参数/代价/容差、默认GN/guard OFF及冻结Rule/Relative/PIRMPC保持。构建和输入开关分别默认OFF/false，只有显式known-synthetic离线目标启用。任一失败清history/无candidate/命令/直接plant推进。

19/19新GTest、2/2 CTest和追加独立复核通过，原窗口12/200、NMPC22/preflight6/固定ROLL与HEAVE及包571/33(raw604)通过。完整连续1000→1001.95，原20ms空窗/native恢复后真实重新采用18条terminal命令、408个实际子区间；path违反0，几何区间最低9.669mm，实际末端足gap9.735–9.738mm、terminal42最低0.026224。独立公式差2.776e-15、plant/metric差3.553e-15；10次实际提交primal与前一真实成功u相同且pi/lam=0。尚无碰撞，actual_touchdown=false/landing_success=null，末端固定T结束RECOVER，不是DONE或实测稳定性。

最终standalone_release完整协议26次API max27.297ms，所有预留solver/backend调用累加记账；最终原窗口完整wall max49.268ms/0错期，protocol52.974ms/1错期，完整50ms/WCET未通过。前轮window53.356ms/1错期、protocol52.080ms/1错期及全部旧时序失败保留。最终依赖套件14/17 PASS、2 FAIL/1 NotRun，保留原名义恢复和native double失败；原reset/fresh、A-CP不撤销。首轮只重采用1命令、后继失败和早期全局profile造成的拒绝语义FAIL都有独立证据；最终显式策略保留原测试输入/预期，并独立通过完整T门。证据根build/contact_candidate_reservation_20261012，[理论](CONTACT_CANDIDATE_RESERVATION.md)、[报告](../results/CONTACT_CANDIDATE_RESERVATION_VALIDATION.md)、[指南§23](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。零计算/采用延迟及已采用命令保持仍是授权离线假设；真实H=0、联合资格EMPTY、PX4/接触/正式采集/实机禁令保持，GOAL未完成。

### 14.15 五场景完整连续恢复与增量预留

2026-10-12，**CONTACT_RECOVERY_FIVE_SCENES_FIXED_T_PRECONTACT_VERIFIED**。原连续协议仅参数化scene，原STATIC轨迹/native字节与封存结果一致。新显式增量预留默认false；已有正下界扣量增长时再预留同一增长，原首次公式/4次预算/eta/代价/物理/库/门保持。冻结TRANSLATION首个失败请求/source不变通过，原26 cold raw2仍保留；不宣称全域robust证明。

STATIC/TRANSLATION/HEAVE/ROLLPITCH/COMBINED各完整1.95s、原20ms保持/native恢复/ACK后重新采用18条terminal，合计2,040实际子区间/85native/90重采用，sampled path违反0/min0.000333434，几何数值区间最小0.520912mm、实际terminal42最低0.00294229。独立公式差2.776e-15、plant/metric4.952e-14、point5.551e-17/nativefloat1.490e-8，各原门通过。新8/8 GTest、2/2 CTest及独立全量末端复核通过；原策略19/2、window12/200、NMPC22/preflight6/ROLL/HEAVE通过。旧profile16 PASS/2 FAIL/1 NotRun，原名义恢复/native double/reset/A-CP及全部首轮失败保留。INFEASIBLE按原硬几何拒绝后恢复超时ABORT，无task命令/plant，负例软件clock不计连续物理轨迹。

最终空目录release新130次完整API max46.447ms/miss0，旧46.528ms记录保留；原window50.777ms/miss1、protocol51.250ms/miss1，50ms/WCET未qualified。实际足gap最小0.588458mm且均正，无碰撞，landing_success=null；J/E/separation为代理，不能称触地/反弹稳定性。compute/adoption仍零延迟；多机会恢复、延迟覆盖、公平baseline完整任务/消融及真实PX4/校准/接触尚未验收。RUN build/contact_recovery_scenes_20261012及[报告](../results/CONTACT_RECOVERY_SCENES_VALIDATION.md)、[理论](CONTACT_RECOVERY_SCENES.md)/[指南§24](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)为证据；真实H0/registry EMPTY和原禁令保持。


### 14.16 已采用控制的50ms前缀与同source未来候选

2026-10-12，**CONTACT_DELAY_PREFIX_NUMERICAL_CANDIDATES_VERIFIED**。新ROS-free前缀复用原rollout/coverage，从当前估计及旧已采用control传播到原wire node1；source在Tc/Ta验证，solver原0.05s source age门保持。只输出前缀诊断与未来输入，无command/plant/history。显式initial_node_index默认0，仅1选择原后缀；solver/binder/reservation/JSON同起点，原21 coarse/201dense/source/T不改，unsupported binary无输出。默认GN/guard OFF和策略false保持。

新空目录10/10 GTest、2/2 CTest通过；独立55前缀/550 RK4与解析/550 Decimal严格球/5,500联合端点，最大均值及解析差1.110e-16≤原1e-10。19个N1..19时间选择、23拒绝/大球/50增球单调、warm/cold/reset/失败清history及未来witness不能被Tc context消费通过。五原scene实际N19同T candidate沿原门通过，后缀path最小0.012671877/terminal最小0.014166338；仅prospective，不是带延迟实际任务/采用/触地。

原zero-delay五段1.95s/18重采用的trajectory/native与封存raw字节相同；原策略19/2、window12/200、NMPC22/preflight6/固定ROLL/冻结HEAVE与包571/33/raw604通过。完整旧profile16 PASS/2 FAIL/1 NotRun，原名义恢复/native double及原cold26/reset/A-CP保留。新5次完整prefix+binder mean29.615/P95=33.639/max34.354ms/miss0，原window48.761ms/0miss、protocol52.458ms/1miss；全部历史失败保留，50ms/WCET仍未qualified。真实H0/联合registry EMPTY、runtime/formal=false、接触/正式采集/实机禁令保持。

RUN build/contact_delay_prefix_20261012及[理论](CONTACT_DELAY_PREFIX.md)/[报告](../results/CONTACT_DELAY_PREFIX_VALIDATION.md)/[指南§25](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)保存真实命令/源码/结果与首轮配置/launch失败。下一依赖为pending dispatch/独立receipt/owner接入、缺失/超时撤销与tail hold的完整非零延迟物理时段，再多机会恢复及公平冻结baseline/必要消融；不以模块数学候选称最终GOAL完成。

### 14.17 单周期非零延迟：独立接收与完整五场景接触前时段

2026-10-12，CONTACT_ONE_PERIOD_DELAY_FULL_PRECONTACT_VERIFIED。显式Tc pending/Ta receipt与原owner、cache/球/reference身份及tail保持接通，命令creation/source保留Tc，原20ms对齐保持；失败清history/无新command或直接plant推进。五原固定T1001各完整1s/200小步/17独立采用，总1000/85；新11/2与独立参考通过，最大差9.021e−15，path违规0，数值几何最小3.006544mm，实际terminal最低.015344679、足gap均正，到T为RECOVER，touchdown=false/landing_success=null。

原4warm超时请求冻结逐值不变，实际cold Bound；只在显式offset1 binder第一solve前清solver history，offset0默认warm/100迭代/库/模型/门不改，同请求reservation仍复用成功primal。原warm raw2/100迭代及全部deadline FAIL保留，当前100 planning max23.807ms/0错期、85 receipt max.318ms，不是全域50ms/WCET资格。原zero五组trajectory/native10字节相同，prefix10/2、reservation19/2、window12/200、NMPC22/preflight6/ROLL/HEAVE和包571/33通过；完整原21入口18PASS/2FAIL/1NotRun，原nominal恢复/native double/reset/cold26/A-CP不撤销。

证据RUN build/contact_delayed_dispatch_20261012，raw由archive_manifest索引/var/tmp归档，历史71334记录/dirty/index/HEAD/PX4保护；无审批/stage/commit/push/真实运行。见[报告](../results/CONTACT_DELAYED_DISPATCH_VALIDATION.md)/[理论](CONTACT_DELAYED_DISPATCH.md)/[指南§26](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。一般非对齐/多周期延迟、真实PX4采用/执行lag、公平baseline完整任务/消融与一般机会生成、校准/formal/碰撞尚未验收，真实H0/联合EMPTY、原禁令保持。

### 14.18 单周期延迟、多机会连续恢复及同输入求解策略

2026-10-12，CONTACT_DELAYED_MULTI_OPPORTUNITY_PRECONTACT_VERIFIED。原五scene、原source/误差/模型/阈值和有限预算下，显式候选I1/I2接通delay/receipt失败→获准20ms旧缓存空窗→原native实际恢复→ACK→同源候选重选→再次COMMIT→独立采用→固定T1001.9完整时段；各1.9s/397实际区间/17terminal+17native，合计1,985/85+85。source故障receipt1000.20拒绝新命令，1000.202请求/1000.210反馈/1000.220首次native、实际恢复1000.900/ACK1000.949分开；非未来端点不枚举、T=Ta原task排除，原机会不顺延，结束RECOVER无DONE。无第二机会/原WAIT到期、人工中止和缺恢复反馈独立退出通过；缺反馈physical止于.220，之后仅软件超时，不造继续飞行。

默认false use_delayed_validated_history仅offset1+显式reservation：相邻实际通过解由原warm_eligible全身份/previous=u0许可移位与RK4，原N变化recreate clean dual；同请求收紧显式FIXED_STEP alpha1，其余有效backend调用恢复原MERIT。原Hessian/库/codegen/门/maxiter/defaultcold/offset0不改，失败清history/无新命令/无直接plant。五cold原失败请求及HEAVE29 future JSON逐值相同、实际求解和独立检查通过；原cold/reset/失败后raw4保留，HEAVE MERIT/fresh-capsule失败保留，不是全步收敛证明。

空目录12/12 GTest、2/2 CTest和独立source/clock/cache/RK4/exact/39/42/20/native核通过，最大差1.944e-11≤1e-10，杆臂5.551e-17/native float7.451e-9。路径违反0，实际几何区间最低.518119mm，TRANSLATION足gap最低.586941mm>0。实际p/v/R/omega/J/E/normal/tangent详见报告；全部是实际precontact，touchdown=false/landing_success=null，代理不证明冲击/反弹/settle。

148完整planning最大35.197807ms、99receipt最大.974004ms、配对API最大27.073813ms，0错期；日志/source写入不在API内，synthetic物理时钟不是host实时。旧window47.090953ms/0错期、protocol50.058960ms/1错期，WCET仍false。原NMPC22/preflight6/ROLL/HEAVE/六scene消融、defaultdelay11/2、prefix10/2、reservation19/2/window12/200/zero五scene8/2、包571/33/raw604通过；zero trajectory/native10文件逐字节同前封存。原21入口18PASS/2FAIL/1NotRun，nominal/native double/reset/cold26/A-CP及所有历史FAIL不撤销。

证据RUN build/contact_opportunity_recovery_20261012、[理论](CONTACT_OPPORTUNITY_RECOVERY.md)/[报告](../results/CONTACT_OPPORTUNITY_RECOVERY_VALIDATION.md)/[指南§27](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，所有argv/env/exit/raw/source/dependency/SHA及原失败封存，保护79,027历史记录与dirty/index/HEAD/PX4；无审批/stage/commit/push/真实运行。当前只给定合成候选带，未资格化一般在线机会生成；公平baseline/必要消融、一般非对齐/多周期及真实接口/执行lag/校准/接触尚欠。真实H0/联合EMPTY及原禁令保持，GOAL未完成。

### 14.19 冻结基线视觉后垂直任务及原恢复锁失效

2026-10-12，FROZEN_BASELINE_VISUAL_PRECONTACT_WIRING_REPRODUCED_WITH_SAFETY_FAILURES。test-only复用原bridge/CV/window/relative/final/detector/native；double target保留、hold-last POSITION清FF、detector按原control_timer先任务后更新/下一周期消费。原YAML/节点/QP/reset无变动，offline explicit下降true不等于真实授权或历史参数。新8测试7PASS/1FAIL，原类手工接线与scalar240周期确认恢复后WAIT锁仍更新初始化relative参考：step140 h_ref1.985、step239 .671，安全门FAIL保留，不能宣称恢复重入安全。

三profile×原bridge五motion，新5mCOM初态/30s有限预算，15段15.95–16.145s到未提交下一步gap≤0模型域边界；4,819生成命令/48,117实际小步/15trial，无actual碰撞/触地、success=null。原path150负样本/min−.054832保留，首次p29推力增量超3N；沿途terminal诊断与path分开，停止处p/v/R/omega/normal/tangent/J/E/separation全保存。不是15完整30s通过或proposed公平对照。独立point/plant1.199e−13、native float1.490e−8、contact/margin6.253e−13通过原门，七actual文件与排队修正前逐字节相同。

空目录Release/compile_commands和全13入口8PASS/3FAIL/2NotRun/exit8；新重入锁、原bridge reset/fresh与native double FAIL保留，fixture依赖不运行保留。两个独立Python直接运行通过，不改CTest结果；包571/33/raw604通过。4,819完整source/point→task→native最大.384364ms仅该合成域，日志/plant在外，不是WCET或真实接口资格。上一RUN NMPC22/原ROLL/HEAVE等证据保留，本轮未改这些源码、不累计新样本。

[报告](../results/CONTACT_BASELINE_VERTICAL_TASK_VALIDATION.md)/[合同](CONTACT_BASELINE_VERTICAL_TASK.md)/[指南§28](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)、RUN build/contact_baseline_vertical_20261012；保护91,313历史/dirty/index/HEAD/PX4，raw归档索引和最终清单保存，无审批/stage/commit/push/真实运行。GNSS/视觉/估计/长失效和接触后完整任务、共同信息/执行域公平对照/消融、真实接口/校准/contact未验收，真实H0/联合EMPTY和原禁令保持，GOAL未完成。

### 14.20 48组共同输入与执行模型对照：独立重放及失败封存

2026-10-12，SHARED_INPUT_48_PRECONTACT_TRACES_REPLAYED_WITH_CONTROLLER_FAILURES。test-only共同视觉后5m初态、原五motion+25m/s不可行、33物理/native默认/29.43映射/.05 ZOH/.005理想COM plant、30s预算；Rule/Relative/PIRMPC/PROPOSED/A-UNC/A-CP/A-PRED/A-ATT实际8×6，共用3,600源文件/723,600节点。唯一带[1014.60,1014.65]运行前登记，原冻结节点/YAML/solver门/库/失败输入不改，开发SYN不宣称heldout/安全概率。

实际170,552小步，结果25完整周期>50ms拒绝采用、15预接触模型域终止、8预算到期；terminal采用0、无新共同任务恢复执行。16,469生成native/16,444采用/16,443消费，25生成未采用和1零时长采用保留。15碰撞trial未提交、实际foot gap均正，actual_touchdown=false、success/false-safe=null；endpoint p/v/R/omega/normal/tangent/J/E是最后采用命令条件下的precontact，不能替代触地/真实冲击。49,890路径负样本保留（不可行49,488/五场景402），沿途terminal诊断另存。25原solver请求21raw0、A-UNC四raw2，全部保留；raw0不等于采用或任务通过，无消融收益宣称，impact-only/tracking-only仍欠。

独立Python重构全部源/COM→B/native float/缓存/RK4/39/42及指标，通过原门：source2.220e−16、point8.882e−16、native1.788e−7、plant1.421e−12、metrics7.276e−12。完整period16,469 max1,095.025ms/25miss，包含同步快照序列化/I/O；window60 max269.791ms/4miss、solver25 max256.153ms/4miss、backendmax253.116ms/4miss，实时/WCET未资格化，不用子API或移除日志改原FAIL。

隔离Release/compile_commands配置/build和遍历48组C++fixture通过，仅runner验收。相关25CTest20PASS/3FAIL/2NotRun/exit8，原reentry lock/reset-fresh/native double保留；原vertical/bridge独立直接重放通过但不重分类NotRun。原固定ROLL/冻结HEAVE、preflight6/NMPC22、安全包571/33/raw604通过；所有历史FAIL保护。RUN build/contact_common_mission_20261012保存源/依赖/命令/日志/退出码、48行CSV、独立JSON和/var/tmp归档SHA；保护93,187历史/dirty/index/HEAD/PX4，无stage/commit/push/真实运行。[报告](../results/CONTACT_COMMON_MISSION_VALIDATION.md)/[合同](CONTACT_COMMON_MISSION.md)/[指南§29](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。一般机会/有效终端执行/完整API实时、必要impact消融、上游完整任务/校准/执行残差和真实接触尚欠；真实H0/联合EMPTY及所有原禁令保持，GOAL未完成。

### 14.21 命令边界诊断捕获与真实POSITION锚点的离线执行

2026-10-12，COMMAND_BOUNDARY_TERMINAL_ADOPTION_AND_RECOVERY_REPLAYED_WITH_FAILURES。仅test target的默认OFF两个选项：控制周期深复制原请求/diagnostics/真实witness、任务后大型JSON导出；确认tick仍POSITION/READY时实际采用原native输出再冻结真实时间/独立参考，不改原0.1s/20ms门或给缓存重标。首deferred phase五场景0.1000000000000227s时间差拒绝/0采用全部保留，default两选项OFF仍原25含I/O超时；原基线/节点/YAML/模型/solver/库不变。

同原48源/初态/33物理/29.43/.05/.005/30s/T1014.65，final82 terminal采用、173,995实际步/819候选状态、95授权20ms旧缓存子区间。full原五场景18/18/10/18/18采用；四场景到T后恢复1014.90，HEAVE tick285/N8 raw2/完整76.797ms失败，止于旧缓存1014.27，未造恢复成功。全48结果17恢复/8完整超时/15模型域/8预算，候选/触地不混同。222原诊断215raw0/7raw2，A-ATT虽raw0仍完整超时；旧所有FAIL保留，impact-only消融/最终接触尚欠。

独立source/杆臂/native/RK4/39/42/命令参考与原阈值通过，最大metrics7.276e-12、reference1.110e-16；全源字节一致，三基线/原25首请求279比较、corrected/final111 actual文件一致。native生成16,698/采用16,690，加82terminal，实际消费16,771 adoption；8未采用/1零时长及15未提交trial保留。terminal与其空窗path负样本0，min .000666768/.026898838；新增native恢复28负样本/min−.467040302，加原49,890共49,918，恢复checkpoint不等于路径约束通过。实际足gap正，full最小5.368398mm，无触地/成功率/false-safe/真实冲击、反弹或settle宣称。

完整period16,780 max325.831ms/8miss（含深复制/小记录/native CSV），window274 max322.777ms、solver222 max317.062ms各8miss；大型任务后导出304记录合计14.270953s/max1.166114s，导出无plant/owner/generation副作用，不撤销旧含I/O FAIL，WCET/实际执行lag未验收。原25相关入口20PASS/3FAIL/2NotRun，原独立refs直接通过不改状态；固定ROLL/冻结HEAVE/preflight6/NMPC22及安全包571/33/raw604通过；非法fresh ON/defer OFF配置退出1拒绝。

[报告](../results/CONTACT_COMMAND_BOUNDARY_VALIDATION.md)/[合同](CONTACT_COMMAND_BOUNDARY.md)/[指南§30](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，RUN build/contact_command_boundary_20261012；保护101,813历史/范围外dirty/index/HEAD/PX4与原归档，source/依赖/所有失败phase及raw /var/tmp归档SHA封存，无stage/commit/push/真实运行。下一阻塞为原HEAVE N8数值与8完整deadline、28恢复slew、必要impact消融/一般窗口/校准/全上游及真实PX4/contact；真实H0/联合EMPTY及原禁令保持，GOAL未完成。

### 14.22 同请求已验证primal的显式收紧策略与五场景终端时段

2026-10-12，VALIDATED_REFINEMENT_FULL_FIVE_TERMINAL_TIMES_REACHED_WITH_REMAINING_FAILS。默认false use_fixed_step_validated_refinement仅reserve/正确构建允许，独立于原offset1 history；同请求收紧调用原FIXED alpha1，仅真实same_request验证primal许可，nominal仍MERIT，模型/库/Hessian/100迭代/原门不改。HEAVE N8原nominal2步raw0、MERIT alpha.057648/100步raw2仍保留；相同N8新策略actual Bound约4.969ms。13原输入/两组26request逐字节相同，模块4/4与2/2、cold/failure/reset/非法flag和独立380状态通过，最大动态差1.923e-13。

同原48数据/初态/物理/执行者/T1014.65，full五motion各18terminal到T后原20ms缓存/native恢复至1014.90，共90采用；A-UNC25部分采用，全组115/1,213候选状态/174,517实际小步。19恢复/6完整超时/15模型域/8预算，15trial未提交，actual足gap正、无实际触地。261诊断260raw0/1原A-PRED HEAVE N19 raw2；4 A-UNC raw0终端迟到和A-ATT raw0超时保持，不以raw0当采用。原三基线及25首请求76字节比较通过，后续改变来自实际控制，原失败不换。

独立source/杆臂/native/RK4/39/42/参考/候选与原阈值通过，maxmetrics7.276e-12/reference1.110e-16。native生成16,710/采用16,708，加115terminal；16,822 adoption实际消费、2 native未采用/4合格但迟到terminal未采用/1零时长保持。原native正常路径负样本49,890加恢复42=49,932，恢复min−.467040302仍FAIL；terminal/空窗负样本0/min1.010e-7/.026898838，checkpoint不证明恢复路径约束通过。成功率/触地误差/false-safe/反弹稳定不可测。

完整计时改按period_time合并CONTROL_PERIOD与ADOPTION_DEADLINE_REJECTED，保留原漏算4次的脚本/汇总及物理数据：16,829完整max333.468ms/6miss、window315 max329.999ms/6、solver261 max319.854ms/5、backendmax313.045ms/4；不能把原2miss当实时通过。任务后导出380记录合计14.084861s/max1.169043s无控制/plant副作用，仍非WCET/真实lag。相关25入口20PASS/3FAIL/2NotRun，原ROLL/冻结HEAVE/preflight6/NMPC22、旧delayed-history12/2和包571/33/raw604通过；全部旧FAIL保护。

[报告](../results/CONTACT_VALIDATED_REFINEMENT_VALIDATION.md)/[合同](CONTACT_VALIDATED_REFINEMENT.md)/[指南§31](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，RUN build/contact_validated_refinement_20261012源/依赖/命令/退出码/CSV/旧失败和raw归档SHA封存，保护124,297历史/范围外dirty/index/HEAD/PX4，无stage/commit/push/真实运行。六剩余deadline、42恢复slew、独立impact消融/一般窗口/校准/上游任务/真实PX4/contact仍欠；真实H0/联合EMPTY及原禁令保持，GOAL未完成。

### 14.23 共同离线执行、连续恢复与一般机会选择

2026-10-12，OFFLINE_FIXED_TASK_TIMING_AND_RECOVERY_REPRODUCED; GENERAL_SELECTION_AND_CALIBRATION_FAILS_REMAIN。显式默认false nominal SQP全步不改变原模型/100迭代/门，六原请求及前序history字节保留；独立RECOVERY_GOVERNOR在post-request POSITION后约束首30ms与后50ms实际控制，保留原native请求。真实控制reference沿采用rate积分，未改native/冻结baseline/节点/YAML。详见[报告](../results/CONTACT_OFFLINE_CHAIN_EXECUTION_VALIDATION.md)/[合同](CONTACT_OFFLINE_CHAIN_EXECUTION.md)/[一般输入合同](CONTACT_GENERAL_OPPORTUNITY_INPUT.md)/[指南§32](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。

原固定48输入独立Release实测175,646小步/180terminal/158恢复采用/1,548恢复小步/1,710候选状态；329诊断全部raw0，25恢复/15模型域/8预算。完整16,931周期mean/P95/P99/max=.239983/.185304/9.120124/26.070264ms、0miss，window/solver/backend全0miss；恢复path39最小.0322967902、连续几何数值下界6.070604mm、负样本0。首次同组max26.184ms/0miss输出保留，重复不计独立样本；原6超时/42恢复及正常native49,890负样本不重分类。

一般20精确端点由同源四渠道H/source生成，首次最早Bound、下一tick优先实际重算同pending；新更早机会导致确认重置先FAIL后修复。全部候选仍实际走原binder/coverage/owner，COMMIT绝对T不滚动。升序完整48实测170,689步/809请求/0terminal/24完整超时（max957.674ms），含9raw2/585raw4，FAIL保留。显式较长时域优先组172,797步/500请求/180terminal/50恢复采用；full/A-UNC五运动各18采用，完整max28.223ms/0miss；A-CP/A-PRED/A-ATT仍15完整超时，全组max161.992ms。该组solver max23.295ms/0miss不能代替累计window门，未声称一般实时资格或消融物理收益。

三组3,600共同源/723,600节点各与旧封存字节一致，三baseline的native/actual/trial共153文件比较通过；独立source/COM→B/native/RK4/39/42/控制reference/采用与恢复事件均按原门通过，metrics最大7.276e−12。所有actual足gap正，15trial未提交；actual_touchdown=false，success/false-safe/反弹/settle不可测。RUN build/contact_offline_chain_20261012 保存完整trajectory/失败/CSV/P99/请求/日志/退出码及raw归档SHA，阶段未ACHIEVED。

模拟观测→原6DoF estimator→预测独立入口两空目录Release/再replay/因果与11原测试通过，120episode/36,120origin/689,808残差，保留3,272 invalid origin。开发/calibration/test身份分离且七输出字节一致，但八calibration episode经验界在独立test覆盖.375–1.0、282/420行欠95%，CALIBRATION_UNQUALIFIED，未交guard/未转标deterministic或真实概率。[上游报告](../results/SYNTHETIC_OBSERVATION_PREDICTION_VALIDATION.md)/[复现](../guides/SYNTHETIC_OBSERVATION_PREDICTION_BUILD.md)。

独立FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY生成/导数/FD通过，18原first request字节一致；1,820实际步/182命令/2,169候选状态/3,097guard事件重放。五运动完整1s数量5/1/0，九raw2与18reported solve>50ms保留；沿原1s开发/zero compute-time，不是共同50ms资格或触地收益。[消融报告](../results/TERMINAL_IMPACT_ABLATION_VALIDATION.md)/[复现](../guides/TERMINAL_IMPACT_ABLATION_BUILD.md)。

加入longest之前相关25最新逐项20PASS/3原FAIL/2原NotRun，初轮新增旧oracleFAIL与修正单项PASS分开保存；protocol仍max52.405ms/1miss。preflight6/NMPC22/固定ROLL-HEAVE/delayed12GTest+2CTest、安全包33目标571GTest/colcon604无错误通过，但回归只归其封存源码snapshot，parent变化核验FAIL保留。加入longest后的当前core独立6/6 CTest（general4/window23/owner50+20及两Python）通过，26候选状态最大2.689e−15；不声称新树全包PASS。所有旧FAIL/dirty/index/HEAD保护，无stage/commit/push/真实运行，real_H0/joint EMPTY/运行禁令及GOAL active保持。未完成任务只在[NEXT §10](../plans/NEXT_DEVELOPMENT_PLAN.md#10-当前授权下一任务)维护。

### 14.24 原输入的一般消融资格与共同impact矩阵

2026-10-12，COMMON_IMPACT_ABLATION_REPLAYED_WITH_DEADLINE_FAILS。原Full-only候选reservation资格现按同实际generated变体映射扩展；A-PRED effective ZOH扣量、A-CP36 COM水平与A-ATT37/38常数原义保持，不借预留补回已移除姿态门。原15FAIL先实际复现；同300原20端点实际153几何Bound/143单候选≤50ms、22,730cells独立，201GTest/12CTest及原Full refinement4/2对应snapshot通过，5CP原长候选仍FAIL。[映射报告](../results/CONTACT_VARIANT_RESERVATION_VALIDATION.md)。

三原消融19个raw2/reported>50ms问题目标FIXED实际19/19 raw0/full42/1–2步，max3.823769ms、324state/356history/1798curvature独立通过；原九MERIT raw2逐值复现不重分类。[数值报告](../results/TERMINAL_ABLATION_NOMINAL_STEP_VALIDATION.md)。

FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY分别原48完整5m任务，same20端点/owner/native/33物理/.05ZOH/.005评估/30s与原门不改，共526,454步/1083terminal/317恢复。10800source与旧封存字节相同，153冻结baseline文件相同；三次完整独立数学重放exit0，10311候选state、原39/42/参考和恢复控制核对。FULL20恢复/5完整deadline，TRACKING18/7，IMPACT23/2，各15模型域/8预算；全部14完整超时、原49,890normal/native负样本每臂、原各组FAIL保留。恢复违规按原门0，连续几何数值下界≥6.053mm。完整max139.694/184.503/52.538ms，全部有mean/P95/P99/max统计，非WCET。FULL原A-PRED/A-ATT十场景不再超时，CP五场景仍FAIL；没有actual touchdown/landing/false-safe/反弹/settle宣称。[共同报告](../results/CONTACT_COMMON_IMPACT_ABLATION_VALIDATION.md)/[理论](CONTACT_COMMON_IMPACT_ABLATION.md)/[指南§33](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。

新的仿真观测joint grid protocol先仅development选择配置，冻结后995 independent episode（每scene99cal/100test、30s），原默认/旧input保持。597995origin/11420598residual，54157invalid与199634unsupported保留；独立stdlib全量重算995 score、99rank、global球及500test联合事件均逐值一致，五scene100/100 joint。grid_H1s仅该有限Synthetic/exact-odometry/固定canonical域；位置球≥51.998mm，原四足physical terminal gap0..10mm要求半径≤5mm，故该球表示的robust捕获集为空。不能扩gap/减noise；continuous/execution/real资格仍空，real_H0。inertial virtual-origin replay在不同dynamic/native UAV路径同noise最大差8.16e−14，原旧default三个source字节不变。完整观测窗口consumer与接触续段尚未验收，[消费契约](CONTACT_SIMULATION_JOINT_INPUT.md)仅拟接口。

新CP cold seed及postcapture evaluator正另组资格化，未用其开发/CPP PASS替代共同实际验收。Root前一矩阵scope122源码/976依赖及不同后端库、命令/退出/log/请求/trajectory/全部FAIL保持；CTest fixture误重跑保护拒绝与source-snapshot口径错误均另存，未换原raw。Git/index/HEAD/dirty保护、无stage/commit/push或真实运行，全部禁令保持，GOAL ACTIVE、离线未ACHIEVED。未完成工作只在NEXT §10。

### 14.25 Center冷预留的首次共同闭环

2026-10-12，FIRST_COLD_CENTER_COMMON_TRACE_REPLAYED_WITH_NEW_FAILS。默认OFF test-only CONTACT_COMMON_COLD_GAP_RESERVATION仅method5/Center启用，须reservation+nominal全步；invalid nominalOFF实际配置退出1拒绝。相同canonical FULL库/原48输入、20端点、33物理/5m初态/owner/native/50ms门不改。原first请求模块17GTest及15/300实际与独立通过归精确snapshot，不能宣称连续终端已通过。

新空共同实际2/2 CTest、完整独立Python重放exit0，175870实际步/347terminal/148恢复/1442恢复小步/3339候选状态；24恢复/1完整deadline/15模型域/8预算。CP五motion各1terminal，N20/N19/N18合法后N17原strict raw4安全拒绝并恢复，完整T未达到；这五新固定输入/真实history保持后续修复。A-PRED translation完整63.280529ms仍FAIL；首组与calibration归档CPU发生重叠已记录，不声明isolated/WCET。完整16954周期mean/P95/P99/max=.294073/.191079/9.308886/63.280529ms，1miss，其他边界全表交付。

3600source/51baseline native-actual-trial逐字节同旧，metrics最大7.276e−12、reference2.220e−16；恢复原path门负样本0，保留normal/native49890及15未提交碰撞trial，无actual touchdown/成功率/false-safe/反弹settle。source109/compileddeps848、原scope与后续开发区分，全部原/new FAIL保留。[报告](../results/CONTACT_COLD_COMMON_EXECUTION_VALIDATION.md)/[指南§34](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，RUN build/contact_cold_common_execution_20261012。该首组完整连续CP未通过，后续独立新组见§14.26；全部运行禁令与realH0、GOAL ACTIVE保持。

### 14.26 合法相邻history的完整共同执行

2026-10-13，SEEDED_COMMON_PRECONTACT_EXECUTION_REPLAYED。cold-gap分支仅移除无条件solver reset，真正合法相邻history仍按原previous/身份/当前x0重积分/cold dual门复用，失败清理不改。原五实际N20→N17链20请求重新实际/独立通过，201GTest/12CTest相关回归对应精确snapshot，原N17 raw4保留。

同原48/FULL/20端点/5m/33物理/50ms门，新空组actual2/2 CTest及完整独立重放退出0：176712实际步/450terminal/125恢复采用/1200恢复步/4275候选状态，500诊断均raw0。五proposed变体五motion各18terminal再恢复，全48为25恢复、15模型域、8预算到期。已记录17034周期mean/P95/P99/max=.337644/.198080/10.557941/42.394648ms，0miss；封存runner漏记25个最终恢复ACK周期，完整终止周期资格尚未通过，原qualification由RUN内termination_timing_correction.json追加撤回，raw/archive不改；window/solver/backend也0miss，恢复原path负样本0、连续几何数值下界≥5.512457mm。

3600source及51冻结baseline actual/native/trial逐字节同旧，独立metrics最大7.276e−12；原49890正常native负样本、15未提交trial和全部旧FAIL保留。因磁盘容量，新raw记录写tmpfs，完整小记录/深复制仍计时，大JSON任务后导出；该I/O环境与旧磁盘组不同，本组0miss不替代旧FAIL/不证明WCET。所有actual足gap正，无touchdown/landing/false-safe或冲击settle收益。RUN build/contact_seeded_history_common_20261012，原命令/退出/log/109source/796依赖、48metrics/192timing/manifest完整保存；[报告](../results/CONTACT_SEEDED_COMMON_EXECUTION_VALIDATION.md)/[指南§35](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。恢复后再次COMMIT/观测输入/物理接触集成仍待验收，GOAL ACTIVE、离线未ACHIEVED。

本轮RAM重复raw的5,707文件/2,126,285,812B已重新逐档案SHA核对，并实际完整同名恢复通过后回收临时副本；原588006581B档案/SHA48ed…和所有raw/FAIL字节保持。RUN内restore_raw_cache.py可无覆盖恢复原cases，完整核对/恢复exit0与日志另存。

### 14.27 独立四足接触后代理评价器

2026-10-13，SYNTHETIC_POSTCAPTURE_EVALUATOR_QUALIFIED。新增test-only evaluator直接复用原首触前plant，最早closing足gap过零事件来自actual executed state；触后四足非吸引Kelvin–Voigt/Coulomb力及力臂力矩推进13维COM/q/实际omega，不做nominal/GT endpoint注入、投影或reset。合成参数范围和实际rate响应假设显式冻结，不作为实机物理资格。

新4GTest和原plant12GTest/2CTest、独立Python完整重放均退出0。27条h/h2/h4轨迹56085实际宏步、40548触后步、88826真正采用内部RK4段/18首次事件；最大state2.414e−11、force2.920e−9N、积分1.860e−11、event6.985e−13s、能量平衡2.204e−10J、角动量1.453e−13，所有原冻结门通过。15条SURROGATE_SETTLE_CRITERION_MET、6 NO_TOUCH、3 WINDOW_OUTSIDE、3 OUTSIDE_DECK_FIRST_CROSSING仅评价器fixture分类，landing_success均null。

首次fixed-step独立能量.019853J>.001及收敛FAIL保留，数值细分/步倍增/局部能量检查修复后独立通过；原REBOUND错误期望与LOW_SPEED真实再接触均保留。原实际末态输入来自method3/STATIC真正terminal末步及固定T1014.55s，其原cache续1s各分辨率NO_TOUCH；未换T/未取恢复状态。完整reaction impulse含驻留支反力，不能当首次impact J比较。封存125MB、191必要文件，RUN build/contact_postcapture_evaluator_20261012；[报告](../results/CONTACT_POSTCAPTURE_EVALUATOR_VALIDATION.md)/[复现](../guides/CONTACT_POSTCAPTURE_EVALUATOR_BUILD.md)。owner允许的实际接触续段、首次触地窗口/状态残差及完整任务未集成，原禁令、realH0和GOAL ACTIVE保持。

### 14.28 当前源码安全包回归

2026-10-13，SAFE_CPP_PACKAGE_CURRENT_SNAPSHOT_VERIFIED。最新冷预留/history核心snapshot在新空shm隔离colcon Release构建与安全33 CTest/571 GTest实际通过，colcon604为571用例+33包装，0error/failure/skip；独立解析XML确认。368源码/77编译单元/1263依赖和33测试/30运行库SHA、旧932项证据保护通过，禁止launch/flight的测试选择保持。shm执行探针确认本机无noexec，没有改mount。附加ldd漏ROS setup的诊断FAIL原样保留，按实际完整setup的新库检查通过；未重跑/替换旧测试。

15.021MiB持久raw archive的2483成员逐项验证，加43文件metadata archive；RUN build/contact_current_safe_package_20261013及[报告](../results/CONTACT_CURRENT_SAFE_PACKAGE_VALIDATION.md)。该包未注册acados/共同任务runner，不替代各离线实际重放；后续观测域或恢复重入改动必须再验证相关模块，不能把此snapshot PASS扩大为未来源码。全部旧FAIL/dirty/index/HEAD及运行禁令保持，GOAL ACTIVE、离线未ACHIEVED。

### 14.29 观测预测连续输入桥

2026-10-13，OBSERVED_SIMULATION_CONTINUOUS_INPUT_BRIDGE_VERIFIED_UNCONSUMED。同封存995仿真episode的597995 origin流式检查、原21均值重建最大8.88e−16。预注册各场景最低testseed的固定5×601帧，2005合格/H1、1000拒绝/H0，403005 dense201点；全60100端点保留，其中40100合格端点因原位置球≥51.998mm而必要robust捕获集为空，不减noise/球/原10mm门。

连续mean采用原CA和逐.05s midpoint Exp coarse节点，每段锚定原q_j；球用全canonical motion 2m/s、5m/s²、3rad/s、1rad/s²和原端点球扩张，计入实际右中心偏差及SO3 left Jacobian路径界。独立全部dense/四渠道offgrid重算通过，最大mean2.22e−16、bounds5.55e−17；四新GTest、原estimator11及joint数学3通过。未来tick301观测实际修改后≤300的原估计/packet/dense/endpoint逐字节不变；unknown artifact全H0，无效NaN suffix退出2并保留forensic输入/部分输出。

新derived proof SHA bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b只表示原simulation episode-grid事件与给定whole-motion下的条件连续传播。原统计artifact1410/qualification d7的continuous=false/execution=false及字节不改，real_H0、runtime/execution残差/真实contact概率仍未资格化。输入桥封存时source DTO尚未接控制消费者，无witness/command/plantadvance；后续显式仿真消费接口已完成数学验收，见§14.30，同观测共同任务的实际负结果见§14.32。

RUN build/contact_observed_prediction_20261012，64原始成员/372184148B逐SHA验证，133317672B完整archive持久保存于RUN，SHA f7ad505a1449e5dfbf49862d135cf26bf589412b50605990e25d73d5f6a0b0da；原72 artifact、9源码/566依赖、旧39+83 artifact保持。[输入桥理论](CONTACT_OBSERVED_PREDICTION_INPUT.md)/[复现](../guides/CONTACT_OBSERVED_PREDICTION_BUILD.md)。全部运行禁令和旧FAIL保持，GOAL ACTIVE、离线未ACHIEVED。

### 14.30 仿真联合连续集合的显式离线消费

2026-10-13，PASS_OFFLINE_SOURCE_CONSUMPTION。新增独立simulation purpose/scope/domain及expected-derived-proof，原Known默认不变、Runtime/ROS拒绝；source必须current-update age0、H≤1及caps=(2,5,3,1)，原统计artifact与qualification字节保持。false-known estimated-node合同仅接受唯一proof、原21-node/unit/time/grid门；NED→deck角速度按同源inverse逐字段比较，不加epsilon。loader实际核原995共享七文件、bundle/export SHA，位置球floor51.998mm拒绝零球伪标。原10mm捕获厚度不变，只有新purpose在guard.prepare后用2ρ>10mm的必要条件返回ROBUST_GAP_NECESSARY_SET_EMPTY，无solver结果/witness/命令伪填。

新9GTest、两完整3005-origin数学分支和独立重放通过；每分支403005点/60100原供应端点/40100合格端点必要空集完整。固定first-state的1492硬path拒绝保持；另当前estimated-mean+.202m纯数学fixture不推进plant/不替换失败实际输入。原absolute H尾点舍入造成16源只19eligible，原门不变。related15/delay2/terminal22全部实际通过；新scope安全33目标/571GTest/604colcon无error/failure/skip，精确源码snapshot独立于此前包。

所有旧scope/roundtrip、false-known、zero-ball、fixed-state、诊断workflow超50ms及取证错误FAIL保持；诊断77/89ms含JSON序列化，纯solver为21.424/33.163ms，不是完整周期资格。RUN build/contact_simulation_joint_consumption_20261013，157编译单元/1631源码依赖/80运行依赖；持久raw161170628B，SHA93638d518db2e258f15cf641cb2103b0ecac8c47e6e7ce4007e8cbde34fe6db6，6233路径含604同字节硬链接逐成员核验通过，实际恢复另存核验记录。[报告](../results/CONTACT_SIMULATION_JOINT_CONSUMPTION_VALIDATION.md)/[构建](../guides/CONTACT_SIMULATION_JOINT_CONSUMPTION_BUILD.md)。无实际触地，原stats continuous/execution资格不改，realH0、runtime=false，GOAL ACTIVE。

### 14.31 连续恢复后的真实再次提交

2026-10-13，新known-synthetic/FULL有限协议实际9用例和独立重放通过。五原运动都实际采用第二段命令、到达第二预先固定Tc并完成第二恢复/ACK；四负例为无第二机会、缺POSITION反馈、ACK超时及手动中止。保持原30s、20端点、.5s WAIT、.8s RECOVER、50ms和39/42门；继续与delay默认OFF，软搜索budget/cursor默认0，pending/prepared_request仅精确保存真实offset1求解输入，深复制计时。旧cache/native/reference/积分不在ACK时重置，未采用pending不能当warm donor。

实际29180小步/224terminal/77恢复/62dispatch与receipt/13ACK、2399候选状态独立通过原门。最终2813周期含9结束当周期，mean/P95/P99/max=.886813/6.748219/20.322091/35.359242ms，0miss；9段actual/native与前delayed逐字节同，不算新held-out输入。正常native90个path负样本保持，terminal/recovery原门负样本0。先前四累计deadline、HEAVE第二COMMIT无第二采用、19未采用raw4、非法JSON与独立读者/压缩IO FAIL全部保留。

RUN build/contact_recovery_recommit_20261013，104相关GTest、原机会恢复12GTest与直接独立重放通过；持久标准raw档案185186932B、SHA789155e7fad31eeb7237388cb067905920aadc387c8679075dc3dd2468ca1c8f，8903 payload及12000同源外部路径逐项核对，20806文件实际完整同名恢复通过；metadata另存SHA297b9964e123682d0836fbd97587fab82870b354e0e1517b4c7553c964ddd3f8。[报告](../results/CONTACT_RECOVERY_RECOMMIT_VALIDATION.md)/[复现](../guides/CONTACT_RECOVERY_RECOMMIT_BUILD.md)。本资格只覆盖明确known域，观测统计输入恢复重入、非对齐抖动/执行残差及真实first-touch仍未验收，无着陆/WCET声明，GOAL ACTIVE。

### 14.32 同一封存观测源的完整共同任务负结果

2026-10-13，MISSION_BUDGET_BEFORE_TEST_HEIGHT。固定五test身份×三冻结baseline与P-FULL，共20任务，原5m初态/33物理/noise/dropout/30s预算与所有门保持。actual和完整独立重放退出0仅证明数据完整性：123840实际小步/12000native采用/12000源身份，独立plant4.423e−13、39/42及误差指标4.547e−13、COM→B8.882e−16、nativefloat8.771e−7，均在原门内。

20组全BUDGET_EXPIRED，planning/terminal/recovery均0；五P-FULL实际Track→Wait→Descend，但原1s连续窗口受观测失效/年龄/速度/xy门反复重置，只89–108/600tick打开，30s最终高度参考2.33–2.80m>原TestHeight=.5m。没有恒定normal反向或tilt映射错误，不能将数学fixture当这些任务已调用window/NMPC。完整12000approach周期max.971754ms/0miss不证明未调用模块或WCET。正常approach原slew违规6952样本单列，footbox/绝对control/姿态/qnorm违规0；123840个terminal42拒绝只为沿途诊断，无实际terminal采用。

source4GTest与独立3005源/403005点映射通过，442非零age的CV只加原.1s lead，invalid清mean，真实visual freshness/age保持；零cov仅旧有限性占位。旧warm-reset、locked-WAIT和证据覆盖拒绝FAIL保持，不能称全部冻结回归通过。RUN build/contact_observed_common_20261013，实际前11源码及803编译依赖SHA、126项目依赖字节快照；全部轨迹/误差/39/42/失败/结束周期统计及完整持久封存保留；raw档案81556452B、SHAda47eddd28484188d968d01f32ed6ceb7e4fa6a9a3ba0c4d8fbdaa12f6489f1c，370 logical/532988064B实际完整同名写入并读SHA核验通过，原ENOSPC临时恢复FAIL另存。[报告](../results/CONTACT_OBSERVED_COMMON_VALIDATION.md)/[构建](../guides/CONTACT_OBSERVED_COMMON_BUILD.md)。观测驱动完整终端链未验收，realH0、runtime/execution=false、原禁令与GOAL ACTIVE保持。

本轮持久存储核验：旧120episode两个完成dataset的26文件全部SHA核对，仅14份同字节副本采用标准硬链接去重，所有文件路径/内容/SHA/原FAIL保留并重新核验，释放1148014367B；未修改任何原archive。新重放仍使用新目录，不写封存只读数据。RUN内storage_deduplication_evidence.tar.gz的5成员核验通过，SHA75c80ad51d81ced453582ea125bfd3532313c5a169959ccbeb567cb22a964e93，完整old inode/mtime与SHA ledger保留。

### 14.33 共同任务终止周期的完整重测

2026-10-13，COMPLETE_PERIOD_RECORDING_VERIFIED。默认OFF test-only记录修复结束ACK遗漏，不改变控制/plant/门。新原48任务actual2/2及独立全量重放退出0；17059完整tick周期含25最终ACK，mean/P95/P99/max=.333308/.195615/10.405726/42.327485ms，0个>50ms。原588MB档案完整SHA验证，3600source、48actual、48native及15未提交trial共3711物理文件逐字节同；原FAIL保留，本次0miss不是新heldout/WCET或包含上游预测生成的完整链耗时。

实际176712步/450terminal/125recover/1200恢复步/4275候选；500raw0，25恢复无触地/15模型域/8预算，正常native49890负样本保持，恢复原门负样本0。454源码/780编译依赖/10运行库及48metrics/192timing完整保存。持久差异标准档案97128712B、SHAf8c3bacd4e6f31d092ce964bab9fa4ad3790897f54f911e583a63f0f8572346c，6267文件含5707raw实际完整同名恢复和重新读SHA通过。RUN build/contact_common_period_recording_20261013，[报告](../results/CONTACT_COMMON_PERIOD_RECORDING_VALIDATION.md)/[构建](../guides/CONTACT_COMMON_PERIOD_RECORDING_BUILD.md)。原遗漏ACK的完整50ms资格撤回保持，无触地/landing声明，GOAL ACTIVE、离线未ACHIEVED。

### 14.34 同源观测预测的明确名义消费对照

2026-10-13，OBSERVED_NOMINAL_SOURCE_CONSUMPTION_WITH_DEADLINE_FAILS。新增immutable offline nominal purpose，复用原joint源/proof/domain/floor/age0/H≤1验证；只在接纳/转换后清effective deck预测四误差，原packet/均值/四球不改，UAV/control/previous/time/whole-motion与所有门保留。candidate/witness用途独占、原Full必要空集不跳，Runtime/ROS/unknown/H0/零球/stale/未来age0仍拒绝；general/delay及观测callback透传，不能回落Known/GT。

新7GTest与独立804配对输入/60实际迭代状态/200连续cell通过，原source转换差0、39/42差7.105428e−14、实际iterate动力学2.263377e−12。Full同源输入必要空集且0solver/witness；名义同源实际raw0/Bound并保留原201源，但53.847253与50.784741ms两完整candidate工作流FAIL保持，无50ms控制资格、命令/actual contact或概率声明。

新五P-DET完整实际/独立通过仅数据完整性，30960actual/3000native/source，五MISSION_BUDGET_BEFORE_TEST_HEIGHT，0planning/terminal/recovery；与旧P-FULL五steps/五native十文件字节同。1332正常native slew负样本和30960沿途terminal拒绝保留，3000approach周期max.282459ms/0miss只该边界。旧20默认Full/冻结baseline完整独立reader回归也通过，不是重跑baseline；原预算FAIL保持。

14 hierarchy、Full9、delay2/独立通过，新安全33/571GTest/604colcon通过且0error/failure/skip；未改terminal22独立旧证据以30原编译单元/662传递依赖SHA核对复用，没有重新运行22。before/current source、306实际对象/1424 current依赖/37独立运行库及33包test运行库、命令/退出/log/所有配置和测试FAIL保持，392是配置编译命令而非实际编译数。持久raw72795484B、SHA83cf0e9e0d35bdf2e016af4938a83a15c6447d74df36bb3aa7e988ebd4a5a257，2271 payload/653749271B实际同名写入/fsync/重新读SHA通过。RUN build/contact_observed_nominal_20261013，[报告](../results/CONTACT_OBSERVED_NOMINAL_CONSUMPTION_VALIDATION.md)/[构建](../guides/CONTACT_OBSERVED_NOMINAL_CONSUMPTION_BUILD.md)。原五来源已看回归，closed-loop资格和新独立controller test待NEXT验收；realH0/runtime=false，GOAL ACTIVE、离线未ACHIEVED。

### 14.35 控制器独立development观测与预测数据

2026-10-13，CONTROLLER_DEVELOPMENT_SOURCE_REPLAYED_UNCONSUMED。新增显式sensor-only development入口，原canonical五profile/30s/.05/旧bounded-uniform noise与完整dropout不改；五seed1100000001..1100400001与旧1115身份完全分离，新controller test未生成。实际3005观测/3005origin/1997supported/278invalid/57267有效预测残差；标准mt19937及18035 uint32/noise/visibility/truth/body全部独立重算，最大2.220446e−16。原Estimator config2与before binary同输入完整输出逐字节相等、11GTest通过；旧legacy三文件字节同，原artifact1410/qualification d7不改不重拟合。

入口缺失/覆盖拒绝/新test入口禁用/独立读者初始scene解析FAIL保存。source尚未登记新derived-proof/guard/控制消费，不拿旧五test bdc标签授权。持久档案14816316B、SHA9444969b1f61db258e500e0d9397844576301400693e8e3979a92afb414f90c1，85 payload实际完整同名写入/读SHA通过；RUN build/contact_controller_development_source_20261013，[报告](../results/CONTACT_CONTROLLER_DEVELOPMENT_SOURCE_VALIDATION.md)/[构建](../guides/CONTACT_CONTROLLER_DEVELOPMENT_SOURCE_BUILD.md)。realH0/runtime=false，GOAL ACTIVE、离线未ACHIEVED。

### 14.36 观测forecast的同源身份绑定

2026-10-13，OBSERVED_FORECAST_TRACE_ID_BINDING_FIXED。原adapter给packet统计kind id、给trajectory具体episode provenance，导致Full/nominal同输入实际前端InvalidInput、零backend；旧共同任务未到terminal而漏检。共享一行令packet id=trajectory provenance，artifact/proof/原四球/201均值/stamp/H/epoch/33物理/所有门不改。原FAIL保存，两个request及201源点before/after逐字节相等，只packet trace id修复。

新actual及独立通过：Full原必要空集/0solver，nominal原非零执行误差raw0/Bound/私有witness，60真实迭代状态最大独立2.462325e−12、200连续cell min path1.559257e−5/min terminal.001272116，零command/plant。50.026162ms>50ms新workflow FAIL保持，不能称控制采用或着陆。相关source4 GTest与独立3005frames/403005points/60100endpoints通过；273invalid/442非零age/534固定state拒绝/16严格H尾点保留。

持久raw1878612B、SHA58c392a194a17d32cd495371da3257076eb55efd69775add1af2d32abfff2c10，163 payload实际完整同名恢复/读SHA通过。RUN build/contact_observed_forecast_binding_20261013，[报告](../results/CONTACT_OBSERVED_FORECAST_BINDING_VALIDATION.md)/[构建](../guides/CONTACT_OBSERVED_FORECAST_BINDING_BUILD.md)。该修复归adapter新snapshot，原core/冻结baseline未改；新的development source尚待新proof接纳和接近/cache实现，GOAL ACTIVE，离线未ACHIEVED。

### 14.37 独立development源的连续预测与消费

2026-10-14，CONTROLLER_DEVELOPMENT_SOURCE_CONSUMPTION_VERIFIED_WITH_DEADLINE_FAIL。原canonical域同noise/dropout/20Hz/30s/exact odometry/原Estimator config2，独立五development来源export及完整propagation核验通过，原statistical artifact/qualification flags及字节不改、不生成新controller test。3005 origin/1997 H1/1008 H0、401397 dense点和60100全部端点保持；独立mean最大2.220446e−16/球5.551115e−17，未来301以后的观测修改不影响此前估计/payload/dense/endpoint byte，unknown/NaN负例保存。

新proof SHA c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5绑定来源/域/原statistical与独立连续证据；只为两个固定proof/身份表注册，旧bdc/Known默认不变、Runtime/ROS仍拒绝。guard/finite false-known/candidate/general/delay/Source/forecast一致透传，51.998mm floor、age0/H≤1/caps与原39/42不改，Role混用/零球/非unit/超时/未知contract拒绝。Python消费入口先核完整source/export/proof SHA，不用label替代认证。

新3实际GTest+finite边界1组、独立6010配对输入/60实际solver状态/200连续cell通过；39/42最大8.881784e−15，实际state动力学1.184164e−11，min path.000121794764/min terminal.00139308515。Full必要空集/0solver，Nominal数学fixture actual raw0/Bound，但工作流60.474485ms>50ms新FAIL完整保存；零command/plant，无controller实际接近/着陆资格。15旧Full/window等入口、delay2/独立、old Source4/完整独立与新安全33/571/604colcon通过，0error/failure/skip。242对象/1422 current依赖/源码及运行库记录。原低层22未本轮重跑，新contract七边界与真实求解另测，不扩大旧snapshot。

RUN build/contact_controller_prediction_input_20261013，[报告](../results/CONTACT_CONTROLLER_PREDICTION_INPUT_VALIDATION.md)/[构建](../guides/CONTACT_CONTROLLER_PREDICTION_INPUT_BUILD.md)。完整持久标准raw154134976B、SHA3f56908b497b0d59d8557d17bb859bb3b500bf1090124f0aa2faccf3fe2feccd，2047 payload/903775441B实际完整同名写入/fsync/读SHA核验通过；current primitive验证不等于完整控制任务。接近/H0/cache/恢复/新独立controller评价仍待NEXT；仿真统计条件不是真实概率，realH0/runtime/execution=false、GOAL ACTIVE、离线未ACHIEVED。

### 14.38 Development观测预测的实际接近与有限缓存

2026-10-14，OBSERVED_APPROACH_REPLAYED_WITH_FINITE_SOURCE_ABORTS_AND_KNOWN_REGRESSION_FAILS。新增test-only proposed接近，复用原Rule/MotionPredictor/下降/native，保留原控制球投影及原Continuous Coverage；冻结baseline/core/原球/所有门不改。五原development源实际及全量独立退出0：11369执行步/799新控制/193合格H0缓存周期/101未资格bootstrap，275完整1s footprint负结果原样另存，另验较短完整前缀；actual逐步39负样本0，11369 terminal全拒绝、0terminal命令。全部五任务在原长失效的10.85–10.95s耗尽H≤1缓存后有限中止，高度参考1.412–1.468m，无reset或新未来source。

独立159800完整cells/310990 Decimal cell checks、actual exact-ZOH/native/39/42及799测量/下降参考通过；margin差1.364242e−12、actual state8.881784e−16、actual metrics4.547474e−13、native float2.980232e−8。1098控制决策周期含5结束tick mean/P95/P99/max=5.900929/9.406510/9.752680/14.435600ms、0miss；799新请求子集mean8.109037ms。上游sensor/estimator/export/Source初始化与事件输出末尾/plant不在此API内，不能当完整链计时或覆盖原超时。

相关native9/Coverage23/rollout18及float reader通过；原vertical/bridge各1GTest FAIL、ideal-double FAIL完整复现，CTest4pass/3fail/2依赖skip，两个直接独立旧任务reader数据通过仍保留原locked WAIT、reset-fresh和native-double安全FAIL。没有改冻结输入/断言，不称全回归通过；另在全新目录实际colcon build/test/test-result完成33审计C++/571GTest/604colcon，0error/failure/skip；新两test为单独入口，不混入包级计数。低层22未本轮重跑仍归旧snapshot。单独接近54对象/819依赖和运行库/6binary/10库、package77对象/1263依赖/33binary/30库分别记录。

RUN build/contact_observed_approach_execution_20261014，[报告](../results/CONTACT_OBSERVED_APPROACH_EXECUTION_VALIDATION.md)/[构建](../guides/CONTACT_OBSERVED_APPROACH_EXECUTION_BUILD.md)。主持久raw77039804B、SHA062b5dbbd544e50534d6c66ce4dc804a957472e8dab194a9e1de306645a100b3，1436文件实际完整写入/fsync/读SHA通过；追加package档案8048632B、SHA4b8c176730bf330b31a538ae76ddd1785863fd99c1fd95b19e7742526ff2a6a7，1043文件实际完整写入/fsync/读SHA通过。仅development接近数据，无一般终端窗口/COMMIT/NMPC/RECOVER/触地或概率资格；realH0，完整链仍未验收，GOAL ACTIVE、离线未ACHIEVED。

### 14.39 原恢复后冷QP失败的同输入修复

2026-10-14，SAME_REQUEST_COLD_QP_FAILURES_REPAIRED_AND_EXECUTION_REPLAYED。原19validation raw4+bounded HEAVE同20 actual request逐SHA恢复，未改core前FIXED/MERIT40次皆首QP/alpha0失败。已有explicit fixed nominal冷QP失败后仅有界一次全reset与同请求有界制动冷rollout；失败iterate不作seed，默认MERIT/single-call/N1/validated refinement不变，39/42/100iter/KKT/动态/50ms/1s累计门不改。原20 raw4 first attempts及默认MERIT失败保持。

20新solver raw0/validated、独立323初值/323解通过，seed差7.105427e−15/exact7.767191e−11；再按原source/offset1传播球送同20原请求完整Candidate/Coverage，20Bound、3230cell独立通过，margin差2.825518e−14，complete candidate max38.375524ms/0miss；纯probe0command/plant。边界检查无future泄漏/失败清history/single-call/N1通过。

实际原五motion/四fault的9任务及完整独立通过，3000 source原字节同；29326步/247terminal/81recovery/13ack/85dispatch与receipt/3069候选状态，五motion两Tc/两恢复，四故障有限退出。正常native90负样本保持、recovery/终端门违规0。2827完整周期含结束mean/P95/P99/max=.891050/6.685573/20.890013/37.267194ms，0miss；只是已列known有限域，不覆盖原deadline或上游生成。actual_touchdown=false/landing_success=null。

相关13窗口/owner/coverage入口通过；独立低层22首次18pass/4缺运行库启动FAIL保留，原env后四项分别pass；新fixedROLL/HEAVE/prereplay通过。新安全colcon33/571GTest/604通过，排除launch/flight。fixture旧schema/namespace/来源锚点三类新FAIL保存，不修改原输入。129实际对象/860依赖最终SHA复核相等。RUN build/contact_recommit_cold_initialization_20261014，[报告](../results/CONTACT_RECOMMIT_COLD_INITIALIZATION_VALIDATION.md)/[构建](../guides/CONTACT_RECOMMIT_COLD_INITIALIZATION_BUILD.md)。持久主差异档案151658352B、SHA2260457e94969b6dc63b05eebbf1bc7cc6d1defcb935c91c799aafff4deece7f，12316逻辑文件/2732988621字节逐文件实际写入/fsync/读SHA通过，含5344payload/3801别名/3171旧成员引用；依赖原93638d档案不改。package8195844B、SHA95ee54231bf38ce6dc3fb21f29e2dd793750dc7e4481651b6a436130a4409333，1112文件/70399368字节同样通过。两者未同时保留全数据目录，完整保留恢复分支未作全量同时测试。首次ENOSPC/exit1/181264384B不完整压缩件SHA836e18及日志完整持久保留，逐SHA恢复后只回收自身旧输出重复副本，旧archive与FAIL仍可恢复。真实H0/原stats不改，观测续接/其余numerics/公平first-touch/上游完整time仍欠，GOAL ACTIVE、离线未ACHIEVED。

### 14.40 当前初始化策略下的三目标共同执行矩阵

2026-10-14，CURRENT_THREE_OBJECTIVE_MATRIX_REPLAYED_WITH_REMAINING_FAILURES。直接复用CommonContactMission/原reader，保留原三臂cold-gap OFF配置，仅新目录和已验证结束周期录制；无控制源码或基线改动。FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY各48实际及全量独立退出0，3600源/723600点三臂与原输入字节同、每臂51个冻结baseline native/step/trial文件字节同；三个实际链接库的54生成文件SHA分别不变，419执行前源码文件相同。

三臂实际步175407/174813/176234，terminal采用360/309/414，恢复采用100/98/119，恢复路径违规各0；完整周期miss5/7/2，max132.766759/191.050414/53.034929ms。总526454步/1083terminal/317recovery/3056恢复步/10311候选状态，正常native149670路径负样本保持。TRACKING A-ATT与IMPACT A-PRED均前三运动各18terminal后恢复、ROLL/COMBINED完整时限FAIL，FULL五A-CP完整时限FAIL保持，不由其他ON实验覆盖。1259独立diagnostic最终1253raw0/6raw4，六为TRACKING A-ATT ROLL tick271短N6..1，N6..2制动冷仍失败，原attempt/input均保存，未推断不可行。旧九raw2及全部FAIL仍保留。

50824完整周期含实际结束/迟到拒绝 mean/P95/P99/max=.307397/.183109/8.529333/191.050414ms、14miss；window1280/solver1259/backend1259及3798全样本重读archive核原每臂统计完全相同。只是原controller边界，不包含上游源/观测估计/plant或退出大导出，不宣称WCET、触地/真实概率。actual_touchdown=false/landing_success=null。

各35objects/780deps/2binary/10runtime libs记录；三个period实际回归通过。未改变源码，按419 source/1263 package及原860依赖SHA相等复用13相关/22覆盖/33-571-604旧安全包检查，没有宣称本轮重跑。RUN `build/contact_objective_common_execution_20261014`，[报告](../results/CONTACT_OBJECTIVE_COMMON_EXECUTION_VALIDATION.md)/[构建](../guides/CONTACT_OBJECTIVE_COMMON_EXECUTION_BUILD.md)，完整144指标、误差/约束/失败分类、50824周期及3798子边界样本交付。三个标准持久档案full/tracking/impact为240906940/228065500/269454420B，SHA3cc5d2800dc2d3d80bffdb07bfc6fbcec8258b872f9fafeab697b07eb64e7f6c / 4f8ae3c1269ead4d1b4b8bdd6fe5b7c5833b6aba30585550536aa10a2a0f34cd / 73ff958ef00d5e9224f06277a9f1f1b5ef7791ecc936d61a49810ed12d3d6ac4，5722/5574/5934文件实际逐文件写入/fsync/读SHA通过，非全量同时展开。仅回收精确可从原不变archive恢复的自身输出副本，旧FAIL/input持久字节不改。剩余14时限/6数值/观测链/实际first-touch仍未完成，realH0、GOAL ACTIVE、离线未ACHIEVED。

### 14.41 四足速度约束下的必要竖直可达性

2026-10-15，VERTICAL_CAPTURE_NECESSARY_EXCLUSION_VERIFIED_WITH_COMPLETE_PERIOD_FAILS。Candidate原prepare/3D球后、solver前新增zero-time-ball/upright RK4域的必要竖直松弛，保留原3D字段/所有物理及39/42/KKT/动力学/50ms门。原六TRACKING A-ATT ROLL tick271 N6..1请求不改，独立Decimal70/10个Fraction LP顶点问题验证最小实际分离.007903204717m，0backend/command/plant；适用域外未排除不授权。新5GTest及同输入独立重放通过，不声称全域formal或真实概率。

当前三目标库各48任务实际及全量独立通过，三臂3600源/723600点与原输入相同、各51冻结baseline文件字节同、各54生成模型文件不改。526715执行步/1101接触前terminal/322recovery/3104恢复步，恢复路径违规0；正常native149670负样本仍保留。1272实际solver最终诊断raw0，另1101 accepted副本不混计。50849完整周期mean/P95/P99/max=.303483/.182393/8.482848/170.844052ms、13miss；window/solver/backend1300/1272/1272，3844子样本从持久档案重读核原统计。计时仍原controller边界，不含上游/plant/末尾大导出，不是WCET。FULL/TRACKING各五A-CONTACT、TRACKING A-ATT ROLL/COMBINED、IMPACT A-PRED COMBINED超时保持。IMPACT本轮耗时改变一终止分支，不覆盖旧14miss/原六raw4或其他历史FAIL，不推断统计收益。

相关12项首次11pass/1readerFAIL，修正独立读者读取原球后直接重放通过，整次exit8保留；两旧GTest只更新同短输入的必要排除预期并强化无backend/正分离。新低层22实际全通过；隔离包首次构建中断后同源码/命令续建及33审计C++/571GTest/604colcon通过、0error/failure/skip。编译对象/依赖/运行库、全部输入/轨迹/约束/失败/计时及初始测试、存储、环境FAIL保存。三标准共同档案5722/5562/6008文件，模块4185/安全包1844文件，均实际逐文件写入/fsync/读SHA通过；只回收已验证自身重复副本，保留旧证据原逻辑路径与SHA。RUN build/contact_vertical_capture_reachability_20261014，[报告](../results/CONTACT_VERTICAL_CAPTURE_REACHABILITY_VALIDATION.md)/[构建](../guides/CONTACT_VERTICAL_CAPTURE_REACHABILITY_BUILD.md)，完整封存见RUN seal_complete.json。13超时、观测链续接/新独立controller/真实命令首次接触仍待验收；actual_touchdown=false/landing_success=null/realH0/runtime=false，GOAL ACTIVE、离线未ACHIEVED。

### 14.42 有限机会调度与Center冷预留共同任务

2026-10-15，BOUNDED_COMMON_SEARCH_REPLAYED_WITH_TWO_DEADLINES_AND_FIVE_NUMERICAL_FAILURES。common test runner新增显式默认OFF的有限搜索选择，复用原WAIT每tick最多2尝试/轮转、pending/Tc锁定与Center冷预留；共享Candidate/window/solver/owner/native、模型及所有39/42/KKT/动力学/50ms门不改。三臂各48实际任务、原全量动力学/约束独立重放与新调度核验通过；3600源/723600点及75首请求字节同原，每臂51冻结baseline文件字节同，三种实际链接库各54生成文件不变。

529505实际步/1271接触前terminal/386recovery/3727恢复步、恢复路径违规0，正常native149670负样本保留。FULL/TRACKING/IMPACT分别450/407/414 terminal，完整周期17059/17044/17013，miss0/0/2、max42.243948/38.339781/52.489204ms。总51116周期mean/P95/P99/max=.314543/.197040/9.575141/52.489204ms，window/solver/backend1503/1443/1443共4389子样本从档案重读核统计。只是原controller边界，不含上游/plant/末尾导出，不是WCET。全部30060端点记录中1448 TRIED/28612 UNTRIED、1428自然过期，未试不判不可行。

IMPACT A-PRED ROLL/COMBINED首N20各一次端点内nominal+两refine共3真实求解仍完整超时，不能靠减少另一个端点解决。TRACKING最终5 raw4为四Center N1及A-ATT ROLL N6；另21 raw0仍原门拒绝（18 terminal硬约束/1原始负gap/2预留lower），全部26 SolverRejected及5 Unreachable保持。原失败request/result逐SHA另存；原13/14/六短域和全部历史FAIL不覆盖。当前模块未满足全组三臂0完整周期超时目标，未以raw0当物理PASS。

新调度6种篡改自检及三臂记录核验通过；预算3 GTest/window任务共2 CTest、新三period回归通过，非法配置2项在common binary构建前拒绝。初始读者成功reason/数值flag误判及重复输出路径FAIL保留。原低层22/安全33-571-604仅在90对象/707依赖/35binary/11库及77对象/1263依赖/33binary/30库SHA相同范围复用，未宣称重跑；本轮各35对象/780依赖/2binary/10库与新回归37对象/781依赖另记。

RUN build/contact_bounded_common_search_20261015，[报告](../results/CONTACT_BOUNDED_COMMON_SEARCH_VALIDATION.md)/[构建](../guides/CONTACT_BOUNDED_COMMON_SEARCH_BUILD.md)。三标准档案6082/5958/5934文件及辅助725文件已实际逐文件写入/fsync/读SHA通过，只回收已验证自身重复输出，旧FAIL/dirty/冻结baseline保持；完整metadata/收据见RUN seal_complete.json。当前2完整超时、5 raw4及其他原门拒绝待同输入分析，观测恢复/新独立controller/实际首次接触仍未验收；actual_touchdown=false/landing_success=null/realH0/runtime=false，GOAL ACTIVE、完整离线未ACHIEVED。


### 14.43 保持预测冷预留共同任务

2026-10-15，当前非certifying初值按原mean法向平移/误差尺度与角速度球选择，显式common配置扩至A-PRED；所有原硬约束、20端点、两次预算与50ms保持。三库45首请求独立重放、A-PRED15/15 Bound；全seed空区间raw4、path-only超时、TRACKING HEAVE回归及修正前全部FAIL保持。

三臂144实际任务、529777执行步、1289接触前terminal/391recovery、恢复违规0，正常native149670负样本保持。3600源/723600点、75首请求和每臂51冻结baseline字节同原。51142完整周期mean/P95/P99/max=0.318697/0.196901/9.843579/54.448765ms，1miss；仍有5个原输入raw非零及其它原门拒绝，不把raw0当物理PASS。该计时不含上游/plant/末尾导出，不是WCET。

新12相关实际/独立回归、三period及安全33/571/604通过；各对象/依赖/运行库精确SHA另存，未宣称重跑原低层22。完整轨迹/失败/计时、源快照、命令/配置/退出码/日志SHA及五主档案均实际逐文件恢复核SHA，通过后仅回收自身重复输出。RUN build/contact_held_prediction_cold_reservation_20261015，[报告](../results/CONTACT_HELD_PREDICTION_COLD_RESERVATION_VALIDATION.md)/[构建](../guides/CONTACT_HELD_PREDICTION_COLD_RESERVATION_BUILD.md)，最终metadata/收据另存。已见开发域不是未见测试；连续观测恢复、未见controller、上游时限与真实采用仿真命令首次接触/驻留待验收。actual_touchdown=false/landing_success=null/realH0/runtime=false，所有禁令不变，GOAL ACTIVE、完整离线未ACHIEVED。

### 14.44 冻结确认周期与实际相邻预留下界

2026-10-15，原IMPACT A-PRED COMBINED tick272保持原request字节、actual previous及有序实际donor；仅显式held冷预留允许相邻已完整验证witness的lower移位/max作非认证初值，previous不匹配仍RESET_COLD，不复用控制/primal或证书。该请求从3次求解减为1次，完整共同周期54.448765→22.825613ms；原600 source/120600点的一项完整任务297周期mean/P95/P99/max=0.676875/4.175669/12.231331/48.162693ms、0miss。18 terminal及5恢复命令被实际消费，3079小步独立重放，恢复违规0，正常native10个负样本保留；止于RECOVERED_NO_TOUCHDOWN，不是着陆成功，也不能外推新144组均通过。

123冻结请求、10850 coverage cells、761曲率事件及原lower/actual previous独立核验；原TRACKING负gap276获原门Bound，5 raw4及20原门拒绝仍FAIL。四Center N1已独立定位到固定入口gap与refinement下界矛盾，仅证明内层构造问题，不证明原物理不可行。prefix全4N维谱/rho门保持；仅诊断复制/前缀/更复杂分块的中间超时和全部FAIL保留，分块版未采用。reset/失败/序号跳变保持原cold；新4个低层/独立、12相关及包33/571/604通过，不宣称原低层22全部重跑。

RUN build/contact_frozen_confirmation_20261015，源码/对象/依赖/实际库、全轨迹/计时/失败及恢复SHA见[报告](../results/CONTACT_FROZEN_CONFIRMATION_VALIDATION.md)、[构建](../guides/CONTACT_FROZEN_CONFIRMATION_BUILD.md)和[证据索引](../results/CONTACT_FROZEN_CONFIRMATION_EVIDENCE_INDEX.json)。该计时不含上游/plant/任务后导出，仍非WCET；已见开发域不是未见controller测试或真实概率。完整三目标矩阵、N1/A-ATT/其余拒绝、粗传感器长失效恢复、异步时延、完整上游和真正首次接触/反弹/驻留待完成。GT边界与全部运行禁令保持，完整离线未ACHIEVED、GOAL ACTIVE。


### 14.45 固定入口预留与四个原N1

2026-10-15，共享advance仅对第0节点已有足够coverage的纯状态行保留已提交lower，避免推力增量收紧时把不可改变的入口gap下界外推成内层矛盾。39/42、strict gap、KKT/动力学/50ms、原误差球/物理参数、所有控制/后续/terminal原公式均保持。新注册小用例先在旧core实际FAIL后通过；原所有FAIL保持，未以raw状态推断原物理不可行。

原121 TRACKING请求/actual previous逐字节同，实际有序donor重新求解，四Center N1首轮仍为相邻移位primal、后续原同请求收紧均raw0并Bound，完整candidate调用0.784992–0.863108ms；与旧donor初值最大差1.289e-9，未放宽原1e-8许可，不声称donor比特同。当前100 Bound，剩余A-ATT ROLL N6一raw4及18 terminal/2 lower原门拒绝；原20拒绝仍FAIL。独立10500cells/746全4N曲率事件及actual donor/非减lower核对通过。原IMPACT两请求/390cells/23事件也通过，tick272完整candidate22.197425ms；前轮完整共同周期及297周期0miss归前轮源码，本轮未将candidate计时冒充完整周期。

三variant公式实际/独立通过，新空Release16相关CTest含原reservation/五恢复实际与独立全部通过。当前109对象/737依赖/5binary/11库及最终源码SHA另记；原package图1263依赖核SHA未变，原33/571/604保留但本轮未重跑。源码、命令/env/配置/退出码/日志及所有旧新FAIL封存，实际有界逐文件恢复核SHA，详见[报告](../results/CONTACT_CAUSAL_RESERVATION_VALIDATION.md)、[构建](../guides/CONTACT_CAUSAL_RESERVATION_BUILD.md)与[证据索引](../results/CONTACT_CAUSAL_RESERVATION_EVIDENCE_INDEX.json)，RUN build/contact_causal_reservation_20261015。仅回收已先恢复核SHA的自身精确副本，原档案/FAIL/dirty/暂存内容保持，无stage/commit/push。

剩余拒绝、当前完整三目标共同矩阵、粗传感器长失效恢复/连续续接、新未见controller测试、非对齐时延/含上游耗时及实际命令首次接触/反弹/驻留均未验收。当前为已见开发回归，无实际触地/着陆成功或真实安全概率；realH0/runtime=false、全部运行禁令保持，完整离线未ACHIEVED、GOAL ACTIVE。


### 14.46 原actual previous推力slew的必要捕获界

2026-10-15，screen_vertical增加原actual previous及3N/步slew、原margin/memory/四元数残差外扩的自由位置上界，与旧末速度LP取min；全部物理/39/42/strict gap/KKT/动力学/50ms门及原时间/姿态域保持。原A-ATT ROLL tick278 N6先实际复现两次cold raw4，再以同request/actual previous独立证明14.787114mm正分离，solver前必要排除、0backend/0witness/0命令，无换输入/搜索/恢复替代。并非找到可行控制或着陆成功。

原ROLL15及全121请求实际有序重放完成，当前100 Bound、20原门拒绝和1必要排除；四N1及276仍有真实witness。全部121原SHA、37适用bound、前轮100 Bound未误排除由70位Decimal独立核验；120 solver请求coverage和744全4N曲率事件重放通过。原六负例/10小LP顶点、350条独立RK4残差抽样/5600阶段、12相关实际CTest通过。全121完整candidate调用mean/P95/P99/max=8.977472/21.269294/24.428558/41.309903ms，0miss，仅API边界，不是新完整共同周期/三臂矩阵或WCET。

剩余18 terminal及2预留下界拒绝的独立末态检查均定位第27行，terminal stage的deck/physical与request相同；cached inequality=0与物理行不足的原因尚待核对，不先假定容差问题。原FAIL保留。包33/571/604、22低层及完整144组未重跑，不能外推。当前均为已见开发回归，不是未见controller或真实安全概率。

RUN build/contact_thrust_slew_capture_20261015，详见[报告](../results/CONTACT_THRUST_SLEW_CAPTURE_VALIDATION.md)、[构建](../guides/CONTACT_THRUST_SLEW_CAPTURE_BUILD.md)、[当前证据索引](../results/CONTACT_THRUST_SLEW_CAPTURE_EVIDENCE_INDEX.json)。完整64,505,568字节/2139文件/680链接已持久分卷保存，并从持久卷逐文件实际写入/fsync/读SHA、逐链接重建核验；小证据及最终源码/metadata亦实际恢复。实际ENOSPC与临时索引阶段保留。仅迁移已持久封存并实际恢复验证的自身副本：旧35份冻结副本原路径读取相同SHA的RAM缓存，重启按索引从旧metadata恢复；旧第二分卷移位到当前RUN p2.bin，原路径/SHA保持；小metadata实体移至本项目新store目录，原路径/SHA保持，新索引为普通JSON。具体映射见索引，不混用RAM与持久恢复凭证。全部旧档案/FAIL/dirty/暂存保护，未stage/commit/push；观测恢复、新独立controller、异步时延/上游计时、实际命令首次接触/反弹/驻留和三臂矩阵仍未完成。realH0/runtime=false及原禁令保持，GOAL ACTIVE、完整离线未ACHIEVED。

### 14.47 共同终端约束的成本对照与原拒绝机制

2026-10-15，原20 TRACKING raw0拒绝经实际生成h_e、同z_N/p_N/lower及独立物理逐项核实：旧inner按已登记消融将terminal24..41置1，外full42正确拒绝，并非缓存错误。原库/20 FAIL不改、不改称PASS。新增默认OFF的共同约束cost-only选择，三臂72点/臂值及Jacobian/Hessian/有限差分预检通过；原默认18点及错误scope拒绝保持。canonical/math generator和全部原门不变。

新协议原121请求有序实际重放/actual previous逐字节不变，116 Bound、4数值失败(raw2/4/4/4)、1原N6必要排除；原100正例全部保留，原20输入16新协议Bound不冒充旧FAIL修复。新donor按原匹配门自然产生，不声称与旧库donor数值相同。独立13,100coverage cells最大误差1.2529667077097392e-10；116完整曲率事件误差2.842170943040401e-14，另758仅核标量。9 C++ targets/201 GTest及3 Python共12 CTest通过，首轮选择器/读者/ENOSPC失败完整保留。

全部121 candidate API mean/P95/P99/max17.555407/21.415602/23.805232/929.915134ms，1miss来自新NoAtt ROLL tick276 attempt0 raw2，不能报时限合格；不含上游/完整controller周期。没有plant推进或新完整三臂矩阵，未重跑整包或旧IMPACT完整任务。RUN build/contact_terminal_constraint_consistency_20261015，[报告](../results/CONTACT_COMMON_CONSTRAINT_OBJECTIVES_VALIDATION.md)/[构建](../guides/CONTACT_COMMON_CONSTRAINT_OBJECTIVES_BUILD.md)/[索引](../results/CONTACT_COMMON_CONSTRAINT_OBJECTIVES_EVIDENCE_INDEX.json)给出持久封存与实际恢复状态及缓存映射。长视觉失效恢复、未见controller、非对齐时延/上游完整时限及实际采用命令first-touch/rebound/驻留仍待验收。所有禁令保持，接触前不称着陆成功，GOAL ACTIVE、完整离线未ACHIEVED。

### 14.48 原previous率与推力slew的逐步必要捕获界

2026-10-15，screen_vertical复用原geometry/Ez/Ev及控制/误差约定，以逐步rate-slew的RK4角度上界和Tlo/Thi形成独立加速度superset，按末速度预算求必要LP。原共同约束NoAtt ROLL tick277 attempt1 N7保持原request/actual previous/ordered history，正分离50.406921mm，0backend/witness/命令/plant，完整调用.072131ms；原N6必要排除保持并加强至107.273972mm。仅正分离才排除，非零时间球/域外仍未排除，未修改原任何候选/执行门。

实际原121队列116 Bound/3数值失败/2必要排除，前轮全部116正例逐项保持。独立70位Decimal重建65适用界，含initial-v与非恒定容量10顶点及原10顶点、原13,100 coverage cells/39/42/lower/轨迹通过；114完整4N事件最大误差2.842170943040401e-14，758仅核标量。12 CTest（9 targets/201 GTest与3 Python）及最终caller 2 GTest/121界复核通过；上一轮221文字误计已按原XML更正，旧封存文本保留。

全部121完整API mean/P95/P99/max19.102453/23.267790/25.430020/1031.066421ms，仍1miss，来自N10 raw2/100SQP/QP9912次及互补残差.068636；N9/N8另raw4。原提前制动初值实验未改善，未采用并恢复solver原SHA，全部FAIL单独封存。计时不含上游/完整controller/plant，不是WCET；当前未重跑原IMPACT完整确认任务或三臂共同矩阵。

RUN build/contact_causal_capture_initialization_20261015，[报告](../results/CONTACT_STAGEWISE_CAPTURE_VALIDATION.md)/[构建](../guides/CONTACT_STAGEWISE_CAPTURE_BUILD.md)/[索引](../results/CONTACT_STAGEWISE_CAPTURE_EVIDENCE_INDEX.json)给出三个runtime、metadata、实际恢复及缓存映射；所有输入、FAIL、baseline、dirty和原暂存保持。完整共同矩阵、长视觉失效粗恢复、未见controller、非对齐时延/上游全耗时及真实采用仿真命令first-touch/rebound/finite-settle尚未验收，所有运行禁令保持，GOAL ACTIVE、完整离线未ACHIEVED。


### 14.49 冻结正定QP互补循环与原N10修复

2026-10-15，保持原121队列/request/actual previous、实际有序donor，在原NoAtt ROLL N10失败后只读取得真实full/condensed QP和HPIPM选项。40维切空间H最小特征值.00561375，原stationarity约3.4e-13而互补.068636；修正后精确QP重建逐数组roundtrip保持，原cond_pred_corr=1仍100次失败，仅置0普通Mehrotra以8次达到互补9.09e-11。共享configure_problem固定该一个数值选项并记录实际读回值；不新增搜索/初值/重试，不改原任何门、成本/物理/误差球、100次上限及50ms。首版错误转置及漏refine lower独立工具FAIL保留并撤销资格，不把独立QP解喂controller。

无采集器原121有序验收117 Bound/2 raw4(N9/N8)/2必要排除(N7/N6)，原116 Bound全保留，N10原929.915/1031.066ms→10.414933ms raw0，4+3 SQP/33+24 QP；全部121 API mean/P95/P99/max10.098205/21.883892/23.180123/24.735391ms、0miss。仅补N10完整矩阵导出的同队列重放最大23.418443ms也0miss，第二次不作为未见数据或择快。独立13200 coverage cells、22全4N曲率事件及实际lower/39/42/strict gap/轨迹通过；实际最终primal/dual/runtime p/每次lower重算NLP stationarity1.84e-12、互补9.31e-11，未用cache冒充独立证明。

新IMPACT原完整确认任务600源/120600点从原持久档案实际恢复与新源字节同，原tick272请求/actual previous同，完整周期22.961482ms。297周期mean/P95/P99/max.694107/3.715950/12.557072/49.022466ms、0miss；18 terminal/5 recovery实际消费、3079小步独立重放、恢复违规0，正常native10负样本保持。RECOVERED_NO_TOUCHDOWN、实际最小gap约2.630mm，无触地/着陆成功。计时不含上游/plant/任务后导出，不是WCET或全144矩阵。

相关9 targets/201 GTest与3 Python通过；首次临时存储满导致3用例导出异常及依赖Python未运行，保留退出码8/中间文件，封存实际恢复后仅受影响项新目录重跑通过。未重跑原低层22/整包33-571-604。RUN build/contact_qp_complementarity_20261015，[理论](CONTACT_QP_COMPLEMENTARITY.md)/[构建](../guides/CONTACT_QP_COMPLEMENTARITY_BUILD.md)/[报告](../results/CONTACT_QP_COMPLEMENTARITY_VALIDATION.md)/[索引](../results/CONTACT_QP_COMPLEMENTARITY_EVIDENCE_INDEX.json)列出采集/首次验收/矩阵重放/首轮回归/最终runtime及metadata、源码/77对象/799依赖/11库SHA和逐成员实际恢复。仅回收已核验自身成功导出/历史对象缓存的精确重复占用，所有原FAIL、冻结输入/baseline、dirty及sole staged计划保持，未stage/commit/push。

原N9/N8、当前三目标完整共同矩阵、长视觉失效粗传感器恢复/连续续接、未见controller、非对齐时延/上游全耗时及实际采用命令first-touch/rebound/finite-settle仍未完成。旧inner消融20FAIL不覆盖；仿真校准非真实安全概率，GT边界与全部运行禁令保持，GOAL ACTIVE、完整离线未ACHIEVED。


### 14.50 跨步推力slew必要界与原N9/N8闭合

2026-10-15，原NoAtt ROLL N9/N8各两次cold raw4的线性子问题失败仍不由raw判不可行。新增必要位置对偶保留原3N/步推力slew耦合，将正负推力目标系数配为原差分不等式；无新QP/初值/搜索/配置/依赖，原物理/39/42/KKT/动力学/strict gap/50ms和控制策略不改。先新断言旧core完整121真实FAIL，再在新空Release验证原121/request/actual previous/实际history：117 Bound、4必要排除、0数值或coverage失败，原117 witness的初值/最终primal/dual/lower及历史来源与前轮持久档案完全相同。

原N9/N8必要分离16.816641826/80.802070103mm，0backend/witness/命令/plant，完整API .252939/.091619ms；N7/N6加强至128.688846365/164.460099911mm。全121 API mean/P95/P99/max9.797249/21.311859/22.965063/24.204385ms，0miss，仅候选API边界。实际guard末态误差球重新导出，四分离与原ordered evaluation逐位同；70位Decimal重建65适用界、243精确小顶点、全部121输入及球单调/invalid检查通过。早先手工末态球探针保留但不替代实际guard证明。

独立117完整轨迹/13200coverage cells及39/42/strict gap/lower通过，18完整4N事件最大误差2.84e-14，另756仅核成功标量。9 targets/201 GTest和3 Python最终通过，另必要界2 GTest和实际guard导出1 GTest通过。首轮旧bound读者断言FAIL已同步新公式后仅该Python重放通过，日志不覆盖；旧stagewise专用CLI保持旧档案口径。原旧inner消融20个full42正确拒绝不覆盖；当前共同约束同20输入17 Bound/3必要排除，原N6另必要排除，不把新协议结果冒充修复旧负消融。

当前源码原IMPACT完整确认任务600源/120600点从旧持久档案实际恢复后字节同，原tick272请求/actual previous同，完整周期22.619018ms。297周期mean/P95/P99/max.666295/3.876831/12.219910/47.581085ms、0miss；18terminal/5recovery实际消费、3079小步独立重放、恢复路径违规0，正常native10个负样本保持。RECOVERED_NO_TOUCHDOWN，无触地/反弹/驻留验收，不含上游/plant/任务后导出，非WCET或新144完整矩阵。

RUN build/contact_slew_coupled_capture_20261015，[理论](CONTACT_SLEW_COUPLED_CAPTURE.md)/[构建](../guides/CONTACT_SLEW_COUPLED_CAPTURE_BUILD.md)/[报告](../results/CONTACT_SLEW_COUPLED_CAPTURE_VALIDATION.md)/[索引](../results/CONTACT_SLEW_COUPLED_CAPTURE_EVIDENCE_INDEX.json)列明原失败、当前队列、相关、mission、真实guard/最终caller及metadata持久封存和逐成员实际恢复。相关与mission大成员在RAM恢复，档案在HOME持久fsync。首次HOME恢复ENOSPC工具退出120、stdout和exit JSON空原件保持，部分8,798,208字节与完整档案成员前缀SHA同且实际完整恢复后才回收副本；不补造失败日志。只去重自身已核验成功导出/相同历史编译缓存，所有原FAIL/输入/baseline/dirty/sole staged保持，未stage/commit/push，未重跑原整包和低层22。

当前共同输入/执行模型下三组权重完整144任务、必要消融、长视觉失效粗恢复与连续续接、未见独立controller、非对齐时延/上游耗时、实际采用命令first-touch/rebound/finite-settle仍待验收。仿真校准非真实安全概率，GT与全部运行禁令保持；GOAL ACTIVE、完整离线未ACHIEVED。


## 14.51 共同约束三组成本完整任务与原始失败冻结

2026-10-15，用户确认共同约束三组成本，旧inner消融及FAIL另行完整保留。当前FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY三臂144任务实际执行和独立数学重放已交付：共同3600源/723600点逐字节同，三组各51份冻结baseline输出实际逐字节同原；529996步、1325终端采用、51162完整controller周期，mean/P95/P99/max=0.296842/0.196033/8.734829/45.866353ms，0miss。仍只有显式known-synthetic开发域，完整周期不含上游/plant/末尾导出，不是WCET或真实安全概率。

当前保留4项数值/原门FAIL：FULL与TRACKING的A-PRED ROLLPITCH tick289 N2 raw4，以及FULL COMBINED tick286 N5、TRACKING COMBINED tick275 N16 raw0后负支撑gap拒绝。各原request/previous/有序history独立冻结，不以恢复退出或其它权重结果替代修复。全部1479请求/2511attempt含7个早期raw4均保留。任务为47 PRECONTACT_MODEL_LIMIT、73 RECOVERED_NO_TOUCHDOWN、24 BUDGET_EXPIRED，未触地。149670原生接近/baseline路径负样本不删除；实际terminal14142步path无负值，恢复3718步按原1e-8独立比较预算违规0，同时保留20个-2.22e-16原始浮点负余量。

采用前重复诊断复制已改为独占返回值所有权转移；默认OFF的成功矩阵精简只作用退出后副本。完整/compact原任务所有控制/轨迹/600源/38请求与非计时字段同一；首次tick271超时与全部工具FAIL保持。当前原IMPACT tick272 request/previous与原失败文件及前轮完整任务逐字节同、603成员实际恢复核同，完整周期24.083808ms，297周期0miss。独立名义39/42/实际lower与12668节点检查覆盖1325实际witness，全部2511选项读回cond_pred_corr=0；394完整4N导出事件和15643标量事件分开资格，不称所有KKT/连续coverage已独立证明。

当前capture/period/search及恢复9场景回归通过；已见50ms对齐恢复29326步、85 dispatch/receipt、247终端采用、2827周期0miss、恢复/Tc违规0。首次RAM ENOSPC原6/9与空/部分文件、截断封存、错误读者均完整保存并按真实scope修正。新旧已完成请求/源及六完整执行同一，第七为精确I/O字节前缀。隔离包33 GTest目标/571 cases、colcon604项均通过；其它包/全部Python CTest未复测。

完整数据/指标/耗时、真实命令/日志/退出码/SHA与持久档案实际恢复映射见[报告](../results/CONTACT_COMMON_WEIGHT_MATRIX_VALIDATION.md)、[构建](../guides/CONTACT_COMMON_WEIGHT_MATRIX_BUILD.md)和[当前索引](../results/CONTACT_COMMON_WEIGHT_MATRIX_EVIDENCE_INDEX.json)。当前事实只证明相应离线开发scope，GOAL ACTIVE、完整离线未ACHIEVED；原运行禁令与GT边界保持。

## 14.52 相邻预留原输入候选与最终矩阵前的回归

2026-10-15，当前共享seed将旧非认证相邻lower在原donor点重表达到当前held参考；固定入口纯状态行保留当前cold seed，未来四脚gap采用既有1e-7正预留，原严格raw gap/39/42/KKT/物理/误差/50ms门不变。四个原FAIL已在原request/actual previous/私有有序donor下验收，最终raw0/Bound；完整API分别1.101/1.084/3.405/7.665ms。59原请求逐字节同、55前缀全部非耗时迭代/lower/参数/witness同原，两个原负gap末态仍严格拒绝。这个重建开关仅存在于专用测试构建。

原IMPACT tick271/272额外历史回归逐项核同原private donor，首轮旧策略tick271出现52.464244ms新FAIL，完整保留。refinement合并改为移动不再使用的attempt诊断容器；同一历史下最终tick271/272为45.283450/22.213071ms，所有非耗时矩阵/迭代字段完全相同。四目标及59请求的118份diagnostic/witness也完全同移动前。61请求共7470连续覆盖小区间独立重放、89完整4N事件与194标量事件分开验证；不外推WCET或所有KKT。最终普通无宏121队列117 Bound/4必要排除、最大29.162654ms，独立重放通过；隔离包33 C++目标/571 GTest及colcon604项、0 error/failure/skip，其它包/所有Python未复测。

最后所有权修改之前的IMPACT中间48任务已实际执行/独立重放，3600源及51 baseline输出同原；17063 controller周期0miss、max43.344472ms，原tick272完整21.331433ms。该中间矩阵有15 PRECONTACT_MODEL_LIMIT、25 RECOVERED_NO_TOUCHDOWN、8 BUDGET_EXPIRED，无触地；不能称最终源码三组矩阵通过。当前完整三成本144任务、相关恢复/连续接管回归、长视觉失效后的粗传感器恢复、未见controller、非对齐时延/上游完整耗时及实际命令到first-touch/rebound/finite-settle闭合仍未完成，GOAL ACTIVE。

命令、配置、全部旧新FAIL、源码/binary/SHA和逐成员实际封存恢复见[本轮报告](../results/CONTACT_ADJACENT_RESERVATION_VALIDATION.md)、[构建](../guides/CONTACT_ADJACENT_RESERVATION_BUILD.md)与[当前索引](../results/CONTACT_ADJACENT_RESERVATION_EVIDENCE_INDEX.json)。中间完整IMPACT需父完整archive+新delta+logical manifest共同恢复，所有7022成员已真实恢复核验；RAM缓存有已核验副本回收及baseline同SHA来源别名，不假设活目录完整。旧共同矩阵、原FAIL和冻结baseline原文件不改；不stage/commit/push，GT边界和全部运行禁令保持。

## 14.53 零附加预留作用域与共同执行回归

2026-10-16，原0470862…正常三成本144任务保留FULL/TRACK各8 raw4与80.250574/59.843449ms超时，原稠密读者FAIL不改。当前核心SHA ccd767877babb645720b46a8c08c709d0dd64ab0467e05fcf7a5255ac64c3d7a，只对原cold seed已启用的脚追加既有正floor，避免将零分支变成首次增量外推；原advance/39/42/KKT/严格gap/误差/物理/50ms/搜索预算不变。16原目标、72相同request、56原失败前缀非耗时字段精确同，最大目标API32.857869ms；独立2640连续区间/122稠密事件通过。scene2=HEAVE、scene3=ROLLPITCH的文字勘误不改输入/旧封存字节。

当前源码无test-control宏的三成本各48任务均实际执行和独立重放，3600source与各51原baseline输出同字节。1500候选全部Bound，2527 raw0 attempt及1中间raw4保留；530180实际步、1350终端采用、51181周期0超50ms，三组max分别32.545018/24.445113/43.326730ms。合计mean/P95/P99/max为0.293021/0.198676/8.529939/43.326730ms；完整144行指标与58284条分边界耗时（含重复）已实际读回核对。原全轨迹149670 path/529698 terminal拒绝计数及逐阶段误差保持，不能称全域零违规。结果45 PRECONTACT_MODEL_LIMIT、75 RECOVERED_NO_TOUCHDOWN、24 BUDGET_EXPIRED，无触地。边界不含上游、plant和导出，不是WCET；95完整4N与16064标量保存事件分开检查，不外推全部witness独立KKT/连续coverage。

原四目标和原IMPACT私有历史共61调用在当前源码再次实际/独立通过，383 JSON除数字耗时外所有字节同父档案，原request/previous/donor不变；IMPACT原tick271/272完整API46.258964/21.940211ms，两原负gap末态仍拒绝。普通原121队列117 Bound/4必要排除、0新增数值失败，独立重放通过。另以生成的隔离harness保留旧前缀/当前target，在原实际命令积分下复现原request/previous/私有历史，完整非耗时诊断和最终primal核同；原tick271/272完整controller周期46.938703/21.872785ms，297周期0超时，tick272实际COMMIT且仅1原机会。3079步/18终端采用、600 source及219完整4N均独立重放，1090成员真实恢复后再次重放同一；上游计时不在此边界内。普通新矩阵前缀迭代与原历史不同的对照FAIL保留，未混用其周期。隔离包33 C++目标/571 GTest、colcon604项0 error/failure/skip；其它包/所有Python未复测。capture/period/search三个相关CTest通过。

九恢复首轮因未显式固定线程环境保留；随后同binary/输入、OMP/OPENBLAS各1的九项均实际执行、完整数据真实恢复及独立重放通过。29326步、247终端采用、85 dispatch/receipt、13恢复确认，2827周期0超50ms，mean/P95/P99/max为0.917487/7.064737/20.424379/34.562170ms；恢复path和固定Tc违规0，90个前接近path拒绝样本保留。原执行steps/native/request与父完整档案逐字节同。新读者可仅选原9组合中的一项，省略选项仍保留原完整9项；公式/预算不变，非法组合实际拒绝。第8项执行成功后的空间守卫FAIL与批次exit1保留，从同一完整staging继续封存，未重跑控制器。当前仅证明已见、50ms对齐的相应scope。

完整记录、原命令/env/退出码/全部新旧FAIL、数据/源码/binary/SHA与缓存恢复顺序见[阶段记录](../results/CONTACT_REFERENCE_TRANSPORT_COMMON_VALIDATION.md)、[索引](../results/CONTACT_REFERENCE_TRANSPORT_COMMON_EVIDENCE_INDEX.json)与[构建](../guides/CONTACT_COLD_SEED_FLOOR_SCOPE_BUILD.md)。大数据不在Git；数字耗时编码保持所有字节且924原历史成员已实际恢复、完整bytes比较并重新数学重放。自身副本回收仅在核验后，原FAIL/dirty/sole staged/baseline/持久档案不变，未stage/commit/push。

29.8秒视频是此前IMPACT/A-PRED/COMBINED已核验执行日志的几何回放，最小间隙2.629532mm、RECOVERED_NO_TOUCHDOWN，不是当前完整链路、SITL或实机录像。长视觉失效粗恢复/连续续接、未见controller、非对齐时延/上游计时、实际采用命令first-touch/rebound/finite-settle仍未完成。GOAL ACTIVE、完整离线未ACHIEVED，GT边界和全部运行禁令保持。


## 14.54 观测长失效的GNSS粗恢复与视觉续接

2026-10-16，仅test-only ROS-free、原五development输入/c70 proof。复用原noisy GNSS模型与GNSS/visual/native primitive，不改变视觉数据/noise/dropout/30s/H≤1/四球/33物理/39/42/50ms；GNSS测量只进粗恢复，GT只进sensor/evaluation，GNSS不生成精确forecast。失效时从实际body/previous连续爬升，重捕获后实际视觉控制续接，不reset plant/native或重标旧预测。最终target共享入口锁住Abort，原同输入接口FAIL保持。

最终同源码五30s任务共30960小步、1047视觉和1617粗采用、10次粗恢复/5次视觉重捕获，续接后313视觉采用。3000决策API mean/P95/P99/max=3.091865/9.797037/10.201182/13.192227ms，0超50ms；未包含上游sensor/estimator/export、最终event/plant或封存，不是WCET。实际39采样负值0，42沿途拒绝30960；最小采样gap .976354534m，未到.5m TestHeight，无一般终端窗口/COMMIT/NMPC/触地或着陆成功。粗恢复没有原连续接触/执行证书，采样通过不外推形式/真实安全概率。

五全量恢复副本独立重放209400完整cells/404350严格Decimal cells；最终guarded任务steps/native/全attempts/metrics四完整文件字节同这些原件、3000非耗时事件同，新GNSS/阶段/目标再独立核算。512个完整rollout path负结果（含19个严格trusted-coverage invalid）完整保留，不扩H或加时间epsilon。750条GNSS测量独立MT/normal/ECEF审计通过，位置差4.192186e−9m、速度0；明确固定工具链模拟域。传输缺失负例在6.5s有限Abort、0粗/终端命令，并完整恢复/独立通过。

80相关GTest+1 Abort与334 native float独立通过；父530 src字节相同，复用旧33/571/604资格，未声称新colcon。所有新旧FAIL、原source/baseline/dirty/sole staged保留。RUN build/contact_observed_coarse_recovery_20261016，完整轨迹/误差/39/42/失败分类/全部耗时见[报告](../results/CONTACT_OBSERVED_COARSE_RECOVERY_VALIDATION.md)、[构建](../guides/CONTACT_OBSERVED_COARSE_RECOVERY_BUILD.md)、[索引](../results/CONTACT_OBSERVED_COARSE_RECOVERY_EVIDENCE_INDEX.json)。base/delta/manifest与缓存bootstrap按索引恢复，不能假设RAM目录完整。核心仍ccd7678，原14.53资格保持；未seen controller/非对齐与上游/一般窗口NMPC/实际首次接触反弹驻留未验收，realH0/runtime=false及运行禁令保持，GOAL ACTIVE、完整离线未ACHIEVED。

## 14.55 逐周期观测估计与可信预测处理

2026-10-16已在隔离ROS-free任务周期内实际执行原Observation→DeckMotionEstimator/config2→predict→连续四球build→一般机会→原接近/粗恢复。完整3005帧与原全部21/201源/失败同一，57545行/1611260数值及整个coarse CSV字节同。原五30s任务30960实际步、313次续接后视觉采用，四数字文件同父全量数学；五完整恢复副本再次独立核新模式/机会/时间。3000决策API mean/P95/P99/max=3.136808/9.819219/10.117605/11.459049ms；计事件/独立plant末尾为3.494132/10.190596/10.500984/11.817168ms，0miss。保留39821 covered eligible端点和60000个负必要gap宽，不当作witness/COMMIT。新3+原投影1+原估计器11通过；新空目录按文档完整构建/源检查/静态30s实际任务/完整恢复独立复核通过。原FAIL/dirty/staged保持。仍为原记录原点exact-odometry同步域，未计像素/噪声生成、装载或非对齐lag；未到.5m、未激活owner/NMPC、未触地，不是完整上游/未见controller/真实安全概率。完整证据见[报告](../results/CONTACT_STREAMED_OBSERVATION_PROCESSING_VALIDATION.md)及[索引](../results/CONTACT_STREAMED_OBSERVATION_PROCESSING_EVIDENCE_INDEX.json)，GOAL ACTIVE，全部运行禁令保持。


## 14.56 实际采用命令的首次接触、反弹与驻留失败

2026-10-16，仅新静态/FULL known-synthetic development ROS-free输入。从原5m初态连续执行原native→一般窗口/owner→18条NMPC→原20ms POSITION确认/ack→固定1s相对反馈；唯一实际13维状态无nominal/GT终点注入，触后actual omega不reset。原Tc1014.55s不变；first-touch1015.3136605033707s，有反弹，最长采样驻留82ms<100ms，主任务与空目录复现均exit1。分类ORIGINAL_WINDOW_MISS_AND_FINITE_DWELL_NOT_MET，landing_success=null，不是着陆成功或任务验收通过。

原开环mg−.1N完整NO_TOUCH对照、首轮native增量拒绝及全部FAIL均保留；新POSITION实际box/dt-slew边界复现同一失败输入/previous后修复，NMPC绑定命令不事后投影。反馈相对.1N/wn8/1s在实现前预登记，不因FAIL调参；与NO_TOUCH从初态至1014.57s的contact步及全部native CSV字节同一。两个完整15550步案例均实际全量恢复后独立物理重算；新237个首触后步、事件/力/39/42/能量动量/身份通过原数学预算，原负余量全留。固定采用schedule的h2/h4共93300完整小步及原收敛门通过，但驻留仍FAIL；采样评价不充作连续区间证书。

新312周期API/含plant末尾max24.500633/30.234953ms、均0miss，全部分位数/样本保留；known source装载/生成及像素/估计等上游不含，不与14.55拼接冒称完整链路。空目录5控制边界+原3接触数学通过，完整实际轨迹等681文件字节同一，39 solver/summary除指定耗时键同一，原FAIL精确复现；数学按字节身份复用而非第二次全重算。父97档案与原32失败文件重新核SHA，sole staged与原生产ccd7678/common0bcdd2不改。

观测联合球捕获集仍空，观测→终端owner/NMPC、动态/三成本/冻结基线公平contact比较、未见controller、非对齐/完整上游、真实首触窗口与连续驻留/执行残差均未完成，仿真校准不是实机概率。运行禁令保持，GOAL ACTIVE。完整[报告](../results/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_VALIDATION.md)、[构建](../guides/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_BUILD.md)、[证据索引](../results/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_EVIDENCE_INDEX.json)，RUN build/contact_actual_contact_20261016；实际恢复/全部FAIL与缓存别名按索引，不能假设RAM即完整档案。


## 14.57 首触分段后的采样驻留计时

2026-10-16，原100ms采样计时会把首次接触所在宏步的接触前部分也累加。共享sampled_contact_duration_s现验证原成功步分段并只返回dt−pre_dt，非法/失败/矛盾flag返回空；三个C++调用者及两个Python main统一。原力/状态/积分函数源码/AST同一，参数/39/42/Tc/1s不改。真实首触record的clock-only反例显示100个原步为100ms，但实际首触后仅99.339496629351ms；仅隔离时钟假设quiet，不冒称原轨迹资格。

4时间+3原数学+5原控制边界通过，原15550步六列时长/quiet/累计与独立Python逐项同一。原首段23ms改为22.339496629353ms，最后最长82ms不变、仍FAIL；空目录12项及完整clock CSV字节同一。父108档案和原source/FAIL/staged重新核SHA。只完成时间接口及原记录重放；原27物理fixture后续已补充实际回归，原完整静态controller的后续实际回归见§14.58，quiet仍是宏步末端采样，不能称连续驻留/着陆或完整离线通过。新大数据需要持久存储空间，RAM仅暂存。

[报告](../results/CONTACT_EVENT_SPLIT_DWELL_TIMING_VALIDATION.md)、[构建](../guides/CONTACT_EVENT_SPLIT_DWELL_TIMING_BUILD.md)、[索引](../results/CONTACT_EVENT_SPLIT_DWELL_TIMING_EVIDENCE_INDEX.json)，RUN build/contact_contact_interval_timing_20261016；原源码/首触/编译FAIL留证并按索引实际恢复。完整原窗口/观测链/公平比较/未见与异步上游仍未完成，所有禁令保持，GOAL ACTIVE。

14.57补充：当前CPP按原九fixture/原三分辨率实际积分27条，84份数字输入/steps/summary/负例trial及golden共85文件字节同原完整独立资格数据；每份从原canonical逐完整成员实际恢复核验后仅回收自身重复输出。旧独立物理按精确字节身份复用。流式独立采样计时复查56085宏步/40548触后步/18事件，原27条settled布尔及时间戳不变。隔离副本只加fixture选择与选中计数断言，模型/输入/门不改；连续驻留/原窗口FAIL及其它全目标仍未完成，GOAL ACTIVE。

## 14.58 存储恢复与原静态controller完整计时回归

2026-10-16，按用户授权清理约12GB可再生成缓存，原2.2GB封存档案完整复制/fsync/独立核SHA后移至/home/j/aruco-offline-archives，原路径链接、字节、mode、mtime及tar成员保持；迁移后又实际恢复三个成员。24份约3.5MB元数据恢复为持久普通文件，最新接触视频及pending RAM证据持久保存/逐成员实际恢复。清理后112父档案、1353源/810依赖和原dirty/staged保护核验通过，GOAL数据库恢复可写；当前存储映射与命令/退出/全部FAIL见[存储报告](../results/CONTACT_EVIDENCE_STORAGE_RECOVERY_VALIDATION.md)和[恢复说明](../guides/CONTACT_EVIDENCE_STORAGE_RECOVERY.md)。

当前clock源码的原静态/FULL完整controller已实际运行：原初态/previous/private history、Tc/.1N/1s/物理不改；273 native、18 NMPC、20续控和15550步再次产生first-touch1015.3136605033707/反弹，原Tc外且最长采样82ms<100ms，主GTest仍exit1。681文件字节同原，39完整solver/summary仅四项指定耗时键变化。726文件base+delta有界完整恢复后，再在新目录同时完整恢复，当前独立Python重算全部15550步/237触后步，原数学预算通过、path154/terminal15109负样本保留。非旧摘要复用，非新的未见controller或观测到接触链。

312周期API mean/P95/P99/max 0.654364/3.423761/13.923932/29.717856ms，含plant为6.765077/10.312251/19.904874/35.290356ms，0个50ms miss；不含完整上游、非WCET。证据按[计时报告](../results/CONTACT_EVENT_SPLIT_DWELL_TIMING_VALIDATION.md)与最新索引的controller_recheck补充读取。该单例完成的是共享计时修复后的原完整controller回归；首触窗口、连续驻留、观测一般窗口/owner/NMPC、未见/非对齐/完整上游及公平contact矩阵仍未完成，GOAL ACTIVE、离线未ACHIEVED，原禁令保持。


### 14.59 原窗口采样评价拒绝（2026-10-16）

源码、原5m输入和完整history实际核查发现Trace.finish/独立读者漏掉原时间窗口。新CONTACT_ORIGINAL_WINDOW_ACCEPTANCE合同/构建先冻结，再以原返回表达式实际编译复现“窗口外但采样驻留成立仍被接受”的exit1反例，修复为有限、非负、存在原COMMIT、first精确等于原Tc且settled不早于first；未加epsilon。人工settled只隔离接受逻辑，原任务settled=-1和全部FAIL保持。summary新增sampled_contact_acceptance及continuous_dwell_qualified，均false，landing_success=null。

RUN build/contact_original_window_acceptance_20261016；两套空目录各14 C++和2 Python检查通过，原15550帧时钟CSV同父SHA。原完整静态/FULL真实controller再次15550步：680文件字节同原、39完整求解/summary仅原四个耗时键不同，接触summary仅新增两个false字段，全部311 ADOPT逐值一致；726全量封存恢复后当前独立物理重算实际15550/237步通过，state1.65e-13/force1.41e-11/energy4.18e-12，原负约束诊断和全部FAIL不删。312周期API mean/P95/P99/max为.612630/3.178496/13.114480/24.443123ms，含actual plant/I/O为6.795390/9.454527/18.831156/30.150093ms，均0miss；不含完整像素上游，不是未见或WCET。

实际原Tc1014.55处仍有约9.73mm四足正gap；首次接触1015.3136605033707，反弹且82ms采样驻留不足，主任务仍exit1。原零时间误差合同与严格正gap捕获门不能同时给出Tc首次触地；已请求用户明确是保留旧捕获门另订物理阶段，还是另订旧Tc首次触地的接触用终端合同。在选择前未改Tc/39/42/.1N/1s/物理。新修复只关闭评价漏检，不是物理窗口/连续驻留修复或完整离线完成。所有生产核心/common/dirty/staged/冻结baseline及禁令保持，证据见CONTACT_ORIGINAL_WINDOW_ACCEPTANCE_VALIDATION/EVIDENCE_INDEX，GOAL ACTIVE。


## 14.60 连续驻留否定证据与独立全量重放

2026-10-16，RUN build/contact_dwell_exclusion_20261016。新增ROS-free流式违反点上界：复用原quiet门，记录原accepted half/end，不改变积分器、控制、原Tc或物理。原静态/FULL 15550步/727完整恢复/16440点独立重算通过；连续100ms驻留上限81.394702911ms，故可明确否定，原窗口外首触/反弹/82ms采样FAIL不变。680原文件字节相同、39仅计时不同、311 ADOPT相同。原九fixture×三步长27实际执行/112全恢复/56085独立步/104390点通过，9条否定18条UNRESOLVED，零连续正资格。两套20 C+++4 Python边界/回归与原15550行clock同一；完整隔离3包791 tests、0错误/失败/跳过。原312周期API/含plant max26.886275/32.613373ms、0miss，非完整上游/未见/异步资格。原配置缺solver前缀/固定VRX blob超时及全部旧新FAIL留证，最终固定依赖离线隔离构建通过，未启动任何运行仿真。

用户已明确选择保留旧捕获门、旧Tc/39/42及全部FAIL，新增单独命名物理接触阶段与事前冻结窗口，要求原5m/实际previous/history完整重跑；无需再等合同选择。新阶段及连续正证书尚未实现，不能将新窗口事后套旧轨迹宣称成功。完整观测→估计预测/不确定性→一般窗口/owner→NMPC→接触驻留、公平三成本/基线、未见/非对齐/完整上游仍待验收。GOAL ACTIVE，landing_success=null、完整离线未ACHIEVED，全部运行禁令/GT边界保持。详见CONTACT_CONTINUOUS_DWELL_EXCLUSION理论、构建、VALIDATION/EVIDENCE_INDEX。


## 14.61 独立物理接触合同与完整失败复现

2026-10-16，RUN build/contact_physical_contact_contract_20261016。按用户选择，旧Tc/39/42/全部FAIL保持；新物理首触窗事前冻结为[Tc+.020,Tc+1−.100]、结束Tc+1及100ms连续驻留/.1N/物理不改。单独固定反馈频率8/.88、原默认8保持；两空目录新完整5m轨迹及311 ADOPT相同，原600源/全部request同一，与旧策略POSITION确认前14570步/291 ADOPT相同。新首触1015.3039288616823在窗口内，但反弹/未settled，独立连续驻留上限72.289749146ms<100ms，分类CONTINUOUS_DWELL_EXCLUDED，固定时间分配策略未修复驻留、保留FAIL。旧默认682文件同父、39仅计时，原FAIL不变。三条727文件全恢复，新旧各15550步/16448与16440点独立物理重算通过；两套23 C+++6 Python与新隔离3包791 tests通过。新312 API/含plant max24.561708/30.219453ms、0miss，非上游/未见/非对齐资格。新23.4s实际状态回放显示窗口内接触、反弹与FAIL，无状态插值，不是运行SITL或实机。首次fixture编译/summary检查器scope FAIL及所有完整GTest exit1留证。

此模块实现并验证独立合同与失败分类，未证明物理接触合同成功、连续正驻留或完整离线ACHIEVED。后续必须从本次冻结失败及实际history继续修复触后续控/连续正证书，并闭合完整观测、未见/非对齐/完整上游与公平contact矩阵。所有旧门/物理/FAIL/dirty/staged及运行禁令/GT边界保持，GOAL ACTIVE，landing_success=null。详见CONTACT_PHYSICAL_CONTACT_CONTRACT理论/构建/VALIDATION/EVIDENCE_INDEX。


## 14.62 几何预载负例与实际积分记录超时

2026-10-16，RUN build/contact_geometric_preload_20261016。预登记四足测量0～2mm/接近/footprint触发恒.1N预载，未用评价/GT反馈，原频率、门、物理和时长不动。原5m两次完整新轨迹682字节同一/311ADOPT同一，父触发前15150步/303ADOPT及冻结触发测量/previous/forecast完全同一；旧8/9.09完整回归各682同父、39仅计时不同。新首触提前至1015.2320898941271、窗内仍反弹，连续驻留上限41.442634582ms<100ms。COM首触速度20.430194mm/s、采样Fn峰值2.930535N，相对父5.378755mm/s/0.759907N更大；单等效点首触proxy与含驻留全过程冲量独立保存，不能称冲击改善。几何预载方案仍FAIL，不晋升默认/成功控制。

四条727全封存/实际同时恢复，新旧三策略46650独立步/802接触后步/49463点通过全部原数学预算，两空目录29 C+++8 Python及独立重放后相关回归、新隔离3包791 tests通过。四任务1248 API周期无50ms超时；但旧默认实际plant+记录3次超时max210.708249ms，API max25.024378ms不能代替该完整周期FAIL。新/父/复现含plant max36.339719/31.435432/31.520382ms；不由此覆盖旧默认3 FAIL，原计时起止和全部数据保留。完整上游/未见/非对齐时延仍未资格。

此轮反例要求后续将接触速度与原slew纳入续控，而非继续单独调频/切换；还需修复上述完整时限、连续正驻留、完整观测/一般窗口/owner/NMPC及公平contact矩阵。GOAL ACTIVE，landing_success=null，完整离线未ACHIEVED；旧Tc/39/42/物理/1s/.1N/100ms/预登记物理窗、全部FAIL/dirty/staged/GT边界及运行禁令保持。详见CONTACT_GEOMETRIC_PRELOAD_CONTINUATION理论/构建/VALIDATION/EVIDENCE_INDEX。


## 14.63 法向slew/接触速度QP、可达候选与首触边界

2026-10-16，RUN build/contact_normal_slew_mpc_20261016。从同一原POSITION ACK/actual previous/forecast构造法向线性QP：原box与dt缩放slew、节点gap、终端g=0/v=−.005/T=原.1N预载；原固定Tc+.45中点status3保留，精确有理数有界Farkas否定冻结浮点QP（严格余量.01180265798）。后续先预登记全部N3..18格点/解析前缀KKT充分witness，一次选最早、锁定，不向后端换seed/重试目标。初版raw零请求被原严格正入口拒绝导致前缀为空，其源码/二进制/两任务保留；修复为原最大下降实际前缀后，N10..17为名义充分witness，选Tc+.50s；不是全可行集最短时间、连续窗口或不确定性安全概率。

同一完整任务曾在1015.299→1015.3发生首次接触区间UNRESOLVED，原15299成功步与失败状态/命令/old/输入冻结。原通用曲率下界的固定比较预算不能排除极小严格正末gap。共享locate只在原深度20、STATIC/严格零rate/q位同一/初始vz非负/叶端非负且增长/两端严格正gap的支持域补原RK4单调无根证明；原符号根/层数/比较预算/RHS/物理不变。冻结同一步可推进且仍严格离板，下一原连续状态原根事件成立；原15299步字节同一，失败一步输入未移动。原九fixture×三步长27实际原物理轨迹/summary同一，完整112恢复及56085步独立重放通过，动态/非支持域没有授予新证明。

正确前缀两空目录从原5m完整运行，每份15550步/311ADOPT、682文件字节同一/39仅计时差；原600forecast/全部request/38 solver（除计时）同一、POSITION确认前14570步/291ADOPT同父及第一ACK测量/previous/source同冻结。新原始请求由原governor/owner实际采用，8个单次QP+2个有序尾部+10预载，不重置触后实际omega。首触1015.0500000000009、COM下速5.000mm/s、宏步总Fn峰值.747424912N，反弹，采样settled_at1015.205；旧Tc1014.55仍拒绝，主GTest仍exit1。原1s/.1N/100ms和新物理首触窗保持，连续违反点上界444.25ms只给UNRESOLVED，无正资格，landing_success=null。495个原path负诊断、15448个terminal负诊断完整保留。

两新/一旧geometric完整恢复后46650步、1318首触后步、49421点独立数学通过；新控制每次矩阵/原对偶/KKT、16候选80位KKT、真实cache/有序来源/所有实际采用逐项通过，KKT对照最大1.302e−11，状态最大1.399e−13（新case）。同一预测根边界CPP/NumPy均first=1015.0499999999998但一侧多检查预载命令，按原1e−10时钟预算单列，实际命令/窗/速度不放宽。两空目录各30 C+++14 Python、独立后同量相关回归、复用父隔离3包前缀的791包tests通过；不能称新的空目录package构建。四中间/最终实际case各727全成员封存有界实际恢复，两个最终case另727同时全恢复；全部原失败、构建/旧二进制误跑、读者/元数据遗漏FAIL和旧默认3次210.708249ms完整记录超时保留。

最终两任务624周期API/含实际plant与记录均0miss，primary mean/P95/P99/max分别.642541/4.006014/13.486704/25.261552ms与6.633230/9.570304/19.186201/30.831020ms；不含完整观测上游，不能覆盖原3 FAIL、未见/非对齐/WCET资格。新增23.4s视频展示真实记录回放，首触前后字幕按实际时序、不插值状态；不是SITL或实机。完整观测→一般不确定性窗口/owner/NMPC、连续正驻留、原完整时限、公平contact矩阵和独立测试仍未完成。全部生产核心/原common/dirty/sole staged/冻结baseline/GT边界和运行禁令保持，GOAL ACTIVE、完整离线未ACHIEVED。详见CONTACT_NORMAL_SLEW_MPC_CONTINUATION理论/构建/VALIDATION/EVIDENCE_INDEX及两个补充理论。


## 14.64 静态触后末段的连续ODE条件证书

2026-10-16，RUN build/contact_static_energy_dwell_20261016。仅新增普通C++17/GTest纯离线评价器与独立Fraction/Decimal80读者，无生产/controller、原RHS/plant/quiet/39/42或轨迹修改。固定取原完整任务最后101个1ms宏步，不按quiet挑段；两个原normal最终case的同一实际状态/零rate命令，在STATIC共面四足/对角惯量/原接触RHS和显式初值各分量±2e−9、时钟±1e−10s假设下，连续保证长度100.9999998ms>100ms。用矩形接触势能的局部严格凸下界、原servo/接触/摩擦耗散及全命令包络闭合能量bootstrap，证明整个区间处于原接触支持域且满足所有原quiet门，不用采样插值、缩门或延长任务。

原实际模型/输入预登记后两空目录实际求证结果字节相同。C++向外区间只是候选，独立有理数完整重建；Decimal80开方候选以原有理数平方精确核界。50个原始区间/全部不等式核验通过：E0上界7.392826138e−10J，连续E上界1.407946501e−9J<辅助cap下界1.521620594e−9J，单足Fn下界.009666628N、总Fn下界.077906290N>.02N、gap绝对上界8.874µm、全足速度≤.138252mm/s、姿态≤4.874e−5rad、实际角速度≤3.357e−4rad/s，footprint内部。辅助cap由原几何/原力/阻尼公式事前推导，未调参。原首触历史须true才用触后RHS，缺guard的早期源码/binary/结果保存，原正输入该标志本已true、全部界/输入字节保持；新增未首触板下状态拒绝。

两个最终case通过该条件证书；原8/9.09/几何预载与错误空前缀case仍ENERGY_BOOTSTRAP_NOT_CLOSED，原中断case仍INCOMPLETE_ORIGINAL_END。源七case各727全成员SHA复核、108599原成功步/2172ADOPT字面身份核验，两个正case各101原数值点及初值球能量/原quiet/全界一致；不是新增controller或全量再积分。父46650步/原27物理重放按原完整数据和RHS/读者SHA身份复用。10个小证明输入文件base+delta完整封存/实际同时恢复后独立重算，7情景/6损坏证据拒绝和精确零开方检查通过。两新空目录各7 GTest、独立后7、原两套各30 C+++14 Python相关回归及复用父隔离三包791 tests通过；无新空目录package构建。

本证书的±2e−9仅原数值重放分量预算被显式作为局部初值假设；未证明整个5m连续ODE误差或真实执行/估计误差在此球内。原观测联合不确定性球没有减小/转标，原大于5mm的空捕获集保持。因此只有conditional_continuous_ODE_dwell_qualified=true；observed_initial_ball_proven/full_5m_exact_ODE_proven/model_mismatch/完整物理合同/未见/非对齐/完整上游资格仍false，landing_success=null。原旧Tc主任务仍FAIL，原STATIC/FULL旧默认3次完整记录超时/max210.708249ms保持，不能用新离线证书计算max.026ms或含输出max.145ms替代。科学图明确区分数值点与连续界。

完整观测链、全程误差与模型失配、上述时限根因、公平五运动/三成本/冻结基线contact矩阵仍待完成。所有原生产/common/dirty/sole staged/冻结baseline/FAIL、GT边界及运行禁令保持，GOAL ACTIVE，完整离线未ACHIEVED。详见CONTACT_STATIC_ENERGY_DWELL_CERTIFICATE理论/构建/VALIDATION/EVIDENCE_INDEX。

存储续接说明（2026-10-16）：当前6个重复full-restore payload缓存按build/contact_actual_period_recording_20261016/restore_cache_recovery_plan.json核canonical/各archive/727成员SHA后回收1,102,535,883字节，原canonical/FAIL/全部档案和receipt未变。restore_reclaimed_cache.py已实际重建一整727 case/fsync/逐SHA重读后再次回收；这些cache需按映射重建再运行依赖它们的历史review，不能将历史恢复receipt视为当前payload均存在。该存储操作不代表三周期时限已修复。


## 14.65 同步实际周期记录优化与固定原输入回归

2026-10-16，RUN build/contact_actual_period_recording_20261016。原STATIC/FULL旧默认cycle240/261/272的210.708249/52.294275/52.119831ms超时输入、原ELF及全部50子步/actual previous/有序采用历史先冻结。它们与历史IMPACT A-PRED COMBINED 54.448765ms不同，全部旧FAIL保留。一次同原ELF/原5m的strace诊断保留15550步/311ADOPT同一，最长write/writev124µs；instrumented无miss不作为修复证据，旧211ms唯一根因仍未证明。

最小改动限于offline共享数组记录与实际周期资源观测：原classic/defaultfloat/17位有限double/float数组在固定4096栈块内格式化，同步写入原ofstream且仍在原period中；不兼容类型/格式/locale/舍入/非有限数在写前返回原路径。无异步队列、mmap、新线程或调度变更。原common主CPP与production core/控制/求解/plant/RHS/误差球/门限不改。线程CPU/上下文切换/缺页追加原CSV，原whole_s起止和50ms门保持；新增through_cost_record_s覆盖新资源采样及其字段记录，自身最后标量/换行仍在采样之后。CPU仅诊断，不替代墙钟。

两个空目录按同一冻结configure profile实际构建，格式/资源各10 GTest通过：原15943个失败语料浮点值、10万个finite位模式、IEEE边界、负零/float提升、跨块/空数组、回退及I/O异常。两套各5重复微基准保持330110字节，仅说明用户态格式成本降低，不能替代controller时限。事前固定legacy/normal各两套完整5m任务均完成原15550步/311ADOPT，原旧Tc主GTest仍exit1。各682文件字节相同、39结果只原四成本字段变，600源/全部request、完整实际状态/控制/previous/history和事件除成本同一；未换输入/首请求/重搜/恢复退出。

四任务各312周期，API、原whole_s和新增through-cost全1248样本0miss；原whole_s各max27.565297/26.786214/26.880295/29.394352ms，覆盖新增记录的墙钟各max27.570301/26.790828/26.884416/29.398109ms。全部原分组mean/P95/P99/max、CPU带符号差、资源计数、binary进程/外层进程及原post-task export单列保存；600源准备/原deferred OCP导出位置不变。周期和导出之外的余量只叫未分配耗时，不假称已分别测得setup/finish，更不是像素/估计预测完整上游。无事后择优重跑。

5条727成员case（含一次诊断）literal base+delta封存后全部成员实际写出/fsync/重读；4条最终case再完整同时恢复，各15550步原13D/采用/首触/反弹/采样驻留独立重算，共62200步通过原预算；独立11列成本读者及6项损坏/保留miss检查通过。两新空目录各17控制+3数学+10时钟及14 Python相关回归通过，原golden/15550行clock字节同一；原静态能量证书7 GTest/精确有理数7情景重算同一（仅独立计算耗时不同）。比较脚本曾误要求耗时逐位相同的exit1及全部日志留存，修正比较范围后未重跑controller。复用父隔离三包build/test/result791 tests通过，不冒称新空目录package。

本次证实原输入记录成本改善和固定样本时限回归，不证明旧唯一停顿原因、OS长尾消除或WCET；完整上游/未见controller/非对齐/模型失配/全5m连续误差与观测球资格/完整物理合同仍未完成。原局部连续驻留仅按14.64条件证书复用，旧Tc拒绝与全部物理FAIL不改，landing_success=null。完整观测一般窗口/owner/NMPC与共同五运动/三成本/冻结baseline的公平contact矩阵继续待办。原dirty/sole staged/全部档案和禁令/GT边界保护，GOAL ACTIVE，完整离线未ACHIEVED。理论/构建/VALIDATION/EVIDENCE_INDEX以CONTACT_ACTUAL_PERIOD_RECORDING命名。


## 14.66 原始位姿一致平移拟合的开发候选拒绝

2026-10-16，RUN build/contact_coherent_translation_fit_20261016。当前源码确认旧DeckMotionEstimator在KF位置序列上拟合v/a，同时使用当前KF位置作为p；这不自动证明旧方法错误。唯一新对照在相同原门接纳的raw惯性NED位置、原1.5s/至少6样本窗口上作列主元QR二次拟合，以同一多项式输出p/v/a；所有q/w/alpha、当前update/invalid、观测age与采样/失效/重初始化门沿原stream。仅新ROS-free test模块，未改production估计器、原stream、任何control/plant/窗口/39/42/球或proof；新DTO不携带旧联合资格，始终H0/NOT_CALIBRATED。

先理论/构建/固定双max门与旧源码SHA，再实现/两空目录实际构建与每套6 GTest（5数学/异常及全部3005帧完整开发重放），原五development/601tick/noise/dropout均不替换。base完整57545行CSV与原封存预测逐字节相同，两套candidate完整CSV也字节同一。6个独立证明输入及两套各7输出文件literal封存并全部实际写出/fsync/重读，再三份完整同时恢复；独立NumPy从原接纳raw位置重新求最小二乘、重建全部平移输出，各57545行原始均值核验max差1.260104e−13，所有姿态/角速度/角加速度原值与支持/失效集合保持。GT只在独立开发误差解析式评价，未进入拟合。

事前门要求全五源supported集合在τ=.05与1s的位置max均不变差且至少一项改善。原模型两项为28.055634771/239.575767794mm，新候选为31.465872603/258.438705882mm，两套完整误差/分位数一致，故DEVELOPMENT_CANDIDATE_REJECTED，独立accuracy gate exit1留存。没有按变好场景选择输入、改门或覆盖旧FAIL，也未启动新的calibration/test或接入controller。新方法比旧方法更一致这一结构性质并不足以满足开发性能要求。图及所有逐点四通道误差/各运动21时域统计完整保存，误差样本不是真实安全概率或统计球。

原stream3+投影1、原估计器11两套相关回归和独立后5数学通过；早期回归脚本套件名错误选中0项被计数检查拒绝，exit1/0项XML保留，正确11项及另一套完整4+11补齐，不重跑开发候选挑结果。父隔离三包build/test/result791 tests通过。所有拟合/含两CSV和trace的逐帧墙钟、进程/预检/构建/封存/重放成本均保存；数据装载在逐帧计时之外，仅进程覆盖，计时末字段/换行在其采样后。没有完整controller、像素/FoV、非对齐或完整上游时限资格。

该失败候选仅保留为开发实验与回归证据，当前已验证控制器仍为原模型。原52mm联合球/5mm空捕获结果、原Tc/所有接触FAIL和历史超时保持；14.65固定4次周期回归仍是其原范围。完整观测窗口/owner/NMPC与误差/失配/未见/非对齐/完整上游/公平contact矩阵仍待验收，landing_success=null，GOAL ACTIVE。详见CONTACT_COHERENT_TRANSLATION_FIT理论/构建/VALIDATION/EVIDENCE_INDEX。


## 14.67 同KF历史的截距单因素对照拒绝

2026-10-16，RUN build/contact_filtered_intercept_ablation_20261016。在14.66 raw拟合候选拒绝后，唯一新实验直接复用原stream/config2的当前KF位置和原接纳历史，在同1.5s/至少6样本窗口求相同QR系数；只保存Δp=C0−pKF并给原21点位置加此常量，所有原v/a/q/w/alpha逐字段复制。每次拟合还核系数导数与原当前v/a在2e−12重放比较预算内，未用此预算放宽任何物理/安全门。重初始化清历史和shift，缺测不添加外推伪样本；base无预测时无候选。新的DTO始终H0/NOT_CALIBRATED，不携带旧联合球/proof，不改变原production、stream、控制、窗口或plant。

先理论/构建/固定双max开发门/原源SHA，两空目录构建（最初同一行多个GTest异常宏造成重复标签、两exit2完整保留，仅拆测试行后各fixed构建通过）。两套各6 GTest，完整3005原五development/601tick帧均值与原base float同一，所有未改列逐字段相同，candidate完整CSV两套字节同一。原6证明输入及两套各6输出literal base+delta封存/全部成员实际写出/fsync/重读，三份完整同时恢复后独立NumPy从原KF current位置重新建立队列/QR/shift；每套57545行位置核验max差6.217249e−15，独立重算导数一致性也通过，支持/invalid集合不变。原全部运动/21时域的四通道误差与mean/RMSE/P95/P99/max及逐点输出留存。GT仅在独立development解析误差计算中使用。

事前门不变：全五源supported τ=.05与1s位置max均不差且至少一项改善。原28.055634771/239.575767794mm，新候选32.015961393/243.852394013mm，两项均变差，DEVELOPMENT_CANDIDATE_REJECTED/accuracy gate exit1保持；两套完整误差一致。该结果不支持仅以同一多项式截距替换原当前KF位置；14.66原raw拟合FAIL也保留，没有换输入、挑场景或调门救援。候选不接控制，不启动新cal/test，不把开发样本误差叫真实安全概率。

两套原stream3+投影1/估计器11、独立后5新数学/clock测试和父隔离三包791 tests通过；prefix复用，不是新空目录package。逐帧算法/含同步输出墙钟与binary进程、所有命令/配置/退出码/日志/源/依赖/ELF/SHA完整保存；全量loader不在帧边界，仅进程总时间覆盖，最后自身时间字段/换行在采样后。没有实际controller、像素/FoV、非对齐或完整上游资格。

本轮仅排除了开发候选，当前控制器与旧统计球/52mm floor/原5mm空鲁棒捕获结论/旧Tc及所有物理、数值、deadline FAIL不变。完整观测一般窗口/owner/NMPC、全程执行与观测误差/失配、未见/非对齐/上游与公平contact矩阵仍未验收，landing_success=null、GOAL ACTIVE。旧6缺失cache仍需原14.65 helper；父7重复恢复cache已共享canonical inode、全部路径/SHA/receipt和原canonical inode/mtime/bytes保持，并实际拆分副本/fsync/重读再共享核验，存储补充见父RUN continuation_state及delivery_outputs。仅按不可变数据读取，新实验新目录。理论/构建/VALIDATION/EVIDENCE_INDEX见CONTACT_FILTERED_INTERCEPT_ABLATION。

封存辅助脚本首次将父索引路径误指向尚未生成的自身索引，读取前即exit1；原脚本/日志保留，修正为冻结父e327a49c…后以新命令封存，不改任何输入、模型或门。


## 14.68 原接纳下因果Singer过程模型开发门通过

2026-10-16，RUN build/contact_singer_translation_model_20261016。先理论/构建及有限六候选、全五DEVELOPMENT四通道双时域门，再实现独立NED三轴(p,v,a)因果KF：白jerk幅度.02固定，纯CA及Singer相关时间.25/.5/1/2/4s、相同R/P和原接纳，不用GT速度/相位或未来输入。原stream先核身份/时钟/观测门并重算baseline；初始化/重初始化清状态、missing/rejected不观测更新；原q/w/alpha完整保持。新模型精确块指数Q、Joseph更新与无副作用预测，均值始终H0/NOT_CALIBRATED，不复制旧联合球/CA连续proof。

两空目录构建、各7 GTest通过；两套六候选每套3005帧、57545行完整CSV无损压缩且逐字节同一，原base全部均值float同原。六输入及两套各31输出literal封存/全部实际写出fsync重读，三份完整恢复后独立SciPy各345270行重建状态/P/预测，最大差4.725387e−14，所有原支持/invalid及角通道同一。所有五运动/21tau四通道逐点误差与supported/all-valid完整分位统计、逐帧和进程耗时均留存。首次reader在最终JSON写出时int64序列化exit1，部分摘要/完整误差/原源码与外层exit1保留；只转计数Python int后primary_fixed独立重放，不重跑模型或改输入/门。

原supported双时域四通道门下纯CA拒绝（1s位置242.096677mm/速度345.762517mm/s超过原239.575768/340.512699），五Singer通过，事前排序锁定T=.25s。新50ms/1s位置max21.719771/65.713555mm，原28.055635/239.575768；速度47.002300/49.393656mm/s，原124.667107/340.512699；两角通道原值。frozen_mean_model.json只锁均值和输入/更新合同，不是安全概率/校准资格，旧52mm floor、原5mm空捕获及所有FAIL均不被改写。新cal/test/未见controller尚未启动。

两套原stream4+estimator11、独立后7数学/clock及父隔离三包791 tests通过；package复用原prefix。记录模型和含同步stdout输出墙钟/进程装载压缩成本，逐帧边界未含loader/像素生成/控制/plant，不能称完整上游或WCET。原生产估计器/stream/窗口/owner/控制/plant未改；全部原物理/数值/deadline/工具FAIL、冻结baseline、dirty和sole staged保持。完整观测一般窗口/四态/NMPC、执行与观测误差/失配、未见/非对齐/上游与公平contact矩阵仍未验收。landing_success=null、GOAL ACTIVE，所有运行禁令保持。理论/构建/VALIDATION/EVIDENCE_INDEX见CONTACT_SINGER_TRANSLATION_MODEL。

本轮开发导出时限负结果：六模型×两套共291个through-output样本超过50ms，最高634.299069ms；选定模型两套各24次，max574.662071/634.299069ms。同步stdout→xz工具存在输出反压，这些样本全保留；不是原controller/plant周期结果，也不能据模型计算小于50ms称新链路实时合格。见export_output_timing_limits.json。


## 14.69 因果观测生产者与Singer连续条件界（H0）

2026-10-16，RUN build/contact_singer_prediction_source_20261016。先理论/构建和全新前瞻协议冻结，再实现只读当前对齐观测的Producer：原config2接纳/age驱动冻结T=.25/j=.02平移KF，q/w/alpha仍原输出，不读profile/GT/未来信息；严格episode/seed/epoch/sequence/tick/时钟门先检查。输出21coarse/201dense均值，始终H0/NOT_CALIBRATED，不复用旧CA source/proof/球，不产生命令。

新Singer cell流使用同一精确F，SO3保留原左锚Exp流；完整后缀检查，四球以Singer加速度衰减/弦余项、速度Lipschitz、SO3左Jacobian范数≤1和凸性路径独立推导，返回条件数学界，不是校准集合/资格。端点原球保持，未改原52mm floor/5mm空robust捕获。

首7项夹具单位姿态/短重初始化间隔违反原门，原FAIL/源码/ELF/日志保留，仅修fixture后两套7项及3005完整帧通过。后补有限极大值反例实际复现flow/条件界输出溢出未拒绝，overflow_before_guard exit1保留；只在新输出增加finite硬拒绝，同固定反例通过。两套最终8项和同原五development/3005帧完整重跑，两次前版与两次最终版正常数据五文件字节同一，全部四套计时保留。每套57267coarse与548127dense点；10输入+四7输出全literal/base+delta封存、全部实际写出/fsync/重读，五份完整同时恢复后独立四重放。coarse每浮点同父选定模型，dense独立max差2.220446e−16；204条件fixture四球独立max差3.469447e−18，解析真值路径采样仅作实现检验，连续依据理论条件，不赋概率。

原stream4+estimator11两套、父Singer7、最终后置8及父隔离三包791 tests通过；prefix复用。新二进制同步记录覆盖当前CSV读取/解析、估计、21预测、201均值与输出/成本字段，压缩移至进程结束后；四套全部分位/样本留存，未含像素生成/检测或控制/plant，不是完整上游/WCET；前轮291次输出>50ms/max634.299069ms保留。实际本轮最大第二wall见VALIDATION，所有初始/最终记录均保存。

前瞻协议仅冻结新cal495/test500及controller保留100seed（与旧namespace不交），model/scales来自父development，cal99/rank99/.01、test100/scene覆盖≥.95、每episode支持≥.50，原噪声/profile/20Hz/30s保持；尚未生成新cal/test/controller，controller完整协议后续另冻结。没有统计资格或真实安全概率，需先cal封存artifact再新test与完整source/连续资格，不能用本轮开发重放替代。

核父1449源码/164档案与补充后，20个完整已恢复case的3919重复缓存与其immutable canonical共享inode，释放1099587584B，全部路径/SHA/mode和canonical inode不变；实际split/fsync/重读/rejoin已验证。另29个本轮重复输出释放332210176B。原6缺失cache仍按14.65原plan恢复；共享两plan及拆分helper见RUN。canonical、全部原FAIL/archives/dirty/sole staged与禁令保持。完整观测→不确定性一般窗口/四态/NMPC→独立执行与contact、误差/失配、未见/非对齐/上游与公平矩阵仍未验收，landing_success=null，GOAL ACTIVE。理论/构建/VALIDATION/EVIDENCE_INDEX见CONTACT_SINGER_PREDICTION_SOURCE。


## 14.70 冻结Singer的全新495cal/500test联合网格验证

2026-10-16，RUN build/contact_singer_joint_calibration_20261016。先理论/构建、冻结协议3ef3a326…/profile/模型/scales，再用独立sensor-only进程与只读observation的21-grid exporter；原Producer/Filter/接纳和T=.25/j=.02/q/w/alpha均未改，GT只用于sensor及独立评价。controller100保留seed未生成。

全部495cal（每scene99）逐轨迹两套实际程序、literal封存/全成员实际恢复/fsync重读及独立MT/SciPy/GT重放后，按原rank99/.01和development scales冻结artifact SHA 6d150f79decf5bc7aa5b6e5d08134e9429e8640e74617a0f649aea1c552b1ccc；自身封存/实际恢复/独立rank/bounds通过后才开始第一条test。全部500test每scene100/100 joint inside、全episode支持≥.50，固定原≥95/100门通过，artifact未改。仅canonical五运动/原噪声/失效/20Hz30s/exact odometry有限21-grid经验结果；99%有交换性/同源假设，不是真实安全概率/未见controller或完整source/连续/执行资格，H0/未登记保持。

新597995帧、543755 valid/398421 supported起点、主11418855预测格点，两实际构建完整均值/meta一致；独立sensor差max3.330669e−16、平移均值9.769963e−15。所有原始观测、完整21-grid、逐点四误差、失效/支持、score最坏点、每scene/tau全部统计和主/副全部耗时/进程/病例成本保存。原201内部均值仍算，但本事件/记录21格，未另称201域已校准。纯整数XOR/byte置换/LZMA literal codec无lossy/浮点重建；995档案25375成员共1673702916B（rawtar4536780800B）全部实际逐病例恢复/复算后回收自身成功缓存，再独立全SHA复核。915档案在HOME，80在/var/tmp同名RUN/cases/test，两个完整index明列所有archive/member/SHA/原路径/真实恢复凭证；不是全995同时展开，不能仅复制HOME。

新future位置球min49.232168mm、1s144.781712mm仍大于原5mm必要半径门。实际contact_terminal_candidate.cpp:419及原gap幅宽10mm注释核对，20点Fraction严格余量全正，按同一joint合同注册后必要筛选仍为空；这不是实际owner/controller执行，也不称物理机会不存在或捕获/着陆成功。旧52mm球/所有原FAIL不覆盖，门不改。

首include错build exit2、helper非法字段名解析exit1、相关环境漏copy exit1及源码/日志均保留，仅工具修正；三个非法generator输入为预期exit1无输出。两套Source8、后Source8/父Singer7、joint4/codec4及两套4stream+11估计器、父隔离三包791通过；prefix复用。按照已授权清理，2105个可重建Zotero HTTP cache文件释放929083392B，先核未被项目证据引用；项目/文库/FAIL/档案不动。源/编译依赖/ELF/环境/所有命令/日志/退出/SHA均封存。主/副共1195990帧cost全部保留，当前生产者帧不含像素生成/检测、owner/control/plant，部分test末段与包回归重叠，不称完整上游/WCET，旧291次/历史deadline FAIL保持。

完整观测一般窗口/四态/NMPC、source/连续/全运动/执行合同登记和可实际采用的精确估计/不确定集、未见controller、非对齐/上游、全程误差/失配与公平contact仍待验收。已看本轮cal/test不得再调参，未来模型须development选择后另新cal/test。原Tc/39/42/50ms、dirty/sole staged/baseline、全部禁令和GT边界保持，landing_success=null、GOAL ACTIVE，无stage/commit/push。理论/构建/VALIDATION/EVIDENCE_INDEX见CONTACT_SINGER_JOINT_CALIBRATION。


## 14.71 Singer连续条件界与原接触窗口适配离线验证

2026-10-17，RUN `/var/tmp/contact_singer_continuous_source_20261016`。这是test-only离线适配模块，不是runtime接线。输入为原对齐Producer的21格四通道联合球、有效性/支持/年龄及 `SYNTHETIC_AGE0` 身份；输出为201个连续时间均值/条件球，并只将严格 `H <= 1s` 内的原20端点送入窗口适配。全运动界与原Singer状态转移固定，未修改原端点球、5mm必要半径或严格可信时域；GT只用于独立数值重放与评价。连续界以冻结21格联合事件为条件，不是无条件真实安全概率。

两套隔离构建的builder各5项、source/window各7项通过；独立数学重放5项通过。9个完整episode（5 development、2 calibration、2 held-out test）共5409帧、3601个有效起点、723801个连续输出点及52812次原binder尝试。所有literal归档实际恢复、逐文件核SHA、独立重放；两构建5409帧状态、命令、窗口与路径裕量相同。固定probe有1808帧 `H=0` 未执行、2591帧 `WAIT`（没有接触可行机会）、1010帧因固定初态违反原硬路径几何/边界进入 `RECOVER`，5409帧均无控制命令。故本结果没有COMMIT、plant执行或接触成功。

从粗帧读取/解析至cost record的两构建均值/max为1.037/4.162ms和1.020/3.279ms，均未观察到单帧超过50ms。此边界不含像素生成/检测、完整估计owner/任务状态机、NMPC、plant、逐帧fsync或退出成本，不能替代完整上游周期/WCET或原tick272故障验收。完整逐阶段分位数、窗口原因、39维初态裕量、原始命令/配置/退出/日志及九份archive SHA见[验证记录](../results/CONTACT_SINGER_CONTINUOUS_SOURCE_VALIDATION.md)和[证据索引](../results/CONTACT_SINGER_CONTINUOUS_SOURCE_EVIDENCE_INDEX.json)。

普通控制包测试与相关回归已通过；一次全工作区Release构建因根分区 `ENOSPC` 中断，未通过。模块没有接入完整观察→估计→一般窗口→WAIT/COMMIT/RECOVER/ABORT→NMPC→独立执行评价；视觉失效恢复后的终端采用、非对齐延迟、全上游耗时、共同执行模型基线/三组cost-only权重/必要消融及first-touch/rebound/finite-settle仍待验收。完整离线未ACHIEVED，SITL、在线接管、真实动态接触、正式采集和实机禁令保持；`landing_success=null`。

## 14.72 Singer过程噪声development筛选及冻结重放

2026-10-17，RUN build/contact_singer_process_noise_selection_20261017。只在原五个DEVELOPMENT scene、3005帧、同一原接受状态/观测/机体位置、T=.25s和冻结R/P/姿态流上，按事前协议筛选四个连续白jerk幅值。两套独立Release构建四候选均完成；预测CSV压缩与解压SHA逐候选相同，更新状态/协方差与source列除计时外逐字段相同。独立SciPy在完整实际恢复的数据上重建230180行，状态/协方差/预测最大差2.22e−15，supported/invalid与角运动通道保持原值。滤波数学5项、粗恢复/流式观测5项、估计器11项通过。

g=.005和.01通过同一development max误差门，按预登记排序选g=.005，仅允许另行冻结calibration/test协议。所选50ms/1s最大位置误差21.715703/65.666065mm、速度46.970201/49.352928mm/s，仍明显高于原5mm必要余量；它没有覆盖率或安全概率资格，原g=.02的49.232168mm联合球不能转用于新均值。H=0/NOT_CALIBRATED，没有启动cal/test/controller/plant，landing_success=null。原原始门拒绝与所有FAIL不变。

所选候选3005周期分段统计均完整保存。同步through-output mean/P95/P99/max=2.432365/.317786/.597912/554.124341ms，23周期超过50ms；候选内部max .416649ms但不覆盖输出长尾。该数据不含像素/检测/owner/实际控制/plant/加载，也不是controller时限或WCET。首次parity断言误比raw forecast、初次编译接口错误、环境漏配及一次恢复视图误选均保留；修复后通过的两套数据实际literal封存/恢复/fsync/SHA重核，候选归档SHA-256 71d8fdcdb02897f24c3d19b237f505d4ddb7e3bf2182fb4e73f3a421a1ad0934。

下一步先按顶层优先级复核原IMPACT tick272周期与5 raw4/21 raw0原门拒绝，按原request/previous/donor闭合任何剩余FAIL；随后才冻结新cal/test协议/seed。随后仍需未见controller、完整可信域到一般窗口/四态/NMPC、非对齐和全上游执行时限，以及实际命令的首次接触/反弹/有限驻留评价。详见[结果](../results/CONTACT_SINGER_PROCESS_NOISE_SELECTION_VALIDATION.md)与[证据索引](../results/CONTACT_SINGER_PROCESS_NOISE_SELECTION_EVIDENCE_INDEX.json)。完整离线GOAL仍ACTIVE且未ACHIEVED，SITL、在线接管、真实动态接触、正式采集和实机禁令保持。


## 14.73 选定过程噪声模型的development Producer重放

2026-10-17，RUN `build/contact_singer_process_noise_calibration_20261017`。仅实现隔离、H0的观测到均值Producer：原6DoF估计与接纳状态不变，平移使用development筛选出的`T=.25s, g=.005`，姿态和角运动流保持原值。输入为严格身份/时钟连续的image-time对齐观测；不读取GT/profile/未来信息，不连接生产、window、controller或plant。

两套独立Release构建及同一原五development episode的实际3005帧重放均通过；每套2项C++测试通过。原状态、supported/invalid集合、g=.020父Producer及原角通道保持一致。g=.005的新21点预测与冻结筛选文件1,145,340个浮点逐值相同；独立SciPy/SO(3)重建548,127个稠密点，最大差`2.220446049250313e-16`。primary/secondary的非计时输出逐字节相同。两份输出共10个成员、195,061,089字节封存；真实恢复、fsync、逐成员SHA核验后，从恢复副本再次独立重放通过。完整命令/配置/失败历史/时延分位数及SHA见[验证报告](../results/CONTACT_SINGER_PROCESS_NOISE_CALIBRATION_VALIDATION.md)与[证据索引](../results/CONTACT_SINGER_PROCESS_NOISE_CALIBRATION_EVIDENCE_INDEX.json)。

该次结果只验证development均值源，当时没有生成新校准/独立测试数据，也没有概率、连续时间、runtime或完整周期资格。分段through-output无>50ms样本仅适用于本离线读/算/写边界，不包含传感器/像素生成、视觉检测、owner/controller、plant或调度；不能覆盖旧selected exporter已有的23次>50ms同步输出样本或原完整周期失败。后续generator/evaluator与协议冻结事实见14.74；原49.232mm球、5mm空捕获结果、所有旧FAIL和运行禁令保持，`landing_success=null`、完整离线GOAL仍ACTIVE。

## 14.74 选定Singer模型的独立统计与封存流水线

2026-10-18，同RUN新增sensor generator、独立201×4 episode误差与统计evaluator、双实际构建及literal恢复重放流水线。两套generator共10次复现原五development seed，观测CSV逐字节相同；两原始构建及实际恢复副本的development scales SHA均为`d267e04589359c93ea670cc9bc40b51ca202e4bf34cb4b50304e8bc2e5ee5d22`。五个完整development病例共3005帧、1997个supported起点、548127个dense点；独立sensor/KF-mean/dense最大差分别为`2.22e-16/1.33e-13/2.22e-16`。五份70,174,192B literal档案、135成员、217,507,840B raw tar均实际全恢复/fsync/核SHA并独立复算一致后才回收本轮成功重复缓存。

统计/数据保护12项、两套Producer各2项、两套原stream4+estimator11和复用codec4通过。复现并修正了未冻结代码中“test支持失败可计入5个覆盖失败”的统计合同偏差，最终要求500个episode全部支持门通过且各scene至少95/100联合覆盖；没有放宽原门。reader的601/episode tick/global cost索引、恢复目录误选、shell包装及dirty输出目录拒绝等FAIL全部保留。原dirty CSV字节SHA不变。当前未重跑全工作区colcon，既有ENOSPC失败仍保留。

两套新development病例的全3005帧through-cost-record mean/P95/P99/max为`0.263468/.311661/.459577/.566033 ms`和`0.268886/.314038/.496116/.569950 ms`，0次>50ms；每病例包含独立误差评价、压缩/真实恢复/再次独立重放的外层进程约24.19–25.59s，所有帧样本与各阶段/进程成本保留。这不含像素/检测、owner/controller/plant或调度，不是完整上游时限或WCET，旧23次输出长尾FAIL不覆盖。

prospective protocol SHA `a513534ec76f673410b599828853cc51c3f14bc510e091bb075f178ad505cd4d`冻结184个源码/合同及58个运行依赖SHA，连同两实际ELF、profiles、dev尺度和seed清单封存195成员并真实恢复核验。原495 calibration已完整结束：五scene各99、全部支持门与逐病例实际恢复/独立重放通过，原批次退出0，完整索引SHA为`e7b08b5a1613285e79d306aecf926ceea8bdde9ecf50251fca73e93d406b1e47`。rank99 artifact SHA为`da020f2b387ec39bfebaac7d4099ac5bc864f79dc43ca6589e073ecd375dc67a`，两成员355,592B literal已实际恢复。新增独立495原始误差核验退出0（545.539250s），五scene rank99及804个全局界与原结果一致，结果自身封存并实际恢复后才启动固定500 test。500 test仍在运行，尚未完成全量测试及独立原始事件核验；H0、未登记runtime、landing_success=null、完整GOAL ACTIVE。 完整命令/日志/退出/SHA见[验证报告](../results/CONTACT_SINGER_PROCESS_NOISE_CALIBRATION_VALIDATION.md)、[证据索引](../results/CONTACT_SINGER_PROCESS_NOISE_CALIBRATION_EVIDENCE_INDEX.json)与handoff。

g=.005的development 50ms位置max仍21.715703mm>原5mm必要余量，未获得一般窗口可行性、COMMIT、连续时间/执行资格或runtime登记，H0/NOT_CALIBRATED。完整观测→一般窗口→四态→冲击约束NMPC→独立接触执行、未见controller、非对齐/完整上游、全程误差/失配及公平contact仍未验收；旧球、所有FAIL、GT边界与SITL/在线接管/真实动态接触/正式采集/实机禁令保持，landing_success=null、GOAL ACTIVE。

## 14.75 原始误差流的独立统计读者与顺序续接

2026-10-18，RUN `build/contact_calibration_trace_audit_20261018`。新增只读Python统计核验器，不导入原episode evaluator/joint统计函数；从literal的errors.bin和原meta重建accepted/support，对全部201×4原误差逐坐标求max/score。原五development病例3005帧、2727个valid/1997个supported起点全部读取，4020个maxima与原评价/receipt及冻结scale逐值相同，自尺度score均严格1。它没有重新构造GT误差/滤波状态，也不是未见controller测试。

10项格式/统计/保护测试通过；新增反例曾复现UPDATED早于初始化漏检exit1，修正前源码/测试/manifest与FAIL保留，最终要求先初始化才有valid/UPDATED。9个源码/合同与全部开发日志封存37成员、62,408B literal，SHA`bfbbcf12ddedc34a548da3ba45f2dc5d057c7a7f823518c3a41865b495f6cf33`，真实恢复/fsync/核SHA后，从恢复代码再次执行10项测试和五场景4020个最大值复算，全部一致。读者源码SHA`16dc9dcfa853b5e0b61c1b1a1027b75834365a42d719aaae3a15ab10df4406db`。

原顺序执行器按原calibration PID/start ticks/argv等待到其退出0，没有重启原cohort。原artifact封存/恢复和独立495原始误差/score/rank99/804全局界核验及结果封存/恢复已实际通过；独立核验读取此前已实际恢复病例的literal内存解码，不宣称再次逐病例落盘恢复，也没有重建GT误差或滤波状态。固定500 test仅在全部前置门通过后由同一顺序进程启动，完整500原始事件/支持门/FAIL分类核验尚未完成。源码变化、PID复用、缺退出/完整索引或任何操作失败均停止，不重生失败输入。

原184源码/58运行依赖、模型、seed、bounds和39/42、5mm、50ms门没有修改。原source age=0及solver起点0/1限制仍在，不能修改元数据冒充非对齐资格；完整闭环/未见/非对齐/上游/公平contact尚未验收，H0、landing_success=null、GOAL ACTIVE。详见[读者报告](../results/CONTACT_CALIBRATION_TRACE_AUDIT_VALIDATION.md)与[独立索引](../results/CONTACT_CALIBRATION_TRACE_AUDIT_EVIDENCE_INDEX.json)，活handle/PID按handoff核实际状态。

2026-10-18校准完成元数据复核：原184源码、58运行依赖与读者9源码SHA全部一致，两个结果literal档案及实际恢复成员再次逐SHA读取一致；HEAD、空暂存区及受保护dirty CSV字节保持。文档更新前7份原文档/索引已持久保存，证明与命令见RUN `calibration_completion_metadata.json`。只读source-count检查曾把整数计数字段当列表而退出1，原stdin/输出/退出及SHA已保存于`source_count_probe_failure`；更正为184/9计数比较，没有修改冻结数据。


## 14.76 冻结独立测试的四进程并行执行

2026-10-18并行执行修订：用户要求加速测试，已按[执行约定](../reference/CONTACT_FROZEN_TEST_PARALLEL_EXECUTION.md)启用4个独立病例进程；调度前186例完整，保留下一例1610100087给同一原驱动，余313例并行。原驱动PID794375/start78347503在调度期间为T，只有当前原子例自然完成后才派发；没有启动第二个cohort。进度读新RUN/state.json（原test_state在恢复前不推进），新handle4476，原顺序handle36447/监督783203继续持有。并行结束后恢复原驱动、由原代码有序汇总全部500并执行独立raw500核验；不把当前部分病例称完整通过。原184/58/读者9和artifact冻结SHA保持，统计FAIL与操作FAIL不覆盖、不重生成。所有原始wall样本保留，但并行资源条件单列，不用于串行基准或50ms控制资格。调度保护4项及实际恢复源码的同4项均通过；新源码/协议11成员literal已实际恢复/fsync/核SHA。GOAL ACTIVE、H0、landing_success=null，所有运行禁令保持。


## 14.77 选定过程噪声模型的5ms连续条件包络

2026-10-18：选定g=.005模型新增5ms锚连续条件包络，复用原Singer/SO3内核，201原球逐binary64保持；SO3中点沿原50ms粗cell取值，避免非交换旋转重基错误。两新空目录各5项C++保护测试、两套原五development共3005帧/800797输出点通过；独立SciPy均值/四球/200全cell余量最大差8.881784197001252e−16，所有1997个受支持起点满足本条件运动域。8个新模块文件及实际编译头依赖、原输入与理论/构建封存并实际恢复；恢复源码另行空目录构建5项通过，恢复读者4项及两份完整恢复数据的独立重放一致，原selected Producer各2项回归通过。此为条件数学，H0/未登记：没有一般窗口采用、controller或plant，不补统计/执行或真实安全概率资格。当前g=.005固定500 test仍在四进程运行，须等待原有序500汇总+独立raw500+封存恢复；原184/58/读者9和artifact SHA不变。新位置球最小41.574989mm仍大于原5mm必要半径；不得据此放宽门或把空窗/恢复称着陆。GOAL ACTIVE，landing_success=null，原Tc/39/42/5mm/50ms、GT和全部运行禁令保持。

完整源/输入/ELF/档案SHA、实际恢复凭证与全部耗时见[验证报告](../results/CONTACT_PROCESS_NOISE_CONTINUOUS_ENVELOPE_VALIDATION.md)及[证据索引](../results/CONTACT_PROCESS_NOISE_CONTINUOUS_ENVELOPE_EVIDENCE_INDEX.json)。本次没有修改生产/估计器/guard/owner/窗口/物理代码；没有重跑全工作区colcon，原ENOSPC失败保持。


## 14.78 新过程噪声完整995统计资格与耗时账本

2026-10-18最新完成：g=.005固定495校准与500独立预测测试及两个全量原始误差审计均结束；五scene各100/100 joint inside、全部支持门通过，统计FAIL=0。artifact da020f2b…5dc67a未改，test index SHA e5f96d2e9870e68174ac86e597b27d9db83b9a05c6cb5658a27ed809e988d692。313例四进程完成后，同一原驱动恢复并按原seed顺序汇总全部500；原监督继续完成raw500和结果封存/实际恢复。原handle4476、36447均已终止，不再poll/重启。完整耗时账本实际读取995病例两构建的1195990帧成本，逐项与原receipt一致，按串行前缀/四并行/串行续接分组；源码和两账本封存/实际恢复，并由恢复读者重新核SHA/全部统计与超时身份通过。该统计只适用于canonical exact-odometry、有限episode/201格/原支持集合；不是未见controller、真实安全概率、完整上游或WCET。Producer仍H0/未登记，5ms连续条件数学不自动给H1；新球最小41.575mm仍超过原5mm必要半径。完整观测→一般窗口→四态→NMPC→接触、未见controller/非对齐/完整上游/公平contact仍未闭合，GOAL ACTIVE、landing_success=null；全部原门/FAIL/GT及运行禁令保持，无stage/commit/push。

完整命令/退出/log、源/账本/档案SHA、恢复凭证和分组成本见[验证记录](../results/CONTACT_SOURCE_TIMING_LEDGER_VALIDATION.md)及[证据索引](../results/CONTACT_SOURCE_TIMING_LEDGER_EVIDENCE_INDEX.json)。历史14.74–14.77的运行中状态是当时捕获，当前以本段为准。


## 14.79 选定源的离线条件H1与共享接线

2026-10-18：新g=.005源的独立offline joint tuple已登记。原Producer的H0/均值/支持门不改；新派生Packet仅在原age0支持集合及全200个5ms cell运动门通过时为条件H1。两套实际完整3005 development帧保持原coarse/dense/meta/summary四文件逐字节同一，1997起点/401397派生点经共享guard接纳，独立SciPy/原201球逐点核验max差8.881784197001252e−16；其余H0不补值。原共享guard在新tuple同一Packet上退出1已保留，登记后两构建各5项通过，原Packet二进制/身份JSON逐字节同一。旧源/guard/trajectory/rollout/candidate/window/Producer相关105项、全新Release工作区3包build/test/result共791项通过。完整源码757成员、两份输出各7成员已封存并实际恢复，从恢复读者重放一致；只回收自身已验证重复export缓存，旧证据/FAIL/baseline不动。

这只交付源资格与共享forecast接线；Runtime/ObservedNominal/Known重标/非age0/非对齐和执行资格继续拒绝，所有旧tuple/floor、39/42、5mm、50ms、Tc与运行禁令保持。单元窗口20次仍为原ROBUST_GAP_NECESSARY_SET_EMPTY，无命令或solver诊断；固定新球最小41.575mm>5mm，不称完整任务或着陆成功。原30秒任务的两次视觉失效触发5m粗恢复符合原合同，本轮没有改其恢复高度/门或延长旧预算。完整观测→owner/NMPC→接触、5mm可行性、未见controller/非对齐/像素上游/公平contact仍待完成，GOAL ACTIVE、landing_success=null。

此次仅四个共享guard/trajectory文件有意改变；历史a513534e…协议的184源不能再全部与工作树比较为同一。原四文件字节/SHA及完整统计源封存在原档案与本轮before_shared_registration中，其余180源、58运行库、读者源和原数据保持。完整证据见[验证记录](../results/CONTACT_SELECTED_SOURCE_QUALIFICATION_VALIDATION.md)及[索引](../results/CONTACT_SELECTED_SOURCE_QUALIFICATION_EVIDENCE_INDEX.json)。


## 14.80 有界谐波原型失败收尾与用户暂停

2026-10-18按用户请求收尾暂停：有界谐波开发20例全部数值FAIL已保留，H0/5mm门未验收，不再自动运行。既有离线源资格与全部运行禁令保持，完整目标未完成。本轮五数学/三读者保护测试通过，四进程20开发用例全操作FAIL(14 support/6 phase1，HiGHS scaled/unscaled状态)，没有可验收预测；20原前缀独立重构和SHA核验通过。异常前LP局部树未落盘，不能称完整树重放。未读cal/test、未运行controller/plant；原184源码四个已登记预期差异及58运行依赖保持。旧成功和FAIL不重分类。无stage/commit/push，landing_success=null。详见[开发收尾](../results/CONTACT_BOUNDED_HARMONIC_DEVELOPMENT_VALIDATION.md)及[证据索引](../results/CONTACT_BOUNDED_HARMONIC_DEVELOPMENT_EVIDENCE_INDEX.json)。用户明确恢复前不启动后续任务。

## 14.81 原20个LP数值修复与强制枚举预算反例

2026-10-18用户恢复完整离线开发。原冻结源码/原20输入逐字节同一复现14 support/6 phase1失败，保存每个首失败完整矩阵及异常前局部树。仅改变原型LP求解策略为highs-ds、presolve=false、primal/dual tolerance=1e-9；同20矩阵全部成功，最大原始不等式违反6.245004514e-17。独立重构全部矩阵/原频率与objective、Fraction对偶/box余项和70位基核验通过，最大基误差8.371317e-16。没有接受NOTSET、改变模型/噪声/球/门或以成功状态代替证书。

进一步精确反例：四个原static前缀的z/roll/pitch测量区间各有共同常量见证，该零振幅函数对任意频率均可行，因此有效phase1证书不能排除任何节点。原强制深度15需要65535节点，冻结预算8191必不足。修复后原static tick100/z实际数值正常，8191节点/4frontier、50.967570s后返回BUDGET_EXHAUSTED；独立逐节点全部支持/精确证书/70位基和frontier覆盖重放通过。这只证明原算法预算不充分，不证明5mm物理不可行；尚无完整20预测或GT预测误差评价，H0、landing_success=null。原20 FAIL/原档案/全部旧球及阈值保持，未启新cal/test/controller/plant/SITL。下一算法必须保留所有频率覆盖，不能删剩余区间或增原预算。

理论、复现命令、原输入/源码/LP/计时、独立核验、相关回归及实际恢复范围见[报告](../results/CONTACT_HARMONIC_NUMERICAL_QUALIFICATION_VALIDATION.md)和[证据索引](../results/CONTACT_HARMONIC_NUMERICAL_QUALIFICATION_EVIDENCE_INDEX.json)。原五数学、三独立保护和新增四数值/失败留存检查通过；整仓构建与闭环验收不由这些检查替代。GOAL ACTIVE，无stage/commit/push，完整离线未完成。

## 14.82 全频率连续外包络与有限数值修复

2026-10-18：新六变量频率Taylor外包络保留完整连续频率区间，二阶余项/精确对偶/向外右端构建，原模型/20输入/噪声不变。固定ε/64分辨率停止规则下，整个原30s/1s域最多4095节点，低于原8191；原15深度/门不改。首轮20例13完整/7数值FAIL，247.049936s，完整原输入/首失败LP/局部树/输出封存并实际恢复。恢复源码独立31214已输出节点、精确证书/70位算术最大加权误差6.412857285e-14，13条完整四球均含GT；完整20与开发门FAIL不改。

一个事前声明的highs-ipm替代策略在7原失败矩阵全部通过，最大原始约束违反8.627151751e-18。只在status4最多一次替代，原失败状态保留；basis/余项/约束AST与原协议同一。修复后20例全部完整、518.043864s、exit0，全部支持树/预测封存并实际恢复。其完整逐节点/70位/GT独立读者仍在同一实际进程运行，不能称全20证明通过。原static最佳50ms位置球5.546584mm仍不满足5mm。提升8项/独立3项/最终矩阵字段4项、原12项Python及相关C++39项通过；未重建整仓，不借父791项充新验收。参见[记录](../results/CONTACT_HARMONIC_ENCLOSURE_DEVELOPMENT_VALIDATION.md)与索引。

## 14.83 同一集合的连续名义截距中心映射

2026-10-18：原名义minimax历史误差未最小化固定首预测时刻的球。新只读映射使用同20的原完整集合，平移a项到固定τ=.05区间中点，其它参数/速度/加速度/角通道不改；所有时域由一条连续曲线生成。四球从原全区间与新均值按Fraction平方/向外舍入重算，不修改旧球/集合/实际状态。20映射已完成、封存及实际恢复；原输出各scene最小50ms位置球static/constant/heave/rollpitch/combined=4.627119/1.737998/2.273583/3.520068/1.340388mm，仅为待完整核验的候选。4数学与3独立损坏证据检查通过。父完整20数学通过后，由唯一监督执行恢复源码的新中心/全盒覆盖/60GT误差核验；当前新开发门仍未验收。

原型数十至数百秒数学计算50ms不合格，不能拿映射小成本代替。只有三点/canonical exact-odometry条件开发输出，未证明连续源/一般6DoF/联合噪声/执行误差，尚未新cal/test/controller/plant或一般窗口采用。原static失败、全部旧球/门/GT和运行禁令保持，GOAL ACTIVE、landing_success=null，无stage/commit/push。命令、原始成本、档案/恢复、活reader及监督身份见[记录](../results/CONTACT_HARMONIC_CAPTURE_CENTER_VALIDATION.md)与[索引](../results/CONTACT_HARMONIC_CAPTURE_CENTER_EVIDENCE_INDEX.json)。根分区已满造成临时文件/缺读者冻结的操作FAIL，保留后改用/home临时路径恢复，不改数据。

2026-10-18收尾增补覆盖上述运行中状态：同一父reader完成20例58,304节点、Fraction支持/排除与70位算术，最大加权误差6.893395445e-14；全部60项GT四球通过，但旧static5mm门FAIL保持/exit1。监督从恢复源码完成新中心的名义/精确全盒/完整字段/60GT，五scene原开发门全部通过，reader及监督exit0并终止。最终日志/报告封存和实际恢复完成，不再poll/重启原进程。该开发门仍非可用窗口：static250ms/1s位置球5.545420/7.487394mm、50ms姿态球.0196425rad，完整提前量/联合几何与50ms计算、连续源和执行资格均待补。旧球/失败/运行禁令不变。

存储能力恢复仅涉及旧项目编译器`.o`中间缓存：2159原对象349452968B去重为199唯一字节成员、7982368B无损档案；每个完整原对象均实际写出/fsync/重读核SHA后移除旧中间缓存，根可用恢复154841088B。原运行ELF、库、源码、观测/命令/结果/所有FAIL未改；逐路径/模式/时间戳及恢复图在中心RUN/compiler_cache_retention。本操作不代表新构建/测试或物理资格，GOAL仍ACTIVE。

## 14.84 原旋转cube的状态相关支持外包络

2026-10-18：同原20前缀/噪声，利用左乘旋转cube的Euler梯度积分，收紧逐帧角观测外界，复用已证明对偶更新同一父频率分区。20例完整、60项矩阵导数/GT四球从恢复源码独立通过，精确新排除488叶/0保守回退；父58,304节点证明SHA固定。静态600/50ms姿态球降至.004161224rad，位置仍4.627119mm、理想充分gap预算5.383890mm。数学5/独立3及相关5+3+25回归通过，完整读者277.351294s；集合更新mean/P95/P99/max=16.326949/50.425393/50.812607/50.909411s，20/20超过50ms，不含父识别与完整上游。H0，无窗口/执行/新全仓构建资格，旧失败和全部门不变。源码、原支持/20输入、命令及实际恢复见[验证](../results/CONTACT_STATE_DEPENDENT_ROTATION_ENCLOSURE_VALIDATION.md)和[索引](../results/CONTACT_STATE_DEPENDENT_ROTATION_ENCLOSURE_EVIDENCE_INDEX.json)。

## 14.85 导出位置球与姿态球乘积的必要排除

2026-10-18：原四足对角线给出任意UAV姿态下的必要宽度`2ρp+d sin(min(ρR,π/2))≤.01m`，独立精确有理下界核对60份证书，50个导出乘积认证为空、10个未决。静态最佳600/50ms超限下界0.767204mm，零执行误差也不能满足此乘积。4数学与独立全60检查通过；不读GT。此结论仅否定球乘积表示的充分性，不证明原观测物理不可能，不改变原噪声/5mm/Tc/约束或Goal范围。完整离线仍ACTIVE，landing_success=null。记录与恢复见[验证](../results/CONTACT_PRODUCT_BALL_CAPTURE_OBSTRUCTION_VALIDATION.md)和[索引](../results/CONTACT_PRODUCT_BALL_CAPTURE_OBSTRUCTION_EVIDENCE_INDEX.json)。

## 14.86 谐波系数与频率偏移乘积的一遍收缩输出

2026-10-18：新每保留叶固定phase1+四个系数支持，Fraction认证c/d范围后收紧e=cΔω/h=dΔω的box及原Taylor幅值，复用父future对偶；无新参数搜索/噪声改变/删未认证叶。原20例全完整/exit0，342.854561s，全部输出及恢复源码封存并逐成员实际恢复。数学4/独立保护3/故障2与相关5+4回归通过。候选static600/50ms理想gap预算4.756658mm，250ms/1s仍5.940805/7.899892mm；不把原30s末尾的预测当任务成功。更新mean51.727395s/max158.430345s，20/20超50ms，不含完整上游。唯一恢复源码独立reader仍在逐叶/全60GT核验，完整门未验收，H0，无实际窗口/控制或新全仓构建资格。原球、50个旧乘积反例、全部历史FAIL/门保持。事实及活进程续接见[记录](../results/CONTACT_HARMONIC_COEFFICIENT_CONTRACTION_VALIDATION.md)和[索引](../results/CONTACT_HARMONIC_COEFFICIENT_CONTRACTION_EVIDENCE_INDEX.json)。

2026-10-18本段收尾覆盖上述运行中状态：原同一reader session2259自然结束/exit0、972.536010s，20例/60项完整字段/GT四球独立通过。新增认证排除522叶、26808收缩叶、0保守回退，加父已排除488恰覆盖原27818叶；最大future算术6.89339544544055e-14。新导出乘积43空/17未决，旧50反例保持；不是实际窗口。完整报告/退出/日志及最终生命周期已封存实际恢复，H0/50ms FAIL/一般6DoF与执行资格不变，GOAL ACTIVE。

## 14.87 条件集合的连续0..1s包络

2026-10-18：固定200个5ms cell，以五次/三次/线性Hermite分别外包f/f'/f''误差，用Fraction Bernstein范围与解析6/5/4阶导数余项覆盖完整连续域和初段短外插；不微分含未知ξ的余项。原20输出/135成员实际恢复，独立读者另解Hermite系统和Bernstein配点，4,000cell/4,020名义节点/8,020GT重放全部通过/exit0，24.168156s；标量算术最大8.765316010981198e-16，采样仅回归。数学7、独立/故障5、相关4+4通过，原临时零宽支持导出FAIL先复现后修复且保留，未新全仓构建。

构造mean/P95/P99/max=.532236/.900487/.916989/.921115s，20/20超过50ms；不含父识别、窗口/控制/plant，不称完整deadline通过。原20前缀在原30s内理想gap合格cell为combined209/constant163/rollpitch58/static0/heave0；末前缀的7静态/97升沉cell超出原预算，不当任务成功，不排除未检查前缀或真实联合集合。H0、一般6DoF/源/执行/实际窗口未过，未开新cal/test/controller/plant；完整Goal ACTIVE。证据及恢复见[验证](../results/CONTACT_HARMONIC_CONTINUOUS_ENVELOPE_VALIDATION.md)和[索引](../results/CONTACT_HARMONIC_CONTINUOUS_ENVELOPE_EVIDENCE_INDEX.json)。

另从恢复源码与原输入在空目录实际重建20个预测payload，全部xz逐字节同一，exit0、19.973399s；Python3.10.12/NumPy1.21.5/SciPy1.8.0/mpmath1.3.0及OMP/OPENBLAS各1已记录。该重放不是新全仓构建或完整50ms验收。


## 14.88 因果相对6DoF谐波候选与联合代理负结果

2026-10-18：新test-only C++17候选用原3005帧available对齐观测、固定QR变量投影频率网格/局部细化，输出完整ZXY及旋转机体参考中的p/v/a、R/ω/α和12维联合shape。共同仿射里程计偏差/共同yaw的抵消、非对齐接收与因果快照等10项数学/异常通过，恢复源码空目录编译同10通过；Python15及相关5+4回归通过。首版角速率Jacobian列/半正定接纳3FAIL与评价时钟2FAIL均先复现后修复，源码/原输出保留。独立SVD/矩阵导数读者核完3005帧、2426有效origin/54966导出点，均值最大差1.082921e-6、shape相对差2.132220e-6；冷恢复二进制全部预测/参数CSV逐字节同一、全201摘要一致。stream保存21锚及201摘要，不冒称直接存全密矩阵。

局部有效预测through-export mean/P95/P99/max=7.173344/7.950529/8.417707/12.532409ms，2426/2426≤50ms；原20全201前缀max12.238022ms。全部3005帧原分段计时保留；排除getline/journal自身写入、像素/坐标时间上游、窗口/NMPC/实际采用/plant和完整记录，非完整时限资格。

GT只在development评价侧；q_dev=4.912652289257682为全记录诊断、非校准。五场景最佳理想gap预算14.587667–17.615029mm，全部原5mm门FAIL。以原30s内记录见证所需较小尺度，Fraction必要条件排除全部54966点（预算内52916），最近法向半径下界14.424760mm；精确回归leverage还排除2426个origin的全未来代理定义，最近下界6.472859mm。另恢复读者不导入被测实现，用矩阵SO3/特征分解/精确LDLᵀ、Hamilton和原始矩公式核完全部误差/预算/证书，exit0，最大误差差1.110224e-16、score相对差3.298229e-12。这只拒绝该proxy；不证明观测物理不可能，不把连续精确定义结论冒称全浮点函数证明。

原开发档案53成员完整实际恢复，最终metadata/两版评价/新代码另封存实际恢复；自身PASS重复CSV只读同字节共享释放79400168B，映射和原始字面档案保留。H0，无实际窗口/源/执行资格，未开新cal/test/controller/plant，未新增全仓构建结论；原球、失败、所有门和禁令保持。理论/重放/命令/退出/日志/恢复见[验证](../results/CONTACT_CAUSAL_HARMONIC_RELATIVE_VALIDATION.md)及[索引](../results/CONTACT_CAUSAL_HARMONIC_RELATIVE_EVIDENCE_INDEX.json)。完整Goal ACTIVE，landing_success=null，无stage/commit/push。


## 14.89 原30s任务的固定接近/恢复策略时间审计

2026-10-18：按父manifest实际提取五任务15个coarse/events/metrics并逐SHA核验，完整3000周期/30s、初态/原33物理/恢复分段均一致；五项MISSION_BUDGET、0终端命令、实际视觉参考最小1.411814–1.739279m。旧接近harness没有一般窗口/NMPC调用，terminal_commands固定0，其PASS不代表闭环。原分段速率/.5m入口/.5s交接/5m粗恢复及baseline保持。

从每项首次/续接的实际参考出发调用原RelativeDescentController，乐观连续允许下降且无跟踪等待，10case/2492行由独立Fraction逐IEEE舍入逐值相同，含离散跨阈值的有理时间下界通过；原下降11测试及读者边界2测试通过。首次理想到达13.50–13.60s，实际续接static17.0s、其它22.2–22.9s；续接4.792716–5.079730m参考仍需12.05–12.65s到.5m，理想到达29.45–35.55s，均晚于下一实际25.5s恢复。结论只限已记录分段/固定参考，不证明新策略/原观测或物理合同不可能。

探针CRLF解析与测试文件名操作FAIL均保存，修正后同cases/原内核exit0，恢复源码另空目录编译/字节重放和独立核验通过。输入/源/输出/全部FAIL和命令已封存实际恢复，无新controller/plant/cal/test或全仓构建资格；完整Goal ACTIVE/H0/landing_success=null。见[验证](../results/CONTACT_MISSION_POLICY_AUDIT_VALIDATION.md)、[索引](../results/CONTACT_MISSION_POLICY_AUDIT_EVIDENCE_INDEX.json)和[理论构建](../guides/CONTACT_MISSION_POLICY_REACHABILITY_AUDIT_BUILD.md)。


## 14.90 有界条带的原生联合参数椭球外更新

2026-10-18：新test-only六维算子对E(c,Q)与|aᵀθ−y|≤ε作二次组合/Woodbury外更新。β候选只影响效率，精确存储β重新以逐步向外区间配方；区间LDLᵀ、中心误差球/Young不等式与Gershgorin舍入膨胀认证存储shape外包含。η=2^-20仅外膨胀，不修改原噪声/旧球/约束；K严格负才判空，未认证/溢出回退原字节。

11项C++数学/异常和恢复源码同11项通过，2项独立读者测试含中心/shape/支持三种损坏拒绝，相关提升8项/因果15项及diff --check通过。64单次+8×64连续共576条全部原数值保留：394更新/179保持/2严格空/1回退/0非法。独立Fraction不调用实现，逐条精确中心、Loewner半正定、K判空及方向支持以0数学容差通过/exit0，1.507723s；恢复源码空目录unit/export编译后数值CSV逐字节同一、再次完整精确读者通过。假设固定GCC11/IEEE最近舍入/渐进下溢、禁fast-math/实际ffp-contract=off，不外推为任意平台或完整浮点形式化证书。

原单次更新mean/P95/P99/max=8.925259/15.776500/16.456500/26.759000μs，含支持/数值flush局部mean33.615271μs/max64.179000μs，原576均无50ms miss。原始样本/计时范围保持：不含完整频率联合估计、观测/时间上游、窗口/NMPC/实际采用/plant及完整记录，非全链时限。源/夹具40成员和最终metadata实际恢复，全部原失败/球/门/冻结baseline保持。这个基础算子无完整相对/连续频率源或实际窗口资格，未开新cal/test/controller/plant，H0/landing_success=null/完整Goal ACTIVE。见[验证](../results/CONTACT_STRIP_ELLIPSOID_VALIDATION.md)、[索引](../results/CONTACT_STRIP_ELLIPSOID_EVIDENCE_INDEX.json)及[重放](../guides/CONTACT_STRIP_ELLIPSOID_REPLAY.md)。


## 14.91 因果联合条带完整候选：开发窗口和时限拒绝

2026-10-19：test-only联合候选以固定128闭叶覆盖原[.1,3]频率域，保留原噪声立方体及Taylor余项，跨长失效保留平移/roll/pitch历史、yaw歧义时单独重建。共同仿射odom偏差抵消与旋转参考相对p/v/a、R/ω/α使用已验证数学；新增批量支持的父11项及576条完整数值/精确证书回归通过。新模型12项C++、恢复源码空目录同12项、6项Python和相关8+15通过。初版接收时钟/观测域2项FAIL和GT评价首参考2项FAIL均先复现再修复，原源码、二进制和日志保留。

同原20起点201点及全部3005原帧实际完成，2426有效stream起点各21锚，无数值退出；恢复源码重编译后两种模式预测/参数逐字节同一，两套3005帧非时间journal与全快照摘要一致。独立无GT读者核20快照7740叶、1661快照严格排除证书（含重复）和54966导出记录（含420重叠），支持/预算差0、相对几何最大差4.440893e-16；未独立重放全部内部更新矩阵。GT只在原development评价，4692真参数成员检查及18通道外界均无违反；不称未见episode/校准资格。

五场景最佳理想脚点预算53.790180–57.536147mm，全部原5mm门拒绝，无实际连续窗口资格。20例均构造满足存储椭球和先验box却违反已用观测条带的Fraction反例，严格违反3.912319–133.876467mm；另一精确Gauss-Jordan核算通过。这证明该外包丢失硬信息，不是满足完整真实频率乘积/物理域的世界反例，不能据此判原观测物理不可能。

原20密查询mean/max625.062433/822.917788ms（20/20超50ms）；stream有效查询mean/P95/P99/max72.440708/94.109759/96.205453/99.559104ms，1742/2426超50ms。冷热四组12020条回调原样本保存；范围从getline后解析至预测/参数flush，含更新/查询/摘要/序列化，排除像素/检测/时间上游、窗口/NMPC/实际采用/plant/完整记录，非全链资格。

原数据/源码102成员及后续metadata、独立核验/GT/反例均实际恢复，独立数学和可迁移评价重放见[验证](../results/CONTACT_CAUSAL_JOINT_STRIP_VALIDATION.md)、[索引](../results/CONTACT_CAUSAL_JOINT_STRIP_EVIDENCE_INDEX.json)和[重放](../guides/CONTACT_CAUSAL_JOINT_STRIP_REPLAY.md)。原旧球/全部FAIL/门/冻结baseline及dirty保护，H0/landing_success=null，未开新cal/test/controller/plant，未新增全仓构建结论。完整离线Goal ACTIVE，无stage/commit/push。


## 14.92 保留全部观测半空间与共享频率的有限点态审计

2026-10-19：test-only参考实现保留全部available因果观测条带，以历史中点换基和七维unitbox表达原[.1,3]频率、谐波系数/共享频率偏移的McCormick必要关系及原幅值圆外包。原8191/depth15/噪声/5mm/Tc/50ms/30s/39/42保持；三提前量仅value，H0，不登记完整相对12状态源。理论/构建在编码前冻结；批常数形状3ERROR及乘积闭顶点1FAIL先实际复现/保留，再按事前换基修正解决，开发前9项数学/异常exit0。

原20个起点单进程实际完成exit0/931.093820s，120轴/75530节点/36304叶完整，无数值退出；补充独立/输入故障后17项及相关8+15回归均通过；独立GT后评价加入后完整19项亦通过。完整原始输出中，匀速tick300的50/250ms理想预算2.809253/4.219684mm、tick400的三提前量1.878704/2.201561/4.086626mm；静态tick300/400的50ms为7.080215/8.050926mm，tick600的4.898073mm在原任务预算外。五场景预算内最佳static7.080215、constant1.878704、heave5.727563、rollpitch3.841870、combined1.533922mm；45点内11个理想点通过，静态/升沉0。独立20/120轴/219345证书/60预算完整exit0（566.555035s），最大已用基中点误差3.638201e−13；不称连续可达窗口或开发源门通过。case mean/max46.544626/146.972563s，20/20超50ms，参考前缀重建非增量实时实现。求解/数学不读GT，单独后评价读取同五development：60点6通道与假想四足预算均无违反，11个预算内理想点无实际gap越5mm；全部原数值/负结果保留。GT仅canonical exact-image-odometry评价，无实际UAV轨迹、新cal/test/controller/plant或全仓新构建资格。

原PID833408和数学PID834321均自然结束exit0，同身份监督亦终态exit0。原源码/输入/全部结果200成员字面封存且实际恢复；冷监督已在数学PASS后从恢复源/输入空目录完整重放原20（exit0、120数值xz/20输入/全部非时间摘要字节同一），失败停止下游、不重启实验。实际/proc、退出/log及当前SHA检查点见[验证](../results/CONTACT_RETAINED_HALFSPACE_VALIDATION.md)、[索引](../results/CONTACT_RETAINED_HALFSPACE_EVIDENCE_INDEX.json)和[入口](../guides/CONTACT_RETAINED_HALFSPACE_REPLAY.md)。恢复读者及最终metadata/收据恢复和最终交付仍未完成，完整Goal ACTIVE，无stage/commit/push。

2026-10-19收尾补充：恢复全数学读者报告/progress逐字节同原，恢复19单元和小repo GT60点两输出字节同原；base200与metadata111均实际恢复，最终收据另实际恢复。原/冷/数学/恢复作业均终态。当前只交付有限value/理想点参考审计，静态/升沉、全时域/连续参考、相对12状态/执行与实时及完整离线闭环仍未验收，Goal ACTIVE/H0。


## 14.93 谐波极值支持的原模型可实现性诊断

2026-10-19：固定原20×上下z极值叶/50ms共40身份，复用原矩阵/求解策略。每身份1支持/1内部点提案，经Fraction混合后40外点均严格满足全部原矩阵/unitbox；最大混合权重9.536762e−7，最多改变lifted未来值28.022613nm。独立40身份/有理关系/80位原曲线核验通过：40点均违反频率乘积关系，同a0/b/c/d/ω原谐波候选均严格违反原sqrt(3)·.015观测噪声；幅值圆、原叶频率/绝对漂移/截距先验均通过。

静态400上下候选原函数与提升值差4.271635/10.716135mm，升沉400为−1.321062/−8.967012mm；这些外点不是可直接用于物理不可能结论的真实世界见证，也未证明原非凸模型最优支持必较小。6数学/异常/损坏及父19通过，夹具漏spec的一次实际FAIL/源码保留。100成员全实际恢复，恢复源空repo40非时间记录同一；恢复6单元/独立报告字节同一。

源码/所有原始矩阵、提案/有理点/逐观测区间、原/冷耗时及命令/退出/日志/恢复见[验证](../results/CONTACT_HARMONIC_SUPPORT_REALIZABILITY_VALIDATION.md)和[索引](../results/CONTACT_HARMONIC_SUPPORT_REALIZABILITY_EVIDENCE_INDEX.json)。无GT/新cal/test/控制/plant，全局Goal ACTIVE/H0；所有原噪声/球/FAIL/门保持，无stage/commit/push。


## 14.94 观测认证局部系数及原生三导数联合包络实现

2026-10-19：已按编码前理论实现test-only一遍局部c/d支持认证、局部McCormick/幅值Taylor余项、全原叶逐一保留/严格排除，以及值/一阶/二阶和一条连续名义参考。保留原尺度、频率/历史/噪声/约束与任务预算；输出coasting图R/ω/α和向外四状态球，尚不称实际body相对12状态/执行源。13项数学/异常/读者/评价夹具和相关父19、诊断6通过。首个终态原case早期独立771叶/17721证书、三导数/运动/四球/三理想脚点通过；不是全20/全源资格。

原20单进程及封存→全数学→独立development GT严格顺序监督已经实际启动；完整审计、冷恢复和完整源/窗口/实时/闭环尚未验收。所有输入/旧FAIL/门/baseline/dirty保护，H0/landing_success=null/Goal ACTIVE，无stage/commit/push。当前实际进度、命令/退出/log和复现见[验证](../results/CONTACT_LOCAL_COEFFICIENT_VALIDATION.md)及[索引](../results/CONTACT_LOCAL_COEFFICIENT_EVIDENCE_INDEX.json)。


2026-10-19原20重放补充：实际20/120轴完整exit0、1393.280824s，36304父叶逐一处理，35523保留、781新严格排除，无操作性求解失败。原45预算内点中23个理想点低于5mm，五scene最佳static3.675250/constant1.132317/heave2.156354/rollpitch2.533608/combined0.573760mm；完整全20独立证书尚未完成，不能称诊断或完整源门通过。原case mean/P95/P99/max=69.638282/229.904060/231.937720/232.446135s，20/20超50ms，仅全前缀参考重建。原PID838839终态、不再重启，数学PID840337仍活，GT/冷重放严格在前序通过后运行；见本模块验证索引。原6保护SHA/HEAD/空staged保持，Goal ACTIVE/H0。


2026-10-19局部系数全数学补充：120轴/36304父叶/35523新保留叶、781新排除和820694证书完整exit0/989.506629s；70位核所有实际非零对偶历史基及全部三导数未来objective，最大已用基中点误差1.217861e−12。后置同development GT60点18通道、四球、理想足点预算和23理想点实际gap均0违反，五场景有限点态诊断通过；完整源/连续可达/执行/实时门仍未通过。457成员93178286B已实际恢复、89.208536MB字面档案，恢复13单元通过，冷20进行中。原数学PID840337已自然终态，不再poll/重启；实际冷任务/后续恢复读者见对应log/exit。

## 14.95 原生有限半空间支持算子

2026-10-19：复用pinned HPIPM/BLASFEO，普通C++17零H LP和向外unitbox残差/归一化phase证书通过7数学异常/3独立读者和相关12 C++。固定旧40矩阵280调用均status0/有效，280 Fraction证书与40严格有理见证通过，无错误phase排除；支持界比父HiGHS最多宽.754249μm。局部support mean/max.724450/1.948463ms，phase .906514/1.882857ms，280无50ms超期，但不含完整频率模型/上游/窗口/NMPC/采用/plant，非全源实时。原/冷完整子进程.954342/.987982s。

260成员全实际恢复，恢复源空目录编译7/3通过，原fixture重生字节同一，冷280所有非时间record同一、精确证书再通过。严格空support原/冷均status2/8iter，valid=false/NaN且保留原始数值，不以求解失败冒充排除证书。编译夹具2/首次依赖路径127均保留且修复操作，不改core/profile。无GT/新cal/test/controller/plant，完整Goal ACTIVE/H0，无stage/commit/push。范围/证据和成本见[验证](../results/CONTACT_NATIVE_HALFSPACE_SUPPORT_VALIDATION.md)及[索引](../results/CONTACT_NATIVE_HALFSPACE_SUPPORT_EVIDENCE_INDEX.json)。

2026-10-19原生支持收尾：原260成员及后续127 metadata均字面封存并全实际恢复，全部native作业终态，当前仅交付数学支持算子；最终收据/哈希见14.95索引，完整Goal ACTIVE/H0。

2026-10-19局部系数模块最终交付：原/冷20、两套完整数学与GT均终态exit0；冷140输入/轴及非时间case同一，报告/progress与GT两输出字节同一。457 base和158 metadata已全部实际恢复，冷120数值文件还从原literal逐文件实际写出/fsync/重读后才只读共享；762原始成本样本/冷热账本和恢复映射完整。source尚无实际相对/执行/实时/可达窗口资格，H0/完整Goal ACTIVE，见14.94验证索引。

## 14.96 六通道连续联合包络和理想脚点区间

2026-10-19：test-only完整20快照逐叶核对父35523保留叶，六轴值/一/二阶采用同曲线及精确Hermite/Bernstein外包，输出4000闭cell/4020node；独立Fraction/80位整cell几何与节点R/ω/α通过。原30s内3000cell中1297理想脚点预算<5mm，五scene数量71/400/312/277/237、最小3.705777/1.146464/2.164135/2.549114/.577291mm。数学PASS后GT8020点18通道/四球/预算及理想gap均0违反。10单元、旧连续12/父13通过；评价器combined漂移覆盖失败原样保留后根因修复，不修改预测模型。

146 base成员实际写出/fsync/重读；恢复源码10/冷20/完整数学/GT全exit0，20payload及非时间case、数学report/progress、GTreport/errors均字节同一。162原/冷耗时原样本：原through_payload mean/P95/P99/max=.616868/.691909/.979722/1.051675s，20/20>50ms；排除父识别/像素/对齐/窗口/NMPC/采用/plant，不是完整时限。仅理想跟踪连续机会，实际相对/执行/可达窗口及完整源仍未通过/H0，完整Goal ACTIVE。最终恢复凭证见[验证](../results/CONTACT_JOINT_CONTINUOUS_ENVELOPE_VALIDATION.md)、[索引](../results/CONTACT_JOINT_CONTINUOUS_ENVELOPE_EVIDENCE_INDEX.json)和[重放](../guides/CONTACT_JOINT_CONTINUOUS_ENVELOPE_REPLAY.md)。

## 14.97 固定半空间缓存基支持：数学通过与紧致性失败

2026-10-19：固定40原矩阵/6旧dual种子，C++7/独立5/父7通过；201×双号×40=16080稀疏原行残差证书、40严格有理见证与50ms网格1680原LP完整dual精确通过，全部reference status0。原query mean/P95/P99/max=4.737982/8.344/10.862420/51.255μs，prepare .961921ms；仅固定矩阵局部成本，非全源/全任务实时。但1680对照中128宽化>1mm、最差73.761995m；matrix27三锚近原LP而.85s缓存73.770438m、原LP.008442518m。有效外界太宽，固定基不通过接触源紧致性，未用于窗口；不是物理不可行反例。

原全密LP日志空间失败及exit1/源码/53252096B部分literal保留；在执行前冻结记录密度修订，缓存仍16080、LP参考1680，不改变算法/物理门。实际ENOSPC probe在19.451ms内退出native -15并join线程，关闭BrokenPipe日志也保留。264 base成员实际写出/fsync/重读，恢复空构建7+7/5、全16080/1680及完整独立读者通过；16120非时间记录、质量CSV与非时间数学报告相同。原/冷全作业终态；49044耗时原样本分列cache/LP各段/子进程，完整上下游未计。完整Goal ACTIVE/H0、无新cal/test/controller/plant/全仓build/test或stage/commit/push。见[验证](../results/CONTACT_CACHED_BASIS_SUPPORT_VALIDATION.md)、[索引](../results/CONTACT_CACHED_BASIS_SUPPORT_EVIDENCE_INDEX.json)及[重放](../guides/CONTACT_CACHED_BASIS_SUPPORT_REPLAY.md)。

## 14.98 有界对偶支持面重优化与已认证后端回退

2026-10-19：原40固定矩阵/16080方向，100替换/1e−9保持。最早违反198次预算/16质量FAIL，最大违反规则965次数值停止/66质量FAIL（均停止），两原始源码/binary/数据/数学与根因exit1保留。最终仅非最优停止时调一次原固定HPIPM，同原约束/profile并保留完整dual，取最小有效证书，不以失败推空。22 C++、4新独立及父5/3通过；16080稀疏、965全status0后端完整dual、40严格有理见证全精确通过。1680已验参考复用，最大宽化0、0条>1μm，有限算子紧致性门通过，不是全源/未见资格。

345 base成员实际写出/fsync/重读；恢复源码空构建22/4、全16080/965及完整独立重放通过，16120非时间原始记录、非时间报告/质量CSV相同。含回退单query整调用原mean/P95/P99/max=58.713502/595.601300/1077.600630/1748.041μs，0/16080超50ms；但402查询+两个prepare的矩阵计算和mean25.429842ms/max236.226039ms，7/40>50ms，尚排除I/O，不能宣称完整源实时。原/冷whole child3.161584/3.199365s；265090实际时钟字段和80显式派生和保留，不含完整观测/频率源/窗口/NMPC/采用/plant。

所有作业终态，raw/archive外置及全部logical/physical/SHA恢复链见[验证](../results/CONTACT_HYBRID_HALFSPACE_SUPPORT_VALIDATION.md)、[索引](../results/CONTACT_HYBRID_HALFSPACE_SUPPORT_EVIDENCE_INDEX.json)、[重放](../guides/CONTACT_HYBRID_HALFSPACE_SUPPORT_REPLAY.md)。未启动新cal/test/controller/plant/全仓build-test，旧球/FAIL/全部门/dirty保持，完整Goal ACTIVE/H0，无stage/commit/push。

## 14.99 原生联合图的状态相关四足间隙收紧

2026-10-19：test-only新数学核用任意输入COM/姿态/杆臂及一般yaw，Interval/Hessian余项给四足真实gap外区间；只精化原39/42中的gap分量，其余逐值保留，旧球/物理门/数值判据不改。7新C++、5Python及原uncertainty单元/独立回归通过。原20源固定8020时刻加20增高/20clock1ms，共8060构造姿态，32240区间80位全核；完整39/42另独立重算最大差3.979040e−13，16124刚体矩阵扰动无违反（采样不替代证明）。构造对齐全约束旧3835/新4101，五scene原预算内137/802/596/552/468；20抬高5m仍terminal拒绝。不是实际可达窗口或执行/接触证据。

消费前修正coasting/world mean舍入与原守卫NED→deck角速度误差转换，原输入/源码/exit1保留。最终8060输入精确clock/父20字段/投影合同独立通过；154 base成员实际写出/fsync/重读。恢复源新构建/全8060/完整独立/原回归通过，所有非时间raw字段及非时间报告同一。单点完整调用mean/max33.242290/84.673μs，32250原/冷时钟字段/原始I/O及全子进程保存；不含完整source/窗口/NMPC/采纳/plant。source批7/40>50ms及全部旧失败保持。

全部作业终态，literal/metadata/最终收据actual restore、外置数据和复现见[验证](../results/CONTACT_NATIVE_GAP_TIGHTENING_VALIDATION.md)、[索引](../results/CONTACT_NATIVE_GAP_TIGHTENING_EVIDENCE_INDEX.json)、[入口](../guides/CONTACT_NATIVE_GAP_TIGHTENING_REPLAY.md)。无新源注册/H、cal/test/controller/plant、全仓build-test或stage/commit/push，完整Goal ACTIVE/H0。

## 14.100 六通道原生连续误差包络

2026-10-19。新test-only原生200闭区间/六通道三导数/四球算子沿用原Hermite/Bernstein公式，消费同20合格锚点/导数界，不改变噪声/先验/网格/原球及5mm/Tc/50ms/39/42，H0。6 C++/5 Python、4000 cell/72000导数区间独立Fraction全通过，最大额外端点2.731733e-14；40父payload字段独立核同一。热全200区间mean/max.572636/.743611ms，含新权重构造首次mean/max8.257862/9.130004ms；parse+构造+两predict+全输出flush max12.353214ms，20/20无50ms miss，仅该算子范围。176 base成员全部实际恢复，冷源码新构建/6+5/完整20数学通过，非时间数据和输入逐字节同一。原10连续/gap7/uncertainty与NumPy相关回归通过；编译GTest宏/父独占输出保护FAIL保留。完整增量源更新/名义节点/geometry/窗口/实际执行/接触/未见/公平/全上游时限仍未验收，旧支持批7/40超期和全部旧FAIL保持，无stage/commit/push。完整结果与恢复见[验证](../results/CONTACT_NATIVE_CONTINUOUS_ENVELOPE_VALIDATION.md)、[索引](../results/CONTACT_NATIVE_CONTINUOUS_ENVELOPE_EVIDENCE_INDEX.json)。

## 14.101 固定参数坐标的因果追加半空间基础

2026-10-19。共享Session新增原子append，稳定旧行/box索引和缓存；29 C++/4 Python通过，未追加的原16080查询全部非时间字段保持。新固定首可见帧+15s坐标按原3005观测追加六通道，20原prefix逐值同一；27384行80位及2160支持Fraction/31完整后端dual全通过，10 yaw重捕获。原source append mean/max15.344/44.343μs，20个含108支持的全parse/append/query/serialize/flush帧mean/max8.719684/18.270870ms、0miss；仅根叶基础，不含完整森林/上游/窗口/控制/plant。根叶z宽最小146.726584mm，未达源紧致性/实际窗口门，H0，不能替代已验局部细分或当物理不可行。354 base及实际vendor全字面恢复，冷构建29/4、16080/3005/独立数学全exit0，8170非时间stream/输入/报告同一；首帧缺失错误假设exit1/原生成器保留。完整时钟与最后收据actual restore见[验证](../results/CONTACT_INCREMENTAL_HALFSPACE_SOURCE_VALIDATION.md)、[索引](../results/CONTACT_INCREMENTAL_HALFSPACE_SOURCE_EVIDENCE_INDEX.json)。旧球/原7/40时限FAIL及所有门保持，完整离线Goal ACTIVE，无stage/commit/push。


## 14.102 完整原生频率森林与29个数值失败核验

2026-10-19。相同原20/120轴完整森林最终exit0，9786节点/591严格排除/116048支持/2900093行由80位及Fraction全核通过；38 C++/5 Python及3005/16080非时间回归通过。原29实际矩阵/status复现：16等价恢复、12属于3个证实为空分支、1精度基恢复，其精确可行LP系数见证/dual gap4.54812e−14。原FAIL/完整失败源码与数据保持，不以数值失败推空。新120曲线身份/2测试、4000连续cell/4020节点独立数学及后置8020 GT均0违反；原30s理想cell共1003，static仅90ms连续段，非实际窗口或执行/接触。完整source快照mean/max3.543181/9.856941s，20/20超50ms；1093284成本原样本分scope留存，不含上游/控制/plant。

目录1115 base/73连续补充均全实际写出/fsync/重读；冷源码构建38/7、20数值/全数学、连续/GT均exit0；9926非时间记录及连续compact/payload/报告/GT误差字节同一，全部作业终态。20个成功冷raw以无损计时覆盖层完整实际重建176706344B且SHA同一，原路径物化/存储映射见索引，FAIL/原literal保持。新只读warm_rows供后续查询缓存，原冻结source在bundle内独立保存。无新源注册/cal/test/controller/plant或全仓build-test，完整Goal ACTIVE/H0，旧球/所有门/FAIL/baseline/保护dirty保持，无stage/commit/push。见[验证](../results/CONTACT_NATIVE_FREQUENCY_FOREST_VALIDATION.md)、[索引](../results/CONTACT_NATIVE_FREQUENCY_FOREST_EVIDENCE_INDEX.json)与[重放](../guides/CONTACT_NATIVE_FREQUENCY_FOREST_REPLAY.md)。


## 14.103 查询槽缓存的固定矩阵原型

2026-10-19。新增test-only 18槽按实际方向缓存基/顶点，append只检查新行，每次仍对原行/box残差向外认证；只读warm_rows不改变旧support入口。6新C++及父22通过；同原40/16080独立Fraction证书、5232全后端dual、40严格有理见证与原1680对照通过，最大宽化0。9852缓存查询mean1.96258μs，但完整query mean318.933μs，构造/402查询/parse/JSON/flush批mean/max157.365/690.390ms、22/40超50ms。未消费输入原6固定种子，不能冒称公平性能改进；后台实际最优基未反馈缓存的影响仍待核验。追加流/冷验收/完整森林未完成，原型性能门FAIL/H0。首次GTest同线宏编译FAIL、ENOSPC部分raw/空exit及ELF复制权限FAIL均保留；同输入/源码/ELF在新RUN完整exit0后才独立核验，未重启同一活作业。见[原型验证](../results/CONTACT_QUERY_SLOT_SUPPORT_VALIDATION.md)。完整Goal ACTIVE，未开新cal/test/controller/plant或stage/commit/push。


## 14.104 实际后端最优候选基反馈

2026-10-19。相同40矩阵/16080方向，原matrix0/query1→19回归先实际CTest8，包装器再复用既有Cache从实际后端dual选独立行并全行核验后缓存。7新/父22 C++通过；16080支持/883全后端/1680参考独立通过，最大宽化0，14402缓存、840后端基prepare，后端调用5232→883。完整批mean/max35.929/252.516ms，11/40超50ms，仍性能FAIL/H0。249成员20482910B实际恢复，冷构建29/40/16080/完整数学通过，16160非时间记录及数学字段同一，计时另存。旧18槽源码在归档内，当前22槽/prime不能混编替换。所有旧FAIL/输入保持，无新cal/test/控制/plant或完整源资格。见[验证](../results/CONTACT_QUERY_BACKEND_BASIS_FEEDBACK_VALIDATION.md)、[索引](../results/CONTACT_QUERY_BACKEND_BASIS_FEEDBACK_EVIDENCE_INDEX.json)与[重放](../guides/CONTACT_QUERY_BACKEND_BASIS_FEEDBACK_REPLAY.md)。

## 14.105 持续频率森林完整开发流

2026-10-19。固定初始化分区/原旧面、因果append及4系数cap收紧、22实际方向槽完成原3005开发帧，40轴初始化/10 yaw重捕获；原和隔离恢复59 C++及独立4 Python通过。TwoSum任务终点修复的199/200-cell原失败保留，不扩30s。全数学exit0：626124行/196100支持/11480消费全dual/32043 cap更新/430严格phase排除，20连续快照/72000区间；原2584bootstrap仅在逐值同一后复用旧完整证明。1742无效后端原诊断保留，不用作支持或推空。后置GT6594锚点+8020连续点0违反/理想false-safe0；不是实际UAV轨迹。

static/constant/heave/rollpitch/combined的最小理想预算4.1591/1.7922/2.0013/2.8112/2.2666mm，最长理想段75/470/1000/135/595ms，非实际可达窗。全部native3005周期mean/P95/P99/max95.748/330.709/597.965/2499.718ms、1637miss，非初始化ready2183周期1598miss；计入parse/append/初始化/全部支持/名义/200cell/geometry/frameflush，但排除最终timing记录与reader压缩fsync（wrapper另存）及上游/窗口/owner/NMPC/采用/plant，源时限FAIL/H0。

原容量终止2195帧/132787256B有效XZ保留，38547前缀非计算时间字节同一；旧评价哈希清单在GT前拒绝，保留后用独立协议通过。255源码/vendor成员4785808B实际恢复，冷新构建/全3005均exit0，45240非计算耗时字节同一，物理秒量不掩盖，数学/GT按此条件复用。完整冷XZ155341420B从基流+1018049时钟字面量实际重建/fsync/重读SHA通过，重复临时PASS回收，恢复入口/覆盖层/原CSV保留。最新证据见[验证](../results/CONTACT_PERSISTENT_FREQUENCY_FOREST_VALIDATION.md)、[索引](../results/CONTACT_PERSISTENT_FREQUENCY_FOREST_EVIDENCE_INDEX.json)、[重放](../guides/CONTACT_PERSISTENT_FREQUENCY_FOREST_REPLAY.md)。未改旧球/5mm/Tc/50ms/39/42/noise/baseline，无新cal/test/controller/plant/全仓最终验收或stage/commit/push，完整Goal ACTIVE。当前工作树后续暖基候选试验有独立源码/测试证据，不能反向替换本冻结源。


## 14.106 查询槽自身暖基候选传递的有限核验

2026-10-19。原7D matrix0/query1绑定追加保留严格有理可行见证，先实际CTest8，旧stop4/1pivot/backend1；共享Session仅新增结构校验候选接口，包装器在缓存miss时传本槽行，新同输入stop1/1pivot/backend0。32查询/父C++及持续源耦合61通过；非法/重复/越界/退化候选与原子性覆盖。默认Session未调用接口的16080/16120非时间原始字节同一。相同40/16080和1680参考独立Fraction通过、最大宽化0，847后端/14402缓存；批mean/max36.523/249.022ms、9/40>50ms，性能门仍FAIL/H0。全3005新source重放及独立数学/GT/冷资格未由该有限算子替代。原完整持续源独立快照保持，见[有限验证](../results/CONTACT_QUERY_SLOT_WARM_CANDIDATE_VALIDATION.md)与[索引](../results/CONTACT_QUERY_SLOT_WARM_CANDIDATE_EVIDENCE_INDEX.json)。原FAIL/所有物理门/dirty与Goal ACTIVE保持，无stage/commit/push。

同修复源实际全3005流exit0/277.182s，原始112800908B保留；非初始化ready2183周期mean/P95/P99/max116.401/350.665/493.762/857.781ms，1599miss（全部3005为1638miss），仍源时限FAIL，static理想段仍75ms。随后独立数学exit0/512.582s，490970行/182268支持/3816消费全dual/28585cap/430phase/72000区间通过，后置6594+8020 GT0违反；有限算子276成员27632906B实际恢复，冷32 C++/16080/1680及16160非时间记录同一。该暖基源完整原版冷资格未由诊断插桩替代；无新控制资格，原14.105冻结交付不变。


## 14.107 全流缓存失效原因诊断

2026-10-19。只对冻结副本插入整数计数，61 C++/原3005实际重放通过，41782普通非计算时间字节同一，H_s/物理持续时间不忽略。2183非初始化ready帧8100040调用：缓存6857424、无旧基1941、仅新面切顶点444090、仅方向使lambda失效774781、两者21804；1242616重优化中方向单失效62.3508%。19570871替换、58893后端，完整逐帧与原calls/cached/backend一致。原数学及GT完成后才复用，插桩不提供源冷资格/周期性能。112812324B普通流从base+972919原时钟字面量实际重建/fsync/重读SHA通过，再回收重复临时成功副本。原始整数流/所有失败/来源与恢复见[诊断](../results/CONTACT_QUERY_MISS_DIAGNOSTIC_VALIDATION.md)与[索引](../results/CONTACT_QUERY_MISS_DIAGNOSTIC_EVIDENCE_INDEX.json)，H0。

## 14.108 方向变化时从可行顶点的原始基重优化

2026-10-19。显式新Session入口，原始/对偶共用100替换、原1e-9候选门/同一残差证书和一次后端。12边形同输入先CTest8，旧initial2/3pivot，新initial3/1pivot；无状态投影或新seed。36模块/65耦合C++及4独立读者单元通过，204边形实际100步Budget/退化/空集/输入原子性覆盖。默认Session16080/16120非时间字节同一。原40/16080与1680参考Fraction通过、最大宽化0，313后端，完整批mean/P95/P99/max18.129/41.988/44.226/44.297ms，原/冷40批均0miss，仅有限算子范围。

新源原3005实际exit0/144.787s，2198ready/40初始化/10 yaw重捕获；460647行/182268支持/3495消费全dual/28585cap/430严格phase/72000区间独立exit0/486.104s，1742无效后端原诊断保持。随后6594锚点+8020连续GT点0违反/理想false-safe0。完整native全部3005 mean/P95/P99/max48.030/151.553/309.530/2732.132ms、867miss；非初始化ready2183为57.783/166.931/304.810/524.342ms、837miss；初始化15周期10miss。包括parse/append/初始化/全部支持/名义/200cell/geometry/frameflush，最终timing记录/reader/压缩fsync入wrapper，上游/窗口/owner/NMPC/采用/plant排除，仍源门FAIL/H0；static理想段75ms，非实际窗口。

冻结源码/vendor/input实际写/fsync/重读后隔离构建65项C++通过，冷16080/1680全独立/16160非时间同一。原版无插桩源冷全3005/41782普通字节同一，物理秒量不掩盖；完整108690220B冷XZ实际重建SHA通过后回收可再生PASS临时文件，base+970893时钟字面量保留，数学/GT只在base完成及逐字节同一后复用。原108683164B raw、实际路径、数据目录包与恢复见[验证](../results/CONTACT_PRIMAL_BASIS_REOPTIMIZATION_VALIDATION.md)、[索引](../results/CONTACT_PRIMAL_BASIS_REOPTIMIZATION_EVIDENCE_INDEX.json)及[重放](../guides/CONTACT_PRIMAL_BASIS_REOPTIMIZATION_REPLAY.md)。首次事后列举测试数遗漏LD而127的记录保留，正确环境确认65；实际冷ctest已先0。所有旧球/FAIL/noise/先验/5mm/Tc/50ms/39/42/baseline/dirty保持，无新cal/test/controller/plant/全仓最终资格或stage/commit/push，完整Goal ACTIVE。

## 14.109 名义求解成本与锚点偏差的开发诊断

2026-10-19。仅读同一原始基源：2183 ready非初始化的六个名义phase求解mean3.462ms/P95=5.681ms/max10.199ms，尚排除逐历史行构建。20快照1080标量锚点诊断不读GT，原任务内static z参考偏离自身支持区间中心最高2.951mm、pitch0.002095rad；只是标量盒中心偏差，不能当物理最小不确定性或可达窗口。原始CSV/退出/输入SHA在build/contact_reference_anchor_bias_20261019，成本样本在完整原始基源RUN。复用既有Hermite核构造C2居中参考的理论/构建文档已保存，尚无新参考实现或资格，见[理论](CONTACT_SUPPORT_MIDPOINT_HERMITE_REFERENCE.md)与[构建](../guides/CONTACT_SUPPORT_MIDPOINT_HERMITE_REFERENCE_BUILD.md)。不声明全局C6，不把中心写入实际UAV状态，H0。

## 14.110 支持居中C2参考的完整开发验证与未过源门

2026-10-19。新增显式support_midpoint_hermite：同一三锚p/v/a中心定义分段五次参考，使用区间系数/精确实数锚距，复用原Hermite与Bernstein核。只证明C2及分段高阶界；无GT、状态重置或源注册。73耦合/隔离C++、4独立参考及5读者单元通过；120曲线/1440端点恒等式/72000区间/144360点通过独立Fraction，最大点误差3.318e-15，原2e-10预算不变。旧20/4000cell/72000区间逐值相同。

原3005实际134.589s，数学489.298s通过460647行/182268支持/3495消费全dual/28585cap/430严格phase/72000区间；1742原无效后端原样保留且不消费。后置GT6594+8020点0违反/理想false-safe0。原始基源41782记录的全部物理支持界/证书/观测/收缩/剪枝/状态完全相同，仅名义/连续及指定计算时间排除，物理秒未掩盖。隔离350源码/vendor/输入成员实际写/fsync/重读后构建73通过，冷120及全3005/41782非时间字面量相同；107927296B冷XZ已实际恢复并保留，SHAfaeb8c5dac70f5b6e3a7924246ecae34cec003e3f080b731e13b0426ce51ce68。并行数学期间冷时钟只作诊断，不用于性能比较。

完整native全部mean/P95/P99/max44.636/145.528/302.959/2627.741ms、788miss；ready非初始化2183为53.516/158.907/292.817/527.531ms、760miss；初始化15为853.263/2595.377/2621.268/2627.741ms、9miss。计时包含parse/append/初始化/全部支持/参考/200cell/geometry/frameflush，最终timing记录/压缩等入wrapper；像素/对齐/窗口/owner/NMPC/采用/plant未包含。static理想段仍75ms，五场景最长75/510/1000/160/1000ms均非实际窗。完整源FAIL/H0，未创建新cal/test/controller或完成完整离线/全仓最终验收。

3677叶快照精确诊断：static旧观测幅值余项最大额外0.345223mm、已有位置稀疏证书RHS加权差最高0.708059mm；五场景最高1.372753mm。仅诊断，尚无RHS修改、重优化或窗口结论。首次编译/空频率读者/冷目录配置/比较缺省字段FAIL及0匹配测试记录均保留，实际修复后测试单列。全部旧球/失败/原始输入/5mm/Tc/50ms/39/42/baseline/六份保护dirty保持。详见[验证](../results/CONTACT_SUPPORT_MIDPOINT_HERMITE_VALIDATION.md)、[索引](../results/CONTACT_SUPPORT_MIDPOINT_HERMITE_EVIDENCE_INDEX.json)、[恢复](../guides/CONTACT_SUPPORT_MIDPOINT_HERMITE_REPLAY.md)。

## 14.111 已认证幅值驱动的历史观测RHS单调收紧

2026-10-19。显式Session/Support原子同A更新，保留box/原行索引，重算22槽顶点并全行复验；旧default/append和100替换/1e-9/一次后端保持。持续轴在旧版本cap证明之后，以认证余项差分收紧测量RHS，输入/epsilon/实际状态不改。A字典不变，每个新版本重新输出消费行实际b；支持/全dual/phase拒绝旧版本。79耦合及隔离C++、10读者单元通过；二维80更新/243查询/2916精确顶点、原默认16080/16120普通记录相同及查询槽16080/1680参考0宽化通过。

原3005完整流170.549s；数学1082.328s通过6179076消费行（5706489次RHS刷新）/646174支持/6314消费全dual/144565 cap与同数RHS版本/430严格phase/72000连续区间；1818无效后端保留且不消费。58915726为producer记录的改变行计数，不等同逐行独立消费数。随后6597锚点+8020连续GT点0违反、理想false-safe0，仅原development。354源码/vendor/输入7911967B各实际写/fsync/重读后隔离构建79通过，实际新读者76依赖另存。冷全3005/302318非计算时间字面量相同，物理秒与RHS版本不屏蔽；240977984B冷XZ已实际重建/fsync/重读SHA=d02fce6bb236fd7fd24b37eedf40a4916bc064c3ff10a147ae1c327d9c0a97d2。冷时钟与独立数学并行，不用作性能比较。

完整native全部mean/P95/P99/max56.568/195.512/378.655/2664.064ms、1138miss；ready非初始化2184为69.321/214.251/371.771/715.738ms、1103miss；初始化15为882.113/2627.824/2656.816/2664.064ms、12miss。包括parse/append/初始化/全部支持/参考/200cell/理想geometry/frameflush，最终timing记录/reader/压缩/fsync在wrapper；像素/对齐/窗口/owner/NMPC/采用/plant排除。相对居中参考53.516ms成本增加；static最小理想足点gap4.096777mm、最长80ms，五场景最长80/525/1000/185/1000ms，不是实际可达窗。原已注册球与捕获合同未修复，完整源仍FAIL/H0，无新cal/test/controller/plant或全仓最终资格。

容量首流1044帧/111892132B FAIL保留，释放逐SHA完全相同旧恢复副本约1066045440B后新RUN同实现重放，150806条失败前缀普通记录相同。原读者误清系数误差缓存，复现exit1/修复后108组未缓存公式逐值同；新完整数学通过后才终止旧慢读者，保留7个共同快照同计数及部分结果/-15。根分区临时文件准备失败造成的首数学拒绝、两空脚本exit0均保留且不计通过，有效重跑另收据。旧输入/FAIL/六保护dirty/所有物理与求解门保持，未stage/commit/push。证据见[验证](../results/CONTACT_MONOTONE_OBSERVATION_RHS_VALIDATION.md)、[索引](../results/CONTACT_MONOTONE_OBSERVATION_RHS_EVIDENCE_INDEX.json)及[复现](../guides/CONTACT_MONOTONE_OBSERVATION_RHS_REPLAY.md)。

## 14.112 连续二阶一致性的独立开发诊断

2026-10-19。仅数学诊断，未新增运行时源或登记：从同一C2误差的Green/Taylor积分恒等式，用已有加速度误差外界与原位置区间相交。3个解析公式单元通过；原居中参考已合格20快照及原3005中全部5个静态理想帧均保留，不读GT/cal/test。部分动态理想段改善（combined/300由90至145ms），但静态最难帧仍75ms，故没有将该方案加入native或宣称解决捕获。理论/构建与原始输入SHA、逐例结果在contact_derivative_consistency_20261019和对应文档，H0/完整Goal ACTIVE。

## 14.113 后验乘积约束与额外静态前缀

2026-10-19增量，理论/构建见CONTACT_POSTERIOR_PRODUCT_SUPPORT_BOUNDS及BUILD，已完成部分的证据见CONTACT_DEVELOPMENT_CAPTURE_PREFIX_VALIDATION。当前主源码增加默认关闭的4个派生乘积单位面：由已认证c/d范围和原频率半径推出u4/u5界，与观测RHS合并一次原子更新；不改维度、物理先验、噪声或原5mm/Tc/50ms/预算。初始化面、旧box候选平移4行、仅乘积更新、当前版本实际b均有独立核验。83 C++/16读者通过；旧RHS-only原3005/302318普通记录相同；隔离83与新源3005/386263冷普通记录相同，619975920B cold已实际恢复/fsync/重读校SHA。

静态第193帧不在原20固定快照中，已用原194因果前缀增加其完整证明。803018消费行、80588支持、7200连续区间数学0；其后282+802开发GT点零违反；前36338普通记录及第193全部共同物理字段一致。原5mm下[15,120]ms理想区间的认证长度为.10499999999999998s>原Tc=.1，不是从5m初态可达/命令采用/实际接触证明。prefix最终交付505成员、每份46947356B已真实写出/fsync/重读SHA和mode；首封存误含自身运行中空stdout的元数据快照保留，最终改由父RUN封存，使用final_prefix_bundle_*及更正凭证。

完整后验乘积源3005/2199ready已经执行，raw619953108B SHA08009b17b5e8d9b633583c2c6101482f62fdbbc10780eab3ef7dc8af2e064b10。全数学已终态0/2964.757s：21425444消费行、811346支持、36714消费全dual、185940个RHS版本（8141仅乘积）、431严格phase及72000连续区间通过；1850原无效后端未消费。后置GT0/50.249s，6597锚点+8020连续点零违反。原PID885020/handle69309已终态，不能重启。ready非初始化142.717/370.006/577.375/1159.222ms(mean/P95/P99/max)、1523/2184 miss；初始化15次953.358ms均值、2646.961ms max。范围含native解析/追加/森林/支持/名义/200cell/理想几何/帧JSON flush，缺像素/对齐/窗口owner/NMPC/采用/plant，完整源FAIL/H0。全source发布审计确认210434个H_s均0；500初始历史、276 STALE、30 yaw重捕获等待，无未解释数值失效帧。额外只使用交付vendor的隔离83测试与完整3005/386263字面冷重放通过，cold619950352B实际恢复0/157.153s；与原cold相同采用base+精确时钟overlay恢复，不屏蔽物理时间。三份原始raw1247676604B逐份实际写/fsync/重读通过，成功重复副本回收而原始/负例保留。原193源自身470.230741ms，计入本次实测延迟后其105ms理想段已过期，非物理不可能证明。完整源交付以CONTACT_POSTERIOR_PRODUCT_SUPPORT_EVIDENCE_INDEX/bundle_closure_audit为准。没有新cal/test/controller，完整离线仍ACTIVE。

## 14.114 已拒绝的单调RHS对偶缓存实验

按CONTACT_MONOTONE_DUAL_CACHE合同实际开发、测试了不依赖旧基点可行性的非负对偶外界，同时保留对新追加观测的检查。87 C++/243查询/2916独立顶点通过，但原3005实际native ready非初始化均值140.897ms、P99 573.696ms、1490次超过50ms，初始化943.051ms均值；源门仍FAIL。相同几何最长105ms不弥补耗时，也没有模型完整数学/GT资格；不推广、不生成新cal/test/controller、不再搜索此开关参数。实验完整591494764B raw、冻结输入/源码/ELF与拒绝凭证保留在contact_monotone_dual_20261019。

7个实验主源码文件已逐SHA恢复，当前112个后验乘积依赖、原ELF及6份初始dirty均一致；HEAD不变、staged空。源码仍是14.113版本，相关83回归复验。后验乘积完整数学后GT已通过；已完成实际成本诊断而未修改该源数值算法。不能只删除统计中的慢帧/初始化或屏蔽实际记录。可达窗口、联合族资格、全观测/长失效恢复/owner/NMPC/plant接触驻留、未见controller/非对齐失配、全上游时限及五场景公平比较仍全部待验收。

## 14.115 因果源成本诊断

2026-10-19，CONTACT_CAUSAL_SOURCE_COST_PROFILE_VALIDATION记录实际完成的纯诊断。冻结194前缀-pg独立构建/执行0，普通及插桩两流各37112条非计算时间字面相同；gmon/flat/callgraph完整保存，两个精确时钟流均实际恢复校SHA。GNU gprof2.38/GCC11.4/Release，库源码/物理输出未改。采样热点在Session/QuerySlot、Eigen LU/逆、认证与basis构造，也有序列化/RHS；未插桩外部库及I/O不能由self占比完全归因。support图中cycle/合并次数不用来宣称实际递归或调用数，producer实际QuerySlot计数为551270。

原普通ELF额外194帧计时：子进程user12.273982s、system.095015s，父读者/压缩CPU12.355248498s，wrapper wall15.139571217s，RSS69892kB。不能把wall-CPU全算作压缩等待，也不能以CPU代替完整50ms。该结果仅定位数值计算/记录成本；无实际控制或plant，无新cal/test/controller，H0/全源时限FAIL边界不变。


## 14.116 当前状态Taylor标量核

2026-10-19，按先写合同完成current_state_taylor.hpp/.cpp及独立Fraction读者。仅从已认证同刻p/v/a外盒和J构造共同二次参考与三阶积分余项，不产生或缩小状态支持。新增7测试，与原83共90个耦合GTest通过；288记录/576整cell公式/9216角点检查、哈希正确但数学错误负例拒绝和独立源码构建/精确重放通过。首编译测试宏重复标签exit2及修复源码保留。实际写/fsync/重读恢复已核SHA，原六dirty/HEAD/空暂存保护通过。见CONTACT_CURRENT_STATE_TAYLOR_KERNEL_VALIDATION及EVIDENCE_INDEX。

完整Axis当前支持、新kind连续几何/GT及3005源还未接入，不能把标量核通过算源门或controller通过。14.113原后验乘积源仍冻结H0、时限FAIL；新cal/test/controller、实际5m到连续接触/恢复、完整上游50ms和公平实验未验收。


## 14.117 当前状态Taylor源接线及完整执行

2026-10-19，显式当前状态模式已实现，默认旧模式保留；6个当前支持/物理J和严格新kind/共同参考/200cell几何已接线。94 C++、25读者及交付vendor隔离构建/相同测试通过，196源码依赖与606322100B原始流已实际复制/fsync/重读恢复。完整development3005执行0/253.520s、2199ready。完整独立数学及两条字面冷回归仍在运行，GT尚未执行，见CONTACT_CURRENT_STATE_TAYLOR_SOURCE_VALIDATION/EVIDENCE_INDEX。隔离配置遗漏两个CMake目标依赖的exit1/补全凭证等原始失败保留。

输出诊断的五场景最长理想段约110/380/710/205/925ms；静态帧193约110ms、3.345605mm，native through-flush 363.566341ms，未补该帧完整cell证明，也非实际可达/执行证据。ready非初始化mean/P95/P99/max为106.973/302.845/451.852/684.099ms、1294/2184 miss；15次初始化mean909.057ms、max2563.464ms。计时范围仍缺像素/对齐/窗口owner/NMPC/采用/plant，完整源FAIL/H0。不同运行背景不作公平速度比较。无新cal/test/controller或实际闭环验收，旧product冻结证据不变；14.116未接线是此前标量验收时状态。

14.117回归补充：新ELF原默认3005已终态0/371.495s，386263条非计算耗时字面记录同原，原物理时间未屏蔽；对应精确冷数据实际恢复进行中。完整数学及隔离新模式冷重放仍未终态，GT未执行，不提前报PASS。


## 14.118 当前状态静态前缀证明与冷恢复

2026-10-19，CONTACT_CURRENT_STATE_CAPTURE_PREFIX_VALIDATION/EVIDENCE_INDEX记录同一冻结模型额外193证明：至192的36338记录字面同原，193共享物理输出完全相同；194前缀独立数学0/129.598s，792880物理行/73988支持/1950消费dense/7200整cell检查通过。后置GT0/3.262s、282锚点+802连续评价点零违反。理想段精确[0,.11]s，计入原363.566341ms source耗时后剩余0；仅这次源耗时条件诊断，不是实际controller/plant或物理不可兼容证明，H0/源门FAIL保持。

619成员46927515B闭合前缀/模型/vendor/父证明归档已实际写/fsync/逐成员重读核SHA；原数据保留。原默认及隔离新模式的两次完整3005字面冷重放都386263记录同原，620023456B和606349396B精确冷流均已真实恢复核SHA，只有成功的新重复副本回收。其后原版本完整3005数学/GT终态见14.119，不从本前缀外推全流资格。

相同普通194前缀的CPU观测保留全部记录，37112条非计算时间字面同原；新raw33982716B实际恢复通过。子进程user9.804303s/system.093374s，父读者压缩CPU10.447566446s，wrapper wall12.312224653s。CPU不替代完整50ms，也不把wall-CPU等同单一等待来源。剩余初始化/全源及完整上游时限、可实际采用窗口、全观测控制与连续接触、未见controller/失配/公平实验未验收，无新cal/test或源登记。


## 14.119 当前状态源完整数学和后置GT

2026-10-19，原worker40321终态0/2972.527s：3005帧、21381687消费物理行、767414支持、36067消费dense、431严格phase及72000连续区间全部通过，1742原无效后端记录保留且未消费。185940个RHS版本检查通过，70316624为producer更新行计数，不冒称全部独立消费。其后GT10873终态0/49.082s，6597锚点+8020连续评价点五场景包络/四球/脚点/ideal false-safe违反均0。两个旧handle均不再等待或重启。

完整发布审计0/30.878s，210434个H_s均0；500初始历史、276 STALE、30 yaw重新捕获，806非ready均有明确原因，无未解释数值非ready帧。源未注册，原计时FAIL、静态source延迟后Tc剩余0保持。见CONTACT_CURRENT_STATE_TAYLOR_SOURCE_VALIDATION/EVIDENCE_INDEX及SOURCE_REPLAY；完整输入/输出/工具/恢复均与当前冻结版本绑定，不从数学/GT推控制资格。

## 14.120 已拒绝的同基逆复用成本实验

仅隔离candidate_repo增加同A/有序基/nearest逆复用，当前RHS/primal/乘子/全行检查/向外证书保持。99 C++、16080查询/1680参考、243 RHS查询/2916精确顶点通过；原/候选两份194流各37112非计算时间记录同原，raw实际恢复通过。配对wall候选11.572065s、原11.491755s，C++CPU9.377007s、原9.306670s，二者均78/93非初始化ready超50ms；不据一次配对作统计速度结论，但未见所需收益，停止推广/调参，不做候选全3005。主C++355快照/196依赖仍原字节，无需回退。实验metadata实际恢复，见CONTACT_STABLE_BASIS_INVERSE_REUSE_VALIDATION/EVIDENCE_INDEX。

14.119交付补充：879封存成员均校SHA，874份代码/metadata 55510434B实际写出/fsync/重读恢复，5份共享大raw有独立真实恢复凭证。交付目录原ELF/private vendor再194帧37112记录字面同原、33971388B冷流真正恢复；准备工具current/default及非法mode拒绝通过，原879成员重核不变。该旧交付的196依赖和原六dirty/HEAD/空暂存保护不变；其不含后来14.121的无损日志增量，不赋源或控制资格。

## 14.121 无损完整证明日志与实际源成本

2026-10-19，test-only CPJCB001编码/原生转换器/独立Python读者及显式--current-state-taylor-cbor-proof完整接线，全部证明/轨迹/原始失败和时间保留，不改数值模型/预算。核11、耦合和private-vendor隔离105 C++、隔离25+6读者、14 CLI检查通过。194前缀37112条非计算时间字面同原，独立float bits/tag1字节同一；数学792880行/73988支持/7200整cell、后置GT282+802零违反。旧196依赖仅export/CMake格式入口与链接变更，原六dirty/HEAD/空暂存保护保持。

隔离完整3005执行0/189.101s，386263记录/2199ready；解码字面比较0/186.782s，全部非计算时间同旧完整Taylor。独立CBOR核验0/472.650s，所有type/float bits/tag1字节同一，最大深度7。数学37339终态0/2875.102s，21381687消费物理行/767414支持/36067消费dense/431严格phase/72000连续区间及185940 RHS版本通过；1742原无效后端保留未消费，70316624是producer更新行计数。随后GT12782终态0/48.947s，五场景6597锚+8020连续点包络/四球/脚点/ideal false-safe违反全0，均不再等待/重启。发布审计0/31.899s，210434个H_s全0，500初始/276 STALE/30 yaw非ready均有原因。

native包含parse/append/全部初始化/收缩/支持/参考/200cell/所有证明编码写出/frame flush；全3005 mean62.747166/P95201.088448/P99304.501380/max2156.272797ms、1187miss；非初始化ready mean79.278456/P99306.497520ms、1152/2184miss；15次初始化mean740.236861/max2156.272797ms、11miss。父压缩/最终收尾另有全部样本，未包括像素/对齐/窗口/owner/NMPC/实际采用/plant，源时限与实际窗口门仍FAIL/H0/未注册。单次同194串行配对wrapper编码9.094365/JSON11.360191s、非初始化ready平均73.856702/95.254438ms，仅本次观测，不作统计速度/WCET结论。

前缀metadata701成员11.74MB全实际恢复。完整decoded606234636B+wire348974852B由持久base/literal/converter实际重建/fsync/重读核SHA，共955209488B，0/323.935s；默认JSON全3005回归0/356.906s、386263非计算时间同旧product，619978188B冷流实际恢复0/157.855s。主metadata1344成员56467142B已实际独立写/fsync/重读核SHA/mode，32394296B主包SHA111491e211c322b1bd8f895ef6e0a612f7ea1bfcfe7f9b74a3504941e4d66ba0；修复恢复补充21成员1330333B实际恢复，258884B补充SHA883fa58e7c8b38383968593a8ea802ca05034f62a603a9d5b24940a376964fe9。首次恢复器拒绝tar硬链接exit1及部分目录/原归档保留，最终入口restore_codec_bundle.py将该成员实际写成独立文件，未改模型/主包。恢复后的准备工具、private-vendor ELF空任务拒绝、converter字面往返通过，非再次完整source/controller实验。cbor/json两准备RUN仅准备未执行；非法mode exit2且未建目录。

源/记录完整数学和数据恢复已闭合，原base/全部新旧FAIL保持；发布域/实际可采用窗口与完整离线目标仍未验收。新旧snapshot严格分开，根最新索引在preseal归档之外。572份自身闭合的冻结源/准备输入副本按byte/mode/mtime一致共享存储，原始输入/工作树/旧base/失败均未删，源树保持只读。详见CONTACT_LOSSLESS_PROOF_JOURNAL_VALIDATION/EVIDENCE_INDEX/REPLAY。

## 14.122 保留后验参数关联的Bernstein支持核

2026-10-19，先写CONTACT_BERNSTEIN_JOINT_SUPPORT/BUILD，新增test-only控制点支持/幂基转换/闭子区间范围三项函数。任意有限M只产生非负候选乘子，沿原native::certify以真实行和unitbox残差认证，不改LP/森林或求解策略。核8+原native7共15 GTest、3读者测试，在原和private-vendor隔离构建均通过。固定133数学输入的107控制点证书、4084可行顶点评价、180基变换系数、64整子区间/288限制系数由独立Fraction核验；整区间用collocation线性系统，未重复native细分或以采样证明。两套输出除kernel_only_s外字面相同，hash正确但upper减1的数学错误实际被拒绝。

完整核数据/源码/ELF/原错误目标构建exit2及全部失败251成员4987751B已实际写/fsync/逐成员重读，1100712B归档SHA c40a0b869113af6642b987c36fea3775e4fbe225ddd4f8e4691cdbe4db075ba0。原六dirty保持；旧源码及正在消费的365文件未改。解析p/v关联例的改善仅是核测试，不赋予甲板窗口/source/控制资格。见CONTACT_BERNSTEIN_SUPPORT_KERNEL_VALIDATION/EVIDENCE_INDEX/REPLAY；原5mm/Tc/50ms/30s/39/42、旧球/FAIL/baseline保持，未新cal/test或登记源。


## 14.123 原193联合支持诊断的负结果

2026-10-19，按固定K=6/三段与原275叶完整构造，87675首次行、705205刷新和17672 RHS版本一致。原/冷独立数学各核22140幂变换、39600支持、7308整闭子区间、600几何cell通过；原200cell逐字面回归。后置三variant共1203 GT行包络/四球/脚点/false-safe全0；隔离新构建33 C++/15 Python及全部非计算秒数字面/GT重放通过。两个错误证书exit1和三个非法几何请求exit1保留。

原Taylor/原始联合/已证交集的最小脚点预算分别3.345605142522mm/29.660073735251m/3.345605142517mm，最长理想段110/0/110ms；原完整CBOR source本帧286.453596ms后剩余均0，不能保留Tc=.1。严格理想改善false，按预冻停止规则不接源、不搜索阶数/分段。真实x仿射非端点控制方向的逆转置乘子约[-.178571,1.178571]，截负虽有效却放大残差，控制点界13.16817；仅定位一类紧致性失败，不证明物理不兼容。

八个顺序离线构造/执行wrapper14.514909s，所有原始核秒数及mean/P95/P99/max/50ms另存；核耗时不包括上游/完整估计源/窗口/owner/NMPC/实际采用/plant，完整时限FAIL/H0保持。原/冷raw、原194输入、源码/vendor、所有失败/命令及数据恢复见CONTACT_BERNSTEIN_DEVELOPMENT_PROBE_VALIDATION/EVIDENCE_INDEX/REPLAY；根索引记实际封存恢复终态。未新cal/test/controller或实际plant稳定接触，完整目标、未见控制及公平矩阵仍待完成，无stage/commit/push。

14.123恢复补充：主归档621成员80939364B已真实恢复校SHA/mode；来自恢复树的文档全流程再构建/完整重放73.126731s通过，完整数学和GT同原。下一方向支持工作仅完成194因果输入审计，尚无新算法/源资格。

恢复补充封存终态：metadata supplement 16315252B，SHA 08ec5615396f7a77388e03fde68b4a667b498375e7068fe3fdfd880833a5095c；235成员18367287B逐个真实写/fsync/重读并校mode通过。补充含封存后原始第二套冷重放、实际恢复收据、文档快照及下一任务194输入审计；主包原件不改。全部作业已终态，不重启旧handles。原六dirty/HEAD/空暂存保护及git diff --check通过；完整离线目标与全仓最终验收仍待完。


## 14.124 原193完整行方向匹配：支持紧致，但窗口仍不足

2026-10-23，原检查点562文件已按新授权精确本地提交2608a82，不push。新test-only重建器恢复275活叶的完整当前物理行与稳定box：835957发表行逐bit一致、17672 RHS版本/4193237收紧一致，独立核105486完整行通过；未把旧消费行池当完整模型。原native及固定double基方法首屏失败均保留/停止，不搜索precision/profile；独立HiGHS发现仅一次39600，17条微负dual严格拒绝。随后仅在h=0当前端点转移原同版本非负证书并重算实际q残差，不截新负dual；其余39583原行字节保持。全39600独立可行下界/非负/残差/紧致性通过，最大gap4.982179e-12，7308整区间/600几何cell及后置1203 development GT零违反通过。

同原参考/200cell/5mm门，理想窗110→130ms，50ms后仅80ms<Tc100ms，未达预冻160ms门；旧286.453596ms延迟后仍0。因此STOP_DIRECTION_MATCHED_ORACLE_NO_ADOPTABLE_WINDOW，不接源/新cal/test、不调K/段或solver。边界cell[130,135]ms预算5.006893mm；紧致支持通过并不消除当前连续外包的保守性，也不是物理不兼容证明。原行重建/全支持发现/端点转移/几何步骤wall分别7.709444/124.883894/24.212442/11.570864s，非完整因果源或控制链50ms资格。H0/未注册，实际可达采用/完整接触驻留、恢复、未见controller与公平矩阵尚未验收。

新模块55 Python、隔离35 GTest及10接纳断言与旧源安全回归通过；所有原FAIL/新17拒绝/读者缺漏与环境/路径失败保留，无新全仓或正式qualification。详见CONTACT_DIRECTION_MATCHED_SUPPORT_VALIDATION/EVIDENCE_INDEX与REPLAY。当前唯一下一入口在NEXT开头，历史14.121–14.123证据与停止状态不变。


## 14.125 固定边界逐叶合并：无必要改善

2026-10-23，先冻结CONTACT_LEAFWISE_SUPPORT_AGGREGATION/BUILD，仅对cell25/26/31复用已证控制点，先每叶限制再取并，0新LP/GT。独立核4950整闭范围/275叶/三个cell几何与其余197cell字面保持通过，5+7回归通过。预算改善仅0.681767/0.539588/0.138173µm，cell26/31仍5.006353/5.328351mm，未达原5mm及预冻1µm改善门；STOP，不运行全200逐叶合并或源。生产步骤wall11.492225s不含完整源/控制链，H0/目标未完成。该结果只拒绝合并顺序候选，未证明物理不兼容；下一直接未来方向诊断见NEXT唯一入口。证据见CONTACT_LEAFWISE_SUPPORT_AGGREGATION_VALIDATION/EVIDENCE_INDEX，父方向支持与所有历史失败保持。


## 14.126 原193直接未来支持：点时必要门通过

2026-10-23，先冻CONTACT_DIRECT_FUTURE_SUPPORT/BUILD与1100固定d0查询，无旧K/段/solver搜索。真实1100原始dual全非负，独立完整行/RHS/精确可行下界/残差/紧致性全过，max gap1.006487e-13；独立80位方向/pad/两参考精确相加时钟、叶并集与点脚点几何通过。150/160ms预算4.890722/4.992742mm，原覆盖cell29/31为5.199986/5.328489mm；点必要5mm及1µm改善门过。点和cell覆盖域不同，不是新连续窗证明，最新连续仍[0,130ms]、假定50ms后80ms<Tc100ms。下一仅另冻6cell端点曲率构造，不接源/新cal/test。

外层整个离线诊断6.350783s、独立核67.568890s，非完整因果源50ms或控制链资格；80 Python、53 GTest及16接纳断言通过，共享数学/旧源未改。原失败/输入/全部计时保留，H0/未注册/可达采用与完整goal未通过。见CONTACT_DIRECT_FUTURE_SUPPORT_VALIDATION/EVIDENCE_INDEX；物理/窗口合同及最终观测→NMPC→原plant接触驻留/恢复、未见controller和公平矩阵均保持。


## 14.127 固定端点曲率：完整必要连续窗达到160ms

2026-10-23，先冻CONTACT_ENDPOINT_CURVATURE_ENVELOPE/BUILD，固定五点2750新查询与已证两点1100引用；原raw dual全非负，独立完整矩阵/版本/精确可行lower/残差紧致性全过，max gap6.822857e-14。七端点与原cell误差d2弦余项、194cell/all-d1d2字面保护及完整200几何通过，理想窗110→130→160ms，假定50ms后60→80→110ms，新必要门过Tc100ms；原286.453596ms source后仍0。新oracle完整wall13.533010s、独立核162.898253s，不是源50ms或真实采用资格。该阶段尚继承离线poly前缀/d2，后续14.128闭合到原因果Taylor，未重跑旧K/39600/7308。见CONTACT_ENDPOINT_CURVATURE_VALIDATION/EVIDENCE_INDEX。

## 14.128 原因果Taylor基底的0-LP连续闭合

2026-10-23，先冻CONTACT_CAUSAL_TAYLOR_ENDPOINT_CLOSURE/BUILD，固定[.11,.13]桥（左Taylorcell21、右direct.13、曲率为Taylor22..25并集）及后6格同Taylor d2，0新LP。独立原raw193身份/3600 Taylor公式/全保留叶物理J、十格Fraction曲率/交集、190cell及全d1d2字面保护、200格原几何与0连通160ms/假定50ms剩110ms均通过；未读取禁止poly连续误差输入。末格4.992925mm<原5mm。证明数学输入可由原因果状态/物理界和3850直接端点取得，不证明实时源/可达采用；在线仍须实际重算全部端点与初始化/更新/重捕获/输出。

本步完整wall.390297s、独立核4.649788s，原两段支持6.350783/13.533010s另存；后置三个variant共1203已见development GT的误差/四球/脚点/false-safe违反全0，非新cal/test或未见controller。本轮112 Python/53 GTest/32接纳断言通过，共享数学/旧源未改、原失败/输入保留。下一按唯一NEXT先冻251因果成本诊断，现有源predict均74.841947ms占79.278456ms约94.4%、五冷启动initialize均1907.300869ms；其source计时仍缺真实上游/队列/owner/NMPC/采用/plant。H0/未注册/完整goal保持未通过，见CONTACT_CAUSAL_TAYLOR_ENDPOINT_CLOSURE_VALIDATION/EVIDENCE_INDEX。

## 14.129 固定251因果成本：身份与账目通过，时限仍失败

2026-10-23，先冻CONTACT_SOURCE_COST_BREAKDOWN理论/BUILD，仅在隔离冻结源加90处旁路和独立251 EOF合同；193仍proof=false，生产数学/原ELF不改。关闭/开启两版实际251冷重放均退出0，原42101前缀非计算耗时字面完全一致（20项精确白名单，H_s/身份/观测时钟/数值/版本/失败/调用不屏蔽），各41598 proof+504 trajectory=42102包；摘要251/ready121/bootstrap7/yaw重捕获1。独立CBOR/decode/包字节/全部251树包含与互斥账、父接收/压缩/收尾/outer覆盖核通过，101.012933s。

关闭细分版完整帧含frame_timing自身flush：78/251超50ms；119 ready非初始化均63.611473ms，193为288.105586ms，100冷启动2073.589489ms，247..250均245.923428ms。control/profile完整outer10.717668/10.953929s，侧账/报告/CSV/close/fsync及进程退出均覆盖，不扣计时器开销，不把父子CPU/wall相加；上游/对齐/窗口/owner/NMPC/采用/plant仍未测。193 profile的contract146.482389ms、当前支持132.565581ms；底层HPIPM核90.849838ms、证明组装31.447699ms、后端抽基27.161337ms为互斥热点，与业务inclusive不求和。当前2738支持=1088系数+1650 p/v/a，290 native后端；3850端点尚未在线取得。

即使193全部native后端免费仍169.591825ms、全部Session免费仍116.986740ms、全部QuerySlot支持免费仍79.269569ms；单换后端不足以过源门。独立建议row_pool所有权微改已在实现前因理想上限不足筛掉，不跑微优化实验；下一仅按NEXT先冻原193 working-row松弛新q小屏，不沿旧dual或同基逆，完整A/b/box/版本/非负残差紧致性和失败回退成本必须保留，过门才另冻3850完整比较。新源仍须解决初始化/证明输出与所有在线支持，原160ms必要窗在288ms后剩0，非物理不可行证明。

22新Python、双11原GTest套件、双7驱动EOF/因果/非有限/重捕获异常及额外close故障通过；原libblasfeo查找FAIL、数量erratum/clock修订和旧版本均保留，第三读者逐字面重建90处修改无实质剩余发现。证据包168512440B、SHA7ad78324…bd0e40，841payload+MANIFEST实际842文件逐SHA/size/mode/fsync重开通过；系统依赖外置声明，非干净机资格。原失败/输入/baseline/冻结包不删，H0/未注册、源时限/真实可达采用及完整接触驻留恢复/未见controller/公平矩阵均未通过。见CONTACT_SOURCE_COST_BREAKDOWN_VALIDATION/EVIDENCE_INDEX/REPLAY；当前唯一入口在NEXT开头。


## 14.130 固定工作行支持：完整成本门失败后停止

2026-10-23，HEAD174a906后先冻结CONTACT_WORKING_ROW_SUPPORT/BUILD与六真实新方向。原193全部当前物理A/b+unitbox保持；仅最终revision current六显式行ID作seed，工作行10/10/55/10/54/57，新q现场求解、raw负严格拒绝、全行数值核与非负残差向外证书。原旧coefficient事件均早一版本未使用，不借旧dual/primal/inverse。独立Fraction读者重核275身份、同q/版本、完整可行下界和原gap门。首次5subset成功、pitch完整行违反8.270934482870155e-5后实际full回退一次；原失败不删。

先数学通过再固定三对冷full/work，所有7进程42query/46backend attempts/4次pitch现场回退均保留。42最终原始非负证书全过，max gap7.622494207e-8；三对完整outer work/full=.9848664801/.9960803144/1.0074037873，全FAIL预冻.8门。native摘要前均值11.014547→9.145715ms，但完整outer17.597386→17.527562ms，仅.40%；外层残余抵消节省，等待机制仅推断、不扣除。outer含协议读取/hash/输入/open/spawn/全部6LP和实际fallback/证书/输出flush/close/fsync/childexit，父Python解释器启动及收据后处理另报，未冒称完整因果源。STOP，不改encoding/seed/solver/时钟重试、不扩3850/接源或新cal/test；并非物理不可行证明。

29 Python、隔离6套GTest（含新7组异常/回退）和独立只读复核通过；原共享源不改。351payload+MANIFEST共352文件/16196954B已真实写/fsync/重开核SHA/size/mode，包2090260B SHAab11e13d9b8751b3f7d1fa956391182dbae8a36936c74ee23a13137e63b475e3；全部七raw保留，原大输入按exact-SHA外置声明，首次开发宏编译错误仅tooloutput边界明确。根postseal结果/最终review不回写主包。详见CONTACT_WORKING_ROW_SUPPORT_VALIDATION/EVIDENCE_INDEX/REPLAY。

六点不更新完整窗：旧理想160ms/假定50ms后110ms保持，原完整source193=288.105586ms后仍0。H0/源50ms/真实可达采用/接触驻留/完整goal=false，未见controller/失配非对齐/五场景公平和最终全仓仍待验。下一按NEXT唯一入口先核实际251必要证明及模型/RHS生命周期与冷初始化/重捕获预算，再冻联合支持/必要证明成本设计；原proof_record+journal全免费仍242.381264ms，全部QuerySlot免费仍79.269569ms，新增3850不能免费。


## 14.131 实际251证明生命周期及初始化依赖审计

2026-10-23，精确本地提交2157883保留working-row的数学PASS/成本STOP之后，只读遍历原251的42102记录及已验profile。原wire122710831B顺序/长度、trajectory字面与proof字段编码长度和原decode SHA核过，未重跑producer/LP/converter/GT，也不冒称重新CBOR逐值解码。首次SPLIT无supports的KeyError保留，修正审计脚本先冻后21.06s通过，基报告pending由独占增量/completion闭合而不回写。原输入/源码/流SHA不变。详见CONTACT_SOURCE_PROOF_LIFECYCLE_AUDIT/EVIDENCE_INDEX。

20246 RHS、19709 cap、537 product、545 bootstrap节点、275 current proof及251frame/timing均实数。当前内部支持204582次，但成功逐项current witness仅1650、全在frame100；193 proof=false仍实际求解，不从无损原输出推所有内部raw非负。系数96832次，80984项在收缩事件发表，另15848项已构造result JSON却无收缩事件；数学不能据此删除，DOM成本未单列。A已按稳定ID增量发表：92724首次A、858702后版b刷新；其中166152次b数值不变仍有版本资格，不直接删。

20521份row_caps均同质且等于同event amplitude，2796858标量/字段entry25269513B；extra_a/b在275已发表行上下文内各常量却重复20521次，字段entry合16147720B，三项同层41417233B。276声明generation/leaf与275已发表行上下文分开，不跨重捕获合并。可精确展开引用尚未实现或计时，不能拿最终cap替代历史RHS；coeff4旧版本→cap/product证书→RHS更新→current6/future14最终版本依赖保持。

独立核冷100旧4950三锚支持位于分区/物理行构造之后，原逐项whole和444.356706ms，仅供旧摘要/nominal/prime/启动门；nominal6次1.912360ms，prime4950次9.837263ms。18prime失败均affine d2零q、Session写warm前早退，不误称其已改constructor warm；跳过仍改变后续current缓存/数值路径，需新源重新证明。物理forest.phase1088次553.426736ms、constructor272批收缩245.921349ms/1088系数/199后端/42600行仍必要；原两项工作量即使理想12路仍66.612340ms>50。因此仅删旧18+线程也实现前筛掉，非新算法或物理不可行证明。

原193全proof/journal免费仍242.381264ms，仅QuerySlot+proof理想12路仍54.812039ms；新3850尚未源执行。下一按NEXT先冻减少phase/支持发现工作量和版本化必要证明的最小联合算法及BUILD，不做单JSON/单线程微改或复活已停止候选。H0/源50ms/真实可达采用/完整观测命令NMPC接触驻留恢复/独立未见controller/失配非对齐与五场景公平及最终全仓均未验收。


## 14.132 连续原始支持候选：120项紧致性失败后停止

2026-10-23，先冻结CONTACT_CAUSAL_JOINT_SUPPORT/BUILD与三独立设计审查，再新增test-only因果QR严格非空见证和同版本连续原始支持；原完整A/b/box/噪声/频率/先验保持。共享rebuild只加默认空只读observer，原275完整模型JSON值回归一致；2182组/1088phase/15340支持输入准备完成，无QR/LP/GT。24批未发表193收缩仅恢复必要q/未变版本，不补旧λ/status。

唯一实际固定六模型120支持，120非负残差证书均独立有效，紧致性117/120。model107/key[0,4,0,27]/rhs72在.135/.14/.145正d0的fresh row208微负被严格拒绝，唯一完整HPIPM守门gap1.5760609376e−7/1.2787457838e−7/1.0123179711e−7超预冻1e−7门。36独立评价LP+84旧精确点全部当前完整行重核，未使用producer点作L。按门STOP，不调精度/顺序/seed/阈值、不跑完整电池/成本/源/cal/test。旧同P/q紧证书存在；后备稠密λ的非互补约束余量贡献约99.66%gap，非巨大残差或物理不可能。评价侧固定基Fraction诊断显示row208 exact0和完整可行点，只解释舍入机制，未替换失败或翻案。

静态筛选必要math15.022287ms、子摘要前24.393321ms、完整outer35.099429ms，外解释器wrapper64.729420ms；不含全源初始化/更新/重捕获/所有叶/连续包络，不是50ms资格。8套CTest/67 GTest+原admission5检查在开发与隔离构建通过；新Python52、玩具CLI37、旧direction104与共享重建8通过，首次错误入口/缺lib/fixture类型失败保留。18KB完整真实失败夹具及证据封存/全仓构建状态见CONTACT_CAUSAL_JOINT_SUPPORT_VALIDATION/EVIDENCE_INDEX，未用测试通过替代source门。

全仓独立colcon按既有solver前缀修正查找后3包build/test/result通过，791测试/0错误/0失败/0跳过；首次缺OSQP前缀失败和全部日志/固定VRX资产过程保留，未启动节点。该包级结果不代替新standalone8套测试或任何完整任务验收。

主包10,354,400B/SHAa9e444b2…4ba8d7，1038payload+MANIFEST共1039文件真实独占写/fsync/重开逐SHA/size/mode恢复；恢复源码/vendor再次Release构建、8套CTest与52 Python通过，原payload未变。根最终状态/全仓收据为postseal增量，不回写主包。

原理想160ms/假定50ms后110ms保持，原真实source193=288.105586ms后仍0。H0/未注册/真实可达采用和完整观测命令NMPC接触驻留恢复未通过；未见controller/失配非对齐/五场景公平待验。下一只按NEXT开头处理独立的发现/证书分离理论，不能复活已停方法。


## 14.133 独立精确非负证书：固定120数学通过

2026-10-23，d111b28保留旧117/120 STOP后，先冻CONTACT_EXACT_SUPPORT_CERTIFICATE/BUILD/两设计读者及协议15c79c32…35c54a。数值Session只给实际末基；每合格非零q统一作dyadic整数Bareiss、有理回代/原等式及严格sign核，再整数下舍构造新非负w/Interval U。原raw乘子/失败不改，NUMERIC_OPTIMUM/fullnumeric及唯一完整backend门保持，原A/b/box/噪声/频率/先验/时间不变，无GT/oracle进入内核。

一次固定原六模型120：113 exact、6zero、1内部backend、无guard；独立原完整P/同q/版本/exact方程/符号/转换/残差/原L紧致性120/120，maxgap1.4009941655e−11。旧model107三微负raw仍保留，actual exact row208=0，新gap约1.46–1.82e−14；旧1e−7门失败不回填。36独立评价LP+84旧精确点在本次只重核，无新LP。static math25.884133ms/exact21.369039ms、outer67.044258ms，不是完整源50ms或正式成本配对。新26 GTest、父8套（共10套/93 GTest及admission5）和21独立读者/37驱动异常通过；源码/ELF/工具先freeze。详见CONTACT_EXACT_SUPPORT_CERTIFICATE_VALIDATION/EVIDENCE_INDEX。

固定120交付主包1,759,112B/SHA46d660e3…5f10fe7d，782payload+manifest共783文件真实写/fsync/重开逐SHA/size/mode恢复；恢复C++源链与freeze同一，Release重建/10套CTest/24 Python通过，原件不变，系统依赖外置。

完整2182组/1088phase/15340支持及三对成本尚未运行；下一只按NEXT先独立核所有历史物理行/版本，过门才固定完整开发电池、LS≥90/原tightness/80%/450ms，再200cell与真正251完整源50ms和实际发布交接采用。原160ms/假定50ms后110ms保持，旧实际193延迟后仍0。H0/未注册/真实可达采用/完整观测命令NMPC原plant接触驻留恢复、未见controller/失配非对齐/五场景公平均未验收。


## 14.134 精确证书完整开发电池：证书有效，完整验收失败后停止

2026-10-23，270d7ff保存固定120通过及783文件真实恢复后，独立NumPy outward历史重放全部2182组/1088phase/15340方向/194frames/275final/24inferred通过，835957原pool行逐bit、17672RHS版本/4193237收紧行/21450追加观测对及全部q/pad/clock/版本通过；report SHA d655a469377220d1be6176a26c4fa0d8ef57e1542197369386c01203da82f895。首v1在frame_timing覆盖遗漏即停止、尚未数值比对；仅补原侧账身份/顺序/194计数，未改A/b/q/pad/RHS算法，v1与erratum保留。数学reader inferred_contracts接线于实际完整运行前修正并再16合成通过；独立crossreview无剩余实质问题。

再冻实际ELF/完整输入/身份/两reader后，唯一full candidate2182组、1088phase、15340support全部结束；LS直接仅263/1088=24.172794%<原980必要数，cold100 math4.519547649s/193 math2.280003207s均超450ms；完整outer9.203234303s，wrapper9.267188146s。raw56108846B、SHA1ad369bed9f503ded5e0992823db7d8d9f4aaa79c1b8572fec22c9d9f1bf9a88，所有初始化/失败/回退/必要证明/实际输出保留。故STOP，不成本配对/不窗口重算/不接源或新cal/test，不调参数或编码重跑翻案。

独立Fraction完整核验388.967914s、退出1：2182组/15340支持的上界证书全有效，1088phase均严格非空；原紧致性门14604通过、712个U−固定可行L超门、24个下界pending。有限下界银行按实现前冻结合同只独立重建实际基顶点，并逐全P/box严格核；193未来另重核已冻结3850端点点证。未执行新LP/QR/native、不用producer数值点作L。最终独立只读审查在712项中进一步以同P/q旧已证上界证明case1684的.145/.15正d0新U确实偏松至少2.079181287e−7/1.310124488e−7，均超1e−7；其余710仅上下界对未通过，不单独证明真实支持差或物理不可行。24项来自两个空有限点银行，不伪造零点。报告88787448B、SHA7edd58ac0dd4625a5e428a9d8385e22e6be45cbb7ac37661c7c72c635e46c472，所有输入/依赖前后SHA相同；最终review SHA445aa6c4…6c02d1，保留原失败不追加寻点。

独立只读phase审计发现825个LS拒绝均有exact真实原观测行违反，775仅fullrow、50同时box/fullrow，全部满秩，无舍入边界假拒；原825后端均严格证成非空、0重试。支持结构审计解释5527/9002已有exact零与2025/2739 raw微负，但没有构造新权重。即全部exact构造免费，cold100仍.992092s、193仍.595601s，均超450ms；即phase和QR全免费，cold100仍4.148493103s，193无phase仍2.280003207s。仅修QR、精度、结构零或局部核不能使本候选通过，下一新方法必须实质减少完整必要支持/可行见证的重复工作。完整候选失败不是物理不可行证明；测试/归档与独立复核见CONTACT_EXACT_SUPPORT_CERTIFICATE_VALIDATION/EVIDENCE_INDEX。

下一方法只读依赖审计进一步确认：193的1088个coeff4自身.465430197s；即全部current6/future14支持免费，cold100/193仍2.104477207s/.544562093s，均超450ms。旧RHS coeff4→cap/product→改b→新RHS current/future因果链不可删，单做union支配跳过或state多q共享也不足。14507实际exact请求对应6021个同P/基组，但coeff4几乎不共享，不能按state重复率外推冷启动收益。`next_method_audit.json` SHA138931e5…849b29只提供已量化的必要设计条件、原消费函数锚点与障碍，未选择或运行新算法。

完整STOP证据33,853,636B主包及92,464B真实夹具/18,124B只读审计两个独占补包均已实际恢复，合900+18+6 payload逐SHA/size/mode/fsync重读通过；恢复32新+24原+6真实反例共62 Python全过，旧包不变。最终收据SHA88148c27…31ef4b，外置原输入/依赖明确，无新native/实际candidate/完整数学重跑；root最终文档为postseal。

原160ms/假定50ms后110ms保持，旧source实际193延迟后仍0。H0/未注册/完整观测命令NMPC接触驻留恢复、源50ms/真实可达采用、独立未见controller/失配非对齐/五场景公平均未验收，唯一当前入口NEXT开头。


## 14.135 固定等价行筛选：数学有效，压缩量及成本失败后停止

2026-10-23，ce817a4后先冻结CONTACT_CERTIFIED_ROW_EQUIVALENCE理论/BUILD、两独立设计及9ddcd667…fe10a协议。新test-only固定正负pair/双栈末三行、2^-52非负且精确和1的权重与原stored-A全残差，仅在严格蕴含后移出数值scan；完整原行、单位盒、噪声/频率/先验/时钟/版本不变。无LP/QR/NNLS/GT、支持或源执行，不替代原full-A逐序numeric1e−9门。图有效即原P和无界delta phase严格等价。

一次原2182组/1088phase义务/15340支持义务实际构图，4365原输出486332579B/SHA2a3a4fc8…5af96dc。cold100/193加权保留行46.531504%/42.739421%超原20%门，构图257.959629ms/157.277875ms超20/10ms；六kind各半行门全过仍FAIL。完整outer8.917749919s、wrapper9.246058203s，native与父收集器完成后exit1/无timeout，全部失败、初始化、必要对象/编码/flush/close/fsync/exit计入，不扣慢样本。family cost0仅未分摊占位，实际帧/类成本不免费。STOP，不调选行/网格/顺序/门、不接NNLS/新支持电池/源/caltest，非物理不可行证明。

首次独立reader105.414864s在EOF原摘要4个安全字段覆盖处FAIL，冻结源/原报告2a1f850…bd790保留。先合成复现，再仅补严格4字段预期、逐字段缺失/篡改/extra拒绝；全部数学/门及producer不变。独立field-only复核与v2 refreeze后，只读同raw104.114227s完整数学PASS：2182组/562872原行、245592pairs、789500尝试、312036成功蕴含节点及DAG/phase/身份/前后SHA全过。报告1219385B/SHA4f701bcf…fad4f、最终只读review b7fc7f6f…397106，prefilter=false/exit1仍工程STOP，不用验证器修复翻案。

开发与等效隔离2CTest（15 GTest+SHA自检）、21 Python与8 CLI拒绝通过；首测试ELF早于最后test源码的问题已实际增量重建后重验。收集器startup缺收据先复现再修；隔离metadata首次CMake路径误录及原script/FAIL保留，后续只修记录路径。未链接solver，系统依赖外置。80KB真实case1684保留原P384行/629尝试/旧真实RHS，6项回归通过、局部保留90行=23.4375%事实复现；不代替整帧门。源/证据/恢复入口见CONTACT_CERTIFIED_ROW_EQUIVALENCE_VALIDATION/EVIDENCE_INDEX/REPLAY。

单一STOP主包53032684B/SHA94da726a…42414b已实际恢复187文件（186 payload/572153566B加manifest），逐项SHA/size/mode及独占/fsync/重开全过，原件及测试后恢复文件均不变。恢复27 Python全过，外wall9.280701161s；最终收据SHAcad054c6…a6151。原raw/电池各收一次，v1失败/v2完整报告/fixture同包；旧capture/模型及系统依赖exact-SHA外置，不称干净机。根最终文档postseal，不回写主包；无候选/完整读者或solver重跑。

原连续必要窗160ms/假定50ms后110ms保持，旧实际source193288.105586ms后仍0。H0/未注册，完整因果源50ms、真实发布/交接/采用/当前可达、原初态30s/5mm/Tc100/39或42及原求解门下NMPC实际命令plant接触/反弹/连续驻留恢复、未见controller/失配非对齐/五场景公平均未验收。唯一当前入口NEXT开头，所有旧原型和新固定栈路线STOP保持。

## 14.136 完整P持久对偶LP合成接口及原模型证书读者修正

2026-10-23，c4193f1封存固定栈失败后，独立只读核原H=0、phase/coeff4/RHS/current6/future14依赖和已装原生库，未将原LP误称正则QP。新待验证转置表示min b̃'w、Ã'w=q、w>=0保留完整原A/b及box；phase另n+1等式，其row dual给u,t及δ=-t。完整非负raw w加原box残差可核支持，严格全P点或正phase下界可核非空/空；S_I需逐physical权重向外累加、除完整区间，不把rounded sum视精确1。stablekind映射覆盖box后新增physical列。独立数学2b7885f0…e7037及最终scope ffe247f1…a1c82d通过仅纯合成API资格，未授真实方向或性能。

独立逐bit2182输入生命周期报告75414eee…550d4核544key/563sameA/550prefix/525changedA；base→refined仅19sameA/525changedA。同A时spec仍746变（reference变化0），当前元数据/q仍须刷新，不从samekey推复用；原input/v1无效0case草稿/v2前后SHA不变。原9840/6588 phase/query义务和非support131.019690/79.131896ms条件成本界不抹除：转置/库状态或小basis均不证明速度，原Session本已n阶。原LS263/980失败保持，新primaryLP不声称旧捷径通过。

本机既存lp-solve5.5.2.5-2build2 runtime f7c84030…61576，缺头后仅下载匹配Ubuntu dev467022B/SHA6dbbd051…f2de18并提取25官方.h，未全局安装；原runtime SHA不变。公开ABI metadata源码/协议先冻，实际编译0/执行0，REAL8/MYBOOL1/COUNTER8及版本5.5.2.5、空make_lp/getters/delete核过，ELF无solve导入、未读实际行；completion2f86d738…d8b42f、8实际ldd文件SHA/size/mode闭包2957c00a…120c03。profile e0227eed…28c1e7为simplex6/scaling196、epsb1e-10/epsd1e-9/epsel1e-12/epspivot2e-7、maxpivot250/timeout0等原默认；presolve mode0，loops仍INT_MAX，参数0不是循环上限。maxpivot仅重分解间隔，未借此声称100迭代门。metadata wall不是求解性能；系统依赖外置，非干净机。

理论9d529caf…d811f8、初始BUILD4569d72f…041b4及36文件/profile实施前协议a0c31cb3…4edf57已冻；固定合成协议a241d4b8…62191下唯一14solve/7对象实际native退出0，57条457072B raw SHA542137a3…2ba0、58冻结文件不变。8支持/4phase覆盖符号、改q/改b/box后追加/A变化重建、非空/空/UNKNOWN；2个n128仅API中止压力例，不能当物理源。预算100例status6/100、过期限例status6/0拒绝，实际冷计数1/重复0。原独立读者退出1，NATIVE_COLUMN_MAPPING:cost，原FAIL d35f635e…bcd9及全部程序/报告保留，不回填原资格。

只读诊断核12项cost回读反缩放±1ULP，原A/b/q/rhs及非cost列系数/kind/ID/bounds逐bit一致，全部原证书可重建。先复现原FAIL，再冻结CANONICAL理论ffe9ade0…80133/REPLAY，只将cost回读改有限诊断并输出精确有理差，无ULP容差；原模型、严格非负、全行数值门、Interval U和phase向外S_I/紧致性不变。数学源段原字节一致，只有check_begin/verify变；同raw新读者报告07bd1d9f…8978核14项合成合同通过，original_frozen_API_gate_pass=false、新native0。真实11KB失败夹具及21单元、等效隔离21单元通过；不能推一般n7或源资格。wrapper15,607,397ns仅Popen至wait，排除父close/fsync，不是完整资格或源耗时。

单一主包792840B/SHA b2bab0b536bdb4d79d08c96dee7597645385ea1fb2a99a2cf155096ca1014311，165payload/3083435B加manifest实际166文件恢复逐SHA/size/mode/fsync重开通过。恢复21 Python及同raw读者通过，最终收据ff0250dd…a67aa核原件/恢复件不变；无新增native。原大输入及8系统库精确SHA外置，非干净机；根postseal结果/索引不回写主包。见CONTACT_PERSISTENT_DUAL_LP_DESIGN_VALIDATION/EVIDENCE_INDEX。

正式core/driver/真实120/2182/1088分类/15340紧致性/450ms、成本配对、连续窗口、新源50ms均未验收；原LS失败不回填。H0/source/adoptable/fullgoal=false，旧窗及旧延迟后0保持，观测命令plant接触驻留恢复、未见controller/失配非对齐/五场景公平仍待完成；唯一当前入口NEXT。

## 14.137 完整P持久事务及原193固定120数学通过

2026-10-23，943c8a1后先冻CORE/DRIVER/SCREEN合同，新增test-only完整P转置LP事务、静态driver与独立Python读者。只复用原Problem/Interval，不改共享源/NMPC/plant。sameA更新原b目标、prefix在稳定box后追加physical、A任意位/坐标/维度改变重建；每非零q真正solve、fresh原始非负w和完整原模型残差/fullnumeric。phase严格原点或向外S_I/D，否则UNKNOWN。所有部分失败/错版/乱序/期限失效，更高revision才恢复；固定profile/100迭代/postdeadline门保持，无clip/QR/exact/备用后端。公开basis原件保留，slack不伪造成原面。

开发/复制源及25匹配头等效隔离均通过2CTest（23 GTest+11新Python）及原21 Python；实际求解失败后恢复、全行/区间/符号/非有限/时钟/身份/EOF/输出失败等覆盖。首轮20/21的失败来自错误测试要求每个基都恰有n原面，原代码已正确保留slack；原测试快照/失败保留，只修断言并加非退化角点/实际失败及回调测试，不改物理/数学门。原共享代码未改。

先只读复核原6模型/120q、275模型/当前raw/3850端点身份及120个固定独立L全P可行，0新LP；再冻49文件及实际ldd闭包，只执行一次原120。native0、114solve+6零，120原非负证书/fullnumeric及独立紧致性全过，maxgap1.8199987524003536e−11（原1e−7门不变）。raw828585B/SHA9c30b95c…d2a80、独立报告8f740877…3b9fe。math11.386674ms、父完整outer33.243934ms含输入open/spawn、实际parse/验证/同步/构造/全部查询/编码/flush/close/fsync/childexit，不含父冻结hash/收据；读者6.419298642s另报。不是完整冷源、50ms或正式80%配对，旧API位回读FAIL与旧LS失败不回填。

原49源/ELF/头/输入/读者和全部实际运行库前后不变。model107原三个微负方向的新raw/完整P/固定L保留15160B已见夹具SHAbd96b1cb…24eb4c，开发/隔离2回归通过，无新native。最终completion SHAad942b48266536f7792d67269286618971e2e141c435048cd64dc5e49851f53f绑定12模块文件及终态；完整原始证据在build保留，此检查点不另称新归档或archive恢复，系统依赖及既有大输入精确SHA外置。见CONTACT_PERSISTENT_DUAL_LP_CORE_VALIDATION/EVIDENCE_INDEX。

完整2182/1088/15340及450ms未运行，完整battery身份/有限L合同与reader尚待完成；静态历史RHS不是新原因果phase→coeff4→cap/product/RHS→current6/future14源。旧160ms理想窗/假定50ms后110ms及旧实际193延迟后0保持。H0/source/adoptable/fullgoal=false，完整源50ms、真实发布/交接/采用/当前可达窗口、原初态/30s/5mm/Tc100/39或42/原NMPC求解门下plant接触/反弹/连续驻留恢复和未见controller/失配非对齐/五场景公平均未验收。唯一当前入口NEXT。

## 14.138 固定持久LP完整开发：微负与完整成本失败后停止

2026-10-24，90fbb91后先冻FULL_VALIDATION/BUILD和独立有限L合同。原2182输入/历史v2报告d655a469…82f895及9依赖SHA核同一，原A/b/box/噪声/频率/先验/时钟不改。评价侧沿旧5974严格点、3850端点/原120 L和本次公开真实基有限Fraction求交，逐当前完整P核，不用producer point作L。新candidate前仅按旧712gap/24pending固定736次独立HiGHS-ds/原OPTIONS：734严格点、2有限重建FAIL原raw保留无重试，outer137.541448152s；评价不读新raw、不进入源/控制。

同screen ELF/原profile，808文件及实际系统库先冻，只运行一次完整candidate，native exit1、2182结果/2182时钟/summary均保留，15340支持义务/1088phase/15832真实solve。raw98427417B/SHA81e75c0e3fd56ce4510862f459df759b1f5bdfed51e3fbd16b3bcedf1971f42d。独立闭合1088严格非空，14720上界有效且紧、0 lower pending；36次status0且有限的原始w真负（−1.94257e−10至−2.12122e−14），随后584次失效事务拒绝、不调用native，合620无资格。没有截断、隐藏重试、旧最小界或把数值OPTIMAL当数学证书，相关P的严格点仍存在，不能推物理不可行。

cold/193 math1.646952616/.726559549s均超450ms。phase inclusive .576011599/0s、support inclusive .768313595/.416263880s；即两函数全免费，保留其余协议仍剩.302627422/.310295669s，含更新/结果组装等，更新不重复加。它是本协议的条件成本界，非普适物理下界。完整outer5.200948481s含输入/output open、spawn、实际parse/验证/全部构造/更新/phase/支持/认证/编码/flush/close/fsync/exit，父freeze/hash及收据另报，不是源50ms或正式80%配对。全部失败/初始化/慢样本保留，按门STOP，不换profile/精度/次序/冷重启或扩评价银行翻案，不运行成本配对/窗/源/caltest。

首读者末尾INPUT_SUMMARY格式FAIL保留：漏接原四个准备字段，报告ed43a0ed…ba3f73f、原源码07bdf020…b0ddd9及124.668737107s原件不改。原AST表达式/摘要先复现，再只修摘要/类型检查，数学AST完全相同；同raw v2 126.158178982s/exit1，报告747b52e4240f8024e1701ed5f1fed483f678cc370bc2a114048d9dde28520e83。没有新native或评价调用，旧FAIL不回填。最终47 Python在开发/等效隔离通过，原C++/共享源/控制器不变。

15008B/SHAc0e2efa3…dc612cc已见回归保存key[0,4,0,27]四原版本528/529/838/1467的完整input/raw literal、真微负及19次后续拒绝和独立严格非空点；仅只读历史投影，不声称native最小重跑。最终completion SHAfae740eacdce1514259d20b95a5a9ed0f450f1c25a3633a53a5105d6512906f1绑定18模块文件、808当前文件及库核同一；v1两源码按原SHA另存。完整原始数据在build保留，不另称新归档/实际archive恢复；旧输入/包/基准和全部失败均不删，外置依赖边界明确。详见CONTACT_PERSISTENT_DUAL_LP_FULL_RESULTS/FULL_EVIDENCE_INDEX。

原160ms理想窗/假定50ms后110ms及旧实际193延迟后0保持。完整原因果依赖与必要证明成本、源50ms、真实发布/交接/采用/当前可达窗口、原初态/30s/5mm/Tc100/39或42/原NMPC门下实际命令plant接触/反弹/连续驻留恢复及未见controller/失配非对齐/五场景公平均未验收。H0/source/adoptable/fullgoal=false，唯一当前入口NEXT，所有停止路线保持。

## 14.139 联合支持工作量与并集极值只读审计

2026-10-24，9031135后先冻结审计合同/脚本/45原输入及旧独立证明，只读原2182组/1088phase/15340支持和275原模型，没有新LP/QR/source/GT。逐literal SHA/版本/q/完整EOF核同一。14744 native支持中14443完整n原面、301含slack；596无native含12零和584失效拒绝，36真负仍保留。2139完整P/坐标组内6553不同数值点/6401完整basis，跨同A/坐标6273完整basis；数值重复不是严格可行/跨RHS复用资格。

39600旧合格连续控制支持按axis/d/branch/sign/control分864组，3850七端点按axis/sign/tau分84组，各组覆盖本axis全部原模型，未选新LP通过子集。对原包络表达式E=h(q)+原pad/additive，以Fraction比较旧严格L加原pad与向外U，相等保留：分别38736/3766成员必低于其他表达式下界，各864/84候选、涉及23/9不同leaf，每组恰一owner。它是包络表达式统计，非物理误差可达下界；旧发现成本不免费，未来省leaf仍须现场当前完整P有效上界及支配证书，不能按已见owner删叶或以比例预测速度。

原canonical权重4735724项/101587非零、library4744604/101703，均含phase、失败及真负；两表示不相互替代。basis/map/两份权重/primal/q原JSON值跨度85270037B，占完整测试raw86.6324%，不是原完整源日志85MB成本；原源不逐内部query发布全部证书。源码消费核旧P coeff4→cap/product/RHS→新P current6/future14、全局min/max及全leaf jerk依赖，不能把24方向当一个P或仅保留future owner。

同原raw按inclusive查询context分解：冷100为phase1088、coeff/current/future3252/1650/3850；193为0、1088/1650/3850。保持其余协议，假定仅future免费仍1.535684482/.578866663s，假定current+future免费仍1.451140631/.471059671s；即全部phase/support免费仍.302627422/.310295669s。条件成本界不等于普适下界或完整源50ms；它排除仅合并极值的局部实现，尚未选择新联合算法或实现新候选。

主审计18.320076111s、第二独立实现15.190155819s是评价耗时；第二实现不导入主脚本，递归JSON扫描重算权重/原字节、逐948组重算Fraction支配，冻结SHA前后不变。复制源码隔离12边界测试和完整第二读者通过；开发12新项+47原只读回归共59通过。首次全目录discovery因缺TRANSACTION_PROBE在旧native测试setUpClass报错，原日志保留；随后显式六个只读模块通过，未重跑已停止native。C++/共享源/控制器/plant不变，未重做其构建或声称新全仓测试。系统Python及旧大输入外置，不另称新archive恢复。

审计raw报告533599B/SHA705d5e817f9aad46f08eab90cf5135c989190ce4f9b71e73ca54b8c5626178ef；独立复核d90fde95…a8071，45文件事前冻结080ac943…67f8e。原输入、全部失败及冻结baseline均保留；合同/复现与证据见CONTACT_JOINT_SUPPORT_WORKLOAD_AUDIT（guides/results）。旧160ms理想窗、假定50ms后110ms及旧实际source193288.105586ms后0保持，本轮无新窗口或采用资格。

H0/source/adoptable/fullgoal=false；源50ms、真实发布/交接/采用/当前可达、原初态30s/5mm/Tc100/39或42/原NMPC门下命令plant接触/反弹/驻留恢复、未见controller/失配非对齐/五场景公平均未通过。下一唯一入口NEXT，所有停止路线保持。

## 14.140 批量原始—对偶内点：合成通过，固定原193筛选停止

2026-10-24，0cf2204后先冻新理论/BUILD/合成独立合同。test-only同P多方向原始—对偶内点用当次LLT两rhs，乘子保持正，原完整G/h及单位盒残差向外认证；无旧基/逆/QR/选行、clip/jitter或隐藏重启。当前原P严格点可同时证明非空，否则phase按原物理权重和S_I与D核；不把无盒δ当support。新模块独立，未改共享源/NMPC/plant，GT不进入核。

首10合成GTest通过后审查修正准备位置/失败新版本消费/预算诊断，原实现及日志保留、profile不变。13 GTest及唯一8请求22支持的独立Fraction全过，21非零maxgap1.541327066e−10，空集与非Slater未知正确；606文件/实际ldd先冻，合成outer3.068182ms不是真实时限。新screen driver合成异常及复制源隔离构建通过；最终32 Python在开发/空隔离读者通过（含6新真实失败投影回归），覆盖错版/错时钟/非有限/期限恢复、缺失/多余输入、输出失败、原L及非法证书。没有新全仓colcon或旧已停止源重跑。

先只读重核旧身份全部四数据SHA和120个原固定L完整P可行，零新评价LP。615文件及运行库先冻，仅一次原六模型0/1/78/96/107/268×20：52提交支持有效且原紧致性通过、60批中未返回明确列BATCH_UNRETURNED、8返回ITERATION_BUDGET。model0/78/268为LLT_FAILURE，model1仅12合格，model96/107各20合格。全部120义务、6结果/6实际flush时钟/summary保留，未称全部已求解。52合格maxgap6.033057756e−10；native exit1，765189B raw SHAffa6767140e2e8cb0d76a809d93d21aad35b72a1909f4a36a72d3bb3c57a5bcf。父outer56.405093ms超事前25ms，含input/output open、spawn/wait、实际编码/flush/close/fsync/exit，父hash/收据另报；不是公平80%或完整source50ms。

独立报告及复制源只读同raw均exit1，字节同SHAa287e4c744fa24da27ecab880e79775f7cdac3a1a95e34f868b843766f6cd5cc；实际615文件执行前后不变。只读8最终预算记录，全部λ非负，fresh U−固定L为1.43309–1.67105e−12且内部gap也满足；7原点精确微出界（max8.17191e−18），1精确可行但8个均不满足Interval严格点。该诊断不回填原status或修改原筛选。三LLT失败未存H/s/λ状态，不能声称已证明条件数/病态根因。

62580B/292a3eed…486d77已见夹具保留原case0/1 input literal/result/时钟及40固定严格L，6纯只读回归通过；只读投影，不是native最小重跑。2356B合成raw夹具539ab481…d837e及所有原始数据/失败/冻结基准保留。新增中文算法说明只改注释，原筛选源码另存、非注释行完全一致，未再运行真实candidate。证据/复现/实际外置依赖见CONTACT_BATCH_INTERIOR_SUPPORT_RESULTS及理论/BUILD/SCREEN合同，不另称新archive恢复。

按门STOP，不换LLT/profile/精度/步数/缩放/严格点门翻案，不跑完整battery/窗/source/caltest；算法失败非物理不可行。下一唯一入口NEXT，先有限单case0诊断，不重跑6/120或把调试当成功实验。旧160ms理想窗/假定50ms后110ms及旧实际source193288.105586ms后0保持。H0/adoptable/source/fullgoal=false；完整源50ms、长失效重捕获、真实发布交接采用/当前可达、原初态30s/5mm/Tc100/39或42/NMPC门下命令plant接触/反弹/驻留恢复、未见controller/失配非对齐/五场景公平均未验收，所有旧STOP及离线禁令保持。

## 14.141 单case矩阵形成失效已证及下一平方根联合设计

2026-10-24，9a03766后先冻单case合同及实际前补充记录范围；不修改原模块/旧ELF，只在build生成原源诊断副本，失败之后才增加序列化。逆变换逐字节得到原a2ddafe6…9fe6e61，原算术表达式不变；不声称机器码或旧未记录迭代前缀逐bit相同。原完整case0/model0/20q与时钟保持，523文件及实际运行库先冻，独占attempt只执行一次，native1、outer10.479147ms含实际输出close/fsync；不是筛选或源时限通过。

本次lane10/iteration27的350完整准备行，独立Fraction核原P/盒/rho/g/h/q/c、正s/w/比值和FE/MXCSR，并用事前γ运算界核H形成/r_p/r_d。精确准备G及浮点D当有理常数的Gram det≈+1.790095635e46仍SPD，而记录H下三角的有效对称矩阵det≈−7.010419496e47，实际Eigen2×2第二pivot=0，证明GRAM_FORMATION_LOST_SPD。κ₂上下界约[4.864302042e24,1.945720817e25]只指该精确浮点D Gram，不是原未缩放LP或旧未记录矩阵，不直接解释另两失败模型。

失败时原out已有17个合格非零支持系数点，全部同原完整P严格可行。补充只读canonical λ=w·rho虽全正，但原Interval残差U=[18.620580491409772,18.62058049140981]，最佳已有点L=[1.9210150106807355,1.9210150106807364]，gap≈16.69956548，原内部/固定L门均失败。raw x通过fullnumeric1e−9，但精确微出界3.4191e−17且Interval不合格，旧near谓词也未满足；只换严格点/下界不能修复当前上界失效。没有将系数点当UAV状态或使用评价L进入producer。

开发/复制源隔离15项合成检查通过；新增6项实际只读夹具后共21 Python开发/空隔离通过，原13 GTest/32 Python及解析toy异常保持。20792B/849847ca…57a3c9夹具保存原input/stdout/stderr字节；同raw复制读者报告字节同SHAa4eaad8763de72fe3b41db8db1fa1282f75d3e461e9fea1b798bf3cd8b2f3c3b。全部523冻结文件前后不变、原模块/原筛选数据不变；不宣称新全仓colcon或archive恢复。证据/实际外置依赖见CONTACT_BATCH_INTERIOR_FAILURE_DIAGNOSTIC_RESULTS及合同。

下一平方根Newton/联合可行下界理论和BUILD已在实现前冻结，尚无代码或验收。其推导用完整加权矩阵薄分解及投影rhs，不形成GᵀDG/Gᵀt；同版本点池/严格中心/精确凸组合下界分离支持与非空证明，保留原非负残差、fullnumeric和gap门，不使用旧QR支持基/选行模块。只有新合成/独立/隔离和一次新固定筛选全过才能继续完整开发/源，不能将设计写成当前能力。

原批内点52/60/8、56.405ms FAIL/STOP不变，单case不再重跑；全部旧失败/基准/输入和离线禁令保留。旧160ms理想窗/假定50ms后110ms及旧实际source193288.105586ms后0保持。H0/adoptable/source/fullgoal=false；完整因果源50ms/长失效reacq、真实发布交接采用/当前可达、原初态30s/5mm/Tc100/39或42/NMPC下命令plant接触/反弹/驻留恢复、未见controller/失配非对齐/五场景公平均未验收，唯一入口NEXT。

## 14.142 平方根联合支持原120数学通过，完整成本停止

2026-10-24，a8319c7之后先冻理论/BUILD/实现与筛选合同。新test-only完整加权G用Householder反射/三角求解，不形成Gram/Gᵀt，不选行、不用旧QR支持基/逆或评价L/GT。原完整A/b/box/q、起点/60步/0.995/σ/rho及参考/时钟保持；canonical λ=w·rho不截负。原raw fullnumeric≤1e−9，同P严格点池/严格中心或精确实数凸组合下界经完整P/box认证，原Interval U和运行时gap门不变。模型系数见证不替代实际UAV状态。共享源/controller/plant未改。

两次初编译错误（旧循环片段/GTest同一行标签）原源/日志保留，仅修实现/排版，不调profile。前置24 GTest、19 Python、8进程边界及8解析批22支持/6下界/4Newton的Fraction核验在开发/复制源隔离通过。原Gram失败case0/lane10/iteration27仅一次affine线性步（0 LP迭代），原精确w/s消元及三KKT尺度误差1.37161e−20/1.79497e−31/1.19320e−19/2.43540e−34均≤1e−12；同raw两读者SHA b8468b23…21fbd5。原旧case0诊断/LP不重跑，单步outer4.365293ms不代表源资格。

另冻实际依赖/ELF/原input及固定120精确L，逐原P重核，零新评价LP；只执行一次模型0/1/78/96/107/268×20。114非零+6零全部返回/接纳，6批及各case50ms均过，原canonical非负/fullnumeric/运行时gap及独立固定L≤1e−7同尺度全过，maxgap8.79536107946543e−10。86单点/28精确混合下界/6零NONE。raw1320219B/SHA8979c08ff8874e964a49c50ad6eb0bf5585fa99903af46351df9f6e255bb2aea，开发/隔离同raw独立报告同SHA58f38774154b782927b28ba723a1a5aba45f698f61ed271bc1b685864cc881c2。

native0但完整parent outer66.794145ms>25ms，资格driver/两读者exit1，**固定候选STOP**。数学合计51.462391ms，原协议其余全免费仍超25ms；余15.331754ms包含parse/编码/输出/调度等，不全称IO，也不是普适source下界。完整outer含input/output open、spawn、实际parse/准备/所有支持/认证/下界/构造/编码/flush/close/fsync/exit，冻结hash/独立资格另报，不能用求解核冒充完整时限。全部原件及56696B真实成本夹具/13648B原单步夹具保留；筛选后4只读真实投影及数值失败后高版本恢复，最终开发/隔离26 GTest/23 Python通过；AGENTS要求另建全仓三包build/test/test-result均0，791测试/0错误/0失败/0跳过，原共享安全门未改，未启动节点。最终合成复现SSE单独改舍入漏拒，先保留五入口失败，再仅扩环境mask至0xe040，26 GTest/23 Python及解析/进程/隔离重验通过，未重跑真实输入或改变已STOP结果；原源和原SHA一致ELF保留。随后仅从实际iteration/固定循环数1387分解/2774rhs，无新solver，无stage墙钟占比或50ms成功声明。见CONTACT_SQUARE_ROOT_JOINT_SUPPORT_VALIDATION/EVIDENCE_INDEX。

本候选未跑完整2182/1088/15340、成本配对/连续窗口/新源/caltest；不能外推275模型、完整窗口或当前可达采用。原110ms假定减50ms仅60ms不足Tc100ms；旧另160ms理想窗/假定50ms后110ms及旧实际source193288.105586ms后0均不回填，不能用本静态筛选耗时扣旧窗当实际source。源init/update/长失效reacq/因果phase→旧P coeff4→cap/product/RHS→新P current6/future14/全部支持/连续包络/必要编码与实际输出50ms未验收。原约5m/30s/5mm/Tc100/39或42及NMPC门下真实发布交接/命令采用/plant接触反弹/连续驻留恢复、独立未见controller/失配非对齐/五场景公平全待验收。所有旧STOP/输入/失败/基准保持，算法失败非物理不可行。H0/source/adoptable/fullgoal=false；唯一当前入口NEXT，离线禁令不变。

## 14.143 固定分组共同dual lift：119/120及完整成本失败

2026-10-24，4416d51后先冻CONTACT_JOINT_DUAL_LIFT理论/BUILD，新增独立Batch，仅复用原newton/witness，不调用/修改旧Batch。current单独、future d0按sign各7个取公开tau中点；完整加权G一次QR给组内校正，原P/box/q/rho/profile/参考/时钟及原非负/fullnumeric/运行时gap门保持，无Gram/逆/选行/旧λ缓存/截负或逐q补求解。全字段长度帧CBOR独立类型/位型验证，不省失败/证书或输入literal。源/实际依赖/ELF/理论/输入先冻，源/ELF在实际调用前实际复制核SHA。

开发/空复制源前置22 GTest/17 Python、6解析例35义务29合格及故意跨面拒绝通过，phase/stale/nonfinite/乱序/期限/数值失败/高版本恢复/context/EOF/输出失败覆盖。测试同一行标签、读者相邻路径优先的首两失败保留，只修排版/导入，不调profile。唯一原6模型120，原input/L逐完整P核同一，0新评价LP且不入producer。42非零锚点、72转移和6零全部返回；119原证书/数值/运行时gap及固定L≤1e−7同尺度通过，max合格gap6.032879434729466e−10。

model268/key[0,5,0,166]/revision21/query1（future +d0/tau0.13）从query4/tau0.145转移，原物理行210权重−0.00020552715804606284，其余该向量非负，raw numeric通过，严格拒绝并整批invalid；无clip/重试/状态替换。native/资格driver/两读者均1，math/cost/screen=false、work_reduction=true，固定候选STOP。完整父outer39.507920ms>25ms，数学27.981162ms即其余免费仍超门；余11.526758ms不是纯IO。实际511锚点QR/1022 Newton rhs、12组QR/72校正rhs；与旧1387 QR及不同输出协议wall观察不构成正式公平配对。父时钟含open/spawn/parse/全部准备发现/转移/证书/见证/构造/编码/实际flush/close/fsync/exit，freeze/hash/独立资格另报。每case50ms过不等于完整源50ms。

raw699019B/SHA7ad02741ba7cd2bfe82bbaed21418d9f25b37d7d3463ef0c27f9f418a1ce5d5f，同raw两独立报告同SHA0e8e7b1a28f01e7dd8f6bed93d88e7e595b2368b13323c9b9181d9497c807a97。随后0新LP/map/QR只读精确诊断：正部残差gap2.0584929985035998e−4>1e−7，不能简单截负称成功；该锚点可行见证在失败q比固定L低1.27785e−8，不推一般共享面不可能。旧平方根raw同literal/P/q/版本/时钟已有全正紧证书gap2.9977623030914085e−10，重核通过但旧成本STOP不回填、不入runtime、不重跑native。因此本失败不是原问题无证书/物理不可行证明，条件数/数值根因亦未证。

24796B小夹具保留失败、锚点、同q旧正证书/固定L/成本。新增5只读真实投影后最终开发/隔离22 Python通过；合成先复现bool False/revision0漏拒，仅加强独立读者int门，同raw新报告逐字节同原SHA。复核另以原分组结构合成成功路径复现读者缺少native exit0/protected成功门，收紧后两树22 Python通过、同actual raw最终报告同SHA，无真实重跑。C++仍22通过；AGENTS另建三包colcon build/test/test-result全0，791测试/0错误/0失败/0跳过，无节点启动，共享源/NMPC/plant未改。见CONTACT_JOINT_DUAL_LIFT_VALIDATION/EVIDENCE_INDEX及completion；全部原件/旧失败/冻结基准保留。

本候选不继续完整battery/连续窗/新源/caltest，不用静态39.507920ms扣旧窗当实际source/当前可达采用。原110−假定50仅60ms不足Tc100，旧另160ms理想窗/假定50ms后110ms及旧实际source193288.105586ms后0不回填。完整phase→coeff4→cap/product/RHS→current/future源init/update/长失效reacq/所有必要支持/连续包络/实际输出50ms、真实发布交接/命令采用/当前可达、原约5m/30s/5mm/Tc100/39或42/NMPC下plant接触反弹/连续驻留恢复、未见controller/失配非对齐/五场景公平均未验收。H0/source/adoptable/fullgoal=false；唯一当前入口NEXT，层级联合证明尚无代码/验收，不能把旧owner发现免费化，所有离线禁令保持。

## 14.144 原物理叶层级并集包含：最终紧致，访问和条件成本失败

2026-10-24，6cac4ec后先冻CONTACT_CERTIFIED_UNION_ENVELOPE理论/BUILD，再实现独立test-only变换/两次Jacobi/固定中分/非负块残差界；只复用Problem/Interval/CBOR头，旧源/安全门/NMPC/plant未改。原275模型全物理P/单位盒、原q/常数精确和/版本/观测1009.65与reference1000保持，原revision0合法，旧原P乘子映射显式新增盒行仅补零。没有owner白名单/GT/负值截断/新LP/QR/源调用。

前置开发/空复制源20 GTest/18 Python通过；实际源/ELF/输入/旧证明先SHA冻结并复制。唯一原12组（全axis/sign，derivative0/branch0/control0）550义务回放：旧合格oracle首次访问才进入池，不免其原已付发现/原P与cap/reference精构造成本。Fraction独立精确T/R逆、原行盒外包、2922触及变换行对所有后代包含、全部非零λ/非对称盒残差/原严格叶点/完整无重叠frontier与严格支配通过，12最终同尺度紧致性全过。两复制源读者同raw报告逐字节同一，native/数学读者均exit0。

访问295/550，仅减少46.36%，超过冻结110上限；native到summary前931.325120ms，完整parent outer967.121723ms>450，资格driver exit1，reduction/cost/screen=false，固定表示STOP。outer含open/spawn/实际输入读取解析/全部变换盒树/λ池试算遍历/证明构造/编码/实际输出flush/close/fsync/exit，其余35.796603ms不是纯IO。旧oracle历史total_s合0.8291684214491397s只作已付记录；准备原始SHA/解析/550原点和λ预核/16,304,948B输入编码另19.925720296s，不能当新源免费输入或叠加成新实测。raw1,590,819B/SHA56c331089efc639badb4efc267ece571d4a9decb8157da59aed02071f7ec814b，input SHAce222d1becd997ce62c59b15c8bcfc347cb136e72193f32ec9713113fcdb9479。未调树/坐标/轮次/λ、补求解或追加本候选864组/窗口/完整源/caltest。

STOP后先冻只读诊断合同，重核550原点全P/box和非负支持证书。固定12首根中6单叶/6聚合分开处理；四聚合根对任意λ≥0的表达式下界均超过原组已认证U+1e−7：axis2负方向7.562259773943541e−6、axis4正4.4836776738763914e−5、axis5负2.1406591281915338e−5/正2.278619477597215e−5。这是该聚合丢失常数/约束关联的反例，不是原E下界或物理不可行证明，仅换乘子不能修复这四个根。原q与sign*q0只10/550字面同一，余原单位盒残差max4.718447854656915e−15保留；只读身份审计未实现新仿射表示。15264B真实fixture重核单叶model95及根松弛算术，外部原94叶完整组上界由绑定原输入/独立报告证明，不在小夹具中冒充自足证明。

首GTest同一行标签编译日志、诊断单叶根误当块源/日志及合成复现、全仓未加载ROS的ament查找失败均留存。仅修测试排版、诊断分支和规定构建环境；STOP后强化driver超时部分输出收据/当前22测试前置，原实际版本保留且无真实native重跑。最终开发/复制源隔离21 GTest/22 Python通过，覆盖原逆/盒/负中心/覆盖/严格叶见证、缺失重复/非有限/负λ/版本/stale/乱序/期限/失效后高generation恢复、关联反例、真实fixture及进程超时保留。另新三包colcon build/test/test-result全0、791测试/0错误/0失败/0跳过，14原VRX blob逐固定Git树核验复制，无新下载或节点启动。收尾另先合成复现高generation观测/调用时钟倒退漏拒，再仅加强synchronize前向门；原实际首次同步不受新拒绝门影响，原版本完整留存，无真实重跑。全部作业终态，理论/构建/结果/原源ELF与所有失败见CONTACT_UNION_ENCLOSURE_VALIDATION/EVIDENCE_INDEX。

没有新完整连续窗或延迟后可采用长度结论；原110−假定50=60ms<Tc100、旧另160ms理想窗与旧实际source193288.105586ms后0保持，不能用静态回放耗时扣旧窗作实际源。完整因果init/update/长失效重捕获/全部支持/连续包络/必要编码与实际输出50ms、真实发布交接/当前可达采用、原约5m/30s/5mm/Tc/39或42/NMPC门下实际命令plant接触反弹/连续驻留恢复、未见controller/失配非对齐/五场景公平仍待验收。H0/source/adoptable/fullgoal=false，算法失败非物理不可能；唯一当前入口NEXT的关联保留表示理论，旧输入/失败/冻结基准全保留，只离线，不push/reset/clean/删除证据，不SITL/在线/实机/Land/Disarm。

## 14.145 原叶内关联支持：固定数值权重共享发现法停止

2026-10-24，daa1533后先冻CONTACT_CORRELATED_UNION_SUPPORT/BUILD，新增test-only核。齐次常量1或原等式y=qᵀu+c严格保留，在每原叶内算λᵀb+c+原单位盒残差后才逐叶min/并集max，不分别max常数与行、不生成旧父节点松弛/坐标逆。原完整P/box、q/c精确和、版本含0、观测1009.65/reference1000、噪声/先验/频率和物理/控制门不变；任意负λ直接拒绝。旧源/共享安全门/NMPC/plant未改。

前置开发/空复制源20 GTest/17 Python通过；全部实际源/头/ELF/依赖/原输入与理论先冻/复制。唯一原275模型/12固定当前组550义务，原输入16,304,948B/SHAce222d1becd997ce62c59b15c8bcfc347cb136e72193f32ec9713113fcdb9479与上次相同。初始仅零λ和原倒数两行的单位λ，现场先首叶、后最大U未访问叶；不读GT/owner作种子。原已付oracle只访问才入池，0新LP/QR/source，不免真实发现/phase/cap/参考构造成本。完整访问/池非零原权重与每叶最终残差/界输出。

独立Fraction逐完整原P/box重算λ右端与残差，公开残差外包补偿、550严格原点/版本/覆盖、最终U−已访问L和U−完整固定L≤1e−7同尺度全部通过。native/两数学读者exit0，同raw报告同SHA2023130c65d424c9ce83474a1953d38cbe80fddcc677c07d4d047911f002f608。raw128039B/SHA5cf4201878300285159f0b413c3e485678ad5d4e8c7d3e9b4f575c0b52cc8e1d。

旧oracle访问227/550，仅减少58.73%，超过冻结110；数学核32.394363ms>25，含Frame完整P核验/复制及全部投影/候选试算/发现/下界/残差。native到summary前191.074960ms，parent完整outer216.286448ms≤450，含open/spawn/实际输入parse/全部计算/构造/必要编码实际输出flush/close/fsync/exit。native余158.680597ms及parent余25.211488ms不全称IO；与旧967.121723ms是不同表示/输出协议的一次观测，不作正式配对/WCET或源50ms结论。预核原550点/λ另6.624768915s，旧历史oracle发现total_s合0.8291684214491397s仅作预付记录，不叠加成新实测。资格driver exit1，math/complete/outer=true、reduction/kernel/screen=false，固定数值权重共享发现法STOP，不调池/初始行/顺序/精度/门，不追加完整5500、K6/三段、窗口/source/caltest或新评价L翻案。

STOP后先冻CONTACT_CORRELATED_SUPPORT_POOL_AUDIT，0新优化只读已发表最终池：219叶去掉全部自身来源λ后，余池最小精确原证书超过原组认证U+1e−7；这是该有限已观测池的限制，不证明任意新参数适配λ不可能或物理不可行。227访问涉及114个非零原行索引集合成员，精确行秩分别核，n7中有大量rank6，不能默认满秩basis或自由参数为0；重复行索引也不等于已获非负/严格原可行/可转移证书。4788B首group0/model0有限池夹具保存完整原P/box/q/c/池/精确界，去自身gap0.033203338921599136，绑定外部原组U报告。只支持下一另冻原行族参数/方向适配理论，runtime不能预装已见114行集合/owner或免旧发现成本。

实际前先合成复现同步后改变SSE舍入漏拒、读者只核精确残差未核公开残差外包补偿的缺漏，再修相应入口/读者，失败源/日志保留。最终开发/复制源隔离20 GTest/20 Python通过，新增有限池精确秩/合成/真实夹具；STOP后仅增加只读审计/测试和历史driver前置计数，无C++后置修改或真实重跑。收尾另先合成复现bool False被当作原叶source=0元数据类型漏拒，再加严格int门；20测试/新复制源隔离及同raw加强报告同原SHA通过，无数学/门或真实native重跑。AGENTS新三包build/test/test-result全0、791测试/0错误/0失败/0跳过，规定ROS/传感器/OSQP环境和14原VRX blob逐固定Git树离线核验保持，无节点启动。全部原件/失败/基准与终态证据见CONTACT_CORRELATED_UNION_SUPPORT_VALIDATION/EVIDENCE_INDEX。

未得到本候选完整连续窗改善、真实延迟后可采用长度或源50ms结论；原110−假定50=60ms<Tc100、旧另160ms理想窗及旧实际source193288.105586ms后0不回填，不能用静态216ms扣旧窗当实际源。完整因果phase→coeff4→cap/product/RHS→current/future/init/update/长失效重捕获/连续包络/必要编码实际输出50ms、真实发布交接/当前可达采用、原约5m/30s/5mm/Tc/39或42/NMPC下实际命令plant接触反弹/连续驻留恢复、独立未见controller/失配非对齐/五场景公平仍待验收。H0/source/adoptable/fullgoal=false，唯一当前任务入口NEXT；只离线，不push/reset/clean/删除证据，不SITL/Gazebo/在线/实机/Land/Disarm。


## 14.146 原行族方向适配：必要670筛选与逐位同一调用复用通过

2026-10-24，父提交3c4f881。代码前冻结CONTACT_ROW_CONE_SUPPORT/BUILD，再实现独立test-only模块。共享现场发现的原行ID，在每个当前原A上薄Householder QR重算λ；所有负值直接拒绝，不截负。rank6/n7保留正交残差，最终证书只依赖原P/单位盒的非负λ、精确常数和及向外完整残差，不依赖QR数值秩。未预装114已见行集合/owner，未更改噪声/频率/先验/原约5m/30s/5mm/Tc100/39或42/NMPC门。

**冻结原输入与有限必要门**

原275模型/12当前d0组550项，加原6模型20查询120项（含七个真实future端点），共132组670义务；相近q/c不去重。全部完整当前P/版本、原观测1009.65/reference1000保持，裸state_screen常数0与完整current常数分开。旧合格DS原λ/严格点只有访问后才能入池；0新LP/source/GT，真实新QR/试算/编码全部计时。旧发现与phase/cap/参考构造成本已付，不称完整runtime。

输入SHA `02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f`。必要门为全数学/覆盖/版本/非负/公开残差/严格点/运行时gap≤1e−9同尺度、原120独立固定L≤1e−7、访问≤134、数学≤25ms、完整parent外耗时≤450ms。固定L仅给独立读者。

**原参考实现与一次无损复用**

第一次输入准备遇原screen第七行footer，保存KeyError/原源/日志，尚未调用native；合成复现并严格识别六case+原计数footer后再准备。唯一参考native全数学通过、97次访问/103族/7150分解，通过减少门；数学37.869832ms>25ms，完整outer265.636592ms≤450ms，因此参考实现成本FAIL停止。原raw402928B/SHA `d11b2ba4d89aabaf79cf1799950bcb38edbd9dcb8f599be71738188858a5df8c`、源/ELF及失败保持只读，旧真实670没有重跑。

随后先冻结CONTACT_ROW_CONE_EXACT_REUSE/BUILD，零新native只读原轨迹：119784试算只有13632个不同(group,leaf,family)，1556点内积只有479个不同输入。先以旧实现复现重复计算回归失败；新实现仅对不可变(P,q,c)复用已处理族/点前缀，保留数值赢家、原严格平手顺序及原浮点运算顺序。没有参数/种子/排序/精度/QR配置搜索。

唯一新实现同输入回放全部必要门通过：97次访问、7150分解不变，13632实际试算+106152复用，479实际点内积+1077复用；数学15.546025ms≤25ms，完整outer215.777056ms≤450ms。raw411862B/SHA `4b111ed41c6cd8f3a31be608b572e7d02ace26eb02313030f8436c82ce46c52d`。独立identity只排除预先声明计时/工作计数，133记录全部数学类型/浮点位/族/发现次序/非负权重/残差/U/L/点来源与原参考完全相同。不是近似相等，也不把两个一次测量当公平性能统计或WCET。

两份隔离源Fraction读者逐完整原P/box核全部原严格点、公开残差外包补偿、完整成员、运行时全局gap及原120固定L，报告SHA相同：`1d1acd8a18d1cf916555d8a4b850414e02dade5a8734e5316ae943160ff69ed7`。最终所选证书含206个n7/rank6，不默认满秩。完整parent时钟含输入open/spawn/实际parse、Frame复制验证、所有QR/试算/发现/下界/构造/必要编码、实际输出flush/close/fsync/exit；其余耗时不全称IO，冻结/哈希与独立读者另报，准备原输入20.398095140s不隐去。

**回归与结论边界**

最终开发/空复制源隔离21 GTest/20 Python通过：rank6残差、参数与方向适配、负/失败oracle、stale/nonfinite、乱序/版本/期限、舍入变化、失败后高generation恢复、点不跨版本、逐次调用复用与平手来源、损坏/缺失证书、进程超时保留部分输出及原参考合成逐位同一。小型reference_synthetic.cbor.xz及合同保存旧实现合成结果；原670失败和冻结baseline/输入/外置证据全部保留。一次测试启动遗漏ROW_CONE_PROBE环境的两个setUpClass错误留存，按已声明环境重验20项通过，没有借此新跑真实输入。

AGENTS规定另建全仓三包colcon build/test/test-result均exit0，791测试/0错误/0失败/0跳过；14原VRX blob逐固定Git树核验离线复制。没有改共享源/旧安全门/NMPC/plant，也未启动节点。

本结果只通过必要670筛选，允许另冻原5500、真实现场发现及完整连续包络/窗口开发协议。未支付新源phase/cap/product/RHS、真实LP与严格点生成、初始化/更新/长失效重捕获和全部必要输出成本。未获得新完整200cell窗口或实际可采用长度，更未证明真实当前可达。原110−假定50=60ms<Tc100、旧另160ms理想窗及旧实际source193 288.105586ms后0保持；不以215.777056ms静态筛选扣旧窗当source。完整因果源50ms、真实发布/交接/命令采用、原plant接触反弹/连续Tc驻留恢复、未见controller/失配非对齐/五场景公平和完整目标仍未完成。所有旧STOP保持，算法失败不是物理不可行证明。H0/source/adoptable/fullgoal=false，唯一当前入口NEXT；只离线，不push/reset/clean/删除证据，不SITL/在线/实机/Land/Disarm。

证据与完整命令见CONTACT_ROW_CONE_SUPPORT_VALIDATION/EVIDENCE_INDEX，唯一下一入口NEXT。


## 14.147 原行族真实现场发现：负raw与完整成本停止

2026-10-24，父ec3d5f8。已付oracle原670筛选通过不等于真实发现合格；先冻结CONTACT_ROW_CONE_LIVE_DISCOVERY/BUILD，再增加opt-in test-only LiveBackend。共享RowCone kernel/QR/score/certify原文件逐字节不变，复用原Transaction与WitnessBank，不更改旧源/共享安全门/NMPC/plant。真实回调懒建完整当前P的原LPsolve5.5.2.5固定profile，必要时实际phase产生严格点，POINT/精确MIX用全原P/box认证，不用旧点/λ/已见行族名单或GT。

**原输入、门与唯一实际结果**

原275模型/132组/670的P/q/c/版本/参考/观测1009.65原值及顺序保持，仅移除所有预计算oracle/点/dual字段。新输入14692705B/SHA `b19565b78de94e5d467e732bc09469a4593b8ab36a5dfc188fdc411f40e9404f`，独立读者逐类型/数值表示核其与原02df…49921f的公开剥离变换相同；原点/原120固定L仅用于评价。裸state_screen常数0不当完整误差。输入派生准备1018.51856ms另记，不作为新因果源构造成本或免费初始化资格。

冻结必要门仍全275/132/670数学、运行时gap≤1e−9同尺度、独立固定L≤1e−7、真实访问≤134、数学≤25ms；真实发现的完整parent外耗时门为50ms，没有沿用已付oracle筛选450ms。CPU1s/父120s只是防挂，不改变50ms资格。全部raw及慢样本保留。

唯一实际调用在第12组（group11，axis5/current d0正向）model186/revision34停止：原status0、7迭代、预算/期限/callback未触发，原library/canonical物理行348权重 `−2.434551566989025e−11`。raw原点完整numeric门通过，但原严格非负门拒绝，Transaction reason=RAW_WEIGHTS_OR_POINT，LiveBackend/Frame失效；没有截负、重新求解或替换原状态。原raw在判断前即刻输出，末条是invalid discovery，没有native summary；native/driver/完整数学reader均exit1，完整math/coverage/cost/source/adoptable/fullgoal均false。

实际raw1220783B/SHA `8f3be209857420bc6c9a32cf94474b51f7bd8d2aa07715a47ecec9b2d759c268`；完整parent outer316.586960ms>50ms。包含input open/spawn/实际14.7MB parse、完整模型复制验证、所有懒建/实际支持及phase/严格点/QR/下界、raw与group构造/必要编码、实际输出flush/close/fsync/exit。不是完整因果source或控制链计时，也不把其余耗时全叫IO。

**同raw独立前缀、反例与成本核对**

完成前11组461项；全部80条已接纳真实发现（包括尚未完成第12组中的成功记录）由Fraction逐原P/box/实际raw/公开残差/POINT或精确MIX重核通过。完整前缀的全部选中证书/覆盖/严格点/运行时gap及原固定点紧致性通过。前缀adapter仅为原数学reader构造明确标识的前缀形状summary，不是native输出，不补成670完成帧，不改变原失败状态或时限。

81次support发现尝试、62次真实phase、合计143次真实native LP，涉及63个原模型。已完成组数学计时合127.426961ms，尚不含Frame复制及最后未完成组，已超过25ms；已保存support事务total_s合43.073034ms，phase事务合53.759986ms。事务时钟包含其懒建/求解/读取/原数值与Interval认证，不单称solver核；这些时间已包含在组与parent计时，不能再相加。phase合计已超50ms，故只加快JSON/编码或删重复试算不能使本固定配置过门。这是本次已执行配置的必要成本失败，非一般源下界、WCET或对真实因果源可证明共享phase见证方案的不可能证明。

失败同一原P/q/c已有旧DS非负支持证书与严格原点，Fraction全行重核gap `5.963462014467185e−17`。这证明此失败不是该原LP缺少紧证书或原P空的证据，数值条件数等更深根因未证明；不推实际物理着陆已可行。16052B小夹具保留完整原P/box/失败raw及旧正证书/原点/版本/成本，SHA `6db49ae0fc268168d719c60ce1931651ea7c5defd183403d104e3968fdfae30e`。

同raw两份隔离Fraction前缀/失败/成本报告同SHA `f1107c05c349958fcc79f329f51f6d07d86dff634a9066eb5af323311a2f0711`；0新LP/QR/native，只读原记录。没有运行5500、连续窗口、新源或cal/test翻案。固定真实LPsolve逐发现/必要phase配置STOP；已验收的行族原数学与已付oracle必要门不回填成FAIL或真实源成功。原reference/全部旧STOP/输入/失败/冻结基准均保留。

**回归与边界**

实际前开发/空复制源隔离28 GTest（原21+live7）、原20 Python+live14全部通过；覆盖真实支持/phase/零目标不伪非空、严格MIX、负/nonfinite/状态/超时拒绝、真实LP计数、原时钟/版本/乱序/失败后新Frame恢复、损坏原点/映射/输出和原进程超时部分输出。STOP后只新增只读审计/小夹具/4回归并锁死实际runner入口，最终两树原20+live18 Python通过；C++/核心及外置原语逐字节保持原隔离编译版。初次合成把数值最优点误要求逐bit等于0.5、合成数据缺oracle_source、插入零组后错组测试变成无修改的三份失败日志保留，仅修测试输入或断言，没有放宽实际门。依赖草案在算法代码前按原实际CMake/BUILD更正为匹配提取头及动态库，草案/修订SHA均保留。

AGENTS规定在同一已隔离生产树重新colcon build/test/test-result，三包均exit0、791测试/0错误/0失败/0跳过；命令与规定ROS/传感器/OSQP环境新日志保留，14原VRX blob固定Git树来源沿上一同树收据核。未启动节点或仿真，standalone live默认OFF，不新增生产依赖。

下一只从NEXT进入当前P版本/严格见证生命周期与联合发现理论；不能重启本backend/profile、改seed/精度/门或靠旧见证免费化phase/cap/product/RHS。还未得到本候选完整连续窗改善、真实延迟后可采用长度或当前可达性。原110−假定50=60ms<Tc100、旧另160ms理想窗及旧source193288.105586ms后0保持，不能用静态回放时间扣旧窗。完整因果init/update/长失效重捕获/全部支持/连续包络/必要编码实际输出50ms、真实发布交接/采用、原约5m/30s/5mm/Tc100/39或42/NMPC门下实际命令plant接触反弹/连续驻留恢复、未见controller/失配非对齐/五场景公平和完整goal仍待验收。H0/source/adoptable/fullgoal=false；仅离线，不push/reset/clean/删除证据，不SITL/Gazebo/在线/实机/Land/Disarm。

完整命令与证据CONTACT_ROW_CONE_LIVE_DISCOVERY_VALIDATION/EVIDENCE_INDEX；当前唯一任务入口NEXT。


## 14.148 原因果P版本与phase见证生命周期：旧点不能跨收紧版免验

2026-10-24，1c0a555后先冻CONTACT_CAUSAL_WITNESS_LIFECYCLE_AUDIT/BUILD，再只读原2182模型快照/1088 phase/15340方向及194帧capture。原P/单位盒及原物理行来源保持，逐矩阵binary64 SHA、source literal、完整key/坐标/版本与275 state193核同；物理构造正确性继承旧独立报告，本轮未新运行构造器/LP/QR/source/GT。

全部1088原已发布phase valid/status0、无原失败/重试，去掉最后slack后逐完整原P严格可行。3820次同key自己/后继P检查，Fraction与独立二进制有理整数内积的首违反行/精确残差/计数逐项相同。base→refined544中48通过；refined→precontract100全部272通过，但→state100仅230/275；→precontract193及state193均仅4，base→state193为0。因此193仅4/275叶还有任一初始化phase点合格，不能缓存初始化非空见证免掉当前P证明，不是当前P无严格新点/物理不可行证明。

18784B完整原反例：key[0,2,0,98]的refined201点在precontract425可行，同A state100/1409 RHS收紧后行210正残差519666264293149/288230376151711744；key[0,0,0,0]的refined1点在state100/1360可行，state193/1635仍revision0但追加观测行344正残差163988385082239341974572295509/324518553658426726783156020576256。原归一化行残差不统一冒称m/mm。夹具SHA9622f1de…71af12，主报告9854d207…62e2d，两隔离整数报告同SHAab8d21b5…594bca，完整SHA在VALIDATION。

原因果capture100/193没有独立phase_event，初始化phase在bootstrap_node内；上一独立后端62次phase不能当一般源每周期的既定重复成本。原bootstrap phase total_s合410.324288ms包含在旧初始化/frame时钟，不再次相加。capture100 initialize2.367939864s/through-flush2.520285655s，193 through-flush0.673840214s；该7c5186…b971 raw额外含193证明，与旧original source cead1a…ec9a的363.566341ms只共享物理记录，计算时间不同，最新journal288.105586ms亦不回填。capture记录25.5/11.2MB未压缩字节不是新源最低编码或IO时长。审计wall37.099770s仅评价成本，不能当runtime改善。

开发/空复制源初16合成及最终20 Python通过，覆盖精确边界/次正规数/box、RHS/追加/坐标/代际/乱序/非有限、原点资格/矩阵signed zero及两个真实反例。AGENTS同已隔离生产树三包build/test/test-result全0，791测试/0错误/0失败/0跳过，规定环境与新日志保留。没有共享源/安全门/NMPC/plant/C++修改或节点启动；原输入/失败/基准/外置证据保留。

事实与证据见CONTACT_CAUSAL_WITNESS_LIFECYCLE_AUDIT_VALIDATION/EVIDENCE_INDEX，下一仅NEXT的当前P联合严格点/支持理论。审计只覆盖已见100/193快照，未证明中间所有版本/重捕获，更未获得新支持/连续窗/50ms源/真实可采用或可达资格。原110−假定50=60ms<Tc100、旧另160ms理想窗及旧实际源延迟后0保持；原约5m/30s/5mm/Tc/39或42/NMPC门下真实观测命令plant接触反弹/连续驻留恢复、未见controller/失配非对齐/五场景公平仍待验收。H0/source/adoptable/fullgoal=false，所有旧STOP保持，只离线，不push/reset/clean/删除证据，不SITL/在线/实机/Land/Disarm。


## 14.149 因果数值提案/当前P均值：数学正确但覆盖与成本门失败

因果缓存提案固定均值规则已STOP：原193仅188/275严格点（门248），全量认证15.145288ms（门10ms）；独立Fraction/整数确认55真实当前行越界、2区间保守拒绝、30缓存缺失/数值不合格，三类完整小反例保留。新默认空只读接口下，两次原194帧37112条非计时记录同原，旧完整792880行/73988支持证书核验通过；开发/隔离116 GTest、新17及旧25+6 Python、全仓791测试通过。源50ms/新窗口/实际命令接触闭环仍未验收。

本次理论/BUILD先冻，query_slot新增只读numeric_point、Axis新增默认空同步callback；不改变原支持求解顺序或默认结果。harmonic原四系数缓存提案/affine原两d0提案固定逐项binary64均值，原请求接受且source numeric1e−9后逐完整当前P/单位盒Interval严格认证；55真实越界不可通过截残差或换点修复。第100帧旁报255/275、9.451815ms。固定193两门FAIL后锁runner，不调权/顺序/新池/phase替换或推广5500/全源/caltest，非物理不可行证明；188有效点仅局部原语。

原194默认/hook各一次，均6bootstrap/94ready，所有初始化及慢帧保留，parent10.971260819/11.591176285s、均79/194超50ms。100/193 through-flush默认2372.769125/605.743755ms、hook2469.718273/716.473310ms；子核不替代完整源/控制链时钟。同原参考全部200cell完全同一，193仍[0,110ms]，假定50后60ms<Tc100，两次实际源后均0，未测额外交接/采用。没有新窗口改善或实际可达/可采用资格。

旧数学协议首次指向已改src的历史哈希冲突留证，八个旧文件在冻结reader中逐SHA找到原字节，仅重绑路径并另绑当前编译源/依赖；未改旧数学门。完整旧读者另核1950 consumed dense/7200连续导数区间/194帧，0raw invalid。两实际stdout与原37112记录的非计时身份独立通过，沿原冻结mask，不屏蔽物理时间或H。

proposals SHA cf68aa7ae07cb2c367f17a8bb1e25849a1f044d9256709b6ab0fb946ff95e459，三类完整原P小夹具57448B/SHA842a944885933b83977ea9e4ba12cec60add19a5e2fbe58ea5f42b6ba58d1533。运行时原源码/依赖/ELF/所有输入及失败保留，实际后仅加只读检查器/夹具并锁runner；完整证据与命令CONTACT_JOINT_PROPOSAL_WITNESS_VALIDATION/EVIDENCE_INDEX/BUILD。首次getter缺失、运行库加载、两项错误测试期望及旧路径失败均留原日志，无真实重跑翻案。

下一唯一NEXT：先冻上界发现与按需严格下界分离的联合合同，全部当前P/非负/残差/紧致性与真实调用成本不免。原约5m/30s/5mm/Tc100/39或42/NMPC门下观测→四态/owner/NMPC→实际命令plant接触反弹/连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline尚未完成。H0/source/adoptable/fullgoal=false；全部旧STOP和离线禁令保持。


## 14.150 上界行族发现与按需严格下界分离：完整670数学通过，冷成本停止

按需严格下界完整必要筛选通过数学：原275模型/132组/670义务，128次上界、30次下界、11次phase（共44次native），全局最大gap1.417148e−13；两独立算术一致。冷数学74.616491ms>25ms，parent266.008645ms≤450ms，固定冷配置成本FAIL/STOP，不能称源50ms或窗口改善。开发/隔离85 GTest、新23及旧20+18 Python、全仓791测试通过；10344B完整首组/全局成本小夹具保留。

56cf2ef后先冻新理论/BUILD。Frame.solve新增默认空lower callback保持原路径、显式模式才不强制每次upper带点；只有最高上界已发现后确有global gap才请求一次严格点，无点/错版/超期/原失败绝不tight，当前P点不跨代际。旧合成逐数学输出/计数身份保持。新Backend只用原query_slot/HPIPM固定配置、原失败门与WitnessBank/MIX，无LPsolve实测/新profile/重试或旧付费点/λ/owner进producer。

唯一实际670完整exit0，输入原P/q/c/时钟同原b19565b7…9404f，33实际支持backend+11phase=44native；上下界全行非负残差/严格点/当前版本及原固定1e−7评价独立通过。raw1163209B/SHA80983537…66816f，三份Fraction报告同SHAed393091…cb1ae，两份整数报告同SHA82d11367…b0348a。不能用与旧另一backend不同/不完整运行的phase计数差称公平加速。

upper inclusive37.998955ms（含query_slot34.719837及native18.219933），lower inclusive10.318508（含phase6.446215）；math剩26.299028含Frame准备4.685901、QR/刷新/回调编码等，子项不重复相加。parent在math外191.392154ms含快照输入/解析/编码/等待等，不能拆成未测单叶构造或冒充原因果源成本。所有冷构造/慢事务保留，数学74.616491ms超原冻结25ms，固定冷配置STOP并锁runner，不换profile/精度/次数/组顺序或扩5500/窗口/新源/caltest。分离公式是数学原语，失败非物理不可行。

8 CTest/85 GTest两树（新14、原行族21/现场7/槽15/重优化14/缓存7/native7），新初16/最终23 Python、旧20+18及全仓791通过，无节点。实际后仅增加只读成本/真实小夹具、锁runner及修读者signed-zero/bool phase status漏拒；两漏拒先合成复现，原C++和数学公式没改，v2同raw报告逐字节不变。缺API、GTest作用域链接/缺ELF及读者漏洞复现原日志均保留。完整首组/132组成本夹具10344B/SHA7c714c34…413c73不是单例计时复现。

下一唯一NEXT：原生因果事务复用/增量P/必要证明输出的整体合同，保留init/update/重捕获/所有支持/包络/实际输出与源/控制链真实时钟。原193110ms理想、假定50后60ms不足及另冻160ms数学窗/旧实际源后0保持；本次未获得新窗或实际可达采用资格。原约5m/30s/5mm/Tc100/39或42/NMPC门下观测→四态/owner/NMPC→实际命令plant接触反弹/连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍待验收。H0/source/adoptable/fullgoal=false，所有旧STOP/离线禁令保持；完整证据CONTACT_DEMAND_WITNESS_SUPPORT_VALIDATION/EVIDENCE_INDEX。


## 14.151 原初始化可续：125单元/完整原数学与真实20Hz周期通过，当前源仍未追平

原快照可续初始化已验收：默认194帧37112非计时记录同原，完整792880行/73988支持证书核验通过；paced194在第156帧完成544节点/275叶/1088 phase/831步，观测→完整接收最大39.718560ms、0超50ms。完成快照已旧2802.595108ms，193每轴仍有78条待追平，故当前预测源/窗口采用资格仍false。两树125 GTest、新26及旧25/6/17 Python、全仓791通过。

5b1d61b后先冻理论/BUILD。native::Builder拥有原DFS/快照状态，step至多一个原完整节点或最终名义；solve_axis仍同步wrapper。Axis默认同步，显式defer/initialize_step将原逐叶初始化contract也分步，未完成result/append/有效predict拒绝、错误锁存；回调捕获this，故Axis地址固定、不可copy/move（现有调用均stack/unique_ptr）。原完整P/box/噪声/频率/先验/节点顺序/原求解与失败门不改。

默认194一次exit0/6bootstrap/94ready，完整物理字面同原；旧数学另核1950 dense/7200导数区间/194帧、0raw invalid。十个历史路径仅映射完全同旧预期SHA冻结字节，另绑当前编译源/依赖，数学与旧SHA门不改。唯一paced194一次exit0，按CLOCK_MONOTONIC 20Hz发送原观测，输入编码/实际IPC、全部模型步骤/prime/contract/旧事件编码输出/flush及父frame写入/JSON解码都保留计时，初始化/慢样本不删。所有1372初始化事件与同100快照原流逐字面一致，计算时间仅原固定mask可异，物理时间/H/版本/行不屏蔽。

观测→完整接收max39.718560ms、发送开始→完整接收max39.661981ms，194周期均0miss；soft35ms只限制新step开启、不抢占LP，最大step5.780658ms，active初始化2046.962587ms。完整paced parent9701.862889ms包含约9.65s实际等待、原始输出/input fsync及退出，不与子项相加；默认parent9977.108622ms是不同非paced回归条件，不作公平加速。该单次开发实测不是WCET/未见或全源资格。

第156帧完成的是100快照，接收138点而模型93点、年龄2802.595108ms；193接收171点/模型93点，全部新观测在原始IPC和历史中保留但每轴78条未进入模型。帧明确SNAPSHOT_INITIALIZED_NOT_CAUGHT_UP，H0/adoptable=false/source_gate=false；旧初始化点不能当当前P严格点，当前RHS/cap/所有支持/连续包络及必要输出联合50ms源尚未实现。924B真实完成时刻陈旧快照夹具SHA d0503f7d…d4dbc防止仅按初始化及时误授采用。

13 CTest/125 GTest两树（新增9、旧链116），新初12/22/最终26 Python、旧source25/journal6/提案17两树及全仓791通过，无节点。保留缺API、EXPECT_THROW标签、NaN按发布null比较、隐式move、CMakeCache预检和helper导入/门拒绝的日志；准备失败均0源执行，真正默认与paced各一次，真实数据不重跑翻案。共享C++在两次真实运行后未改，后置只读回归/夹具及锁collector。完整证据CONTACT_RESUMABLE_INITIALIZATION_VALIDATION/EVIDENCE_INDEX。

paced raw22920387B/SHA ff6b118772e21dabee442328163e853f34ee30dbf34e6c90346a06d08f588ad9，实际IPC4a9f0731…37a8，两复制源完整报告同SHA29e2a0fa…627476。下一唯一NEXT：批量因果追平/当前P版本与原生事务复用，保持全部物理行/观测及严格见证再认证，联同cap/RHS/支持/包络/必要输出计时，再真实发布交接采用/当前可达和Tc100窗。原193110−假定50=60ms不足、另160ms数学窗及旧实际源后0保持；原约5m/30s/5mm/Tc100/39或42/NMPC合同下观测→四态/owner/NMPC→实际命令plant接触反弹/连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍待验收。H0/source/adoptable/fullgoal=false，全部旧STOP和离线禁令保持。


## 14.152 批量积压观测：完整数学等价，固定串行成本及窗口停止

原100快照后78条积压观测的唯一真实配对已完成，275模型/42900新增物理行不省略；逐点与批量822组上下文/全部事件/六轴预测/200cell逐值同一。aggregate bulk append43.351659ms>25ms，原逐点149.054635ms；同一理想窗口均仅[0,95ms]<Tc100ms，假定50后45ms不足。固定串行配置FAIL/STOP，不推广、不改批量数/顺序/精度/预算重跑；没有新源50ms或可采用/可达窗资格。

6fbaa60后先冻理论/BUILD，Axis只新增append_many，原append逐字节保持。复用既有Support/Session多行append、稳定box与真实warm状态，先整批校验时序/有限值/正误差/30s/2048行预算，空批不刷新；内部异常锁存整轴无效。全部新增行仍须检查，旧点不自动获得当前P严格资格，原求解/失败门及物理先验不改。

每轴真实独立构造两份原93样本快照并做current100，然后分别逐点/批量追加全部78样本，最终1009.65当前预测及包络。两条路径均不在积压样本之间contract，所以其P不能冒充原逐帧收缩的193 P。bulk真实275叶级append，原相同275叶×78=21450；原194输入、275原state100和1372初始化事件严格绑定。数学读者两树报告完全同一：784432物理行检查/19728支持证书/2374 dense消费/7200导数区间/2完整连续快照，0 raw invalid；cap/RHS/派生产品/稳定box、非负λ与Fraction全残差及原80位余项均核验。

完整parent8941.777443ms含两份真实初始化及current100（2609.157840/2688.117753ms）、追加、最终全部支持及全P诊断输出（1728.123600/1685.506871ms）、连续包络（3.756478/3.810919ms）、读入/编码输出/压缩fsync/退出；初始化和慢事务全部保留，子项不重复相加。本次不是实时发布/交接/命令采用流程，也不是独占CPU/WCET或统计加速证明，不能把诊断全P成本当未来最小必要输出源的固有成本。原110ms、假定50后60ms不足、另160ms数学窗及不同旧源后0均保留，没有以新P改写旧失败或宣称物理不可能。

两树14 CTest/133 GTest、新最终20 Python、旧persistent25/resumable26/proposal17/journal6及额外source_cost22通过，全仓三包791/0错误/0失败/0跳过，无节点。788B真实全局成本/12轴/95ms窗口反例SHA d962b95c…79cf60随源码保留，actual raw SHA8e62361e…58fae。缺API、运行库/旧测试路径、稀疏pool不等于全矩阵行数、3仿射/272谐波上下文计数和旧读者导入作用域等失败均留证；后置只读修正未改物理公式或真实producer，三个读者版本及执行后613编译源/头不变、原append字节身份保留。runner已锁，所有实际进程/读者已终态，无旧worker待poll。

下一唯一NEXT：逐叶可续追平、原当前P/cap/RHS版本及持久支持事务与必要证明输出的联合源协议，保留初始化/更新/重捕获/全部支持/包络/输出真实50ms，随后源/控制链时钟分列、原状态可达且采用后Tc100窗。原约5m/30s/5mm/Tc100/39或42/NMPC/接触合同下完整观测→四态/owner/NMPC→实际命令plant接触反弹/连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍待验收。H0/source/adoptable/fullgoal=false，全部旧STOP/离线禁令保持，证据CONTACT_BATCH_OBSERVATION_VALIDATION/EVIDENCE_INDEX。


## 14.153 真实持久原状态的新方向事务：完整670数学通过，整体93.93ms停止

原193新方向已接到真实观测形成的持久求解对象，完整275模型/132组/670义务数学通过，最大global gap1.4657892954961227e−13；121 upper/29 lower、仅1 native支持+12 phase。新方向整体93.932246ms>25ms，固定串行配置STOP；没有新完整连续窗/源50ms或实际可采用可达资格。

27ba4d3后先冻理论/BUILD。Axis新增support_current，初始化/当前预测完成、样本/RHS版本/observed/完整稳定box P字节一致且声明时钟50ms内才实际使用原槽0；append后须重新预测，stale/nonfinite/错版/错误FP拒绝，原backend失败锁存，raw/signed dual/原物理行和box位置保留。原append/append_many字节保持，默认predict数学不变。Backend默认冷路径单元通过；显式existing callback才省掉冷Support，数值提案仍须当前WitnessBank严格复验，不免费借旧点/λ/owner。

唯一新联合实际exit0，原194观测实际初始化原100森林并逐帧原append/contract/current到193；不以批量跳过中间cap/RHS，不独立重跑旧固定默认194。随后同进程执行670必要新查询。生产者仅拿方向/ID/版本/常数/cohort，无档案P/付费点/λ/固定L初值。独立36,722原事件/194帧/275完整当前P及坐标版本逐值同原，Fraction全部非负残差与严格点、29 lower/12 phase整数另核通过；两个最终完整报告同SHA4f24a7c1…3ebcf0。

新math含Backend/Frame准备、全部回调/严格点/组外编码实际输出93.932246ms，kernel86.816411ms；upper5.691154（含query_slot4.501468）、lower10.208181（含phase6.628448），单native支持0.472542ms；kernel剩70.917076及stage在kernel外7.115835，包含QR/刷新/认证/回调输出等，不能全归因于QR或IO。8428薄QR/15777试算/470原候选pivot保留。native次数减少不等于完整成本通过，不做一次测量的统计加速或WCET结论。

完整parent13095.989017ms含付费原前缀12969.736387ms、全部新事务、压缩fsync/退出。原初始化100主动through_flush2698.922383ms、193为1030.201690ms，194帧79次主动处理>50ms全部保留；该前缀不是20Hz真实交付，through_flush不代替观测→完整父接收或命令采用clock。原200cell与原帧逐值同一，没有新5500/完整联合未来窗。原110、假定50后60<Tc100、另160ms数学窗和不同旧源后0均保持；不拿93.93ms子核扣旧窗，缺实际时钟不填0。

原严格CBOR首次拒绝12个NaN，均为原仿射零q/d2=0/无backend的fallback.max_violation未使用诊断，原JSON映null。实际字节保留，后置本地bounded只读扩展仅该精确路径/类型/零方向按旧JSON语义核数学；Inf/其它记录/physical/q/估计/界非有限全部拒绝。旧严格wire门继续FAIL，不由数学通过授wire/source资格。新6异常与真实字节回归通过。

两树18 CTest/179 GTest、新最终20 Python及旧persistent25/batch20/demand23/resumable26/proposal17/journal6均通过；全仓三包791/0错误/0失败/0跳过，无节点。真实9816B首组完整P/证书/严格点、全局成本及诊断字节夹具SHA16d9c311…dadd78；raw24059588B/SHAaef2c691…ba0b80。重复target/缺API/根imported target与严格wire失败日志完整保留，producer只一次；执行后656个C++源/头未改，后置仅只读检查/小fixture、锁runner和文档。全部实际/读者已退出，无旧worker待poll。

下一唯一NEXT：模型所有权隔离、FP/回调/证明传输语义及原cap/RHS/持久支持前沿/必要输出的完整预算事务，先核真正剩余成本与数据流，再实现可续或隔离执行及真实50ms发布。固定串行冷/批量/持久必要试验全部STOP，不换槽/精度/顺序/预算救门或盲接5500/caltest。原约5m/30s/5mm/Tc100/39或42/NMPC/接触合同下完整观测→四态/owner/NMPC→实际命令plant接触反弹/连续驻留恢复、长失效重捕获及五场景/独立未见controller/失配非对齐/公平baseline仍待验收。H0/source/adoptable/fullgoal=false，证据CONTACT_PERSISTENT_DIRECTION_QUERY_VALIDATION/EVIDENCE_INDEX，全部旧失败/物理合同/GT边界/离线禁令保持。


## 14.154 模型所有权隔离：原约束保持，十二进程实际交付仍失败

925f5da后先冻理论/BUILD/序号分区/代际与时钟合同，Axis仅新增显式Ownership和局部封装，默认完整轴不变，原append/append_many保持。每个owner独立完整Builder、独立原生线程/FP/槽/回调，按完整叶遍历序号均分；局部complete=false，须同轴/时刻/样本/代际/全覆盖才能按p/v/a min/max及J max重建原Taylor参考。空分区不代表全类为空，排空仍须原严格非负证书；错版/缺失重复/非有限/FP/失败拒绝。

唯一实际原已见251按20Hz发送，十二worker+合并器原生线程均1，全部exit0，零异常/零丢帧。各owner全部初始化、历史排队、200..246长失效及247..250 yaw新代重捕获保留；247/248/249不足四个观测不形成完成局部源。193当前P的275份binary64全矩阵散列/spec/171样本/版本及六次支持逐一同原；37541事件的重复全部Builder与所属叶cap/RHS/支持/100证明逐字面同原。两复制源只读报告同SHAad0d18edcf42083f2ecb22dc38c409c2fc32748f32beb008f67b412f83fbd1cb。

实际193 scheduled+49ms工作截止前仅x/y/yaw三份到齐，三个仿射父完整解码1.116419–1.400401ms，九个谐波50.174402–135.081387ms全部超50ms。193当前结果过期，未请求670/未运行原200cell；前沿25ms无本次测量，不能填0/继承旧耗时或称新数学失败。固定十二owner已STOP，runner锁定，未调owner数/槽/顺序/精度/预算救门，未扩5500/caltest。全parent12734.039679ms含启动18.911253ms、所有初始化/观测等待/更新/尾部输出压缩fsync退出；251个H0发布17次超50ms全部保留，heartbeat不授源或控制资格。

193谐波worker接收→computed43.754957–120.185286ms，其中predict inclusive41.285273–117.710409ms，computed→父整行4.734017–21.617355ms；各极值不能相加。只读字节审计248个cap+248个RHS共5300422B，row_pool2159443B/supports1672463B/row_caps888593B。原predict包含数学/记录构造/编码/阻塞，不将字节量当CPU占比或将差额全称IO/QR。未额外运行性能/source实验。

两树19 CTest/191 GTest、新最终16 Python、旧方向20/batch20/demand23/resumable26/proposal17/persistent25/journal6及三包791全通过。实际后883个保护文件未变，后置仅只读审计/22756B实际失败夹具、入口STOP和文档；夹具SHA4d31b74b0a9f499d0a1b428df27e74beeb210df83bfc1662acb76081346ab4f3。准备/异常类型修复日志与全部失败保留。源盘不足，实际36443780B无损原流及完整时钟保留外置retained_evidence，经RUN/actual索引，不属于可清理编译缓存；源码/ELF/构建元数据留RUN/frozen_execution。全部实际/读者终态。

本次未产生可采用预测、命令、新连续窗或plant接触/驻留结果；source/adoptable/fullgoal=false。原110−假定50=60<Tc100、另160数学窗和不同旧源后0保持，不能据缺失本次输出填成功长度。全部原约5m/30s/5mm/Tc100/39或42/NMPC/物理接触/GT合同、旧STOP、输入/冻结基准与证据保留，仅离线。唯一任务入口NEXT，完整证据CONTACT_OWNED_SOURCE_VALIDATION/EVIDENCE_INDEX。


## 14.155 分区CPJ/RLE：逐位全流通过，实际完整交付仍失败

91eed4f后先冻理论/BUILD、无状态cap RLE、3MiB门和一次新表示251协议。复用CPJCB001，控制包tag1/证明审计tag0，仅压缩有限非负row_caps的相同类型/位连续run；-0/+0不合并，不改任何模型/LP/profile/噪声/物理行。控制非有限拒绝，原证明未使用诊断保持JSON null语义而不授物理资格；失败先留原记录审计再锁存。旧默认JSON worker经宏剥离后字面同91eed4f，原数值代码不改。共享协调器仅加显式packet_reader与完整结果齐后立即发布，未齐仍49ms截止/H0、50/25ms门保持。

零LP只读转换上一十二完整251原流，47657条native逐JSON行及Python字段/类型/float bits完全一致，所有计算/物理时钟都保留，193 cap/RHS/owner包2427143B<=3MiB。完整wire/decoded及转换费用保留；转换时有独立构建负载，不把此耗时当串行性能/源加速。新固定表示实际251只一次，全十三进程exit0、零异常/零丢帧，startup19.674871ms、全parent12663.107953ms含观测等待/全部初始化/更新/尾段/压缩fsync退出。

193在49ms前仅5份父解码完成、50ms前6份，全部最迟95.515614ms；H0实际发布50.427981ms，251状态16次超50ms全部保留。源当前不完整，未启动过期670或原200cell，25ms前沿无本次测量，不能填0或继承旧93.93ms。固定CPJ/RLE配置STOP/入口锁定，不改codec/队列/owner数/槽/组序/精度/预算救门或扩5500/caltest。193谐波predict inclusive36.844885–84.654809ms、已记录cap支持7.209338–25.595586ms，不能把余项全称IO/当前LP。原生调用总2738支持/290 LP，cap事件只记992/124，余1746/166还含无cap变化而未输出事件的系数调用；首版current错误标签保留，corrected明确范围。代码确认native每次重建dim/QP/sol/arg/workspace，未测其独占主因。

两复制源完整读者同SHA1248b0cceb3688652fd64c4e24d8c2412660224a3c6d6da6502b06fb64017997；275实际193全P散列/spec/171样本/版本与六当前支持同原，37541前缀事件同原。另新旧完整251全部47657记录的数值/失败/代际语义相同，只分列pid/闭名单单调clock及纯计算成本；物理秒/current_time/observed_clock/H/资格不掩码，两条真实时钟各保留。200..246长失效、247/248/249不足4观测拒绝局部完成、250 yaw新代实例完整保留，未改实际UAV状态。

两树20 CTest/198 GTest、新Python最终13/无skip、旧owner16及direction20/batch20/demand23/resumable26/proposal17/persistent25/journal6、全仓三包791全通过。新表示/坏包/逐位/时钟/异常/失败夹具回归通过，实际后901保护文件未变，后置仅只读审计/22696B夹具、入口STOP和文档。夹具SHAdd9afd9daea56913635e3bc0473974d0a8b6ee914d351eda67ec55ea8d457144；新raw24087908B及完整表示wire/decoded外置retained_evidence保留，RUN为索引、源码/ELF/元数据留frozen_execution；全部旧输入/基准/失败/原始流不删除，全部作业终态。

本次没有可采用预测、新连续窗或实际命令plant接触/反弹/连续驻留结果，source/adoptable/fullgoal=false。原110−假定50=60<Tc100、另160数学窗和不同旧源后0保持，不用缺失本次输出填成功长度。原约5m/30s/5mm/Tc100/39或42/NMPC/接触合同、GT边界和五场景/独立未见controller/失配非对齐/公平baseline目标不变；唯一任务入口NEXT，证据CONTACT_LOSSLESS_OWNER_JOURNAL_VALIDATION/EVIDENCE_INDEX。仅离线，无push/reset/clean/删证据或SITL/Gazebo/实机/Land/Disarm。


## 14.156 原生准备审计：占比3.28%，停止allocation-only推广

90a6fe4后先冻理论/BUILD与prepare≥1ms且占native total≥20%的工程优先门，没有先实现缓存。唯一静态原语从原193完整P取全部state_screen六模型0/1/78/96/107/268，每模型原22请求，共132（120 state_screen+12代表current_control），不是完整670或原因果源现场P。运行端无旧点/dual/GT，未改原native/export C++、ROBUST/100/1e−9或原失败门。171样本/版本/原完整稳定box检查后，native隐式unitbox与去显式box的342/370物理行完全等价，其余A/b/噪声/频域/先验不变。

全部132原生调用exit0：prepare1.549169ms、solve38.618197ms、certify7.069004ms、total47.236370ms；准备占3.2796106%<20%，优先门FAIL/STOP。保持本次solve/certify费用而完全消除prepare的条件记账为45.687201ms，不是未来cache/并发/WCET/完整源上界，不将六模型132项外推全source。没有实现或推广allocation-only缓存，不调阈值/数据/profile重测，不接source或正式cal/test。runner测量边界218.151863ms含input复制/native启动解析/全部调用/完整raw/flush/fsync退出，静态输入读取选择编码另271.923489ms；外层launcher/导入未另计不填0，没有用47ms内核冒充完整50ms。

Fraction完整原行与unitbox残差证书132通过；独立整数有理算术另核同132证书/132原固定点在完整增广P上严格可行，无Fraction/强转浮点。原state_screen有409个非dyadic固定点分量，首次dyadic-only草稿在实际前保留并修正，原点/原L不变。raw负dual0，最大完整box补偿1.140841523140769e−9；对固定严格L的1e−9检查94/132、最大gap9.26015663308825e−8，未把固定点当已知精确最优或宣称新紧界/窗。两复制源Fraction报告同SHAbec27134c89d7ba514443ed2e9dfd96a38ed780afd25f66193bd8af7fb95b17b；整数报告同SHA0f2ff0b714eddecf0b59218f28622b6644429aed457c37f1c076ddf831851f19。

开发/隔离原native7 GTest/1 CTest、新最终16 Python及全仓三包791全通过，无共享C++修改/节点。完整box/版本/非有限/负零与类型、残差、严格一般有理点、错误status/错序/Boolean id/失败bound不消费/时间账与真实夹具回归通过。实际后410保护文件未变，后置只读校验/22456B实际优先门反例、入口STOP与文档；夹具SHAe1343f267c5ac842d4ecb6a1e41983481c1c9112faaa7df0c0cd2dd4aa5f63e0。raw1118568B/SHAf660e7a119da491c55aff9dc1079138136fa72baf57ecb0114642f8cf7c71dde，全部输入/原始输出/费用及旧失败/基准/档案保留，外置retained_evidence不作缓存清理；所有作业终态。

本次无新source/连续窗/命令采用/plant接触反弹/连续驻留或恢复；完整目标与五场景/独立未见controller/失配非对齐/公平baseline仍待验收。原CPJ source193最迟95.515614ms/仅6份50ms及时、原110−假定50=60<Tc100、另160数学窗及不同旧源后0不改写。原约5m/30s/5mm/Tc100/39或42/NMPC/接触/GT合同、全部STOP和离线禁令保持，source/adoptable/fullgoal=false；唯一入口NEXT，证据CONTACT_NATIVE_RESOURCE_AUDIT_VALIDATION/EVIDENCE_INDEX。

## 14.157 整类当前支持：32组有效证书，见证选择与成本停止

aae4a77后先冻CONTACT_CURRENT_COHORT_SUPPORT理论/BUILD：原193整275当前P/171观测/单位盒与原spec/约束版本，6轴完整cohort各p/v/a±共36组1650义务；现场无档案点/λ。新薄适配复用原basis_direction/Frame/demand Backend；continuous_snapshot新增显式held_axes仅供公平旧参考比较，默认旧路径/中点门不变，完整200cell/5mm/任务时钟保持。未改旧support_current/current_ready/append或控制代码。

唯一实际完成32组1294义务，Fraction与另一个不用Fraction的整数幂二读者全核非负原行/box残差外界、当前版本、21严格下界/15phase及全局U/L；31/32紧致。pitch正p组U0.0017667895927437976/L0.0016699994442711252，gap9.679014847267233e−5rad超原1e−9相对门，COHORT_NOT_TIGHT后4组356项不执行。259upper/21lower，44native支持+15phase=59全部保存，没有补跑或截负翻案。

model186/revision34只读根因：原Backend先选择第一个数值可行的槽/重优化点，忽略本组已实付的更好native primal；该native点在完整原P严格可行/numeric门通过，距同组U仅1.1827452908655455e−13，原phase点只得原L。原档案严格点只作后置评价，在同一实际q/c下全89叶最好点距U7.281352712613931e−15；现场未使用、未改写FAIL。该raw负dual0，非负乘子截断不是此失败原因，更非物理不可行证明。见证选择修正尚未实施。

源外的静态冷查询z/roll到done编码前66.215926/65.606950ms，前者已是父全部交付必要下界>25ms；未把math53.37/54.56ms或任何内核当完整源。父launcher含创建/导入/输入/工作/完整raw fsync/退出187.879964ms，exit1：原父汇总对5 done重复axis关键字，TypeError使query_delivery和transaction/completion时钟未落盘，保持null，不能以mtime/0补记。汇总错误已最小修正，完整合成1650、单轴失败、错误boot轴的父路径及句柄关闭通过；原193不重跑，预执行冻结代码/trace保持。

原旧参考全部200cell/Taylor/几何/四球独立通过，理想段仍[0,110ms]。候选少4组且一组松，没有完整新当前盒/三套连续包络或新窗口；没有用旧pitch填洞，也不声称完成了完整窗口改善比较。旧110−假定50=60<Tc100仍失败，实际观测→发布/交接/采用均未执行。固定6进程候选STOP，不调进程数/组序/精度/预算重测、不接完整source/5500/caltest/controller；下个唯一任务从NEXT进入。

开发/空复制隔离21CTest/204GTest、新最终20Python通过；旧owner16/CPJ13显式新worker与codec无跳过，direction20/batch20/demand23/resumable26/proposal17/persistent25/journal6及全仓三包791/0跳过通过，无节点。首次GTest宏同一行编译错、漏动态库环境加载失败、父TypeError及句柄警告原记录保留并修正。实际后2597保护文件不变；后置仅只读/反例/合成与汇总修正/CLI STOP/注释文档，数值C++无后改。19324B完整单叶反例SHA9f7dfd2d…3966e，六原始CPJ2201185B及所有输入/旧失败/基准/档案保留。源码盘满时冻结副本迁外置retained_evidence，1022文件/7001519B逐文件SHA保持且原路径有索引，不删除证据；全部实际/读者终态。

H0/source/adoptable/fullgoal=false。原约5m/30s/5mm/Tc100/39或42/求解与物理接触/GT合同及离线禁令保持；原初态完整观测→命令→plant接触反弹/连续驻留恢复、长失效重捕获、五场景/未见controller/失配非对齐/公平baseline仍未验收。事实/全部SHA见CONTACT_CURRENT_COHORT_SUPPORT_VALIDATION/EVIDENCE_INDEX。

## 14.158 当前严格见证选择修正通过；固定边际Taylor窗口上限140ms

96fd383后先冻CONTACT_CURRENT_WITNESS_CHOICE理论/BUILD，两个合成反例先在旧代码复现：首可行点遮蔽更好native严格点，名义最大候选MIX后更差。最小共享Backend修正只保存本次upper原numeric/fallback/实际成功native三提案，lower才去重并按原完整numeric/strict门处理；每请求最多offer一个最强严格点，再按原POINT/MIX认证下端选优，相等原序。Upper.numeric仍原诊断；原P/单位盒/噪声/频域/物理先验、100iter/1e−9、21点容量、失败/超时/错q锁存、current_ready/support_current不变。原完整384行反例Mock仅加14重复box适配已有回调布局，未放松元数据门，归档点不进入真实pair。

唯一新单叶冷pair原186/rev34完整384行/171样本/同spec/q/c，先p−upper无lower，再p+upper/lower，实际1 native、0 phase；原始输入无point/λ/phase/GT，最终严格POINT确为本次native primal。Fraction与不用Fraction的整数读者全原行/box/非负残差/来源/gap通过，完整证书gap1.4399719047361592e−11≤1e−9。内部全部解析/构造/支持/严格核验/残差/编码/必要flush2.178124ms≤5，runner含native创建及fsync5.371189ms，完整launcher含Python创建/导入/输入输出/退出33.203471ms≤50；静态原档案抽取/输入编码准备另270.055724ms全保留。这只通过根因子事务门，不是完整原因果源50ms或旧全cohort25ms。没有新完整窗/观测→采用时钟/命令接触；原六进程FAIL/四缺组不补、该固定新pair CLI也已锁，不重跑。

另先冻CONTACT_MARGINAL_TAYLOR_CEILING_AUDIT，只读重新核原z轴94当前P/六组564完整证书和严格L。原LP边际盒对旧参考中心必须至少含对称半宽[.002944090517431164m,.01225752995713876m/s,.031691532884932413m/s²]；Cartesian当前边际Taylor即使令jerk与其他五轴误差为零，垂向半宽仍至少ρp+hρv+h²ρa/2。用同旧参考/角PAD的80位区间|n_z|下界证明完整200闭cell的预算floor；所有floor≤原已存预算。0.14–0.145s floor5.054588mm、0.155–0.160s floor5.310945mm已超原5mm，后续全cell亦排除，仍可能的最长段只有[0,140ms]，故固定该LP边际Taylor/旧参考表示不能达到160ms门。它不是实际误差球/新窗口/物理不可行证明，不限制保留同叶联合未来相关性的表示，没有缩小真实误差或改物理合同。旧真实理想窗仍110ms，减假定50剩60<Tc100保持；不再继续优化此表示冒充窗口改善。

两树22CTest/213GTest、新最终21Python，旧cohort20/owner16/CPJ13（显式新worker/codec、无跳过）及direction20/batch20/demand23/resumable26/proposal17/persistent25/journal6、全仓三包791/0跳过通过，无节点。新增测试覆盖POINT/MIX选择、未执行backend不借点、非有限/越界、去重/容量/相等、原phase失败与超时锁存、原共享当前版本门、残差/严格点/时钟/来源/失败IPC及上限算术。控制及物理接触门未改，旧回归不冒充新全闭环。首次CMake父作用域缺imported targets、Python通名遮蔽、磁盘满读者退出120/空报告全部保留并修正；RUN95文件逐SHA迁外置保持原路径，后置只读同raw，未重复原语。执行后2204保护身份不变，后置仅只读审计/单元/入口锁定及文档，数值C++未后改。

原始CPJ15648B/SHAdc40df97…469bc；两复制Fraction报告同SHA24f51fe9…69d63，整数同SHA530cffcc…ddd87，200cell上限审计同SHA65208b16…99f8f。所有原始输入/失败/冻结源与ELF/旧baseline/外置retained_evidence保留，不push/reset/clean/删除证据。全部实际/读者终态，下一仅NEXT的联合未来连续支持证书合同，不重启K6/三段或旧六进程配置。原初态完整源/50ms/可达采用/接触反弹/连续驻留恢复及五场景/独立未见controller/失配非对齐/公平baseline仍待验收，H0/source/adoptable/fullgoal=false，仅离线禁令不变。证据CONTACT_CURRENT_WITNESS_CHOICE_VALIDATION/EVIDENCE_INDEX。


## 14.159 联合未来原行弦数值证书通过，单cell紧致性/5mm/成本门失败停止

5de1c62后先冻结CONTACT_CONTINUOUS_ROW_CHORD理论/BUILD，原193完整94个z叶/当前全物理P/单位盒/spec/171观测/版本、旧六轴参考和[155,160]ms闭cell。固定同叶端点非负证书凸组合与解析二阶曲率弦，完整保留原频率线性化余项/舍入pad，不截负，不重启旧K6/三段/六进程。仅共享continuous_snapshot增加校验入口调用原ideal_gap，旧默认体与控制/物理合同不改。现场输入没有档案point/λ/GT；其余五轴及z速度/加速度沿原完整baseline仅用于同参考比较，不声称新源现场结果。

唯一实际4cohort/376端点和188弦义务全部完成，66upper/2lower/15native含1phase；两复制Fraction+80位区间独立读者核原行/box非负乘子/残差、严格点与版本来源、原解析方向/频率余项、全cell曲率/弦极值/六轴几何。四组端点gap最大约1.21e−13≤1e−9，最大残差L1上界2.4665509715559915e−10m，实际native负dual0，数值证明正确。但连续U−已付解析端点L为53.7993776636/10.1391286303µm，前者超过预冻50µm；新六轴本cell预算5.0392617440mm（旧5.8966040994，下降0.8573423554）仍超过5mm。临界算子从DOM后、构造前到全部必要输出flush50.647008ms>25ms；DOM46.132790、内部96.779798、runner含fsync116.522097、完整launcher140.203976ms及静态准备4817.583316ms全部保留。局部外层450ms门通过不授原因果源50ms，子exit1/父0准确区分；development_pass=false，固定候选STOP/入口锁定，不调阶/段/顺序/精度/曲率/阈值或重跑。

同原输入/参考/物理时间重算旧200cell，完整理想窗仍110ms；必要单cell失败，不执行新完整窗或盲接source/cal/controller。观测→发布/交接/命令采用未执行null，110−假定50=60<Tc100不变。LP/余项外模型严格点不是实际轨迹/UAV状态，失败不是物理不可行证明；单cell改进不冒充及时可达可采用窗。另先冻只读拒绝归因合同再实现：重核同raw后，固定其余五轴旧盒及已付两侧严格L，原b=.160s名义姿态4脚×64误差角的线性预算floor5.009715787532018mm>5mm；原二阶项非负，故仅消除z弦松弛也过不了这个固定比较表示。原全公式乐观端点盒5.029083803493991mm，只比实际少10.177941µm；没有发表小盒或证明物理不可行。既有时钟非负闭合：Frame含回调29.588654ms，内backend17.472735/native7.970379，backend其他9.502356、Frame QR/刷新/回调编码等12.115919、core中Frame外全部工作21.058354ms。Frame本身已>25，不能只省DOM/静态准备。双源审计同SHAa76f2ff3…a08d0，未新solver/source/GT调用。下一只NEXT的同时改善其余轴联合时间包络/六轴接触几何和事务成本的新合同。

开发/空复制隔离23CTest/221GTest、新最终27Python两树通过；旧witness21/cohort20/owner16/CPJ13显式新worker/codec无跳过及direction20/batch20/demand23/resumable26/proposal17/persistent25/journal6、全仓三包791/0错误/失败/跳过通过，无节点。覆盖解析弦/浮点异常/共享几何/完整合成输出/证书负例/实际失败/时钟倒退非有限bool/退出伪装/非法采用与STOP。独立读者负向舍入漏sign在实际前修正、补齐两树回归后冻结；接口缺失/漏动态库环境127失败及源码盘满空草稿保留。四个闭合原归档155461472B逐SHA/size/mode外置，原路径symlink和内容保持，无删除。执行后3301保护身份不变，后置仅只读诊断/时钟/38844B失败回归/CLI锁定/文档，C++数值未后改。

原始CPJ700463B/SHA0ba708f1…f39b0、输入SHAf3e8096c…ad44e，两复制最终报告同SHAa4625852…57b02；冻结源/ELF/库/原输入/失败/旧baseline/外置retained_evidence全部保留，不push/reset/clean/删证据。全部实际和读者终态。H0/source/adoptable/fullgoal=false；原约5m/30s/5mm/Tc100/39或42/求解与物理接触/GT合同及离线禁令不变。完整原因果源50ms/长失效重捕获/六轴连续可达采用窗/真实命令plant接触反弹/连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline均未验收。见CONTACT_CONTINUOUS_ROW_CHORD_VALIDATION/EVIDENCE_INDEX。


## 14.160 六轴物理插值必要几何通过，完整事务64.759ms失败停止

b8a67ca后按预冻CONTACT_PHYSICAL_INTERPOLATION/BUILD完成原275当前完整P/单位盒/spec/171观测/版本、原物理cap/频域/噪声/先验、旧六轴参考和[155,160]ms必要试验。端点用原非负原行/box残差与频率余项；连续插值曲率用原真实固定频率物理曲线|e''|≤Aωmax²+|μa|，全六轴位置重新证。它不声称约束整个LP松弛曲线加R的所有中间点；已付严格LP端点L仅衡量端点外模型/插值数值松弛，不当真实物理轨迹下界。其余v/a和rate沿原baseline只作同参考四球/5mm比较，不是新完整源。

一个进程一次DOM，固定12轴/符号线程各自独占Backend/Frame/HPIPM工作区，原正负方向每端点共用一次生成，同符号a后b。所有线程/失败/慢样本收齐，原CPJ流固定合并仅省重复magic，计时包含全部构造/发现/严格点/证明/包络/旧200cell比较/必要编码合并/实际flush/fsync与退出。唯一实际24组/1100端点/550物理连续义务全部完成，266upper/12lower/93native含10phase；两复制Fraction及80位区间独立核原完整约束/版本/非负残差/严格来源、物理cap/domain、插值和原几何通过。六轴两符号连续数值gap最大2.0680787811422356e−12，实际native负dual0；同参考本cell预算由5.8966040994降至4.9927448214mm，下降0.9038592780mm，通过本cell5mm/.5mm改善门。

完整core64.759312ms>25ms必要门，development=false；全join已50.392507ms，最晚pitch负owner在50.326722ms完成/历时44.749883ms。主墙钟分区5.361477（首线程前）+44.965245（全部并行owner）+.065785（收齐）+14.366805（join后至完整输出）闭合；各owner重叠墙钟不能相加成core或称CPU时间。最慢owner内Frame38.734323/backend26.367980/native15.265748ms，其他全部保留。DOM131.466072、内部196.225384、runner含CPJ/stderr fsync217.204857、完整launcher240.575221ms及静态原档案绑定/准备5107.915196ms均保留，不只计solver、不删慢轴；450ms局部门通过不授原因果源50ms。

固定12线程事务按成本门STOP/入口锁定，不调线程数/方向顺序/曲率/精度/段界/阈值重跑，也未重启旧K6/三段、旧12进程源或其他STOP。旧200cell同参考重新核仍[0,110ms]；新完整200cell/连续窗口/真实观测→发布/交接/命令采用未执行null，110−假定50=60<Tc100不变。没有把必要几何通过当完整接触可行/可达/可采用窗，没有缩实际误差/改UAV状态，成本失败不是物理不可行证明。下一只NEXT的避免重复发现/认证/必要编码计算的完整事务合同，不能盲接source/cal/test/controller。

开发/空复制隔离24CTest/233GTest，新最终20/旧共享读者27Python两树通过；旧witness21/cohort20/CPJ13/owner16显式新worker/codec无跳过及direction20/batch20/demand23/resumable26/proposal17/persistent25/journal6，全仓三包791/0错误/失败/跳过通过，无节点。覆盖物理插值/频域边界/浮点异常/完整P、独立native支持及phase并行工作区与串行同一、失败/超时/版本/缺轴/乱序/完整前缀/CPJ截断/全时钟与慢样本/退出0但成本拒绝/STOP。共享仅Python endpoint_audit显式signs参数，默认四组行为不变，旧原94叶raw报告仍同SHAa4625852…57b02；原C++共享核/生产控制不改。初JSON头缺失/GTest同一行EXPECT_THROW标签冲突/对应NotRun日志保留，最终通过。

两复制最终数值/成本报告同SHA369ffd49…bc272；原CPJ2632695B/SHA7226a74c…68cce、输入14416330B/SHA407112a9…ff0ca和39376B真实迟到fixture保留。执行后4422保护身份不变，后置只读诊断/时钟/fixture/CLI锁定/文档，无C++数值后改；全部实际/独立读者终态，原输入/失败/冻结baseline/旧归档/外置证据不删，不push/reset/clean。H0/source/adoptable/fullgoal=false；原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/物理接触/GT合同与离线禁令保持。完整原因果源50ms/长失效重捕获/六轴连续可达采用窗/真实命令plant接触反弹/连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline仍未验收。详见CONTACT_PHYSICAL_INTERPOLATION_VALIDATION/EVIDENCE_INDEX。


## 14.161 非负dual消元83项紧致7行证明通过，完整后处理13.611ms失败停止

4919acf后先冻CONTACT_POSITIVE_DUAL_PURIFICATION/BUILD，只读同原物理插值实际24组中全部83个已付native upper返回，原275完整P/单位盒/spec/版本/时钟/q/原dual/界、噪声/频域/先验/参考不变；不重新求解LP或执行旧候选/源。原raw sparse的6/7项候选0/83达到native界1e−9，z15项差距52.785845µm–55.009930mm、roll37项5.586227µrad–9.995338mrad、pitch31项4.486068µrad–2.034491mrad，不能把其大保守界作紧致族。

新单次原行扫描用非负dual的成本下降消元提案，任何负输入/负更新直接拒绝；最小比值离开行置零的舍入误差在最终原残差/单位盒全补偿，不依赖数值逆精确性。唯一实际83/83均得到7项严格正原行乘子，31291次更新/249换基，最大置零舍入剩余1.3552527156068805e−20，无截负。两复制Fraction重建原完整A/b/box/q、原dense证书及新稀疏rhs/残差/U，全部正确；U−U0数值范围[−2.1371179006e−7,−7.3375984108e−14]（各目标原单位m/rad，不作跨轴物理量比较），全部U≤U0+1e−10，超过67/83预冻必要门，最大残差L1数值1.2185416338e−9已全补偿。不是物理非空/轨迹或新窗口证明。

完整主core从DOM后、全P物化前到全部消元/认证/必要记录编码flush为13.610764ms>预冻10；核合计8.787111ms、核外4.823653ms均保留，不用核<10掩盖整项失败。DOM141.243097、内部至flush154.853861、runner含CPJ/stderr fsync及退出217.557759、完整launcher240.920055ms和原档案/原完整证明重核/准备15489.306804ms全部保留。child0仅表示83项形状/紧致通过，development=false。固定独立后处理原语STOP/入口锁定，不改排序/选基/阈值/精度/重试或重跑，不接Frame/完整源/cal/test/controller。原83 native upper费用已在旧现场支付，本次native_calls0不代表现场发现免费或完整源0费用；未来调用者仍须实际付费。

开发/空复制隔离25CTest/244GTest、新最终20/旧物理20/旧弦27Python两树通过，旧witness21/cohort20/CPJ13/owner16显式新worker/codec及direction20/batch20/demand23/resumable26/proposal17/persistent25/journal6无跳过；全仓三包791/0错误/失败/跳过，无节点。覆盖已知二/七维单位盒最优、原行残差、退化/次正规/负输入/非有限/溢出/RNE/FTZ/CPU超时、完整83合成/证书与来源伪造/缺项/全部时钟/真实核内通过整项迟到/STOP。没有共享C++/生产控制修改。旧回归脚本初次次序竞争及路径错误留证并修正按正确新构建路径顺序全验，未将失败计作通过，实际83没有重复。

原CPJ46507B/SHA3b8229b5…876a、输入15162548B/SHAbbc655c7…5ec3d、16180B完整P单例/实际迟到fixture保留；两复制最终报告同SHAa1b8dfbb…3a48d。执行后5556保护身份不变，后置只读诊断/fixture/回归/STOP/文档，无C++数值后改，全部实际与读者终态。旧4.992745mm必要本cell/完整窗110ms保持，新完整200cell/源/可达采用/发布交接命令时钟未执行null，110−假定50=60<Tc100不变。下一只NEXT的新同内存当前P的一次归属/最终非负认证和稀疏族来源完整现场事务合同，不能删必要工作或借档案λ改判。原输入/失败/冻结baseline/外置证据不删，不push/reset/clean；H0/source/adoptable/fullgoal=false。原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/物理接触/GT合同及离线禁令不变，完整原因果源50ms/重捕获/及时可达采用窗/真实命令plant接触反弹/连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline未验收。见CONTACT_POSITIVE_DUAL_PURIFICATION_VALIDATION/EVIDENCE_INDEX。


## 14.162 本次native就地稀疏事务30/30紧致证书，完整51.232ms失败停止

f182f50后先冻CONTACT_PURIFIED_SUPPORT_TRANSACTION/BUILD，同原193全275当前P/单位盒/spec/171观测/版本/噪声/物理幅值及频域/旧参考/[155,160]ms必要cell，输入字节仍SHA407112a9…ff0ca，无档案point/λ。保留原Backend/Frame副本及初始化验证，唯一固定12轴符号owner在每次真正已付Backend.upper后，对原完整native选择调用固定positive_dual；成功只换Oracle实际稀疏权重，raw/numeric/原选择标记/严格点提案不改，失败回原安全Oracle。Frame边界继续逐原行非负/完整残差认证及真实新族来源，原版本/时钟/严格L/失效门保持。

实际24组/1100端点/550连续全部完成，173upper/12lower/40native含10phase，30次本次native尝试全部正权重≤7行、有效/紧致/选用；原raw负dual0，无截负新界。Frame178族、1001/1100族证明，原目标叶/q重新求非负λ及残差，不免费借档案。两复制Fraction支持/严格点/版本/来源及80位物理几何报告同SHAc27d2d5d…f8a18e；最大连续诊断gap2.070402e−12，本cell预算5.896604→4.992745mm通过原必要门，与旧物理cell基本同，LP端点L仍非物理轨迹下界。

完整core51.232177ms>25 FAIL，DOM136.360025/内部至flush187.592202/含fsync退出217.349589/完整外层264.476660ms、静态准备5133.643028ms全保留，development=false。主分区5.214693+31.622753+.178636+14.216095ms闭合，最慢pitch正owner31.302890ms，Frame扣Backend/provider仍11.830560ms、owner外Frame7.206123ms；join后包含流合并/旧完整200cell比较/新几何/必要编码flush，没有细分纯编码时钟。只读cost_attribution保留每组分解/试探（pitch正2759分解及2759/2937试探）及原Frame eager refresh逐族全成员行为，不把未细分成本当可删除或求解核收益。单次64.759→51.232ms、93→40native不代表源时限分布。固定现场事务STOP/CLI锁定，不调线程/顺序/排序/选基/精度/门重测，不接完整源/cal/test/controller；算法失败不是物理不可行证明。

两树26CTest/254GTest、新最终26Python、旧positive20/physical20/chord27及旧11模块/全仓三包791零失败跳过通过，无节点。共享仅physical.solve默认空UpperTransform和reader默认空upper_check；Frame/Backend/solver数值体/生产控制未改，旧默认原raw报告仍SHA369ffd49…bc272。初测两个不正确断言/回归环境漏设和过早隔离前置拒绝保留，修正后完整回归，无真实重跑。实际前1003冻结文件/ELF/库/输入，实际后2334保护身份不变，后置只读账本/17252B真实完整P首证书及迟到fixture/STOP/测试/文档，无C++数值后改；所有实际/读者终态。

原CPJ1625301B/SHA4fbf9690…60f0c和全输入/失败/冻结baseline/外置证据不删，不push/reset/clean。新完整200cell/窗口未执行，旧完整理想110ms，110−假定50=60<Tc100保持；发布/交接/采用未执行null，H0/source/adoptable/fullgoal=false。下一只NEXT的延迟行族求值/剩余必要输出完整成本合同，不把已付档案或省掉必要工作改判。原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/物理接触/GT及离线禁令保持；原因果全源50ms/长失效重捕获/及时可达可采用窗/真实命令plant接触反弹连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline仍未验收。见CONTACT_PURIFIED_SUPPORT_TRANSACTION_VALIDATION/EVIDENCE_INDEX。


## 14.163 延迟族和无损权重全证书通过，完整55.477ms失败停止

d6ae1b3后先冻CONTACT_DEFERRED_SUPPORT_TRANSACTION/BUILD，原275全P/单位盒/spec/171观测/版本/物理先验/噪声频域/旧参考/[155,160]ms/12轴符号owner及a后b不变，输入仍SHA407112a9…ff0ca，无档案point/λ。Frame显式deferred只为已认证U最大的叶试新族，未刷新叶仍保留同P/q有效证书；严格L/全1e−9/失效门和每成员最终原行/box残差不改。Writer显式sparse_f64_v1仅无损省浮点正零，负零/整数零/null/异常/全部非零及原native/raw/点/残差/时钟全留；默认两路径不改。独立读者严格验schema/维度/索引后展开，再完整数学核验。

父822记录只读重编码全值/类型/浮点位模式一致，1625301→973291B，无新支持/phase/源试验。唯一新实际24组/1100端点/550连续完整，173upper/12lower/40native含10phase，30次本次native稀疏证书全有效紧致/选用；两复制Fraction+80位报告同SHA1a5c0b68…d4694，最大连续诊断2.070402e−12、本cell仍4.992745mm通过原必要门，LP端点L非物理轨迹下界。新完整窗未执行，旧完整200cell仍110ms。

完整core55.477420ms>25 FAIL，DOM130.755835/内部186.233255/含fsync退出217.416362/完整父264.249771ms，静态准备5140.276631ms和全部慢轴保留。主分区6.048335+35.252250+.155585+14.021250ms闭合，最慢roll正34.766401ms；join后已有baseline子时钟4.043285ms，余9.977965ms未进一步细分。分解14483→13953、试探28427→24801、原实际raw1625301→973590B而native次数不变，单次完整时限未改善；文件变小/单元收益不能推CPU或源时限，未删必要工作。development=false，固定候选STOP/CLI锁定，不调顺序/并发/精度/表示阈值/选基重测，不接完整源/cal/test/controller；非物理不可行证明。

只读同raw/输入精确检查首个实际已付numeric/fallback/native提案：六非线性owner首组首次lower前已付18/22/28/23/24/29次upper，均为各组全部upper；仅z负首提案严格满足原全P/box，L0=.003664906722801633距最终L约9.8e−15，94个最终证明均≤L0+1e−9。其他11个owner首提案均不严格，没有免费早期L；最终证明的回顾性支配不是在线时限/算法收益或真实物理可行结果，没有执行新phase/LP。下一只NEXT的首次发现即真实付费严格全局L合同，保留原POINT/MIX/phase和全部失败/成本，不把1e−9数值点或后来档案点当严格L。

两树27CTest/264GTest，新最终23Python、旧26+20+20+27/11模块及全仓791零错误失败跳过通过，无节点。共享仅Frame显式deferred、Writer显式sparse、physical显式组合执行及默认空读者记录展开，默认eager/dense/旧报告SHAc27d2d5d…f8a18e保持；Backend/solver/生产控制不改。首次GTest同一行宏标签冲突及CTest缺BLASFEO加载留证，修正测试/环境后完整通过，实际未重跑。实际前1013源/ELF/库/输入冻结，后2348保护身份不变，后置只读/17104B真实完整P/稀疏首证书迟到fixture/STOP/测试/文档，无C++数值后改，全部实际/读者终态。

原CPJ973590B/SHA740ae90a…a6460及全部原始输入/失败/冻结baseline/外置证据不删，不push/reset/clean。发布/交接/采用未执行null，110−假定50=60<Tc100，H0/source/adoptable/fullgoal=false；原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/接触/GT与离线禁令不变，完整源50ms/长失效重捕获/及时可达可采用窗/真实命令plant接触反弹连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline仍未验收。见CONTACT_DEFERRED_SUPPORT_TRANSACTION_VALIDATION/EVIDENCE_INDEX。


## 14.164 首次付费严格L行为通过，完整53.200ms失败停止

6f11c96后先冻CONTACT_INITIAL_STRICT_LOWER_TRANSACTION/BUILD，原193全275/P/单位盒/spec/171观测/版本/物理幅值频域/噪声/旧参考/[155,160]ms/12轴符号owner及a后b不变，输入仍SHA407112a9…ff0ca，无档案point/λ。Frame显式initial_lower默认false，在缺全局L的首次实际upper经原非负/残差认证后立即支付同叶原POINT/MIX/必要phase；失败/CPU过期/坏版本锁存，每叶每组一次，原21点/256族及solver门不变，原deferred/sparse默认保持。Backend/solver/生产控制未改。

唯一实际12owner均首upper→同叶严格lower→后续发现，24组/1100端点/550连续完整，173upper/16lower/44native含14phase，30次本次native非负稀疏证书全有效紧致/选用；两复制Fraction+80位报告同SHA8b3ef024…bfa48，全部1e−9/50e−6/物理几何门过，本cell仍4.992745mm，LP端点L非物理轨迹下界。初严格点质量不一：z−/pitch−接近最终L，z+/roll−/roll+/pitch+分别低约.346943/.052089/1.417417/.700586mm或mrad，后四项需另付部分lower。首点精确值不是未记录的中间Frame浮点L；最终证明回顾性支配不作初始免费数据或物理可行结果。

完整core53.200142ms>25 FAIL，DOM129.687905/内部至flush182.888047/含fsync退出218.225420/完整父264.413945ms，静态准备和全部慢owner保留。主分区5.506096+33.798189+.172289+13.723568ms闭合，最慢roll正33.572075ms；join后已有baseline4.008540ms，余9.715028ms未细分，不能移出或称全为编码。173次upper完整有序P/q/版本序列与父完全同，未减少任何实际发现，分解仍13953/试探24801→24753，phase10→14/native40→44。提前严格L单独不足，development=false、固定候选STOP/CLI锁定，不调初叶/时机/顺序/并发/精度/阈值重跑，不接完整源/cal/test/controller；非物理不可行证明。

只读按已核验族来源和upper顺序重建查询前已登记族，173次中23次包含后来实际非负证书行集，150次不包含。只是元数据集合包含，不证明旧族无其他证书/发现必需或任何在线节省，后来λ未注入runtime，无新Frame/LP执行。下一只NEXT的原完整P精确正负行结构及批量方向匹配非负初始证书合同，不剪负或以大保守界授资格；完整残差/严格LP紧致性、所有物理/成本门保持。

同输入原约束结构只读核对已完成：275模型/105486原行，显式加原单位盒后109306行，60649精确反向行对（含重复方向组合），4352行无精确反向配对，负/零半宽对均0。未选择或删除任何行/计算新乘子/运行源，1464.316333ms为保留诊断成本，不证明方向证书紧致/计算时限/窗口或物理可行。下一批量提案必须继续保留所有未配对原约束与单位盒。

两树28CTest/272GTest、新最终18Python、旧23+26+20+20+27/11模块及全仓791零错误失败跳过通过，无节点。覆盖首次认证反例/每叶一次/失败/负值/错版/超时上界返回不得调用lower/乱序/陈旧/新generation重付、全275与坏轴、严格点/元数据伪造及真实迟到/STOP，默认旧raw报告SHA1a5c0b68…d4694保持。本轮前置无测试失败。实际前1020文件/ELF/库/输入冻结，后2361保护身份不变，后置只读/18300B真实完整P及actual upper/strict点迟到fixture/STOP/测试/文档，无C++数值后改，全部实际/读者终态。

原CPJ991698B/SHAed3ac26d…42cd3及全部输入/失败/冻结baseline/外置证据不删，不push/reset/clean。新完整窗口/发布交接命令采用未执行null，旧完整比较仍110ms，110−假定50=60<Tc100，H0/source/adoptable/fullgoal=false；原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/物理接触/GT及离线禁令保持。完整原因果源50ms/重捕获/及时可达可采用窗/真实命令plant接触反弹连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline仍未验收。见CONTACT_INITIAL_STRICT_LOWER_TRANSACTION_VALIDATION/EVIDENCE_INDEX。


## 14.165 原行对提案全证书有效，但覆盖和39.848ms成本失败停止

302eef8后先冻CONTACT_PAIRED_BASIS_PROPOSAL/BUILD，保持原193全275/P/单位盒/spec/171观测/噪声频域物理先验/版本/旧参考/[155,160]ms/固定12owner，输入仍SHA407112a9…ff0ca，无档案point/λ/L。仅在离线test新增精确相反原行及单位盒最紧rhs归属、固定半宽数值缩放/列主元QR取n对；按当前q求有符号项，负项完整由反向原行承载，原全P/box重核非负证书残差，不截负，不删4352未配对行。共享Frame/Backend/solver/生产控制未改。

唯一实际550次准备全数值满秩、无单位盒回退，24组/1100提案/550真实物理连续外界全部完整有效。两复制Fraction原行/精确秩/当前q和版本/缩放/符号/非负残差及父实际严格LP点、80位连续几何报告同SHAf2bff2e5…c5f7cd，同一个独立于C++的读者算法不称两种算法。父同组全局L只在读者作诊断，无运行注入；相对全局L的单叶负gap可有效，不将LP点当真实物理轨迹。173原实际上界请求中z覆盖2/49、roll13/58、pitch17/60，各未过预冻50%；x/y/yaw各0/2，不表示在线避免了任何调用。最差z负第二端点leaf14高于同组L约62.218412mm，新同cell预算71.991276439mm，旧5.896604099mm/原已付物理LP4.992744821mm，紧致性未改善。

完整core39.848458ms>25 FAIL，DOM130.685443/内部170.533901/含fsync退出217.698099/完整父264.155447ms与静态准备5124.437033ms全部保留。join26.148447ms、join后13.700011ms未细分不能删或全称编码；最慢z负owner18.536308ms，准备/查询核15.827228ms，其余2.709080ms。全部初始化/慢轴/输出不丢，native/strict0仅指闭式初始提案。数学有效且单次比原Frame快不等于紧致性、窗口或源通过。candidate/development=false，固定候选STOP/CLI锁定，不调缩放/选基/rank/排序/精度重测，不接Frame/完整源/cal/test/controller；失败不是物理不可行证明。下一只NEXT的原全部行方向相关非负目标优化数值合同，不再只换固定几何基或借后来点/λ。

两树29CTest/282GTest、新最终25Python、旧18+23+26+20+20+27/11模块及全仓三包791零错误失败跳过通过，无节点，默认旧报告SHA8b3ef024…bfa48保持。首次合成Python误用旧资格baseline字段的断言失败留证，修正合成断言后完整通过，真实完整读者/候选/门限不变，实际没有重跑。执行前1030源/ELF/库/输入冻结，后2376保护身份不变，后置只读/16768B完整P符号承载及松界迟到fixture/STOP/测试/文档，无C++数值后改，所有实际/读者终态。

CPJ2287记录/973855B/SHAeb4242a6…ff858和全部输入/失败/冻结baseline/外置证据保留，不push/reset/clean。新完整200cell/窗口/发布交接命令采用未执行null，旧完整110ms，110−假定50=60<Tc100，source/adoptable/fullgoal=false。原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/接触/GT及离线禁令不变。完整源50ms/长失效重捕获/及时可达可采用窗/真实命令plant接触反弹连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline与完整goal仍未验收，不以WAIT/拒绝COMMIT或安全退出代成功。见CONTACT_PAIRED_BASIS_PROPOSAL_VALIDATION/EVIDENCE_INDEX。


## 14.166 方向非负有限换基仍有有效巨松界，57.002ms失败停止

6c8670d后先冻CONTACT_DIRECTIONAL_DUAL_PIVOT/BUILD，原193全275/P/单位盒/171观测/spec/噪声频域物理先验/版本/旧参考/[155,160]ms/12owner保持，输入SHA407112a9…ff0ca，无档案point/λ/L。每当前q从原单位盒证书起步，固定binary64全主元LU/原全部行reduced扫描/最小比值换基，至多512次；候选权重有任何负值就停止不剪负，数值失败保留此前原P/box全残差认证最小U，过期/非法输入valid=false。未改共享Frame/Backend/solver/生产控制。

唯一24/1100/550完整有效，20406分解、单查询最多39，无单位盒单独结果；267数值驻点、720非负性中止、113秩中止，不把驻点称严格最优或物理可行。两复制Fraction+80位报告同SHAcfdb32f0…2b251，同一独立于C++的读者算法不称两种算法。父严格全局L只读诊断；原173实际上界请求中z覆盖34/49、roll45/58、pitch48/60，均低于预冻90%，x/y/yaw各2/2，不代表在线省调用。最差z负第二端点leaf58只3次分解后非负性中止，保留U46.049435953m/初始80.582072558m，比父同组L松46.045752987m；rhs项46.041946972m、存储残差约2.98e−14m，不能把巨松界归于向外舍入。新同cell预算2181.869221445m，旧5.896604099mm/原已付物理LP4.992744821mm；没有窗口改善。

完整core57.002301ms>25 FAIL，DOM137.421877/内部194.424178/含fsync退出216.572844/完整父264.293753ms、静态准备5281.952567ms及全部慢轴/输出保留。join43.113206ms/之后13.889095ms未细分，最慢pitch正37.210914ms/准备查询核33.507114ms/其余3.703800ms，不能把核或并行合计冒充源时限。native/strict0仅初始提案。candidate/development=false，固定候选STOP/CLI锁定，不调pivot/排序/阈值/精度重测，不接Frame/source/cal/test/controller；非物理不可行证明。

只读1100结果rhs/精确残差/最优记录基条件数保留，失败步基和负数值未记录，不能冒充其根因；无优化器回放。原已付30个当前native稀疏证明全7行/精确秩7/严格正/无单位盒，条件数约3763.957–74466.621，证明可用原证书仍存在，不推原问题必然秩亏或把档案权重免费注入新运行。原全275 A逐模型不同；原Frame已有(族,叶)分解缓存并跨查询复用，不重复称为新优化。下一只NEXT：在现有已证native/strict紧致路径上先界定可消除必要工作和输出成本的量化上限，再冻保留原证明的新合同，不盲启另一通用换基/固定基或参数搜索。

两树30CTest/294GTest、新最终25Python、旧25+18+23+26+20+20+27/11模块和全仓三包791零错误失败跳过通过，无节点。初次构建异常宏同一行标签冲突保留，修正测试分行不改算法/门限，真正实测未重复。执行前1040源/ELF/库/输入冻结，后2391保护身份不变，后置只读诊断/35172B完整P非负性/秩中止及迟到fixture/STOP/回归/文档，429个C++/CMake身份不变，全部实际/读者终态。CPJ2287记录/872041B/SHA7f3a7e6c…20588、全部原输入/失败/冻结baseline/外置证据保留，不push/reset/clean。

新完整200cell/窗口/观测发布/交接/命令采用未执行null，旧110−假定50=60<Tc100，source/adoptable/fullgoal=false。原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/接触/GT及离线禁令保持；完整源50ms/长失效重捕获/及时可达可采用窗/真实命令plant接触反弹连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline与完整goal仍未验收，不以WAIT/拒绝COMMIT/安全退出代成功。见CONTACT_DIRECTIONAL_DUAL_PIVOT_VALIDATION/EVIDENCE_INDEX。


## 14.167 原因果射线池的理想优化仍不够，必要成本与原行结构审计

17d676c后先核原实际层级时钟，再冻CONTACT_CAUSAL_RAY_POOL_AUDIT/BUILD。原core53.200142ms，全部join后免费仍39.476574ms；全部Frame/provider及join后免费、保留Backend/owner其余仍28.113714ms；全部native solve及join后免费仍32.906309ms，均>25。这些只是代数删除账本，非运行下界/资格，不可真删必要工作；已有(族,叶)分解缓存/跨查询复用不是新优化，275原A各不同。

原193完整275/P/单位盒/171观测/spec/版本/噪声频域物理先验/旧参考不改，输入SHA407112a9…ff0ca；原父raw SHAed3ac26d…42cd3/全部严格点和数学重新核验。唯一静态173请求中每次查询前只用同owner更早已付upper非负权重，当前完成后才登记；在目标原P上重算v/β，Fraction免费理想优化α≥0的c+αβ+||q−αv||1，不剪负，不借未来权重，原最终L仅乐观回顾诊断。161项选择更紧射线，独立读者用原行/完整残差/非负来源和左右导数/加权中位数核最优，两复制同SHA3bbbb4a9…14892，同一独立读者算法不称两种算法。

z覆盖1/49、roll0/58、pitch0/60，均未达预冻50%，x/y/yaw0/2；与固定α1覆盖相同。假设覆盖upper免费且后来仍贡献原池、全部Frame/provider和join后免费，剩余仍28.113714ms>25。z正event24理想U由64.832456降至23.631848mm，仍比原最终L松19.087345mm；不因相对单位值改善称成功。必要门false，固定精确射线池STOP/CLI锁定，不实现C++/接Frame/source/cal/test/controller，不调α/池/来源/顺序/阈值或用未来池翻案；算法失败非物理不可行证明。

静态绑定5119.728347/父完整数学14659.193924/理想前缀及报告3671.983983/函数总23450.906254ms，父含导入/编码输出fsync退出23654.097970ms全保留；无新native/源或控制运行，不能把静态诊断当源耗时。新完整200cell/窗/发布交接命令采用未执行null，旧110−假定50=60<Tc100保持。

收尾只读原行族目标结构：91096个义务中78902可用相邻精确反向原行；余12194在局部连续四原行中每列binary64值均精确两两抵消，故负原行等于其他三原行之和，涉及2448不同目标模型/行、无未匹配。不是浮点sum==0判恒等式，没有新权重/查询/solver；455.551181/38.250509ms元数据成本非性能收益或紧致性资格。下一只NEXT先冻原实际发现行族的逐权重方向适配/精确原行非负展开合同，负项完整承载且计入全部原rhs/box残差，保留既有缓存/原native/strict来源和旧默认路径；原1e−9/50e−6/5mm/.5mm/25/450门全部实际通过后才推广。

两树新28Python、旧8读者模块/11模块和全仓三包791零错误失败跳过通过，无节点；C++未改，17d676c已验的两树30CTest/294GTest基础保持。初次首组乱序缺漏及读者模块命名冲突保留日志/源码，修正入口与命名后通过，有限实际审计未重跑；BUILD链接在编码前修正并保留原hash。1040文件/原P/raw/report冻结，后2401保护身份不变，射线/读者数学与audit函数前缀无后改；后置仅来源元数据类型门加强/CLI STOP/回归/14368B完整P前缀池失败fixture/只读结构/文档，429个C++/CMake身份不变，所有作业终态。ray_audit.json342319B/SHAe464feae…cd500和全部原输入/失败/冻结baseline/外置证据保留，不push/reset/clean，见CONTACT_CAUSAL_RAY_POOL_AUDIT_VALIDATION/EVIDENCE_INDEX。

source/adoptable/fullgoal=false，原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/接触/GT及离线禁令保持。原因果全源50ms/长失效重捕获/及时可达采用/真实命令四态交接Terminal NMPC接触反弹连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline未验收，不以WAIT/拒绝COMMIT/安全退出代成功。


## 14.168 原行非负展开617份证明与发现减少通过，完整44.690ms失败停止

e6f0497后先冻CONTACT_COMPLETED_ORIGINAL_FAMILY/BUILD，原193完整275/P/单位盒/spec/171观测/版本/噪声频域物理先验/旧参考/[155,160]ms/12owner不改，输入仍SHA407112a9…ff0ca，无档案λ/point/L。Frame显式complete_signed默认false，保留原薄QR/缓存；负族系数完整由当前精确反向原行或四行每列成对相消后另三原行承载，原rhs全付费/重行按序累加，最后原P/box非负/全残差认证。不以浮点和==0判恒等式，不截负，不删不支持模型/原约束；原同步清缓存和时钟/版本/失败锁存不变。physical显式CompletedFamily沿deferred/sparse，无初L变化，旧默认与Backend/solver/生产控制保持。共享读者默认空family钩子仍走原所有来源/严格点/非负/残差门。

唯一24/1100/550完整，617个最终证明实际有负项展开，6570次局部准备/9610负族试算/0不支持。16次本次native均形成正权重稀疏证明并选用，原raw/numeric/状态保留，原生负dual0。两复制Fraction完整当前P/q/版本/原族来源/精确反向和四行/按序累加及非负残差、严格POINT/MIX/phase及80位物理包络/几何报告同SHA4e061a87…53647，同一独立于C++读者算法不称两种算法。actual upper173→77（少55.49%）、native40→26（少35%，16支持+10phase）、lower12，过冻结upper129/native30门；分解13953→7530/试算24801→11329，全部发现/来源实际付费。

全局1e−9/每符号连续50e−6通过，最大连续诊断2.070402e−12，同参考必要cell5.896604099→4.992744821mm，过5mm/.5mm门，与旧已付物理LP基本同，不是新完整窗/物理可行证明。完整core44.690140ms>25 FAIL，DOM127.983015/内部172.673155/含fsync退出217.516463/完整父264.179878ms，静态准备5108.995200ms及所有慢owner/初始化/实际输出保留。主分区5.449513+25.352601+.103341+13.784685ms闭合，最慢pitch负25.110003ms，Frame18.980783/Backend6.715169（native2.828082）/provider .343589ms；Frame扣Backend/provider11.922025ms，owner外Frame6.129220ms。join后未细分，不称全为编码或可删，并行墙钟不相加。单次55.477→44.690ms不代表源时限分布。

数学与发现减少有实质收益，完整成本仍不通过，development=false/固定本次执行STOP/CLI锁定，不调局部/表示/排序/精度/线程/阈值重测，不接完整源/cal/test/controller，失败非物理不可行证明。只读新账本：仅join后免费仍30.905455ms；全部Frame其他及join后免费、保留Backend/owner其余则18.293902ms；只是代数反事实，不是新时延/资格。下一只NEXT先冻保持数值结果和原证明义务的执行合同，核对舍入邻点/展开分配/拥有对象复制及完整输出等价性，再有限组合成本实施，不重搜数学参数或删必要工作。

两树31CTest/307GTest，新最终27Python、旧9读者/11模块和全仓三包791零错误失败跳过通过，无节点。覆盖原2/7维支持/减少合成发现、完整三rhs/浮点假零拒绝/不支持回原发现/重复合并/溢出非有限/错版CPU/FTZ/乱序陈旧/求解失败/新generation变P清缓存、完整275和坏轴保留10owner/伪造来源残差/真实迟到与STOP。初次测试namespace缺括号编译日志保留，修正测试后完整过，实际未重跑；收尾只加强新原族来源类型门，bool不冒充0号来源，加强前后两复制同原报告SHA。旧默认原实际报告仍SHA8b3ef024…bfa48。

实际前1055源/ELF/库/input/flags/link冻结，后2416保护身份不变，434 C++/CMake无后改；后置仅只读账本/46864B完整目标及来源P、原upper/native与单反向/四行展开迟到fixture/STOP/类型门/测试/文档，全部实际/读者终态。CPJ726记录/861966B/SHA9526e49d…c6c3c及原全部输入/失败/冻结baseline/外置证据保留，不push/reset/clean；见CONTACT_COMPLETED_ORIGINAL_FAMILY_VALIDATION/EVIDENCE_INDEX。

新完整200cell/窗口/观测发布/交接/命令采用未执行null，旧完整110ms，110−假定50=60<Tc100，source/adoptable/fullgoal=false。原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/物理接触/GT及离线禁令不变。完整源50ms/长失效重捕获/及时可达可采用/真实命令四态交接Terminal NMPC接触反弹连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline未验收，不以WAIT/拒绝COMMIT/安全退出代成功。


## 14.169 原证明逐位等价执行降低至36.843ms，完整成本仍失败停止

c5e6a33后先冻CONTACT_EQUIVALENT_EXECUTION/BUILD，仅test共享binary64邻点正常内部整数推进/边界原nextafter、最多21槽原行展开按原次序累加/最终排序、最后读取后的拥有对象移动。原P/box/q/rhs/QR/族叶查询次序/12线程/native/strict/版本/时钟/失败门及全部输出保持；不缩误差球，不减少一次外包，不截负或借档案。正常邻点的全部指数边界/随机位型/四种舍入模式/fenv/errno及原FTZ/DAZ门通过；展开与原map逐次累加/输出逐位相同。Backend/solver/生产不改，旧默认日志语义保持。

唯一新执行726记录所有非计时字段、类型、binary64位型与父实际逐位同，数学身份SHA00a713ff…8508；包括原24/1100/550、全部275/spec/171观测/版本/噪声频域物理先验/参考、upper77/native26/lower12/phase10、617负项证明、6570准备/9610展开/7530分解/11329试算和原raw/native/严格点/连续包络/200cell比较。全局1e−9、连续50e−6、同cell4.992744821mm/5mm/.5mm及发现减少门保持。两复制独立Fraction+80位完整报告同SHA9cf7923e…55fe9，同一独立读者算法的隔离复制，不称两种算法。旧父报告只读复核仍SHA4e061a87…53647。

完整core36.843101ms>25 FAIL，父旧44.690140ms到本次下降约17.56%，不是分布或源资格。DOM130.265631/内部167.108732/含fsync退出216.500424/完整父264.254299ms、静态准备5499.726003ms及所有慢owner/初始化/实际输出全留。主分区4.675403+22.852325+.062469+9.252904ms闭合。最慢roll正owner22.636463ms，Frame14.288738/Backend6.562551/provider .801258ms，owner外Frame8.347725ms；各并行墙钟不可相加，owner外Frame与join后未细分，不能称纯复制或编码。仅join后免费仍27.590197ms，全部Frame其他及join后免费保留Backend/provider/owner其余则20.665268ms；只是代数反事实非运行下界/资格，不可删除必要工作。尚差完整11.843101ms。

固定有限组合STOP/CLI锁定，不调实现/次数/顺序/参数/精度/线程/门限重测，不接完整源/cal/test/controller，算法失败非物理不可行证明。下一只NEXT先核不可变P拥有/复制及认证/必要日志实际工作图与生命周期，冻结有足够完整成本空间的有限合同后才实现，不盲搜下一数学或微优化参数。源码可保留已证等价改进，不据单次加速宣称通过。

两树32CTest/311GTest、新最终39Python、旧10读者/11模块及全仓三包791零错误失败跳过通过，无节点。覆盖完整275/坏轴保留10owner、陈旧/非有限/乱序/求解失败/超时/版本/FTZ/新代重捕获缓存与原安全门，比较器不能掩盖计数/状态/权重/负零/类型/完整baseline几何/窗口变化或以candidate冒充参考，真实迟到与缺慢owner仍拒绝。初次全仓测试未加载ROS测试环境、旧回归脚本错缓存前缀及计数脚本未给库路径的诊断保留；修正运行环境/辅助入口后完整过，未改数值算法/门限或重跑实际。

实际前1062源/ELF/库/input/flags冻结，后3608保护身份全同；437个C++/CMake数值实现执行后不变，仅一个测试helper注释纠正且两树测试ELF逐字节同（后置仅CLI STOP/39测试/2656B真实迟到fixture/只读账本/文档）。CPJ861966B/SHAa34e3b2a…cd9f6、报告/原输入/父完整P夹具/所有失败/baseline/外置证据保留，见CONTACT_EQUIVALENT_EXECUTION_VALIDATION/EVIDENCE_INDEX。不push/reset/clean，全部实际/读者终态。

新完整200cell/窗口/观测发布/交接/命令采用未执行null，旧完整110ms，110−假定50=60<Tc100，source/adoptable/fullgoal=false。原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/物理接触/GT及仅离线禁令保持。原因果全源50ms/长失效重捕获/及时可达可采用窗/真实命令四态交接Terminal NMPC接触反弹连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline尚未验收，不以长期WAIT/拒绝COMMIT/安全退出代降落成功。


## 14.170 原owner内7530子矩阵全部逐位不同，静态精确复用方向停止

ca28d94后先冻CONTACT_FACTOR_GEOMETRY_AUDIT/BUILD，只读原完整275/P/105486行/单位盒/spec/171观测/版本/噪声频域物理先验/旧参考与已付实际CPJ/数学报告，input仍SHA407112a9…ff0ca。不执行新QR/LP/native/source/controller，不重跑任何已STOP事务。原(族,叶)缓存已跨q复用；本次另查被选行子矩阵逐位身份，键包含维数/族行数/原行序/全部binary64和负零，不近似合并/归一化/换序。

十二owner可能池规模依次3/3/3/3/1128/1222/3/3/1513/1068/1513/1068，共7530，全部矩阵各不相同，恰等于原实际分解数7530。原计数每缓存缺失只增一次，两组间不清缓存，所以实际为全可能池，owner内实际可重复分解上限0；预冻总60%及六重轴各50%必要门false，实际cache命中/节省仍null，因为没有实现缓存。独立reader用列序float.hex/原二进制承载重建全部来源/模型revision/矩阵/重数/直方图及子集上限，两隔离复制同SHAb3bf8577…ddb93，同一独立读者算法复制。仅限当前owner内精确矩阵，跨owner未审计，不推所有算法或物理不可行。

反例z负初始族0原行382，在原模型ID2/3的第2列（0起）为.8373016642567781/.8659202613899452，22,472B夹具含两个完整原P及完整计数/身份/时钟。固定方向STOP/CLI锁定，不实现QR缓存或改键/族/行序/精度/阈值/池重测，不盲接完整源/cal/controller。原绑定4657.992710ms、审计至编码前5028.685946ms、编码fsync49.438725ms、父含导入输出退出5272.068893ms全留，静态分析不是源25/50ms资格。audit.json6483425B/SHAcd3922d1…db9d0，全部原输入/失败/冻结baseline/外置证据保持，见CONTACT_FACTOR_GEOMETRY_AUDIT_VALIDATION/EVIDENCE_INDEX。

两树新最终43Python、旧等价39Python、既有32CTest/311GTest及全仓三包791零错误失败跳过通过，无C++/Backend/solver/旧读者/生产/安全门修改。新覆盖精确2/7维/unitbox/负零/行序/微差、坏P/rhs/族/版本/索引/重复ID、F0/1子集上限、伪造承载/计数/重数/当前来源/删owner、全部父时钟及错误退出/STOP。审计前1061源/输入/原raw/数学报告冻结，后4880保护身份全同，audit和reader数学函数未后改，后置仅STOP/夹具/测试；全部实际/读者终态，不push/reset/clean/删除证据。

下一有限CONTACT_OWNED_OVERLAP_EXECUTION/BUILD已在实施前冻结，尚无代码/新实测：真正const Axis强拥有及aliasing当前模型强引用，原默认副本隔离保持、错对象拒绝、新代清缓存；同12worker的主线程在等待期间付费算独立原完整200cell参考，参考异常也先收齐全部owner前缀。保留原全部P/q/rhs/非负残差/strict/native/QR/查询次序和完整输出/时钟及原门，实施前后新旧回归、隔离构建、全部冻结及唯一必要真实事务仍须完成。只读机会账本将owner外Frame及postjoin全免费而保留完整Frame为21.903750ms，非复制/参考实际收益、运行下界或资格，单独postjoin免费仍27.590197ms；当前原core36.843101ms>25和差额11.843101ms不变，不能靠账本授通过。

新完整200cell窗/观测发布/交接/命令采用未执行null，旧110−假定50=60<Tc100，source/adoptable/fullgoal=false。原因果源50ms全部初始化/更新/长失效重捕获/查询包络编码实际输出、及时可达可采用窗、实际命令四态交接Terminal NMPC/原plant接触反弹连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline尚未验收，原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/接触/GT及仅离线不变，不以WAIT/拒绝COMMIT/安全退出代降落成功。


## 14.171 拥有模型与独立参考重叠逐位同，完整26.456ms仍失败停止

d79fd83后按先冻CONTACT_OWNED_OVERLAP_EXECUTION/BUILD实施test内Backend/Frame/physical的默认空owned_models：默认仍副本隔离，显式不可变强引用须当前对象地址同且有控制块，错对象/空控制块裸别名拒绝。新probe将原Axis move进真正const拥有对象，正负owner共享P但不共享State/native/族/分解/点，所有原全量验证/代际清缓存/版本/时钟/失败门保持。主线程在原12owner工作时计算独立原200cell参考，参考异常也先收齐全部失败前缀。无QR缓存/数值次序/精度/solver/生产控制改动。

唯一原275/P/105486行/box/spec/171观测/版本/噪声频域物理先验/旧参考/输入SHA407112a9…ff0ca保持，24/1100/550全过，726非计时字段/类型/binary64全同SHA00a713ff…8508；617负项证明、upper77/native26/lower12/phase10、7530分解/11329试算、native原负dual0及原1e−9/连续50e−6/同cell4.992744821mm/5mm/.5mm均过。两复制独立Fraction+80位完整报告同SHAaa30f5cc…76d71，同一独立读者算法复制，不称两种算法。

完整core26.455644ms>25 FAIL，父旧36.843101→本次单次降约28.19%，非分布或源资格。DOM127.655034/内部154.110678/含fsync退出216.943107/完整父264.421855ms、静态绑定5248.502645ms、全部初始化/慢owner/实际输出全留。主分区5.017820+20.190143+.177179+1.070502ms闭合，原完整参考实际4.831875ms在主线程重叠内付费；最慢pitch负18.834850ms/Frame16.313045/Backend5.645479/owner外Frame2.521805ms。并行墙钟不可相加，原core/父定义不变。仅postjoin免费仍25.385142ms>25，完整还差1.455644ms，不能删输出或挑快样本。

固定组合STOP/CLI锁定，不调共享/安排/线程/顺序/精度/门限重测，不接完整源/cal/test/controller。两树33CTest/324GTest、新最终42Python、12旧读者/11旧源安全门及全仓三包791零错误失败跳过通过。新增13GTest含默认副本、整个const拥有对象生命周期/释放、同值异对象/无控制块拒绝、2/7维证书/严格点、新代换P清缓存/旧引用、错版锁存/非有限/陈旧乱序/期限/FTZ/原solver失败不重试/physical无查询拒绝；Python含完整275/坏轴十owner/坏参考十二前缀/owner和未采用参考双失败、默认与owned合成逐位同、完整时钟/真实迟到/STOP。

首轮测试两个同一源行异常断言标签编译冲突留证，拆行后全过，数值实现/门限不变且唯一实际未重跑。实际前1072源/ELF/库/input/flags冻结，后6056保护身份同，440个C++/CMake实际后无改；后置仅STOP/2740B真实迟到fixture/42测试/只读源级零操作及本机libm身份反汇编/文档。raw861966B/SHA12a1f95f…07f02、原完整P夹具/全部输入/失败/baseline/外置证据保持，不push/reset/clean；全部实际/读者终态，见CONTACT_OWNED_OVERLAP_EXECUTION_VALIDATION/EVIDENCE_INDEX。

只读最终证明至少39948源级零邻点评估（非编译后libm调用/耗时）；本机glibc2.35零nextafter的SSE分支构造最小次正规并置denormal/underflow/precision，不写errno。下一CONTACT_ZERO_NEIGHBOR_EXECUTION/BUILD在实施前冻结，尚无代码/实测，只能在三状态已置、三异常已屏蔽且原浮点环境合格时考虑等价整数返回，其余仍标准库，须完整CSR/errno/x87/bit及隔离子进程SIGFPE与旧安全回归后唯一完整实测。不能按源级计数/微基准宣称25/50ms通过。

新完整200cell窗/观测发布/交接/命令采用未执行null，旧110−假定50=60<Tc100，source/adoptable/fullgoal=false。原因果全源50ms全部初始化/更新/长失效重捕获/支持包络编码实际输出、及时可达可采用窗/真实四态交接Terminal NMPC及命令plant接触反弹连续驻留恢复/五场景/独立未见controller/失配非对齐/公平baseline仍未验收，原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/接触/GT/仅离线保持，不以WAIT/拒绝COMMIT/安全退出代成功，算法失败非物理不可行证明。


## 14.172 零邻点候选逐位同但完整27.269ms失败，实验隔离未推广

3848039后先冻CONTACT_ZERO_NEIGHBOR_EXECUTION/BUILD，再实现本机固定x86_64/glibc2.35的零nextafter等价路径：仅DE/underflow/precision三状态已置、对应异常已屏蔽且RNE/FTZDAZ合格时返回同一最小次正规位型；其余仍原std。真实libm与候选比较±0/两方向/64状态/四舍入/FTZDAZ/errno/完整CSR及同初始x87状态均过，隔离子进程取消三例屏蔽，双方均SIGFPE，不能消去重复未屏蔽异常。

唯一原275/P/105486行/box/spec/171观测/版本/噪声频域物理先验/旧参考/input SHA407112a9…ff0ca保持，24/1100/550全过，726非计时字段/类型/binary64同SHA00a713ff…8508；617负项证明/upper77/native26/lower12/phase10、7530分解/11329试算/native原负dual0及原1e−9/连续50e−6/同cell4.992744821mm/5mm/.5mm保持。两复制独立Fraction+80位完整报告同SHA1062081c…91a3，是同一读者算法的隔离复制。

完整core27.268933ms>25 FAIL，未显示相对原26.455644ms的完整改善，不据一次差异推平均性能或原语分支成本。DOM127.844480/内部155.113413/含fsync退出216.406001/父264.214595ms、静态绑定5197.114291ms及所有慢owner/原参考/必要编码输出保留。主分区4.679648+21.403781+.119769+1.065735ms闭合，最慢pitch负19.338529ms/Frame16.608077/Backend5.855001/native2.613129/owner外Frame2.730452ms。没有测量编译后原语命中/调用/单项时间，39948源级零评估不是时间收益；固定候选STOP/CLI锁定，不调条件/掩码/平台/门重测，不接完整源/cal/controller，失败非物理不可行证明。

失败后只增加实验编译域宏，候选条件体/掩码/数值完全不变。仅本实验根CMake显式启用，两树实验probe ELF同冻结实测、开发unit同；隔离unit含不同绝对源路径，按同源/实际测试核验，不与开发unit直接混比整体SHA。默认无宏，neighbor汇编同3848039，另新目录原owned probe整个ELF也同3848039、四原核心程序通过且未回放真实输入，故失败原语没有推广到默认路径。辅助unit身份误比诊断保留，未改验收门或实测。

两树34CTest/327GTest、新最终47Python、13旧读者/11旧源安全门及全仓三包791零错误失败跳过通过，另默认FPU三测试通过。1079源/ELF/库/input/flags含libm执行前冻结、7304实际后保护身份同；443个C++/CMake后仅interval.hpp/CMake作用域隔离及说明改动，其余441同。STOP/2856B真实迟到fixture/完整十二owner/默认未推广证据和raw861966B/SHAa42469ef…9cdb7f全部保留，作业全终态，详见CONTACT_ZERO_NEIGHBOR_EXECUTION_VALIDATION/EVIDENCE_INDEX，不push/reset/clean/删证据。

只读原3848039编译score符号0x618e0/0x232确认operator new/memmove/delete，原1100初始化与9610成功负族试算至少10710次进入非空残差分配；仅是分配请求证据，不是耗时承诺。下一CONTACT_SUPPORT_WORKSPACE_EXECUTION/BUILD已实施前冻结，尚未代码/实测：7槽前n残差同序、复用原candidate和Expansion输出、严格赢家独立拥有，原返回接口/QR/全部浮点次序不变，异常无陈旧valid，不启用失败零宏。须新旧回归/两树构建/791/唯一完整原25/450等门及726逐位同，不沿未测热点无限微优化。

新完整200cell窗/观测发布/交接/命令采用未执行null，旧110−假定50=60<Tc100，source/adoptable/fullgoal=false。原因果全源50ms全部初始化/更新/长失效重捕获/支持包络编码实际输出、及时可达可采用窗/真实四态交接Terminal NMPC及实际命令原plant接触反弹连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍未验收，原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/接触/GT及仅离线保持，不以WAIT/拒绝COMMIT/安全退出代成功。


## 14.173 原支持工作区复用逐位同，完整25.347ms仍失败停止

d1f7fc0后按先冻CONTACT_SUPPORT_WORKSPACE_EXECUTION/BUILD实现test内score残差7槽前n承载、每组candidate与21槽Expansion复用、正项只读原族ids、严格赢家复制独立拥有并清旧signed。旧返回接口调用同一展开实现，复用入口先撤销valid，非别名清空，unsupported/overflow为空无效，坏shape/nonfinite/别名抛错无旧资格。原动态Eigen QR/算式次序/族叶顺序/P/q/rhs/box/strict/native/版本/失败锁存/12owner及原参考重叠不变，未启用失败零宏，生产控制和solver不改。

唯一原input SHA407112a9…ff0ca、275/P/105486行/spec/171观测/物理噪声频域先验/旧参考保持，24/1100/550全过，726非计时字段/类型/binary64全同SHA00a713ff…8508；617负项证明/6570准备/9610试算/0拒绝、upper77/native26/lower12/phase10、7530分解/11329试算/native原负dual0及原1e−9/连续50e−6/同cell4.992744821mm/5mm/.5mm保持。两复制Fraction+80位完整报告同SHA8c2f6001…49702，是同一独立读者算法的隔离复制。

完整core25.346905ms>25 FAIL，距门.346905ms，不因接近门限放宽或重跑。相对原默认26.455644ms只报告本次减少1.108739ms约4.19%，不是平均/分布/WCET。DOM128.916761/内部154.263666/含fsync退出216.640771/父264.283568ms、静态绑定编码fsync5363.408333ms及所有初始化/慢owner/参考/实际输出全留。主钟4.660507+19.514870+.113955+1.057573ms闭合，原完整200cell参考4.756050ms重叠付费；最后完成pitch负起7.098720/终24.175377ms、持续17.076657/Frame14.558243/Backend6.024259/native2.649736/Frame其余8.533984/外Frame2.518414ms。z正持续17.586022ms更长但结束22.362701ms更早，不能取最长持续冒充关键路径，不能并行相加或把未分解差值称QR/IO热点。

原score已编译确有new/memmove/delete，新score函数无operator new/delete，原1100初始化+9610成功负族试算至少10710次非空残差分配被消去；21槽跨成功失败复用保持原存储地址。该明确工作消除仍未满足完整门，固定组合STOP/CLI锁定，不调容量/容器/Eigen/顺序/线程/安排/精度/门重测，不接完整源/cal/controller，算法失败非物理不可行证明。

两树34CTest/332GTest，新最终47Python、13旧读者/11旧源安全门及全仓三包791零错误失败跳过通过。新增8GTest含5000组2/7维独立有序map逐位、旧返回接口同、21槽/重复行/±0/unsupported/overflow/坏shape/非有限/别名失效与恢复、两叶正负切换/三组/新代改P及旧证明独立拥有；旧eager/deferred/initial/completed/strict/版本时钟/陈旧乱序/FTZ/solver失败/超时/拥有生命周期/坏参考十二前缀与双失败保持。初轮Python三旧对照漏环境未启动的日志保留，补齐BUILD/环境后42，再加真实失败fixture两树47通过，算法/门不改且实际未重跑。

执行前1089源/ELF/库/input/flags/link含本机库身份冻结，后9970保护身份同；446个C++/CMake实际后全部逐字节同，后置仅STOP/2764B真实迟到夹具/测试/只读账本/文档。raw861966B/SHA0fe9cec1…539ac3、全部原输入/失败/冻结baseline/外置证据保留，全部作业终态，见CONTACT_SUPPORT_WORKSPACE_EXECUTION_VALIDATION/EVIDENCE_INDEX，不push/reset/clean/删证据。

停止这条微优化路线。下一CONTACT_CAUSAL_WORK_REQUIREMENT_AUDIT/BUILD已实施前冻结，尚无代码/执行，只读原完整251/47657流/逐worker真实钟与冻结代码依赖，闭合2738支持/290LP、cap992/124、余1746/166未分解范围和49/50ms/全部初始化重捕获/必要编码实际输出。原CPJ源193最后95.515614ms>50、新670/200cell未请求，不能把本次25.346905与另一执行拼成实测完整源、把14MB夹具DOM当原因果P更新时间或凭差值继续猜热点；先有明确可消除义务再另冻有限源内方案。

新完整200cell窗/观测发布/交接/命令采用未执行null，旧110−假定50=60<Tc100，局部cell非连续可采用可达窗，source/adoptable/fullgoal=false。原因果全源50ms全部初始化/更新/长失效重捕获/全部支持包络必要编码实际输出、及时可达采用、真实命令四态交接Terminal NMPC/原plant接触反弹连续驻留恢复及五场景/独立未见controller/失配非对齐/公平baseline仍未验收，原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/接触/GT/仅离线不变，不以WAIT/拒绝COMMIT/安全退出代成功。


## 14.174 原因果工作全流闭合，性能推广仍停，分离具体未知量后再改源

0939051后按先冻CONTACT_CAUSAL_WORK_REQUIREMENT_AUDIT/BUILD实施纯Python只读审计，未改共享C++/默认源/solver，未启动worker/观测/LP/controller/新窗/caltest。原十二worker×251=3012分区帧、47657记录/全部275当前P/spec/171样本/版本/原独立数学报告与历史流SHA闭合；每帧整数纳秒分段和等于taken−scheduled。两份同算法复制报告3270218B/逐字节同SHA463e747eed678a641f31a6b2253b50151081c23d9364aa81edd29082e5701a7e，不称两种算法。

原193最后roll owner2/count3完整父解码95.515614ms>50，49/50ms前5/12及6/12；原全部3012中286 computed/295父decode超50，全部251发布中16次H0超50保留。1929初始化步骤含十二份100及yaw250重捕获，不能并行相加；原parent12663.107953ms/startup19.674871ms保持，200..246长失效/247..249新代不足4样本/250新代初始化保留。原新670/完整200cell均未请求，钟为null，不填0，不与另一事务25.346905ms拼成实测完整源。

按原控制包/唯一cap叶和冻结两个调用点逐owner闭合：275当前叶6向1650支持，272 harmonic叶4向1088支持，总2738/290native；cap事件992/124，另96次系数支持无cap变化。总余1746/166不能整体称current LP；关键roll owner2的29harmonic叶cap全覆盖，故174次当前支持/34次native可分，但其独立时间未知。原predict84.654809ms减cap已测25.595586ms不代表current/JSON/QR成本，所有未知项仍null。

冻结依赖图核实certificate_record更新emitted_rows并构造原版本稀疏行池，随后同步sink，之后才提交cap及RHS版本；延后构造再读可变对象会混版。current六次支持后才Taylor参考/193完整P捕获与散列/computed，编码输出在其后。coefficient numeric_point确有复制且worker callback拒绝coefficients，但augmented_problem/ProposalView.problem是const引用，不是每次全P副本，不能捏造复制收益。14MB必要cell夹具DOM来自另一事务，不能当该原因果P更新时间。现有数据未隔离足够可消除成本，性能推广决定STOP。

历史清单19输入中17有原SHA，receipts/publications两个附属jsonl未入原清单的缺口保留。本次审计前首次固定其SHA616b0e26…475fe/248d5225…6d597，不称20261024已记录、不回填清单；全部publication payload同历史hashed clock，clock仅另加post-flush时钟，193 receipt每owner逐ns同原cost_diagnosis，其余帧与原钟因果闭合。初轮读者在全流前错误要求pre/post-flush全对象同一，两失败日志和初冻源保留；查原run.py后加三schema测试、重冻reader_repair再两份全流过，不改原数据/钟/49或50ms门。

两树最终20Python、13旧读者/11旧源安全门及全仓三包791零错误失败跳过通过；1764B真实停止推广夹具防止删慢帧/初始化、null当0、错分native或审计通过当源资格。1079初冻/1079修复快照/11310保护身份留存，成功后核心audit.py同修复冻结版，后置只有fixture/测试/只读调用推导/文档；全部原源/输入/钟/失败/冻结baseline/外置证据不变，作业全终态，见CONTACT_CAUSAL_WORK_REQUIREMENT_AUDIT_VALIDATION/EVIDENCE_INDEX，不push/reset/clean/删证据。

下一CONTACT_CAUSAL_COST_DIAGNOSTIC/BUILD已实施前冻结，尚未代码/执行：原冻结源外置副本只加一次有界分段诊断，分当前/系数原r.total_s/native及result_json/certificate_record/同步callback/emit的wall/thread CPU，嵌套不相加，原12分区/周期/数学/物理/失败/完整251不改，父不发frontier/merge；原默认源仍STOP，不拿插桩速度授25/50ms或窗口资格，不调粒度/线程/门重跑。只有同次明确分段再冻一项有限源内方案，否则停止日志/表示优化，不能无限猜热点。

完整源50ms所有初始化/更新/长失效重捕获/支持包络必要编码实际输出、及时可达采用新窗、四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复、五场景/未见controller/失配非对齐/公平baseline仍未验收。新窗口/发布交接采用未执行null，旧110−假定50=60<Tc100，必要cell非完整可达可采用窗，source/adoptable/fullgoal=false；原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/接触/GT/仅离线及全部旧STOP不变，不以WAIT/安全退出代成功，算法失败非物理不可行证明。


## 14.175 有限原因果分段保持原数值，支持求解主导，停止日志微优化

aa3d758后先冻CONTACT_CAUSAL_COST_DIAGNOSTIC/BUILD，只在原源外置副本插入RAII wall/thread CPU整数ns和两原支持调用点计数/已有r.total_s整数累计；predict与初始化分列，binary64→ns位运算下取整每项累计误差小于调用数ns，不新增FP算术，源码数学插入可逐字节移除还原。仓库共享C++/默认源/solver不改，12分区/单线程/原周期/物理噪声频域先验/原求解profile保持，父不发frontier/merge/控制。

唯一真实251/13进程exit0、零异常丢帧，原47657记录/275P/spec/171样本/版本、全部251数值事件/失败/代际逐类型/float bits同原，只排原封闭计算时钟/pid及新增诊断。两同算法复制报告10174498B/逐字节同SHAc0ee58da83fd1e4d23d422fe98a3f80d777d729e29235122469cce79f08de83f。193当前1650/165native、系数1088/125native，总2738/290；cap事件992/124，未记录96系数中1native，因此此前余166为165当前+1系数，现在有实际调用点证据，不回填另一运行成本。

本次最后完成roll owner1/count3，完整92.502072ms=.299702排队+79.967218 receive→computed+12.235152 computed→父完整解码。原predict77.344261ms，当前支持30.074866/系数22.717904ms；native prepare1.484732/solve26.022680/certify5.101032ms包含在支持总时长中。result_json1.261006/certificate_record8.277032/callback体9.665162ms，event_emit5.832545ms已包含在callback，不能重复相加；worker尚未分解7.971248ms不称单一热点。snapshot在computed后、该包emit前，后续费用由真实父钟覆盖、未测子项保留null。

支持总52.792770ms本身>50；仅已测JSON/证书/callback免费则完整仍73.298872ms，连其与后续传输都免费，worker仍60.764018ms>50。保持其它观测不变的反事实账本不是新运行/下界/资格；准备仅1.484732ms更不足解释缺口。故停止日志/表示/准备分配微优化，回到支持计算义务，不再加诊断/调codec或线程找热点。原旧95.515614ms和本次92.502072ms属不同执行，不推统计加速/分布/WCET，不拿插桩成绩授25/50ms源资格。

所有3012分区帧/1929初始化step/完整重复Builder/200..246长失效/247..250新yaw代际保留；362 computed/367父decode超50、22次慢H0全留，startup19.381513/parent12666.145856/launcher12750.085812ms和24205564B原始压缩流/实际编码flush/fsync退出付费。新查询/merge/完整200cell未请求，钟null不记0；没有新窗口/交接/命令采用或接触结果。

两树21CTest/206GTest、最终24Python、旧9模块及全仓三包791零错误失败跳过通过。新增8GTest覆盖四舍入/FE flags/CSR/errno、整数转ns/异常/phase恢复/嵌套/溢出/无native/未知输出，Fraction独立核13192位型全指数边界/符号/随机；SHA/唯一锚点/插入可逆/保护原输出/禁止Popen的运行导入及1788B真实反例防止漏样本或假资格。既有2/7维/原源/codec/非有限/错序错代/solver失败/超时/重捕获安全门保持；单元用既有合成native，读者自身零LP。

归档运行源码仅存入口CMake，首次配置失败原留；按实际前Git91eed4f恢复18上游CMake与2旧矩阵/来源后完整旧测试通过，float宏混double测试编译错误改显式double数组。首次launcher在缺CPJ parser的import处退出，actual/worker/观测尚未开始；从同一Git补481缺Python，导入禁止进程单测通过、重冻runtime_repair后唯一真实251。全部116已有源/构建/fixture文件逐字节同两树通过版本，无数学/粒度/门变化或原源重跑。初冻1224文件/13714保护身份和609修复文件保留，实际后原数据/CPP/ELF/输入/证据同；450仓库C++/CMake及插桩CPP实际后全同，后置仅STOP/fixture/测试/只读分析/文档，所有作业终态，见CONTACT_CAUSAL_COST_DIAGNOSTIC_VALIDATION/EVIDENCE_INDEX，不push/reset/clean/删证据。

下一CONTACT_FEASIBLE_BASIS_PRIMAL_FALLBACK/BUILD已编码前冻结，尚未实施/实测：Session已有warm并非新池，只在原槽缓存/原primal候选不可用时，对既有warm_rows用原prepare在当前完整P数值复验，合格再交已有primal接口，默认false/原预算/证书/失败门保持。先单元/旧源安全/两树/791，再固定原最终275P/2738方向同冷槽成对必要门（1e−9质量/native50%/完整25ms父450ms），不得把最终current P上的系数方向当实际cap前旧RHS、与旧warm290比源速度，失败不调参重跑；过后才另冻原因果集成/新P物理重建及共同参考窗口资格。

完整源50ms全部初始化/更新/长失效重捕获/支持包络必要编码输出、及时可达可采用新窗、四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复、五场景/未见controller/失配非对齐/公平baseline仍待验收。旧110−假定50=60<Tc100，必要cell非完整可达采用窗，source/adoptable/fullgoal=false；原约5m/30s/5mm/Tc100/39或42/solver/接触/GT/仅离线和旧STOP不变，不以WAIT/安全退出代降落成功，算法失败非物理不可行证明。


## 14.176 当前P可行基回退仍失败：质量变宽、冷基线超时与完整成本全保留

88a49de后按先冻CONTACT_FEASIBLE_BASIS_PRIMAL_FALLBACK/BUILD实现test-only QuerySlot显式默认false参数。仅自身缓存/原primal路径不可用时，对同一Session既有warm_rows用原prepare完整当前P复验，有限/满秩/原numeric1e−9可行才交已有primal接口，否则原回退；没有新池/扫其它槽，不改原约束/单位盒/100pivot/ROBUST HPIPM100iter/四1e−9/失败锁存/FP/生产或控制资格。

原193完整275P/105486行/spec/171样本/噪声频域先验/参考1009.65重新绑定同SHA407112a9…ff0ca。固定每模型冷槽系数4向+当前6向要求2738，系数也用最终current P，明确非原因果cap前旧RHS、不与旧warm290比加速。默认模式原CPU1s终止exit−9，2472完整query后truncated payload/原5046272B流保留；完整native/core未知null、前缀1073次native，父1019.296717ms。候选2738完成/513native/2738检查2097转移，完整core649.204558ms>25、父668.643237>450；父含导入/配对输出/退出1699.814932ms。没有续跑基线/删慢样本/调预算或重测。

两份同算法隔离独立Fraction+80位报告各3342790B/同SHAc50c80d57574888d6a91d6ea22e3f9ea14d7fa5998a698a490b52449f958ba6b，全部5210完整记录当前原行非负消费乘子/full rhs/box外向残差/原方向/版本/预算有效，但完整成对pass_math=false/complete_pair=false。共同2472前缀36个新U超原相对1e−9质量门；首query45/model5差2.4953567573371416e−8，最大query849/model85差2.0405907382760324e−7。有效外界仍非紧致性成功，native50%完整门null，不以截负巨大界、前缀、数值停机或调用减少授成功。固定候选STOP/CLI锁定，不调warm/槽/行/秩/精度/预算/线程/门或重跑、不接源/cal/controller。

两树35CTest/340GTest、14新Python、各13旧证书模块363/11旧源模块207项、全仓三包791零错误失败跳过。2/7维自身优先/跨方向可行转移/append与RHS全行重验/非法输入原子性/对象隔离/defaultfalse差分及旧源stale/nonfinite/错序错代/solver失败/超时/恢复门保持。16384B真实完整P/query45/两个实际证书与停止摘要夹具防止过拟合门/null当0/截断漏记/模块通过冒充源通过。

事前1102冻结文件/600仓库CPP及14472旧保护身份留存。GTest同一行两个throw宏编译错误、首次缺lib路径、全仓未source导致ament导入失败均保留，修正测试/原环境后通过。初冻copyfile漏执行位，execve在任何模型/查询前失败，0B空流和原失败副本保留；copy2同SHA建立runtime_ready、核X_OK后才唯一真实成对。读者后置增加CPU截断完整前缀处理而不改原proof/门/数据；C++/ELF实际后同，后置仅读者失败语义/STOP/夹具测试/只读账本/文档，见CONTACT_FEASIBLE_BASIS_PRIMAL_FALLBACK_VALIDATION/EVIDENCE_INDEX，所有作业终态，精确本地提交不push/reset/clean/删证据。

下一CONTACT_SUPPORT_WIDENING_AUDIT/BUILD已代码前冻结，尚未实施：只读36实际差异，精确拆分及稀疏满秩基的全行KKT核对，保留未知/截断null，不调用LP或给该候选换warm补救。新完整连续窗/观测发布/交接/命令采用未执行null，旧110−假定50=60<Tc100，source/adoptable/fullgoal=false。完整源50ms所有初始化/更新/长失效恢复/支持包络必要输出、及时可达可采用窗、实际四态交接Terminal NMPC命令原plant接触反弹连续驻留恢复及五场景/独立未见controller/失配非对齐/公平baseline仍未验收，原约5m/30s/5mm/Tc100/39或42/solver/接触/GT与仅离线保持，不以WAIT/安全退出代成功，算法失败非物理不可行证明。


## 14.177 36个变宽证书精确闭合，右端项主导，最终基不能从请求停机标签推断

2bbb0d8后按先冻CONTACT_SUPPORT_WIDENING_AUDIT/BUILD实施仅Python只读审计，原275P/105486行/spec/171样本/参考/物理噪声频域先验/input SHA407112a9…ff0ca、原两个CPJ和数学报告c50c80d5…58ba6b身份不变。默认2472完整记录后截断与候选2738全留，缺失266及baseline完整native/core继续null；不调用LP/producer/GT或重跑原语。通用Fraction消元复用旧文件但未执行Bernstein模型。

两个同算法隔离报告205366B/SHA5656c93c9156d2383c5980a3f7bb10537fea996e0071daf38dcf3c50f6ac3fd8逐字节同；全部36消费证书与分量差精确闭合，36旧稀疏证书均变为新完整后端dual。rhs贡献92.88143265%～99.90246038%，残差差2.340264466e−12～5.784889080e−10、padding差−7.688479595e−14～3.609370140e−11；同证书代数反事实中，即使候选residual/padding均免费，36/36仍超原质量门。raw native负乘子0，不将负截断、舍入优化或有效大外界称成功。

36旧证书基均精确满秩/λ≥0，Fraction解B x=b/Bᵀλ=q及独立80位LU、全原行与unitbox核过；27点严格可行/满足KKT，9不严格可行。query827的证书基系数顶点最大违反3043.8238795093584，明确不是实际UAV状态、不是最终数值primal。原请求Stop::kNumericOptimum和新请求initial3/Stop::kNumerical属于整个请求；Session保留历次最小有效证书，因此不能将保存证书行当最终pivot。中间轨迹/最终基未记录，保持unknown，不由标签猜数值根因。27项可证该原P支持最优值，9项缺此证明；全部非负上界仍有效，不能推物理不可行。

新增19Python覆盖2/7维精确KKT、全行/box、真微负λ不截断、精确秩缺与缺行unknown、错rhs/版本/q、缺原36/记录、null伪0/时钟/资格误推及真实首45/最大849/证书基反例827；48788B三原P夹具保留。两树19新+23旧读者、全仓三包791零错误失败跳过，C++未改。初单元证书来源假设错误的失败原留，只修测试；空间满使首次夹具写入及4依赖项失败原留，将旧checkpoint review的42MB原样外置并保留原路径链接，1573内容/权限/链接逐项同，没有丢证据。

首次只读两报告仅有内部时钟，后另固定父包装器并禁止child Popen，补完整费用的两份报告仍全同；全部是只读复核、非跑源/挑性能。内部含import/输入/数学/必要输出fsync3.368991527/3.392804700s，父含退出3.400879917/3.424845971s，不是源/控制或可消除成本。审计数学代码自初次执行后未变；原测试SHA快照在测试变更后据已知字面逆变换严格匹配重建payload并明确后置物化，不伪称当时已存。600仓库CPP/15962旧保护身份及所有旧失败/基线/输入/流/证据保持，见CONTACT_SUPPORT_WIDENING_AUDIT_VALIDATION/EVIDENCE_INDEX，全部作业终态，本地精确提交不push/reset/clean/删证据。

该有限审计完成，旧候选649.204558ms/36质量失败/CPU截断与STOP保持，不借审计过门开放源/控制。后续仅NEXT：先完成面向全时间窗的函数型非负证书理论/构建与完整工作量门，尚无新合同/代码/实际结论。完整源50ms/全部初始化重捕获/连续包络实际输出、及时可达可采用新窗、真实四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍未验收，新源发布交接采用钟null，旧110−假定50=60<Tc100，source/adoptable/fullgoal=false，原约5m/30s/5mm/Tc100/39或42/solver/接触/GT与仅离线边界不变，不以WAIT/安全退出代降落成功。


## 14.178 函数型支持前置门否决单独C预计算：已有缓存、正部界变宽及源成本空间不足

dae04a6后先冻CONTACT_FUNCTIONAL_SUPPORT_PREFLIGHT/BUILD及ns下取整补充，再新增仅Python前置门。对原完整P/box的有限映射μ=Cq，证明正部权重必须支付全部负部残差；按原1/3反向行完整展开则rhs=Σ[(b−b^-)/2·μ+(b+b^-)/2·|μ|]，残差q−Bᵀμ，β负也不截断或推空。精确实数上它逐q重写已存在complete_signed，不增加约束/方向信息；binary64累计差异保留，不假称位型同一或反推未存C。

原input407112a9…ff0ca/275P/105486行/spec/171观测/参考、completed-family raw9526e49d…6c3c/726记录及独立完整证据8c2f6001…49702不变。全部24组/617负项证明的q/版本/原反向恒等式/实际stored权重/full rhs/box残差及函数等式核过。正部rectified在566项上超原1e−9紧致性门，分轴最大z 1.0707425585824473m/roll 1.2208840119221374rad/pitch .9800426093788656rad，跨通道数值最大不能当米，最大减小仅z 1.419184485473373e−13m；有效非负外界不等于紧致或窗口成功。补回反向行的函数等价原展开，不授新的连续范围或源资格。

冻结实际源码确认原Frame按family/leaf存Q/R、后q复用三角解，QuerySlot已有槽逆inverseᵀq，不能假设每时间点重做同矩阵。原同次原因果关键roll owner1/193完整92.502072ms，支持52.792770、47native32.608489；只换C/表示、原native业务不变，即使全部非native支持免费，登记账本72.317791ms，保留原300ns支持下取整误差的最乐观值72.317491>50。只免current仍62.427206；全支持免费其余39.709302，新全部支持名义预算10.290698。只是同次反事实，非新运行/未来运行下界/统计或WCET；按前置门尚未识别足够收益，独立C预计算/表示路线STOP，不实施昂贵新原型、调旧精度/行序/线程或重跑。

首次两同算法复制报告各1155837B/SHA48fe3adca8ca29994f14952055a953b5a940c367a5a92725177ad167676853d7原留；补每轴单位的最终两报告各1157166B/SHA6784330dd572846721cb1cf2ee34b84895c8b7c91dd7bdae2b6d8b49c69d30d1逐字节同，全部原字段与证明/机会门计算AST相同，内层Popen禁止，零LP/producer/GT/旧真实重放。父含import/全部输入/数学/必要编码输出fsync/退出5.253534140/5.254660797s，内部5.206885957/5.207758724s，非源费用资格。单位修正的两父钟5.242882276/5.195415835s全部保留；两树19新Python/48旧独立reader类及全仓三包791零错误失败跳过，25456B首个/最大真实变宽P夹具保留。600 C++及16126旧保护身份、全部失败/冻结baseline/原输入/流/外置证据保持（状态文档更新除外），数学源码实际后未改，初14测试追加4回归后按原SHA恢复冻结文本并明确后置物化时间，全部进程终态，见CONTACT_FUNCTIONAL_SUPPORT_PREFLIGHT_VALIDATION/EVIDENCE_INDEX，本地精确提交不push/reset/clean/删证据。

下一CONTACT_DEMAND_PUBLICATION_NECESSITY/BUILD已代码前冻结，尚未实现/实测：原模型owner分区，以当前/未来联合需求发现替逐叶current发现，原族/box无发现1088系数提案、全200cell新算外包及整个[0,.16]物理弦交集，改变实际业务而非新C缓存。只有原数学/物理、完整run160且增50、core25/父450/最大owner10.290698/native60固定必要门全过才另冻真正原因果源，不能直接接cal/controller或用旧275散列代新P。新源仍须全部初始化/更新/重捕获/支持包络实际输出50ms、新RHS全物理重建、真实发布交接命令采用剩余长度与当前状态可达性，四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复及五场景/未见controller/失配非对齐/公平baseline未验收；新窗/发布/交接/采用钟null，旧110−假定50=60<Tc100，source/adoptable/fullgoal=false，原约5m/30s/5mm/Tc100/39或42/solver/接触/GT及仅离线保持，不以WAIT/安全退出代成功，算法失败非物理不可行证明。


## 14.179 无发现系数提案入口及原193 owner身份已验收，完整必要事务未执行

4e8a44f后按代码前冻结CONTACT_DEMAND_PUBLICATION_NECESSITY/BUILD实现共享Frame::proposal。只消费当前原P/版本的已发现行族及unitbox，精准提取原solve的QR/完整负项展开试算，不建新C/逆/池；每族原行非负权重/full rhs/外向残差认证后逐证书比较，族不足保留真实box。无oracle/下界回调，不新增族/点、不消费solve组号、tight=false/lower=-inf（导出null），不能证明非空或恢复失效。版本/shape/有限性/FP/stale/回退/deadline锁存、拥有寿命及原默认solve保持。

prepare只读原193 assigned/population/原leafid/时钟，全部275恰分原12模型owner，数量1/1/32/31/31/1/30/30/29/30/30/29，不按活跃位置重取模。原完整input407112a9…ff0ca、独立报告1248b0cc…17997和全部12流SHA同；映射7f68ab1563bc4e0839de3ee885fec7dee27f4583b2ebcb128c81b04adc127021，不输出cap/旧基/λ/点/旧误差界。首次提取后独立确认原散列，CLI随后补同样强制门，原映射不改；无LP/源或原停止事务重跑。

两独立复制各35CTest/352GTest（20新）、15新Python、13旧证书363+11旧源/时钟安全207项无失败跳过；Fraction读者两份为同一独立算法。原默认旧ELF与两新ELF以2/7维各3叶/6组合成对照，全部非计时字段/计数/binary64位型同；全仓三包791通过。首次GTest同一行异常宏标签冲突与zsh加载bash环境失败日志保留，修正测试排版/显式bash原设置后通过，未删失败或调数学/成本门。源码/两ELF/原库/输入/全部日志及原保护身份见CONTACT_DEMAND_PUBLICATION_PRIMITIVE_VALIDATION/EVIDENCE_INDEX，精确本地提交不push/reset/clean/删证据。

该前置模块通过不等于完整必要事务通过。当前/未来联合组、本次200cell Taylor/整个[0,.16]物理p/v/a弦交集、1088系数提案和完整编码输出执行器及独立读者尚未完成；固定193实际事务未运行。新完整run/增长/core/parent/最大owner/native总数及真实发布/交接/采用钟null。原160ms且增50ms/core25ms/parent450ms/owner10.290698ms/native60/CPU1s父3s/失败STOP门不变；全部必要门过后才另冻真实原因果集成。完整50ms源含初始化/更新/长失效恢复/全支持包络输出、可达可采用窗、四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复及五场景/未见controller/失配非对齐/公平baseline均未验收。source/adoptable/fullgoal=false，旧110−假定50=60<Tc100，原约5m/30s/5mm/Tc100/39或42/solver/接触/GT/仅离线及所有旧STOP保持；唯一下一入口NEXT，不以WAIT/安全退出代成功，算法失败非物理不可行证明。


## 14.180 联合需求完整必要事务在两局部紧致性及失败前缀成本门停止

1ce5e63后按先冻CONTACT_DEMAND_PUBLICATION_NECESSITY/BUILD实现原12模型owner的当前/未来p/v/a联合发现、原严格点/phase/非负原行族、1088无发现系数提案及本次200cell物理函数外包/比较执行器。全原input407112a9…ff0ca/275P/105486行/spec/171观测/噪声频域先验/共同参考与映射7f68ab15…127021保持，不借旧λ/基/点/GT作producer输入、不启用已停feasible_transfer。逐owner独立新CPJ逐记录flush，主流读回合并，所有输出成本付费并保存异常/终止前缀；主magic也在core起点后编码。

源/ELF/全部实际库/装载器/input/映射/flags/两读者事前冻结后只运行一次固定193，CPU1s/父3s未触发，native退出1为ENDPOINT_NOT_TIGHT。12owner全终态，10完整/2失败。原axis2 owner0当前负速度组间隙9.570632781077948e−9m/s，原axis4 owner2当前正roll位置组2.575667712098606e−9rad，原非负支持证书及严格当前P下界都有效，但未过原1e−9·max(1,|L|)。全部已记录3566证书/full rhs/box残差/版本与严格点/物理字段由两个同算法隔离读者核过；223604B报告SHA568a9e7fcb29ccb05acd0a36cf7c4957e0d29efb8885439c6b9a1a432e9488f7逐字节同。113非零组中111紧致/2不紧致，另12解析零；摘要groups108仅10完整owner。288upper/82lower，25upper native+33phase=58实际native，系数844/1088。完整协议所需调用/完整新窗未知，不能用58宣称native60门过或与旧warm290比速度。

档案decode/验证137.377248ms，native内部195.884901ms，已执行到失败输出的core58.507653ms>25；join55.651952ms，最长axis5 owner2完整业务54.175026ms>10.290698。runner247.210119ms、完整父含进口/身份验证/启动/全部fsync/退出315.730592ms≤450。只是一条固定已见失败轨迹，不是完整协议费用、统计加速或WCET。缺244系数/578端点证明、完整200cell及baseline比较未执行，run/增长/真实延迟可用长度均null；发布/交接/采用钟null，source/adoptable/fullgoal=false。主流2459375B/SHA18a8967cb0b1d208d4b667f211b55a245f4c51db8305c67727a7a56b844b546f、12原流2457507B及全部原输入失败基线保持。候选STOP、CLI拒绝再跑，不放宽门/调.16/网格/族/秩/精度/预算/线程，不接源/cal/controller。

两新空build各36CTest/365GTest，主程序magic计时边界精确重编及拒绝参数测试后实际前36新Python各通过；实际后STOP/24556B两真实完整P/q/非负证书/严格有理点/失败账本夹具回归，各42新Python通过。两树旧13证书363+11源/安全207=570及原三包791零错误失败跳过。首次JSON重载编译、零半径合成规格原门拒绝、Python路径污染及mtime旧对象失败全部保留；以两个全新空目录重建，不拿混合版本过门。实际后C++/ELF/原P未改，仅加CLI STOP、只读失败回归和文档；原保护身份/全部日志与证据见CONTACT_DEMAND_PUBLICATION_TRANSACTION_VALIDATION/EVIDENCE_INDEX，精确本地提交不push/reset/clean/删证据。

下一CONTACT_GLOBAL_PHYSICAL_PUBLICATION_PREFLIGHT/BUILD已代码前冻结，尚无代码/报告：先查局部失败的同轴全局必要性，被严格全局L支配不删模型；必要时核实际原行基的精确全行见证，不搜基/投影/截负。再只读核固定物理弦函数的逐cell限制、端点积分导数/物理a、完整200cell和真实业务/成本机会，并查原实际UAV状态身份及必要可达时限；缺失unknown，不能拿160ms静态外包代可采用窗。只读audit不调用LP/producer/controller，不重跑旧候选。完整50ms原因果源含初始化/更新/长失效恢复/新P/RHS/全部支持包络/实际输出，及时可达可采用窗，四态交接Terminal NMPC实际命令到原plant接触反弹连续驻留恢复及五场景/未见controller/失配非对齐/公平baseline仍待验收。原约5m/30s/5mm/Tc100/39或42/solver/接触/GT/仅离线及全部STOP保持，不以WAIT/安全退出代成功；算法失败非物理不可行证明，唯一下一入口NEXT。


## 14.181 全局支持必要性及物理函数前置门取得160ms数学窗口，真实源与控制资格仍未知

从da9912d/feature分支实际核HEAD/status后继续，旧检查点已提交而跳过重复。CONTACT_GLOBAL_PHYSICAL_PUBLICATION_PREFLIGHT/BUILD在代码前冻结，仅新增Python只读模块，强制绑定原input407112a9…ff0ca、owner7f68ab15…127021、最新actual18a8967c…b546f/报告568a9e7f…9488f7和旧completed raw9526e49d…6c3c。旧input与当前input逐字节同，原275P/105486行/unitbox/spec/171观测/频域/幅值/噪声/先验/二次参考1009.65保持。先重算全部原3566证书/严格L/失败/费用并与旧报告全等，再核旧完整证明，原ID/版本/q/常数逐一绑定当前τ0及旧同P τ.16的1100正负位置证书，不混约束/参考或调用LP补缺。

两个局部失败均不决定对应全轴支持：owner2当前负z速度U被owner3严格L支配，全局gap6.417262554681002e−14m/s；owner8当前正roll位置U被owner6严格L支配，全局gap4.172096695898020e−14rad，均过原1e−9。24个全局位置请求全部紧致。只说明下一全局需求可省掉这两个局部额外收紧，原逐owner协议及58.507653ms/54.175026ms失败、844/1088系数/完整新窗null全部仍STOP，不删模型或恢复旧invalid Frame。实际基Fraction求解因全局已支配而不需要；通用精确消元只在2/7维单元反例核过，不冒称取得新实际点。未搜索旧K6/三段、基、阶数、分段、H、网格、精度、线程或参数。

固定H=.16，前32cell每叶真实误差物理弦二次在原cell按端点/解析驻点限制，secant积分给v、原幅值频域给a，再取axis并集；后168cell用本次p0/secant-v0/物理a0联合盒及原J Taylor，不交旧p/v/a缩球。Fraction外向binary64及原四球/脚点5mm/完整200cell重算，baseline完整连续几何也重核。原连续run[0,.11]变为[0,.16]，160ms且增50ms，假定扣50ms后110ms，必要数学机会门通过。155–160ms cell4.992744821464530mm，下一160–165ms cell12.937750116986483mm因后段保守外包不通过，不能推物理不可行。两份同一独立算法复制报告各463537B/同SHA4f07e46b5350d1337254a2d093508ca5967c0bc2fb01e1c75222574094724685，完整cells/run/端点来源及所有残差证据保留；新producer/native/控制未执行，源/交接/采用钟null，source/adoptable/fullgoal=false。

全局位置24是请求定义，不是native调用数；未来完整业务仍1100端点证明/1088系数/275模型健康/全部冷准备/200cell/编码实际输出。旧同次最长owner若phase全免费仍49.935585ms、所有lower免费仍48.957258ms，仅反事实账本而非新运行/时间下界或WCET。新完整core/parent/owner/native与初始化/重捕获/参考及新cap/P/RHS费用未知，原25/450/10.290698ms/native60/CPU1s父3s及因果源50ms保持，不单独推广phase/表示微优化。原193观测/episode/tick/time绑定到预设coasting传感器里程计p=(1.93,−.965,−5)、v=(.2,−.1,0)，其原generator/输入SHA明确；这不是命令驱动plant状态，必要到达时间unknown，不按相同timestamp、预测中心或人工近甲板状态假绑定。GT_read=false，没有用该传感器轨迹伪造可达性；160ms只给保留Tc100的采用总延迟≤60ms必要预算。

两最终复制各26新Python、42旧联合需求及13证书363+11旧源安全207=570回归，原三包791零错误失败跳过；纯Python模块未宣称新C++ producer构建。25324B原P其它owner严格点/full行/非负证明/原局部失败和5mm边界夹具SHA0e3438a6…795394保留。首两读者因线性频域null校验过严中止57.938959720/57.499110443s，失败原留；仅修非谐波schema并先加用例，之后两完整父60.558184408/58.933961996s exit0，含import/输入/全部证书/200cell/状态绑定/输出fsync/退出，Popen禁止/native0，只是只读费用，不是源性能。成功后数学源码未改，仅加实际夹具/4回归。磁盘12MB时旧package build原样外置/var/tmp/aruco_offline_package_build_20261025，2110内容/权限/链接及SHA同，原逻辑路径symlink；未删证据。1401初始保护文件仅实际前修正的两Python变化，旧C++/默认读者/CSV/输入/失败/冻结baseline保持，全部清单见CONTACT_GLOBAL_PHYSICAL_PUBLICATION_PREFLIGHT_VALIDATION/EVIDENCE_INDEX，所有审计/测试作业终态，精确本地提交不push/reset/clean。

有限数学前置门通过后已另外代码前冻结CONTACT_GLOBAL_POSITION_PUBLICATION/BUILD，尚无该producer/实测。原12分区Backend→每轴完整Frame的四个位置需求，24全局请求替132局部p/v/a，完整物理函数导数发布、1100证明/1088提案及全部冷协调/P复制/等待/200cell/输出付费，固定完整必要门一次验收，失败STOP不调参重跑；唯一当前入口NEXT。完整因果50ms/初始化/长失效重捕获、真实时钟及当前状态可达可采用窗、四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍待验收，原5m/30s/5mm/Tc100/39或42/solver/接触/GT/仅离线与所有旧STOP不变；WAIT/拒绝COMMIT/安全退出不能代降落成功。


## 14.182 全轴位置完整事务取得160ms数学窗，但85.295005ms完整core及原owner成本门失败

9df2b4e后先核branch/status/HEAD，原检查点已提交而跳过重复；按事前冻结CONTACT_GLOBAL_POSITION_PUBLICATION/BUILD新增test内组合，原共享C++/默认源/solver不改。原input407112a9…ff0ca/owner7f68ab15…127021、275P/105486行/unitbox/spec/171观测/噪声频域/幅值/先验/二次参考1009.65全部保持。原12分区冷prepare强拥有Axis/私有Backend，每轴按原ID汇齐完整Frame并逐P/spec/版本/方向重绑，最多12并发的固定12准备+6全轴两波；必要P复制/完整验证/等待/线程均实际付费。四个τ0/τ.16位置正负全轴组替旧局部p/v/a业务，原严格L/phase/1e−9和负项完整反向行展开保持，全部1100端点非负原行/full rhs/box残差证明及1088本次无发现系数提案输出；不读归档点/λ/预付当前界、不更新本静态事务P或假称完成下一因果cap/RHS。

本次物理函数逐cell限制/驻点、secant v/原物理a、后168cell联合Taylor及原四球/脚点5mm/完整200cell重新执行，baseline同输入/参考/时间/物理门重算。两空树及前置回归通过后冻结1145源码、ELF、全部库/loader、输入/映射、读者/父包装器，仅运行一次固定193。CPU1s/完整父3s未触发，native/外层exit0，全部24组紧致、1100端点/1088系数全完成；87upper/20lower、23native=11upper-native+12phase。完整连续run由[0,.11]变[0,.16]，160ms且增50ms数学必要门过，假定50ms后110ms；不是实际可达/采用窗或着陆成功。

冷准备汇齐5.194145ms、全部join63.193864ms、DOM150.332707ms、core85.295005ms>25、最长原owner62.462777ms>10.290698，后两成本门FAIL；native内部235.627712ms、runner含全部fsync301.312180ms、完整父含内层import/实际输出/runner-fsync/退出334.442459ms≤450。12owner从各自冷起点到所属轴工作/输出/Backend及P释放结束，包含等待/汇齐/复制，所有慢样本保留，不只计kernel。关键axis5四组Frame.solve合计24.371208ms，若其它免费仍超owner门；全部Frame.solve免费同次最长owner仍38.091569ms，仅反事实非新运行/未来下界或WCET，不能单独改一块后授资格。系数30760族试算/31848认证，超过最终1088证明义务，但未单独计其完整时间，不能凭次数推速度。原QR已缓存，opposite_rows本就查附近±3/四行抵消，不假设全行重复扫描或重做同矩阵来造收益。

主raw1673558B/SHA42fe84cfc118f70f621d2d4528d29fc00fe26627cd83378243f343cf9ff58df7及18个原分区/轴流逐记录flush并实际fsync，所有原流/失败/冻结baseline/输入保持。两个同算法独立Fraction+80位读者逐条核全部原方向/版本/严格点/完整非负证书/200cell/连续run/时钟/计数，报告各156135B/SHA8ddbc0a8d78b92b4d2261f33572f2519d3aa6eaeaf5403ca042413d253339ed9逐字节同，数学窗通过但development_pass=false。读者含import/全部输入/数学/必要输出fsync20.229530793/20.245257987s，Popen禁/native0，非源费用。候选STOP/CLI拒绝再跑，不调H/网格/族/顺序/精度/门/线程重测，不接源/cal/controller。源/发布/交接/采用钟null，H_s0/source/adoptable/fullgoal=false；原193预设coasting传感器身份不等于命令驱动实际plant状态，必要到达时限未知，不用预测中心、同timestamp或人工近甲板状态替代。

两个初始空build各38CTest/379GTest（14新）、实际前17新Python；各570旧证书/源安全+42旧联合需求+26旧前置=638旧Python，原三包791零错误失败跳过。首次缺依赖前缀/JSON insert重载编译错误/将冷ready误当全P健康的用例假设失败均保留并修正。实际前将Backend/P释放纳入轴/owner/core；先核两构建终态再复制修正/新mtime重编/全CTest/Python，不用旧对象。实际后新增25404B当前/未来pitch完整P/q/非负证明/严格点/160ms与成本FAIL夹具SHA5fbacd4d…37dfa，两交付复制各23Python通过；C++运行token/数学读者实际后不改，只有CLI STOP/实际回归和secant Doxygen区间说明的精确字面替换。1403旧保护身份、1145实际冻结源码与原ELF/库/loader/input/map保持，全部日志/外置复制与初次重复copytree拒绝记录见CONTACT_GLOBAL_POSITION_PUBLICATION_VALIDATION/EVIDENCE_INDEX；全部作业终态，精确本地提交，不push/reset/clean/删证据。

唯一下一入口NEXT：CONTACT_CERTIFICATE_COVERAGE_PREFLIGHT/BUILD已代码前冻结，尚无审计代码/报告。先有限只读核当前严格L的合法覆盖、唯一最后已发布位置族的系数及原幅值/product收缩中性、物理函数全span支配的完整业务机会，缺oracle/时序或cap前P则unknown，不借末态winner/L预付producer、不换族/参数救门。只有全部机会门成立才另冻真正新算法，不单独推广某一块微优化。完整原因果源50ms含初始化/更新/长失效重捕获/新P-RHS-cap/连续包络实际输出、及时可达可采用窗、四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍待验收，原5m/30s/5mm/Tc100/39或42/solver/接触/GT/仅离线及全部旧STOP保持；算法失败非物理不可行证明，WAIT/拒绝COMMIT/退出不能代降落成功。


## 14.183 有限只读证书审计：272叶单位置族收缩弱化STOP，物理函数裁剪相等但覆盖业务仍UNKNOWN

f2a00c4后先核branch/status/log，历史检查点已提交不重复；按事前冻结CONTACT_CERTIFICATE_COVERAGE_PREFLIGHT/BUILD新增test内纯Python独立读者，不改共享C++/默认源/solver。原input407112a9…ff0ca/owner7f68ab15…127021/raw42fe84cf…58df7、275P/105486物理行/box/spec/171观测/噪声频域先验/参考1009.65不变。先复核旧两报告8ddbc0a8…39ed9全部1100+1088证书、严格L/24间隙/200cell/原窗与全部时钟和STOP；新审计Popen禁止/native0，不重跑旧事务。

每叶固定最后τ.16正位置proof的原族，独立Fraction精确投影、80位交叉核、所有负项原1或3行完整展开/full rhs及box残差；四系数1088证书有效，但全部272叶至少一个β提案变宽，80叶A_new也变宽，unknown0。ID2/axis2/rev38/family19原幅值.5255883269633344m变.527984994858149m，β从[.3368493569680745,.17813698267669395]变[.725000000000002,.725000000000002]；两个方向退真实unitbox。三个轴最大幅值退化ID2/97/186，最大β ID155。全部为同一当前P上的下一收缩比较，非原cap前P，β不增是对任何parent均中性的充分门；失败不声称所有未知parent均退化。45416B实际完整P/旧新证明反例SHA4a492150…94b1c，固定单族路线STOP，不换族/参数救门。

原已付点/族按真实事件顺序登记并对当前q重算严格L，不用未来最终L/winner；重轴2/4/5端点试算4855/4547/7163，至少734/615/559个被拒证书及逐叶refresh时刻未记录，合法先覆盖和≥85%联合工作减少仍UNKNOWN/null，不用计数补造权重/时钟或LP补账。所有原数学证明和275模型保留。原H=.16的四个p/v二次上界做全span精确支配、相等保最小ID及终止见证链；三重轴构建/链核验833/753/791加各160cell极值，合993/913/951，均≤原12032/11392/11392的25%。前32cell只省函数评估，原a并集和后168cell联合Taylor/J不变；全部200cell精确相等（SHA744fbeb4…6e7e4），原四球/脚点5mm连续run仍[0,.16]，同baseline[0,.11]增50ms、假定50ms后110ms。只是数学工作机会，不能单独证明CPU/owner或完整源50ms通过。

两完整源码复制修复后报告各4439783B/SHA7c1e485e44aa9e73bb8b70fe10fef7ab3f020bf15b2bc960473d9c9c689ab03a；首次两报告也逐字节同。读者含import/输入/原全证书/全部新增数学/编码fsync32.865596220/32.634295280s，非源钟/完整进程退出父钟。首次common.py导入同名冲突保留原失败后改coverage_math；新增混合float/Fraction微差用例先复现差多项式舍入、终止见证拒绝，再在difference先转Fraction根因处修复，真实原系数本已Fraction故四报告同。全部原失败/源码副本/输入/基线/外置证据保持。

两交付复制各26新Python及13旧证书363+11旧源安全207+23/26/42相邻=661旧Python通过，无跳过；原三包等效隔离生产树build/test/test-result791零错误失败跳过。代码前1419文件到数学结束全SHA同，两修复复制1157冻结文件到审计结束全同，随后只加真实夹具/4回归，文档改动显式记录；纯Python没有宣称新C++ producer构建。全部作业终态，完整日志、复现与清单见CONTACT_CERTIFICATE_COVERAGE_PREFLIGHT_VALIDATION/EVIDENCE_INDEX，精确本地提交，不push/reset/clean/删除证据。

完整机会门不成立，原全轴core85.295005/owner62.462777ms及旧STOP保持，不接完整源/cal/controller。唯一下一入口NEXT，已在代码前冻结CONTACT_CAUSAL_CERTIFICATE_LIFECYCLE_PREFLIGHT/BUILD，当前尚无该审计代码或结果：原22槽逆/顶点缓存已存在，但其返回要求primal feasible且dual_ok；同A/q/box下旧非负证书对追加面/收紧rhs是否能按真实过去身份保留须另核，不能由缓存名称猜速度，不能把归档λ预付新producer或把系数一块机会当联合门。完整原因果50ms含初始化/更新/长失效重捕获/新P-RHS-cap/连续包络及实际输出、真实观测/发布/交接/采用钟、原命令驱动状态可达性、四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复及五场景/未见controller/失配非对齐/公平baseline仍待验收。原5m/30s/5mm/Tc100/39或42/solver/物理接触/GT/仅离线边界保持，coasting身份不能代实际plant状态，WAIT/拒绝COMMIT/安全退出不能代降落成功；source/adoptable/fullgoal=false，候选失败非物理不可行证明。


## 14.184 同方向已付证书生命周期有效，但123叶弱化收缩，固定过去保留策略STOP

a25eda8后继续按代码前冻结CONTACT_CAUSAL_CERTIFICATE_LIFECYCLE_PREFLIGHT/BUILD新增test内纯Python读者；不改共享C++/QuerySlot/默认源/solver，不把归档λ预付新producer。原22槽逆/数值顶点缓存已存在，本次只核严格过去最后已发布改变cap/product的四个同q返回；不选历史最优、补未记录96个无变化调用或用193结果倒灌。代码前逐行澄清当前冻结P保留[初始面,中间2n稳定box,追加面]，原稀疏编号不变，只有未增广backend.dual的initial以后加2n；先前新合同误假定移box末尾的原件保留、未进入实际算法，既有直接核全P读者不受影响。

原12owner完整251frame/47657记录、1929初始化step/全部286次owner计划起点到computed超过50ms（含到达/排队，不含其后控制JSON与发布）及原完整source clock保留；每事件时钟/坐标/版本/代次/row_pool初次A和RHS刷新核验，axis3长dropout后247–249新generation1不完整、250仍新代，旧缓存不跨代。后193仅核生命周期/格式/钟，不宣称新代完整P/窗口资格。原frames b983eb64…d5be4/P02dfd5d7…9921f/两报告1248b0cc…17997和全部流按原索引SHA核；当前input407112a9…ff0ca与原275P/key/spec/版本逐项同，原105486保留行/内部box/额外数学unitbox、171观测/噪声频域先验不变。当前原24actual文件对原提交索引b1f6ab1a…b8afa6a逐长度/SHA核，不因另一有效证明就假定是原冻结基线。

全部272叶都有严格过去四个返回，1052稀疏+36已采用backend（所选原backend负分量0），原λ非负/旧完整残差界、当前A位型/版本/坐标/所用rhs不增及新全rhs/box残差经Fraction/80位重核，1088当前证书均有效。未解QR/LP、不做投影/截负/换族；旧完整前P未消费行无法由row_pool补造，whole_previous_P_monotonicity仍UNKNOWN，当前有效不授严格健康、旧primal可行或LP紧致。按同一当前P原外向幅值/product下一提案与真实全族比较，123叶弱化、149叶中性（轴2为40/54，4为38/51，5为45/44），79叶幅值也弱化；非原cap前P，也不猜未知parent。首ID2的frame190/rev36四返回用于当前rev38，A从.5255883269633344m变.527984994858149m，β从[.3368493569680745,.17813698267669395]变[.3376730072998863,.19598009243666792]。三个轴最大A退化ID2/97/186，最大β ID186首β，增307612225447835/9007199254740992。44668B完整当前P/过去原证书/当前证明及ID35中性对照夹具SHAee7e0425…908a3保留，固定策略STOP，不换历史/族或加搜索救门。

两最终独立源码复制报告各12125528B/SHA5f022e8b5f836b8f814ce9578dea863ed8ba0e55814aaeca963478ffc3d6d28d逐字节同，Popen禁/native0，含import/输入/生命周期/当前证书/编码fsync36.203631749/36.335348772s，非源或含进程退出父钟。首次两报告12123297B/6b1f3eec…faa82，补24actual身份核后除新增身份表外所有数学/生命周期内容相同；原报告/源码和代码前错误合同/初次测试失败均保留。实际后数学源码不变，只加实际夹具/4回归。两交付复制各18新Python及363+207+23/26/42/26=687旧Python、原三包等效隔离生产树重新build/test/test-result791零错误失败跳过，所有作业终态；2582初始保护文件中仅显式文档更新，旧共享C++/默认读者/输入/CSV/失败/冻结baseline不改。全部复现/日志/外置证据见CONTACT_CAUSAL_CERTIFICATE_LIFECYCLE_PREFLIGHT_VALIDATION/EVIDENCE_INDEX，精确本地提交，不push/reset/clean/删除证据。

本模块没有新窗口/源/控制运行；原同输入参考200cell数学run160ms、假定50ms后110ms及完整core85.295005/owner62.462777ms失败不变。旧1650 current支持和二次参考、1100不同方向端点/严格L、初始化/新P-RHS-cap/全部包络输出并未免费，原85%联合工作仍UNKNOWN，不能把物理函数裁剪和本次合法λ拼成通过源50ms的实测。唯一下一入口NEXT：先完成不预付旧current/参考的完整原因果查询与共同参考理论/BUILD，当前尚无新算法合同或代码，不延续已STOP复用变体。完整原因果50ms/初始化重捕获、真实发布/交接/采用钟和命令驱动状态可达性、四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复及五场景/未见controller/失配非对齐/公平baseline仍未验收。原5m/30s/5mm/Tc100/39或42/solver/接触/GT及仅离线边界保持，不以预测中心/近甲板人工状态或长期WAIT/安全退出代成功，source/adoptable/fullgoal=false，算法失败非物理不可行证明。


## 14.185 端点共同参考可严格搬移证明，但未延长160ms窗口、不能减少联合族工作

01f13ab后先核status/branch/HEAD，旧检查点已提交而跳过重复；按代码前冻结CONTACT_CAUSAL_QUERY_REFERENCE_PREFLIGHT/BUILD新增test内标量C++参考核和独立Fraction/80位读者，不改共享C++/默认源/Axis/QuerySlot/solver，不重跑已STOP LP/producer。原input407112a9…ff0ca/map7f68ab15…127021、275P/105486保留行/内部稳定box/额外数学unitbox/171观测/spec/噪声频域先验不变，24actual对原索引b1f6ab1a…b8afa6a逐长度/SHA核，先重核原8ddbc0a8…39ed9全部1100端点/1088系数/24严格间隙/200cell/窗口/完整费用及STOP。

从原两个端点误差区间加旧参考、外向得未减名义参考的原源坐标位置区间；该“绝对”不是世界系deck或实际UAV状态，沿原输入语义。固定binary64中点/割线生成a=0仿射名义参考，C++六轴--math-only标量probe与Python系数逐位同，probe始终source/adoptable/fullgoal=false。原q/行/λ不变、精确公共常数差搬移1100原行/full rhs/box残差证书及严格L，24精确gap不变，重新外向编码后过绝对1e−9和原relative门；不截负或用精确中点替实际发布系数。名义参考不是严格可行点或实际UAV状态。

公平baseline由原current绝对p/v/a和J形成同一τ三次误差多项式，逐原200cell核端点/导数实根（80位区间sqrt），避免两个时间区间重复相加；原参考直接baseline包含于旧Taylor外包且仍110ms。候选保持原A/J，M=Aω²+|a_new|，前32cell逐叶物理弦/secant、后168cell联合Taylor，全部275模型、四球/脚点5mm/任务/Tc不改；裁剪与全叶200cell逐区间相等，重轴构建+评估仍993/913/951过25%门。原参考baseline/物理完整run110/160ms，新共同参考95/160ms，假定扣50ms后均110ms；新同参考数学增65ms过必要门，但没有把已有160ms窗口进一步延长，更没有实际采用/可达或接触证明。

共同参考只平移公共常数，不改变端点/系数q或行矩阵/族投影。旧实际重轴端点+系数试算14255/13803/19267沿固定枚举义务保留，归功于参考减少0，不能满足≥85%联合机会；这些不是新实际trial/CPU，浮点变化对未来发现路径不作收益或计数保证。旧1650 current支持未必是新标量参考的输入，但原contract/cap/product/P-RHS、100pivot逐次认证、初始化/重捕获/必要输出未消失；不能删除整个predict调用或伪置current_ready_samples以授旧接口资格。因此reference-only完整性能路线在实现前已停止推广，有限读者不接新源/cal/controller，原core85.295005/owner62.462777ms成本失败保持，不能把标量核/函数裁剪与另一事务拼成50ms源计时。

两组完整源码复制1173冻结文件逐SHA同，初始空最终build各1CTest/11GTest，实际前10Python；两报告各1973688B/SHA63f1b79b5845814a491bdc8ef3e253d8e35478698e47bfb13edc04ed0c9dfd1e逐字节同。包装器含import/输入/六轴标量C++probe/原全证明/新增数学/报告fsync31.839193983/31.943681452s，非源或含进程退出父钟；审计Popen禁止/LP0，标量子进程不是native solver。实际后冻结数学源码/ELF不变；工作区header仅精确补充Doxygen非法区间异常说明、运行token不变，另加15544B完整heave P/搬移证明/95与160ms边界夹具SHAdbb8739a…da88ab及测试。两交付复制各17Python、363+207+23/26/42/26/18=705旧Python及原三包重新build/test/test-result791零错误失败跳过，全作业终态。

首次GTest同一行双异常宏label编译失败/未运行CTest，随后公开Interval被修改逆序与NaN时域的2个漏检先复现，再在新接口入口补完整字段检查；Python单端点列表被zip截断先留用例/旧源后加长度门。原日志/失败/旧源副本保留；旧回归包装器把skipped_revision用例名当跳过的误判保留，实际18全过，按末行OK复核并只补未运行目录。2591代码前保护中仅显式文档变动，旧共享C++/默认读者/CSV/原输入/失败/冻结baseline/外置证据不改；全部复现与清单见CONTACT_CAUSAL_QUERY_REFERENCE_PREFLIGHT_VALIDATION/EVIDENCE_INDEX，精确本地提交，不push/reset/clean/删除证据。

唯一下一入口NEXT：先冻联合减少真实当前收缩与全局位置发现的完整原因果算法，待核同一次实际四系数返回的所属叶当前行集作为位置候选；不把返回证书当末基/严格点，不从档案预付P/λ/基/点，不漏逐pivot/native/phase或cap/RHS费用，尚无该新完整合同/代码或性能事实。完整源50ms含初始化更新重捕获/真实输出、真实观测发布交接采用钟/命令驱动状态可达性、四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复及五场景/独立未见controller/失配非对齐/公平baseline仍待验收。原5m/30s/5mm/Tc100/39或42/solver/接触/GT及仅离线边界保持，source/adoptable/fullgoal=false；WAIT/拒绝COMMIT/安全退出不能代成功，算法失败非物理不可行证明。


## 14.186 全部当前四系数事务及完整收缩前后P闭合，联合减少机会仍UNKNOWN

b8fc2eb后先核status/branch/HEAD，旧检查点已提交而跳过重复；按代码前冻结CONTACT_CURRENT_CONTRACTION_SUPPORT_AUDIT/BUILD，仅新增test内只读审计，不改共享源/solver，不重跑已STOP候选。找到原79,628,730B完整proposals流cf68aa7a…95e459，全544/550上下文及固定193的272/1088返回闭合。275目标/105486保留行与原input407112a9…ff0ca同，12owner完整251帧/47657记录核同，992公共返回只按事前封闭计算时长字段mask核位型，96次标真实另流而非补造原事件，不拼时钟。

同次source/target完整P的A/稳定中间box相同、全部b单调不增；从原真实initial_rows/initial_samples锚与171观测，重建全部观测RHS/父product min/幅值及版本，位型同原更新。1088稀疏及125完整非负native dual由Fraction+80位核full rhs与L1单位盒残差，前后P均有效，无负权截断。只证明本次完整收缩，不把历史消费行单调UNKNOWN改写为全历史事实；返回行集不是末基/严格可行点。

原业务574 cached/125 native/1012 pivots，按原循环必要认证下界B=cached+pivots+valid native=1711，未计初始/末态候选、factor/scan、输出和其它业务。重轴2/4/5的B为537/732/442，原post-P trial为14255/13803/19267、proof certification为10910/10607/13407；15%×(T+C)=3774.75/3661.5/4901.1。下界未超必要预算只给UNKNOWN，不能证明≥85%减少或未来源时限。旧静态post-P全部成本STOP不变，完整源native域与旧native60静态门的关系已询问用户、尚未答复；没有改门或执行依赖该范围的完整候选。

两1355文件完整源码复制的6177012B报告逐字节同，SHA f425cca8689198ae125782f277f4ad696b5eae380ca1317dd2d48307e9ead566；包装器至报告fsync含import/原输入/全部证书/P更新为37.291019093/37.390532244s，非源/进程退出父钟。Popen禁止、native0、producer0；仅追加真实夹具/测试后各12新Python、722旧Python及原三包791零失败错误跳过。105275B gzip完整真实fixture保留原86未变更缓存与158四native/16pivot/344行收紧，原解压366090B另存。复制路径/导入/测试早于夹具完成/EXDEV/回归包装器语法错误留原日志收据，原数学输入与门未换。

本次无新窗口或源/控制运行，原160ms理想窗/假定50ms后110ms及core85.295005/owner62.462777ms STOP保持。全部复现与保护见CONTACT_CURRENT_CONTRACTION_SUPPORT_AUDIT_VALIDATION/EVIDENCE_INDEX，唯一当前入口NEXT；完整50ms原因果源、初始化重捕获、真实发布交接采用钟/命令驱动状态可达性、Terminal NMPC实际命令接触反弹连续驻留恢复及五场景/未见controller/失配非对齐/公平baseline仍未验收。原5m/30s/5mm/Tc100/39或42/solver/物理接触/GT仅传感器仿真及评价边界不变，source/adoptable/fullgoal=false。仅离线，不push/reset/clean/删除证据；算法失败不是物理不可行证明。


## 14.187 同次四系数所属行集的1100位置证明合法，但完整窗口0ms，直接发布STOP

0e5f298后先核status/branch/HEAD，旧检查点不重复提交；理论CONTACT_OWNED_ROWSET_ENDPOINT/BUILD先冻，新增test独立C++17数学核与Fraction/80位读者，仅复用原Interval/completion.cpp，不改Frame/Axis/QuerySlot/solver，不链接HPIPM或控制器。原275P/105486保留行/171观测/参考/1100实际q及常数/版本不变，272 harmonic叶只用本次真实四个返回行集及contract后完整b，线性仍保留原18当前支持。每集薄QR、负项完整精确反向展开、数值score选赢家后外向认证；未把稀疏行当末基/严格点或截负。

唯一固定193数学执行275叶/1100证明全部完成，actual881417B/SHA5e06948a…9a1f6d，native0、无producer。含完整P读取到最后叶flush165.158926ms，父至实际输出fsync216.949802ms，非源50ms/纯核函数或完整源资格。两独立报告2011851B/SHA3bb3d7e6849bb3a34fe157e0fdc6cea672c37bfcc226c7e663c243d313089435逐字节同；全部非负full rhs/box残差合法，但仅线性轴12/24组紧致，重轴全部12组失败，最大间隙升沉92.977110mm、roll10.465653mrad、pitch23.093402mrad，需新发现的叶查询110/93/136次。档案严格L仅比较，不作免费运行输入。

同原参考/5mm脚点/物理门完整200cell连续run退化0ms，最小理想脚点预算65.394634mm，假定50ms后仍0ms；原110ms baseline/160ms已付全局物理窗保持。故直接所属行集发布按冻结停止门STOP，不补LP/扩族/调序救门、不接完整源/cal/controller。三重轴真实trial1504/1424/1424、certification752/712/712加原contract必要认证下界537/732/442，乐观义务2793/2868/2578相对原T+C减少88.90/88.25/92.11%，未含完整contract/phase/初始化更新重捕获输出，不能据此称完整性能通过或补偿0ms窗口。失败是该候选缺位置约束关系，不是物理不可行证明。

1364文件源码复制，两空最终build各1CTest/9GTest、实际前4Python；首次读者要求正系数原行[344,49]也排序的错误在原模型0/ordinal3复现，保留旧读者/日志/真实P后仅修正顺序分支，C++/ELF/input/actual均不变、不重跑数学执行。读者含import/原输入/1100证明/200cell/报告fsync9.917298949/9.578622576s非源费用。交付各8Python、734旧Python、原三包791全过；20203B真实gzip夹具含原85升沉大间隙和原0读者顺序，解压73447B，全部原证据/失败保留。复现与保护见CONTACT_OWNED_ROWSET_ENDPOINT_VALIDATION/EVIDENCE_INDEX。

用户已答复新完整源按原求解器配置/数值门和完整50ms验收、全部native如实报告；旧静态native60及其成本STOP保持。唯一当前入口NEXT，后续同P多q原生准备复用尚未实现或验证，不把该新范围当本失败候选资格。完整源含初始化更新重捕获/必要实际输出、真实发布交接采用钟/命令驱动状态可达性、Terminal NMPC实际命令原plant接触反弹连续驻留恢复及五场景/未见controller/失配非对齐/公平baseline仍待验收。原5m/30s/5mm/Tc100/39或42/物理接触/GT仅传感器仿真评价及仅离线合同不变，source/adoptable/fullgoal=false，无push/reset/clean/证据删除。
