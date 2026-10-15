# 接触规划预测输入与区间时间契约：实现验证

日期：2026-10-11。状态 **CONTACT_PREDICTION_INPUT_AND_TIME_TUBE_VERIFIED**。范围仅`OFFLINE_KNOWN_SYNTHETIC_SOURCE_TIME_MAPPING_AND_POINT_INPUT_ONLY`；最终GOAL未完成。runtime joint/contact/execution资格=EMPTY、真实H=0、runtime_qualified=false；四态任务、连续窗口和真实PX4/触地仍未完成。

## 输入、输出与实际实现

[理论](../reference/CONTACT_PREDICTION_CONTRACT.md)和[构建§14](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)先冻结再编码；qualification_contract/reset_identity_contract记录源码尚不存在。新增probe前单独登记probe_validation_contract与allowlist_revision，保留原allowlist hash/原保护快照，只新增这个离线验证文件，不扩大其他范围。

新增contact_prediction_guard.hpp/.cpp、普通GTest与独立test/contact_prediction_offline。package CMake只新增source与测试注册；旧estimator、point数学、NMPC、生成库/配置、冻结baselines均未改。guard单线程深复制完整packet，最多256点，调用prepare实际进入旧ContactUncertaintyTightening。位置frame明确local NED或冻结t0的UAV body-origin B；只加一次B位置与误差，不把COM或未来UAV位置代入，不追加UAV速度。NED angular velocity旋转为deck坐标，球半径额外包含orientation chord旋转mean omega的项。

packet明确四渠道scope/H、NED/SO3误差球、whole-motion界、origin/obs/pub/receive、clock/epoch/seq、OOD/valid与artifact traceability。旧heuristic trusted不当资格，normal-only不当fullSO3；marginal不能冒充joint。所有runtime输入拒绝，仅显式offline deterministic合成输入可消费；hash字符串是traceability，不能制造资格证书。

完整suffix、age/transport/因果顺序/有限性/单位四元数/必需channel与envelope必要一致性全部检查。ingest失败清旧cache，clock回退/未来/epoch域异常latch到reset；seq严格递增，reset generation防止同epoch同seq复用旧witness。prepare绑定source，时间区间连同clock/contact残差须完全在所有H及实际coverage内，anchor实际差额计入传播，拒绝预填time radius；失败无contact_input/NaN margins，不发布command或推进plant。Accepted仅表示合法输入，负/未分辨margin仍不得当window/COMMIT。

## 实际测试与计数

| 实际门 | 结果 | 权威证据 |
|---|---:|---|
| 新guard GTest | 25/25 | guard_final.gtest.xml；corner_tests.result.json |
| 原point tightening回归 | 12/12 | standalone_final/contact_uncertainty_tightening_test.gtest.xml |
| 独立standalone CTest | 4/4 | standalone_final/ctest.xml；final_suite.result.json |
| 新独立NumPy mean/mapping | 240/240 | standalone_final/independent_reference.json |
| raw联合球+expanded contact扰动 | 7,200/7,200 | 同上 |
| 单调参考/独立拒绝参考 | 720/720、18/18 | 同上 |
| 安全纯C++ package GTest | 524/524 | colcon_build/.../test_results/31个XML |
| 安全纯C++ package CTest | 31/31 | colcon_build/.../Testing/.../Test.xml |

colcon raw 555=524例+31包装，新增25与旧12已含于package，独立/重复构建不能再次累计。四个standalone门包含上述两GTest和两个Python门；首次完整final_suite通过后仅补齐原计划中的overflow/时间分辨率/非法构造和reset边界测试，独立源与guard不变，最终25例单独重建重测且package全部重建通过。

新25例覆盖local/frozen B/COM区别、omega旋转及orientation球、时间区间/clock/contact传播、四渠道逐一H0/nextafter越界、coverage、delay/stale、tail/OOD、suffix/缺channel、NaN/Inf/时间溢出/不可分辨绝对网格、epoch/reset/generation、seq/深复制/时钟latch、所有2×3⁴=162 purpose/channel组合及六半径/时间渠道20级单调检查。独立NumPy不调用C++模型/solver，单独重建映射、时间表达和joint raw ball样本；contact公式复用上一轮独立NumPy参考（SHA保留）。mapping最大差0、公式最大差6.8212102633e-13，沿原abs1e-9+rel2e-12逐项门及1e-10支配门，未调阈值。这是开发数值检查，不是校准/heldout、安全概率或完整roundoff证明。

## 只读完整时段集成

读取旧full_duration六场景/四消融344个episode/request/result源文件并保存SHA，所有文件只读。消费完整packet后才到point core；packet的资格/metadata是显式新合成fixture，不能声称测得production时序或校准。候选时间取原node_times_s与epoch_origin_s；actual点用原独立synthetic analytic deck，并先与旧path39/terminal42核对。actual是该时刻点检查，不提供额外未来窗口。

共1,935 candidate nodes、1,825 actual samples=3,760点，加1个null失败和1个原不可行证书=3,762记录；零/小/大集合共11,280 probe行。原25m/s deck违反5m/s envelope的1点×3行INVALID保留。另66个候选端点×3行因严格H覆盖拒绝，absolute/relative double余差2.2759572e-14或4.5519144e-14s，不加正容差延长H、不改原源文件。总201行无payload，剩余11,079行逐项独立复核；最大公式差7.5495165675e-15，mapping差0。

| 场景 | candidate / actual | strict H/输入拒绝点 | actual零/小/大集合点门 | 全部点拒绝零/小/大 |
|---|---:|---:|---|---:|
| SYN_STATIC | 230 / 221 | 8 | PASS/PASS/REJECT | 8/8/413 |
| SYN_TRANSLATION | 230 / 221 | 8 | PASS/PASS/REJECT | 8/8/413 |
| SYN_HEAVE | 230 / 221 | 8 | PASS/PASS/REJECT | 8/8/413 |
| SYN_ROLLPITCH | 230 / 221 | 8 | PASS/PASS/REJECT | 8/8/417 |
| SYN_COMBINED | 230 / 221 | 8 | PASS/PASS/REJECT | 8/8/415 |
| SYN_INFEASIBLE | 0 / 1 | 1 | REJECT/REJECT/REJECT | 1/1/1 |
| A-FULL | 230 / 221 | 8 | PASS/PASS/REJECT | 8/8/413 |
| A-CP | 95 / 56 | 2 | PASS/PASS/REJECT | 60/65/134 |
| A-PRED | 230 / 221 | 8 | REJECT/REJECT/REJECT | 39/57/450 |
| A-ATT | 230 / 221 | 8 | PASS/PASS/REJECT | 8/8/417 |

该PASS是actual点path加实际final的terminal门，不能等同连续window；A-CP只有.25s前缀，原request5 raw2/NOT_CONVERGED、candidate=null、actual_terminal=null保持，表中prefix PASS不能当终端成功。A-PRED名义物理完整1秒成功仍是原事实，新数值分辨余量门拒绝其精确控制边界；无删除失败、替换输入或裁零负margin。候选端点超H使本轮不能宣称完整候选已获资格。新solve/command/plant advance=0，没有重跑旧acados；原ROLLPITCH/冻结HEAVE、warm/cold/reset/history与full nominal验收由不变旧证据保持，不是本轮新执行。

probe batch 1.3089s包含stream解析/序列化/数学，不能当完整solve或WCET。本轮无新求解耗时分布；完整原167 request含失败的mean/P95/P99/max=14.406/69.537/227.756/270.373ms仍见旧NMPC报告G节，只有1秒离线开发门资格，不证明50ms实时性。

## 失败、构建与保护

首次新probe编译exit2：packet与physical vector局部变量重名，保存initial_build_failure源文件/日志后仅改名。首次suite exit8：collector只预期原不可行输入拒绝，未保留严格H端点；且N2三节点误用了development示例时间。initial_integration_failure完整源/CTest/log保存。collector改为直接读原node_times_s/epoch_origin_s，并独立核对所有实际超H拒绝；guard、阈值与冻结源文件不改。四门最终通过不是全点feasible，通过包括正确拒绝。

实际工具链GCC11.4.0、Eigen3.4.0、GTest1.11.0、CMake3.22.1、Python3.10.12、NumPy1.26.4；未新增依赖。standalone不requireROS/acados/CasADi；package沿已有ROS2 Humble/px4_msgs/OSQP1.0.0/OsqpEigen0.11.2环境，安全target audit排除launch/flight/集成启动。原terminal_contact_stabilization.cpp的unused parameter warning原样保留，不顺手修改。

精确argv/env/PID/exit/log/hash在build/contact_prediction_contract_20261011所有*.process.json/*.result.json/*.log。configure_final/build_final/final_suite均exit0；补充build_corner_tests/corner_tests与package_build/package_build_final/package_test/package_results均exit0。首次失败和前置合同不可覆写。新复现依指南§14使用全新输出目录，exclusive JSON拒绝已存在证据；旧episode不存在须按§12在新目录生成，不虚构integration PASS。

交付保护核对全index、HEAD/branch、范围外dirty/untracked源及七个历史RUN全文件SHA/mode，包括原ROLL/HEAVE、旧生成库/default JSON与冻结baselines。原allowlist hash和before快照保留，新增probe范围修订有独立记录；最终保护、源码manifest、qualification_decision、actual_facts和evidence_summary保存在新RUN。没有stage/commit/push/reset/clean或任何SITL/在线接管/下降/contact/正式采集/实机操作。

## 未完成工作

连续approach及候选区间无空洞覆盖/控制跳变left-right limit、可达性筛选与same-T/epoch/generation/seq正余量validated solver witness、WAIT/COMMIT/RECOVER/ABORT与完整新离线闭环及冻结baseline公平统计仍未完成。当前66个strict H端点拒绝必须在独立时间/数值包络方案下处理，不能扩大H救援。真实预测联合覆盖/可信时域和执行模型须新独立校准，原10/10 NOT_CALIBRATED/H0不能救援重调；真实PX4控制权/采用时刻和接触/反弹/稳定性须授权逐级验收。point/timing guard不是最终方案完成，所有禁令保持。当前状态 [[GOAL:CONTINUE]]。
