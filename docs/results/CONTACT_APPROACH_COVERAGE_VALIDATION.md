# 连续接触前路径覆盖与终端区间：实现验证

日期：2026-10-11。状态 **CONTACT_APPROACH_NUMERICAL_COVERAGE_VERIFIED**，仅 `OFFLINE_KNOWN_SYNTHETIC_CONTINUOUS_NUMERICAL_ENVELOPE_ONLY`。最终GOAL未完成；runtime joint/contact/execution资格仍EMPTY，真实H=0，runtime_qualified与formal_roundoff_qualified均false。本轮没有新solve、command或plant advance。

## 输入输出、假设与实现

[理论](../reference/CONTACT_APPROACH_COVERAGE.md)与[构建§15](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)在编码前冻结。qualification_contract记录新源码不存在及全部数值门；terminal_binding_contract在实现前补充终端anchor/误差球绑定；scalar_enclosure_contract在新scalar精度实现前登记可由Decimal独立复核的世界位置三角界。三个合同与首次通过版本保存在独立RUN `build/contact_approach_coverage_20261011`。

新增ROS-free ContactApproachCoverage、普通GTest与stream probe/独立NumPy/Decimal参考。只复用已验point tightening、prediction guard和nominal RK4；package CMake仅新增source及一个测试注册。本轮未修改旧数学、预测器、NMPC、生成库/默认配置或冻结基线。

输入为已ingest完整prediction packet的guard与完整ZOH plan：同now/source/epoch/clock/generation/sequence、entry实际控制及其球、每cell左右point Use、连续hold_sequence和terminal时间集合。最多256 cells，每个正时长严格≤0.05s；hole/overlap/reorder、非连续state/source节点、物理参数混用、hold跳号、control/history/半径跨同hold变化、首previous不包含entry、终端anchor缺失/跨控制切换/偷偷缩球均拒绝。RK4均值端点p/v/SO3差须≤原1e-10对照门；它是名义一致性检查，不是正式ODE误差证书。

共同clock/contact phase半径整段不变，表示共同时间映射及同偏移ZOH schedule；任意clock drift、不同cell独立时序抖动、实际PX4 lag/adoption不在此模型中。两端guard实际传播的time_error连同名义时差组成outward enclosing duration，完整时间支持必须位于原H/points coverage。UAV whole速度/加速度/角速度界还需覆盖held thrust/body-rate球与动力学必要界；deck whole-motion界来自同packet的显式合成协议，不能从两端检查推断真实校准。

每足连续geometry下界使用端点集合最小值减二阶曲率界 `M*h²/(8*scale)`；M涵盖deck旋转、Coriolis项、两刚体平动/角加速度和杆臂。新半径用世界位置/arm三角界，避免把旋转矩阵浮点计算当scalar证书。控制box/slew在每hold保持，切换两侧分别检查；SO3 path态度使用最近端点角速度Lipschitz界。最后完整contact时间区间由原guard→point terminal42传播，不能从path端点PASS推导终端PASS。

输出每cell的path39/四足M/h/均值闭合差、全路径逐项min及terminal42。合法负或未分辨margin保留，valid仅表示结构/计算合法；失败全NaN且无partial payload，不返回COMMIT或控制。新正项算术向外nextafter，最终下界向负方向，固定扣减 `1e-9+2e-12*abs(lower)`；feasible还须超过相同分辨门。IEEE binary64/FE_TONEAREST/无FAST_MATH为必要条件。旧point SO3/Eigen/libm、积分均值预算没有形式化总误差证明；新Decimal检验只核对新h/M算术，不能解除该限制或声明安全概率。

## 实际测试与验收

| 实际门 | 结果 | 权威证据（新RUN下） |
|---|---:|---|
| 新连续coverage GTest | 23/23 | standalone_final/contact_approach_coverage_test.gtest.xml |
| 原prediction/point回归 | 25/25、12/12 | standalone_final对应两个GTest XML |
| 独立standalone入口 | 5/5 | standalone_final/ctest.xml、final_suite.result.json |
| 独立NumPy计划参考 | 160/160 | standalone_final/independent_reference.json |
| 连续内部joint扰动样本 | 9,600/9,600 | 同上 |
| 单调计划/独立异常拒绝 | 1,008/1,008、10/10 | 同上 |
| Decimal严格h/M包络 | 开发3,504 cells、历史4,974 cells | 两独立JSON，90位精度、无正容差 |
| 安全纯C++ package GTest | 547/547 | colcon_build/.../test_results/32个XML |
| 安全纯C++ package CTest | 32/32 | colcon_build/.../Testing/.../Test.xml |

colcon raw579=547例+32包装；coverage23/guard25/point12包含于package。独立/重复构建及包装不累加为独立实验。5个standalone入口包含三GTest和development/history两Python门。新23例覆盖完整1秒128cell路径、两端点PASS而中间穿透、nextafter空洞/重排、左右控制极限、容量/有限性、source/physics/clock/reset、动力学伪端点、首previous/history球、终端跨hold/假anchor/缩球/nonzero接触时间、H0/stale、whole UAV运动界、负值/溢出无partial、半径/运动界单调性及非法round mode。

独立参考不调用C++模型或solver，复用既有独立NumPy接触/预测参考，并独立实现RK4、long-double解析ZOH及Decimal曲率。开发seed=2026101103；160计划×3cells×20内部扰动=9,600。误差集合、解析甲板/控制均为显式synthetic development数据，无正式calibration/held-out或概率主张。独立参考源码SHA及既有参考SHA记录在两个JSON；完整stream由冻结seed/历史输入和源码可再生，stream SHA保存。

实际逐项门仍abs1e-9+rel2e-12，内部支配1e-10、mean closure1e-10，未放宽。开发最大公式差3.5527136788e-14，历史5.4400928207e-15；Decimal从binary64输入的精确值算h/M，严格要求C++上界≥高精度值。单调检查不允许不确定性增大后false→true。

## 原完整时段的只读连续集成

读取旧full_duration六场景/四消融344个episode/request/result文件，另保存上一轮严格H报告的SHA，共345个源文件。原495 candidate plans（165请求×零/小/大集合）使用原mean、原node_times_s/epoch_origin_s；物理previous从原计划u导出，并单独审计optimizer辅助a与实际previous的一致性，原1e-8门、实际最大差0保留。

**原495组候选没有联合正余量的完整路径证据。** 471组因原绝对double相邻时差0.05000000000006821s严格超过注册0.05s（6.8209327075e-14s）被结构拒绝，无payload。独立collector逐条验证该具体原因，未用宽泛失败类别替代；没有改原输入、加入正时间容差或扩大H。余24组N1候选可合法评价，但连续path39下界全部不可行，零/小terminal门通过不救援path。粗50ms曲率扣减需要新独立细分证据；actual轨迹细采样不能冒充前瞻candidate。原66个严格超H端点拒绝由上一轮只读报告保留，不能因更早的cell门拒绝而宣称已消除。

原9段实际完整/失败前缀轨迹×三集合=27计划全部合法评价，共1,650个原记录正时长interval/4,950个三集合cell（含原对照场景，不是独立随机实验）；加24候选cell=4,974 Decimal checks。完整actual每段200cells，A-CP前缀50cells；零时长控制别名不是区间，165个原控制切换别名保持state一致且两侧控制分别验收。这里重新构造显式whole-origin synthetic packet，并非原live predictor：原episode时间/mean/hash保留，absolute wire roundtrip最大5.4622972812e-14s，按冻结V/A/W传播加到UAV/deck球，另加固定1e-10数值输入余量，仅扩大集合。该余量不是校准概率或formal证书。独立analytic deck加速度/角加速度与旧nominal path逐项核对，原失败没有更换或删除。

| actual轨迹/原结果 | 零/小集合path / terminal | 大集合path / terminal | small最小path下界 |
|---|---|---|---:|
| SYN_STATIC，完整1s | PASS / PASS | REJECT / REJECT | 0.0180823 |
| SYN_TRANSLATION，完整1s | PASS / PASS | REJECT / REJECT | 0.0180823 |
| SYN_HEAVE，完整1s | PASS / PASS | REJECT / REJECT | 0.0180827 |
| SYN_ROLLPITCH，完整1s | PASS / PASS | REJECT / REJECT | 0.0108692 |
| SYN_COMBINED，完整1s | PASS / PASS | REJECT / REJECT | 0.0131531 |
| A-FULL，完整1s | PASS / PASS | REJECT / REJECT | 0.0180823 |
| A-ATT，完整1s | PASS / PASS | REJECT / REJECT | 0.00715287 |
| A-CP，原0.25s失败前缀 | PASS / REJECT | REJECT / REJECT | 0.0179150 |
| A-PRED，原名义完整1s | REJECT / PASS | REJECT / REJECT | -0.00133333 |
| SYN_INFEASIBLE，原零command | 无actual区间计划，证书保留 | 同左 | — |

A-CP原request5 raw2/NOT_CONVERGED、candidate=null、actual_terminal=null保持；前缀path通过仍非terminal到达。A-PRED原名义物理成功保持，新控制slew数值余量零集合约-1e-9、小集合约-0.0013333，不获连续证据资格。大集合全部拒绝，未裁负margin。验收5/5通过包含正确拒绝，绝不意味着全部候选/消融feasible。

新历史probe batch实际0.6904s，包含stream解析/序列化/数学，不能当solve耗时/WCET。本轮new solve/command/plant=0；没有重跑旧acados，原ROLLPITCH/冻结HEAVE/warm-cold-reset/失败清history由受保护旧资格保留。原167完整请求（含失败）的whole mean/P95/P99/max=14.406/69.537/227.756/270.373ms仍见旧NMPC报告G节，只有1秒离线开发门资格，不证明50ms实时性。actual全时段结果是只读评价，不能称新闭环、真实触地或反弹/settle实测。

## 构建、首次结果、日志与保护

实际工具链GCC11.4.0、Eigen3.4.0、GTest1.11.0、CMake3.22.1、Python3.10.12、NumPy1.26.4；逐命令版本输出保存在actual_facts.dependency_versions。standalone不requireROS/acados/CasADi；package沿ROS2 Humble/px4_msgs/OSQP1.0.0/OsqpEigen0.11.2既有环境，safe_package_audit只执行32个普通纯C++targets，不启动node/launch/flight。原terminal_contact_stabilization.cpp unused parameter warning保留，不修改邻近代码。

本轮没有测试失败。首次unit为3/3，随后登记scalar精度补充并保留原core/XML；首次独立/历史完整suite为5/5。最终collector进一步严格审计原候选每次拒绝与辅助history，并归档原Python及两个首次PASS JSON；不改core或原门。最终在独立standalone_final目录重新配置/编译并实际5/5通过。package构建/测试/结果全部exit0；Python审计补充不改变package C++源码。全部命令argv/环境/PID/exit/elapsed/log SHA保存在*.process.json/*.result.json/*.log，首次通过版本不得覆写。

精确入口：configure_unit/build_unit/first_unit；configure_reference/build_reference/first_reference_suite；configure_final/build_final/final_suite；package_build/package_test/package_results；collect_facts；whitespace_check/protection_final/final_collect。测试命令和独立环境依[指南§15](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)在全新目录复现。JSON独占写入，不能重跑覆盖已有输出。缺旧episode/上一轮严格H证据时不能宣称完整integration，须先在独立RUN按相应指南再生并保留新身份。

保护核对全index、HEAD/branch、范围外dirty/untracked源与八个历史RUN全文件SHA/mode，包括冻结ROLL/HEAVE输入、qualified库、default JSON及BL0/BL1/BL2。新allowlist14文件从任务开始登记；最终protection_comparison_final、source/artifact manifest、actual_facts、qualification_decision与evidence_summary在新RUN。未stage/commit/push/reset/clean，未运行SITL、在线接管、动态下降/contact、正式采集或实机。

## 剩余阻塞与下一动作

下一步首先建立新前瞻candidate的细分连续覆盖及一致时间表达，独立验证真实held ZOH和whole envelope，保留原471 cell/66 H拒绝及全部原失败；随后实现必要reachability、同T/source/epoch/generation/sequence且首控制连续的正余量validated solver witness，再实现有限WAIT/COMMIT/RECOVER/ABORT与完整新离线任务链/冻结baseline公平对照及消融。旧point/libm/ODE的formal总误差资格仍未完成。

真实预测联合覆盖/可信时域、执行模型及接触时间残差仍需新的独立design/calibration/test协议；原10/10 NOT_CALIBRATED/H0不可救援重调。真实PX4采用/唯一控制权与接触/反弹/稳定性需要各自授权逐级验收。连续NUMERICAL_ENVELOPE模块通过不是最终方案完成；GOAL保持 [[GOAL:CONTINUE]]。
