# 五场景完整连续恢复与增量预留验证

2026-10-12，状态 **CONTACT_RECOVERY_FIVE_SCENES_FIXED_T_PRECONTACT_VERIFIED**。证据根`build/contact_recovery_scenes_20261012`；先冻结[理论](../reference/CONTACT_RECOVERY_SCENES.md)及[构建§24](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。没有stage/commit/push，未启动ROS、SITL或PX4。

## 实现与实际验收

原连续恢复测试仅提取scene参数，原STATIC调用及原名义失败门不改。新独立target复用原五reference_scenario，原1000.2 OOD、20ms旧已采用命令保持、1000.202恢复请求/1000.21独立反馈/1000.22 native采用、原[0,0,-0.38]m恢复目标与有限预算不改。足够实际爬升后1000.949 ACK，再规划原T1001.95；无假控制或失败直接推进。

首轮TRANSLATION有五个原请求在名义成功及4次真实预留成功后仍被完整coverage拒绝，随后1001.3 cold raw2失败，全部request/source/attempt冻结。新增显式`extrapolate_reservation_increments`默认false：已有正下界的扣量增长时，额外预留同一增长；首次保持原公式。原策略、4次预算、eta、生成库/物理/成本/容差/coverage门不改。它是候选局部构造，未证明全域robust界或收敛；最后仍靠原真实求解/完整覆盖验收。

最终空目录release新8/8 GTest、2/2 CTest exit0；独立补齐末端全部path/terminal与接触前指标复算exit0。冻结TRANSLATION首个19请求及201节点source逐值相等并通过，独立增量公式最大差2.776e-15。首次/单调/不确定性增大/非有限和非法策略组合检查通过。原STATIC参数化前后及新策略实际trajectory/native与上轮封存文件字节相同。

## 完整实际轨迹

| 场景 | 重采用terminal命令 | 实际时段 | path样本违反 | 几何区间最小mm | 实际terminal42最小 |
|---|---:|---:|---:|---:|---:|
| STATIC | 18 | 1.95s | 0 | 9.669258 | 0.0262244 |
| TRANSLATION | 18 | 1.95s | 0 | 0.520912 | 0.00294229 |
| HEAVE | 18 | 1.95s | 0 | 9.669472 | 0.0261636 |
| ROLLPITCH | 18 | 1.95s | 0 | 4.497170 | 0.0228136 |
| COMBINED | 18 | 1.95s | 0 | 2.630199 | 0.0134821 |

五段合计2,040个真实RK4子区间、85个native记录、90条重新采用terminal命令（加故障前10条共100条）。实际path最低0.000333434，独立plant/metric最大4.952e-14≤原1e-10，COM→B最大5.551e-17≤原1e-12，native float最大1.490e-8≤原5e-5。原实际爬升0.05m/v_z<0、0.8s恢复预算和mission1002全部保持。

| 场景 | 实际接触点ep deck mm | 姿态失配rad | 相对角速度rad/s | smooth J Ns |
|---|---|---:|---:|---:|
| STATIC | [−0.2735,−0.1367,9.7362] | 9.125e-6 | 0.0002272 | 0.00031194 |
| TRANSLATION | [−69.3764,−19.2925,5.1709] | 0.0315061 | 0.0284269 | 0.00026908 |
| HEAVE | [−0.3053,−0.1526,9.7369] | 8.749e-6 | 0.0002568 | 0.00032021 |
| ROLLPITCH | [−3.3403,2.7545,7.1545] | 0.0150115 | 0.0107264 | 0.00025029 |
| COMBINED | [−41.8175,−7.9160,6.2225] | 0.0254921 | 0.0192687 | 0.00021236 |

各场景四足gap、normal/tangent速度、接触点ev、J/E/separation全量在`independent_final_metrics.json`。五场景四足normal速度总范围−0.00471965至0.00443477m/s，tangent最大0.03166373m/s；最小实际足gap0.588458mm（TRANSLATION），没有碰撞。E为1.157e-8至2.652e-8J、smooth separation约3.875e-5至4.170e-5m/s。这是确定性PRECONTACT完成，actual_touchdown=false、landing_success=null；不是触地成功率、实测冲击、反弹或settle统计。原26 cold失败仍原样保留，不能宣称新构造修复该孤立数值请求。

## 回归、时耗与保留失败

原预留策略19/19 GTest及2/2独立门通过；原window12/200通过；原NMPC22/preflight6/固定ROLL与冻结HEAVE通过。完整旧profile套件16 PASS/2 FAIL/1 NotRun、exit8，原名义恢复失败/native double23条最大0.000231412>5e-5/依赖Py未运行保留；原baseline reset/fresh及A-CP失败未修改。

AGENTS包级隔离symlink/compile_commands构建、经审计纯C++测试和test-result均exit0，571 GTest/33 targets、原始604、0 errors/failures/skips；未运行Python/launch/飞行入口。原unused-parameter warning仍在。重复回归不累计独立实验样本。

最终空目录release完整协议130次API mean12.004ms/P95=28.651ms/max46.447ms/50ms miss0；前一increment run的12.391/30.602/46.528ms及全部历史记录保留；原window101次完整wall max50.777ms/miss1，protocol153次max51.250ms/miss1。全部旧超时保留，完整50ms/WCET未qualified，零compute/adoption delay仍为明确离线假设。空窗旧terminal控制资格撤销后仍物理保持70ms采用年龄的风险继续记录，不证明真实PX4采用/切换。

首轮GTest4/6（TRANSLATION及新INFEASIBLE错误预期FAIL）、Python依赖NotRun和直接独立脚本FAIL全部保存；新负例原输入0.05s已超几何边界，修正新oracle为WAIT→RECOVER→0.8s超时ABORT，零命令/零plant。角度1.5°独立表达式一ulp顺序错误按原公式更正，逐值门不放宽。首次CMake imported GTest target作用域缺失、失败源/日志/退出1亦保留，空新目录显式find_package后构建通过。

## 证据及剩余

每个命令记录argv/env/PID/退出码/耗时/log SHA；失败源、原输入、真实requests/results/每小步actual与独立评价分别归档。source/compiled dependency/artifact/保护清单随RUN记录。最终构建位于/tmp/contact_recovery_scenes_release_20261012，raw cases/XML/参考/配置/compile_commands/default headers已复制回external_release_evidence；与increment run的五场景trajectory/native字节相同。原库、冻结Rule/Relative/PIRMPC、dirty/index/HEAD/PX4状态和历史regular文件/linktext保护；旧安装头symlink会跟随本轮授权头修改，原字节独立快照，不能将live安装头称immutable源码。

尚需多机会完整恢复与非重叠窗口重选、非零终端计算/采用延迟及其覆盖构造、完整任务冻结基线公平比较与必要消融。真实联合预测/执行资格EMPTY、真实H0、PX4/接触/反弹/settle及formal总误差未验收，原运行禁令保持，GOAL未完成。
