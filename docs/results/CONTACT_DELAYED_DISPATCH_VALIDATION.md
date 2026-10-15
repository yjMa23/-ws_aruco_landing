# 单周期延迟排队与独立接收：完整物理时段验证

2026-10-12，状态 **CONTACT_ONE_PERIOD_DELAY_FULL_PRECONTACT_VERIFIED**。仓库写入、构建与测试直接完成，无审批请求。RUN build/contact_delayed_dispatch_20261012；[理论](../reference/CONTACT_DELAYED_DISPATCH.md)、[构建§26](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)在对应实现前登记，额外 cold 初始化修改前保存证据/原源码与独立验收方案。未stage/commit/push或运行ROS/SITL/PX4。

## 实现与全时段

ContactWindowTask 的显式已采用记录入口从 Tc 构造原50ms前缀与同source未来候选，pending descriptor没有控制，private witness不允许外部注入。独立Ta ready-to-adopt receipt核对身份/cache/估计球包含/当前独立reference，再交原owner创建时Tc参考与原命令时间戳；20ms alignment和其他原门保持。成功后外部执行模型才采用一次u0；规划/接收失败0新command/0直接plant推进、清history。缺失/早迟/重复/owner/clock/epoch/generation/cache/球/nonfinite/reference/OOD/manual被拒绝；成功receipt只允许一个同Ta新planning tick。短T<=Ta被排除，尾段仅完整新source path+terminal合格且上一采用hold_end==T才保持旧cache，不求解N0。到T仍RECOVER，没有DONE。

新11/11 GTest、2/2 CTest exit0。五原scene固定T1001，完整1000→1001，各20周期/200实际5ms小步/17次独立采用，合计1000步/85采用/5 tail；连续动力学、原path39/terminal42、支持点区间几何和冲击代理真实记录。独立Python不调用被测solver/plant，重算全部步骤/解析ZOH/接触量/区间及source身份，最大差9.020562e−15≤原1e−10。20组明确异常receipt、重复/owner/source/人工/未声明rate误差负例无新命令/额外推进。

| 场景 | 几何区间最小 mm | 实际terminal42最小 | 实际末端ep mm | 姿态失配 rad |
|---|---:|---:|---|---:|
| STATIC | 4.366383 | 0.022143144 | -0.006819/-0.003410/4.429044 | 0.000002429 |
| TRANSLATION | 4.366383 | 0.022143144 | -0.006819/-0.003410/4.429044 | 0.000002429 |
| HEAVE | 4.362630 | 0.022124518 | -0.006649/-0.003324/4.425327 | 0.000002477 |
| ROLLPITCH | 3.006544 | 0.015344679 | -2.355350/-0.825875/4.462606 | 0.008388814 |
| COMBINED | 3.446502 | 0.017543901 | -1.212387/-0.646597/4.448764 | 0.005731045 |

actual normal/tangential velocity、FRD/deck angular mismatch、J/E/separation、全39/42 margins和足gap逐步保存在raw及independent_release.json。所有sampled path零违规，最小path0.015343954；数值区间最小3.006544mm，末端足gap均正。actual_touchdown=false/landing_success=null，未测碰撞/触地成功率/反弹/settle，J/E仅代理；已预测末端不是实际触地。

## 原失败与同输入修复

第一轮 fixture 旧 adopted rate error=0，却提供 observed .0001，正确拒绝；原失败/source保存，完整测试显式提供旧cache .001N/.0001rad/s，扩大前缀不确定性并保持所有原接受门。补充负例仍拒绝原0误差声明。

warm策略在并行编译及隔离release都超时，不能归因仅为并行负载：STATIC/TRANSLATION/HEAVE原Tc1000.6/N7 warm raw2/100SQP/600QP后原cold raw0/6SQP/36QP；COMBINED原Tc1000.5/N9 warm64SQP/384QP。已冻结原四未来request/source及全部attempt。只在显式offset1 binder第一solve前reset solver history，保留offset0默认warm、库/生成数学/代价/100迭代/容差/所有门；同请求预留仍用真实已验证primal。四原未来request JSON逐值完全相同，实际cold Bound并经独立动态/约束核验，各solve约3.77/3.80/4.03/4.25ms。原warm/timeout输入与FAIL不删除，不宣称warm修复或全域cold收敛。

最终100 planning完整wall mean8.069/P95=19.552/max23.807ms、0次50ms错期；85 receipt max.318ms，85对应planning+receipt max19.796ms。包括prefix、全部binder/refinement、复制、owner与receipt，raw日志/独立评测写盘在API外，physical synthetic clock不等于host wall。原release四失败与最大72.372ms保留，50ms/WCET整体仍未qualified。

## 回归、保护与剩余

原zero-delay五场景8/8与独立2/2通过，10组trajectory/native与前轮封存字节相同；原reservation19/2、window12/200、前缀10/2、NMPC22/preflight6/固定ROLL和冻结HEAVE通过，包隔离symlink/compile_commands经审计纯C++571/33(raw604)通过。当前完整旧链21入口18 PASS/2 FAIL/1依赖NotRun、exit8（含zero-delay新2）；扣除该2就是原19入口16 PASS/2 FAIL/1NotRun。原名义恢复和native double23条/max.000231411533>5e−5保持，旧reset/fresh/cold26/A-CP与全部deadline FAIL保持。原window max48.240ms/0错期，protocol保留1错期。

所有命令/env/退出/log、早期失败与source快照、四原失败输入、编译依赖/产物/XML/raw与成员SHA随RUN封存。首次audit exec工作目录未创建，子进程未启动，非审批拒绝，原启动错误单独记录；后续实际audit exit1保留。raw归档位于/var/tmp/contact_delayed_dispatch_evidence_20261012，仓库只存索引/manifest与轻量结果，旧历史未删除/移动。范围外dirty、HEAD/index/PX4、71334历史记录和冻结库/ROLL/HEAVE按保护清单核对；旧header symlink只保护linktext，授权当前目标随源码变化，原字节有快照。

真实联合资格EMPTY/H0；PX4实际采用/执行lag、一般非对齐或多周期延迟、完整多机会恢复、公平冻结baseline/必要消融、formal roundoff/真实校准/接触未完成，原运行禁令保持，GOAL未完成。
