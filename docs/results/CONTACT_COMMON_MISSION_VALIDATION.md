# 48组共同输入任务对照、消融与独立重放

2026-10-12。状态：**SHARED_INPUT_48_PRECONTACT_TRACES_REPLAYED_WITH_CONTROLLER_FAILURES**。48组原始试验已执行、独立重放、逐组统计、相关回归并封存；控制验收仍FAIL，最终GOAL未完成。C++ PASS仅验证runner完成和内部不变量，不能替代任务或接触验收。

协议见[共同任务合同](../reference/CONTACT_COMMON_MISSION.md)，复现见[构建指南§29](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。RUN为`build/contact_common_mission_20261012`；原始文件在`archive_manifest.json`索引的`/var/tmp/contact_common_mission_evidence_20261012/raw_evidence.tar.gz`。归档保存失败构建、最终build/cases、回归和包级产物，成员SHA与源/依赖清单可复核。没有stage/commit/push，原dirty、Git index/HEAD、PX4及所有历史证据保持。

## 输入与比较范围

8方法×6场景：冻结Rule、Relative MPC、PIRMPC(.25)，PROPOSED，以及A-UNC/A-CP/A-PRED/A-ATT。五场景为原static/translation/heave/rollpitch/combined，另用原25m/s不可行输入。冻结节点、YAML、QP、native核、模型/库、solver门和既有失败输入不修改。新增仅test-only runner、独立checker和文档。

所有方法从视觉接管后同COM(.04,−.025,−5)、v0、Rx(.005)Ry(−.007)、hover14.715N出发；同33物理/几何参数、native默认值、29.43N/normalized映射、ideal-rate COM plant、20Hz/.05s ZOH和.005s评价步。每scene/clock只创建一份immutable源，3,600文件/723,600节点，原21coarse/201dense解析绝对mean、四通道.0001误差、控制误差.001N/.0001radps；三冻结基线消费原接口支持的当前值/CV/PIRMPC参考，proposed消费该共同packet。每方法自己的当前body/previous adopted command为独立反馈，不能把不同方法的实际plant伪装相同。

30s有限预算。冻结基线执行原reactive window/分段下降/final；proposed执行原Rule接近到TEST_HEIGHT后调用原窗口/NMPC。唯一机会带[1014.60,1014.65]/T1014.65在本轮运行前登记，未按结果顺延。A-UNC源文件不改，消费副本显式忽略误差；其余为原中心接触/ZOH预测/无终端姿态OCP variant，外层原39/42门保留。它们不构成impact-only/tracking-only消融。

本实验是explicit known-synthetic development，含以前试验已使用的运动和时段，不是独立heldout或真实校准。真实H=0、联合资格EMPTY，无安全概率宣称。没有GNSS/相机/在线估计器完整输入、真实PX4执行lag或碰撞/反弹/settle模型；SITL、在线接管、动态下降/contact、正式采集和实机禁令保持。

## 48组实际结果

| 方法 | 组数 | 模型域终止 | 完整周期超时拒绝 | 30s预算到期 | 实际小步 | terminal采用 | 完整周期max ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| Rule | 6 | 5 | 0 | 1 | 22,880 | 0 | .080224 |
| Relative MPC | 6 | 5 | 0 | 1 | 22,867 | 0 | 1.717675 |
| PIRMPC | 6 | 5 | 0 | 1 | 22,870 | 0 | 1.457400 |
| PROPOSED | 6 | 0 | 5 | 1 | 20,387 | 0 | 102.278623 |
| A-UNC | 6 | 0 | 5 | 1 | 20,387 | 0 | 1,095.025030 |
| A-CP | 6 | 0 | 5 | 1 | 20,387 | 0 | 66.083893 |
| A-PRED | 6 | 0 | 5 | 1 | 20,387 | 0 | 67.312749 |
| A-ATT | 6 | 0 | 5 | 1 | 20,387 | 0 | 68.711308 |

15组冻结基线在15.950–16.145s到未提交下一小步foot gap≤0的模型域边界，保留15个boundary trial；此前所有已提交actual foot gap>0。这不是实际碰撞、触地成功或完整30s安全通过。proposed及消融的五可接近场景均在13.65s因完整周期>50ms终止；8个不可行场景执行到30s预算到期，未进入终端任务。

总170,552实际小步；16,469生成native命令、16,444采用、16,443实际消费物理区间。25条生成但未采用的末次native命令保留。Relative MPC combined在1015.95已采用sequence321，但下一trial立即越界，消费时长0；该条保留且不算执行。详见`execution_consumption_audit.json`。endpoint指标按最后adopted control计算，是该命令条件下的接触前指标，不是PX4实测body rate；该零时长样本的最后实际消费控制另存。

60次planning、25份solver request/result：21份raw0/VALIDATED_CANDIDATE，A-UNC static/translation/heave/rollpitch四份raw2/NOT_CONVERGED。25份原请求、原result及SHA全部保存；raw2不推出“不可行”。本轮没有terminal采用、BODY_REQUEST_ACCEPTED或恢复物理执行，因此不能声称新共同任务的接管、恢复或消融收益已通过。失败terminal API均无new command、无直接plant推进；原独立执行者只消费已采用缓存，本轮没有运行获准20ms恢复空窗，不能借用上一轮结果计作新样本。

`metrics_actual_stops.csv`为48行独立统计，保存停止原因/时段、等待/状态转换、39/42、foot gaps、normal/tangent、p/v/R/omega误差、J/E/separation、沿途极值及完整耗时。`metrics_methods.json`提供分方法汇总，`independent_common.json`保存逐组解释与共同源SHA。停止点误差不是触地误差；沿途终端条件未满足不等于路径条件违反。

原39路径门负样本49,890：25m/s不可行场景49,488，五可接近场景402，全部保留。五场景最小path−.05483185648918121；包含原native接近阶段推力增量>3N，不剪裁或改阈值制造通过。不可行输入min path−574.4449929993118、min terminal−21,185,091.256112557单列，不能混作有效着陆域。170,505个沿途terminal拒绝样本保留。actual_touchdown=false，landing_success_rate和false_safe_rate=null；未测真实冲击/反弹/稳定保持。

## 独立重放与计时

系统Python/NumPy参考不调用被测binary/native/solver。全部共同源按原epoch/coarse相对网格与dense绝对插值重构；检查逐组初态、request源/物理/variant、采用序列/cache origin/previous control、未消费命令、全部实际RK4及未提交trial、COM→B杆臂和native float历史、39/42及全部评价指标。

| 检查 | 最大差 | 原门 |
|---|---:|---:|
| 723,600源节点 | 2.220446049250313e−16 | 1e−12 |
| body-origin杆臂 | 8.881784197001252e−16 | 1e−12 |
| native float | 1.7881393432617188e−7 | 5e−5 |
| actual RK4/trial | 1.4210854715202004e−12 | 1e−10 |
| 39/42及指标 | 7.275957614183426e−12 | 1e−10 |

最终独立checker exit0，含所有48组、180.351s验证运行；此PASS只确认记录与独立公式一致，不覆盖控制结果FAIL。早期checker失败日志及源快照保留：coarse节点误用absolute−epoch导致25m/s精度损失、list/array类型、浮点末尾微区间的old-cache判定、跟踪e_v与投影接触速度混淆。修正参考解释而不改48组原数据/原门。跟踪速度误差为inertial_relative−omega_D×r_DC，冲击代理使用actual投影接触点速度；二者分别核对。

| 计时边界 | 数量 | mean ms | P95 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|
| 完整controller→native/owner周期 | 16,469 | .399989 | .123024 | 1,095.025030 | 25 |
| window API | 60 | 23.440616 | 238.625474 | 269.791341 | 4 |
| solver API | 25 | 51.511309 | 243.039958 | 256.152996 | 4 |
| backend | 25 | 50.508013 | 235.278133 | 253.116338 | 4 |

完整周期包含同步diagnostic snapshot序列化/写盘；solver API/backend不包含这些外层I/O。21份raw0在solver API内完成仍未通过完整50ms采用门。A-UNC四份raw2连solver/API本身也超时。不能从上述数据分离得出无日志实时WCET，更不能将耗时较小的子API换作完整验收；WCET=false。没有为获得terminal命令去掉记录、改预算、选择较快seed或重跑替换48组。

## 构建、回归和封存

空目录corrected Release/compile_commands，explicit canonical PACKAGE_ROOT、原native/OSQP/acados/qualified landing pin，configure/build exit0；C++单个fixture遍历48组exit0/1PASS。缺plant链接和原生成器profile路径拼写冲突的两个build exit2保留。当前CPP字节与首次实际运行源快照一致；原类/库/模型无后续变动。完整命令、环境、退出码和日志SHA在RUN。

相关25个CTest入口：20PASS/3FAIL/2NotRun、exit8。FAIL为原冻结恢复WAIT重入锁、原reset/fresh1e−9一致性和native ideal-double5e−5；fixture依赖NotRun保留。原vertical与bridge独立参考直接运行exit0，不改CTest状态。window/task/owner/guard/coverage/rollout/terminal/math原回归通过，原失败数据不撤销。

原固定ROLLPITCH、冻结HEAVE分别actual replay exit0；preflight6/6，NMPC22/22（含原六scene/消融、warm/cold/reset、失败history）通过。原TRANS26 cold/A-CP/nominal恢复/旧deadline等历史FAIL和冻结输入仍保留，不用新PASS抹除。安全33纯C++包目标571 GTest通过，colcon原始统计604/0 errors/0 failures/0 skipped，build/test/results exit0、symlink-install/compile_commands；排除Python/launch/flight测试，未启动ROS/PX4/Gazebo，原unused参数warning保留。

封存核对93,187历史记录、范围外dirty文件、Git index/HEAD及PX4 pin；原archive均保护。最终10份范围内source、实际compiled dependency、所有新external文件/归档成员SHA和review.patch由RUN清单记录，`manifest_verification.json`为封存结论。新大raw置于/var/tmp，原仓库卷与历史数据不清理或搬移。

剩余：在新登记、同原输入与严格门下分离证据I/O与实际控制计时并实现有效终端执行；保留本轮所有FAIL，不能覆盖或更换请求。补齐impact-only/tracking-only独立OCP消融、一般机会生成、上游传感器/预测校准/执行残差、长失效任务和接触过程。真实PX4/碰撞/反弹/settle与全链路最终验收仍待外部条件及独立授权；本轮不解除任何禁令。
