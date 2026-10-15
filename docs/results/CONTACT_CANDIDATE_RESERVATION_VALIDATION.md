# 接触候选余量预留与连续恢复重新COMMIT验证

2026-10-12。状态：**CONTACT_CANDIDATE_RESERVATION_FIXED_T_PRECONTACT_VERIFIED**。证据根`build/contact_candidate_reservation_20261012`。本轮仓库写入/构建无需审批；没有stage/commit/push或启动ROS/PX4/Gazebo。

## 实现及范围

先冻结[理论](../reference/CONTACT_CANDIDATE_RESERVATION.md)及[构建指南§23](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。新增顺序约束余量构造，复用原point/guard/rollout/coverage，给原path39/terminal42设置非负下界并重新真实求解；最多4次，eta=1e-7，原全部数值/物理/1s门不变。下界接口独立校验原nominal margin与提交下界，普通solve恢复零下界。只有同请求完整逐值身份一致的真实已验证candidate可重用其primal并从原x0重新RK4；dual reset。失败诊断末态绝不参与初始化，失败清history/无candidate/无命令/无plant推进。

构建开关CONTACT_CANDIDATE_RESERVATION默认OFF，输入reserve_constraint_margins默认false；新target明确选proposed构造，冻结tests保持原策略。默认GN/guard OFF、生成模型/54参数ABI、EXACT资格库和Rule/Relative/PIRMPC基线不改。此构造不是全域robust OCP或校准概率证明，最终资格仍来自原完整coverage。

## 实际测试及回归

| 入口 | 实际结果 | 范围 |
|---|---|---|
| standalone_release新GTest | 19/19，exit0 | 原5个恢复用例+10个原失败请求+下界/history/单调/大球用例 |
| reservation_release.xml | 2/2，exit0 | 最终源码、新target及独立连续/输入/公式/零dual复核 |
| verified_dual_and_reference | exit0 | 再核实际提交primal、零pi/lam及完整数学，非新独立实验 |
| release_dependencies.xml | 14 PASS/2 FAIL/1 NotRun，exit8 | 最终源码的原12个window门和200 GTest全部通过；native9/float334通过；原名义恢复失败和native double失败保留，依赖Py未运行 |
| current_regression_ctest.xml | 22/22，exit0 | 原固定ROLLPITCH、冻结HEAVE、六场景、消融、warm/cold/reset及失败history等；前置6/6和两固定重放exit0 |
| package_required_* | build/test/results均0 | 571 GTest/33 target；colcon原始604，0 errors/failures/skips |

原10个请求和source分别逐值相等，物理/初态/previous/固定T/201节点/误差不变；原名义策略仍10/10拒绝，新策略10/10 Bound，共20个真实backend attempt。独立NumPy构造公式差2.776e-15；10个同请求初始化逐项匹配前一真实成功u并独立reroll，实际pi/lam全零。不同seq/state/节点/variant不能进入此分支；大球新策略也拒绝并清history。输入与历史文件SHA见原recommit_failure_inputs及新保护清单。

## 完整连续物理结果

沿用原STATIC初态、原1000.2尾部异常、原20ms空窗、原native恢复目标、原任务预算和原新T=1001.95。旧已采用命令只由独立执行模型在故障空窗推进，故障task直接推进0，采用时间不刷新。故障checkpoint与原证据差7.744e-15；实际恢复爬升51.868mm后才ACK回WAIT。

重新规划实际采用18条终端命令，完整物理时间1000→1001.95、408个RK4子区间，17个native控制记录；全部实际path39样本违反0，最小margin=0.000333437，20维几何数值区间最小9.66926mm。连续plant/解析ZOH和独立点指标差最大3.553e-15，central COM→B差5.551e-17，native float独立差0；沿用原1e-10/1e-12/5e-5等门。

实际末端：接触位置误差deck=[−0.273483,−0.136721,9.736194]mm；四足gap=9.73463–9.73776mm；normal相对速度=−0.000210873至−0.000133244m/s，tangent约0.000141023m/s；姿态失配9.12488e-6rad，相对角速度0.000227210rad/s。smooth J=0.000311936Ns、E=2.51628e-8J、separation=4.13046e-5m/s。实际terminal42最低0.0262244。

这是**PRECONTACT**：没有碰撞，actual_touchdown=false、landing_success=null，末端任务因固定机会结束进入RECOVER，不是DONE。上述量不能称为触地误差/实测冲击或反弹。空窗旧terminal控制在资格撤销后仍保持70ms命令年龄的风险单独记账；它是用户已授权的离线保持假设，不证明真实PX4采用/切换。

## 求解耗时与保留失败

最终standalone_release完整协议26次API：mean9.737ms、P95=24.837ms、max27.297ms，50ms错期0。最终原window101次完整wall max49.268ms/0次错期，原protocol153次max52.974ms/1次错期。前一standalone_verified的window max53.356ms/1次和protocol max52.080ms/1次、旧102.090/53.651/52.576/56.582ms失败全部保留；完整50ms/WCET仍未通过。compute/adoption delay仍零假设，不能用局部26次替代真实实时资格。

最后修正多次预留求解的统计：solve elapsed/backend elapsed累加全部调用，attempt累计耗时加上前次调用偏移，完整binder/task仍以整段wall time计。新断言核对backend和总solver时间不超过完整API；standalone_release与standalone_verified的trajectory.jsonl/native.csv字节相同，数值轨迹没有改变。不同重放的耗时只作为本次观测，不累计独立实验样本。

首轮17例通过但只重新采用1条命令，1001.1后继失败；第二轮保留相邻history后，1001.1下界cold仍失败，补充的完整T门exit8。standalone/standalone_final及before_history_fix/before_validated_seed保留。改为同请求私有已验证primal重积分后通过完整T，未调tol、换失败输入或重用失败iterate。

早期全局启用profile使两条原拒绝语义测试失败，reservation_profile_units.xml/日志保留。以显式构造策略区分冻结与proposed，原测试/输入/预期不改；最终原23个binder门在默认false通过，新10请求同时检验false拒绝/true Bound。原native double23条差异最大0.000231412>5e-5、原baseline reset/fresh 1.029e-6>1e-9及A-CP失败均保留。

## 复现与剩余

每次配置/构建/CTest/独立脚本有run.py保存argv、env、PID、退出码、耗时、日志SHA；所有证据独立输出，未覆盖历史。最终source/dependency/artifact manifest及保护结果见本RUN，按指南可从空目录复现。包仅选已审计的纯C++ `_test$`，没有运行Python/launch/在线实验。

尚需多场景/多机会连续恢复、执行/采用延迟和完整任务的冻结baseline公平比较与必要消融。真实联合预测/执行资格EMPTY、真实H=0、实际PX4唯一消费/反馈/响应及接触/反弹/settle均未验收；SITL、在线接管、动态下降/接触、正式采集和实机禁令保持。GOAL未完成。

历史保护另行区分regular文件与安装symlink：17个历史树47,454记录及995个范围外源文件不变；5个旧安装树的10个头指针仍指向当前两份已授权修改的头。原linktext有旧manifest证明、原头字节已保存在initial_source；不能把这些live安装头宣称为immutable历史header。首次保护审计因未识别*_final/symlink字段而报缺证，原FAIL保留，补全已有独立manifest后通过，没有修改历史树。
