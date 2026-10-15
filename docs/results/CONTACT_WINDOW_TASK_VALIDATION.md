# 有限接触窗口、四态任务与完整离线precontact验证

日期2026-10-11。状态 **CONTACT_WINDOW_TASK_OFFLINE_PRECONTACT_VERIFIED**，范围 `KNOWN_SYNTHETIC_FROZEN_COMPUTE_TIME_IDEAL_RATE_FINITE_WINDOW_TASK`。最终GOAL未完成；runtime/formal=false，真实joint registry EMPTY、真实H=0；实际触地次数0。

## 实现与输入输出

先冻结[理论](../reference/CONTACT_WINDOW_TASK.md)、[构建§18](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)及qualification_contract/precode_manifest，再编码。仅新增ROS-free ContactWindowTask与standalone测试；point/prediction/coverage/rollout/binder/nominal/solver、package CMake、默认GN/guard OFF、qualified库及冻结baseline均未改。无新依赖、publisher、ROS订阅、arm/land/disarm或SITL动作。

同一当前feedback和完整不可变packet支持最多20个严格递增、精确coarse endpoint T；任务自己生成request_sequence，保持来源序号/epoch/所有mean/球和约束，截取原dense prefix后由原binder实际solve/完整coverage。按T搜索到首个真实Bound后停止，不从外部result晋升，不插值可行时刻为连续窗口。短T实际solver失败后另T重新真实solve通过的搜索用例保留；必要reach筛选永不单独COMMIT。

不同物理tick连续同绝对T的正witness才COMMIT；无窗口/变T清未commit count，硬失效无迟滞延后。COMMIT锁T，每tick用当前状态/上一实际control/球重新求解，N递减；T耗尽、prediction/solver/coverage/owner失效立即RECOVER，无命令。当前clock与request/initial时间必须精确同值，最近返回control必须与下一request.previous相同；这种采用关系仅在本轮ideal offline plant中实际验证，真实PX4采用另需证据。

规划COMMIT与控制资格分开：使用原RuntimeControlOwnershipStateMachine，任务不生成反馈或将ACCEPTED当BODY_RATE确认。首/后续物理u0都经原normalized/rate/独立reference/时序连续性门；thrust_scale=30 N/normalized只属显式synthetic接口条件，不是推力辨识。首次调用绑定owner对象，owner需存活至任务结束，更换实例撤销两者并ABORT；新任务接用已有TERMINAL_CONTROL拒绝。这里验证对象与串行消费契约及两种误用，不证明进程/publisher或真实PX4唯一控制权。

RECOVER失败当次清witness/history并停止；后续仅从独立新鲜恢复source/state/heartbeat请求POSITION。独立post-request POSITION反馈确认后仍须显式ack才能回WAIT，重新readiness/previous anchor；固定mission deadline不刷新，wait/recovery都有有限超时。恢复运动控制和真实上升/接触行为未在本轮资格化。人工abort/任务时钟异常锁存ABORT，无零推力/hover假fallback。

## 实际模块与回归

| 验收入口 | 真实结果 | 证据（均在新RUN） |
|---|---:|---|
| 新窗口/四态GTest | 22/22 | standalone_complete_final/contact_window_task_test.gtest.xml |
| 原owner两个GTest | 50+20 / 70 | 同目录两个owner XML |
| 原point/guard/coverage/rollout/binder | 12+25+23+18+23 / 101 | 同目录contact_terminal/*.gtest.xml |
| 新standalone完整入口 | 10/10，193 GTest+2 Python | ctest_complete_final.xml；suite_complete_final.result.json |
| 独立完整task/plant/指标 | PASS，1,000实际采样点 | standalone_complete_final/window_reference.json |
| 原binder独立Decimal/解析capture | PASS，400 Decimal/8,000 draw | 同目录contact_terminal/independent_reference.json |
| 原NMPC完整相关门 | 22/22；65 GTest含legacy1 | regression_ctest.xml；regression/standalone/*.gtest.xml |
| 原预检/固定ROLL/冻结HEAVE | 6/6；两原输入replay exit0 | regression_preflight.xml及两个result/log |
| AGENTS symlink/compile_commands包级 | 565/565 GTest、33/33 CTest | colcon_required_build/test_results；package_required_results.log |

raw colcon598=565用例+33包装。各phase重复、两种package build、独立wrapper与旧module不重复计算独立实验。原NMPC六场景、四消融、warm/cold/reset/失败清history、all-N曲率与完整名义precontact门本轮实际重新运行；A-CP原失败仍按原预期通过，不作为新窗口消融或公平baseline证据。

新22例覆盖有限搜索/无窗口/原不可达/非法或重复T/上限、same-T不同tick迟滞/变T清count、固定T锁定、H0/OOD/stale/coarse mismatch、球增大撤销、request反馈分离/真实u0归属/measurement与不连续reference拒绝、当前时间与previous不匹配、clock回退/repeat/reset/epoch/非有限、wait/mission/T/recovery截止、独立恢复显式ack、缺恢复源/人工中止、双owner/已有active owner误用、真实相邻warm control与失败清history后cold，以及新六场景完整任务。失败分支无command/evidence，不推进plant；未用fake callback/result或替换原失败输入证明选择器。

## 新完整离线任务及独立评价

原五可行reference的初始state/previous/physical/运动配置与T=1001保持；新known-synthetic协议沿前一已验deck[5,2,3,1]/UAV[5,20,3,4]全区间界、四渠道H=1s、小球各1e-4、held rT=1e-3N/rW=1e-4rad/s。这是显式离线条件，不是真实校准或概率。每tick新当前预测packet来自显式合成provider，UAV只传当前独立plant反馈；不读actual未来状态。计算时物理clock冻结，未模拟真实计算/采用延迟。

五场景每个完整1.0s、20周期：前2周期（0.1s）使用独立approach实际保持输出；不同tick确认后只发BODY_RATE意图，独立反馈后18周期执行当次真实bound u0。共101个tick含infeasible首次、100个实际backend请求、85次warm被接受、90次terminal commands、10次independent approach holds。它们是5个确定性precontact episode，不当随机成功率或触地成功；infeasible无窗口即停止，0 command/0 plant advance。其初始actual诊断保留，仅作失败输入评价，不算执行到T的终端指标。

下表全为独立plant执行到T的**实际precontact**；foot gap均正。J/E/separation是smooth代理，未发生冲击/碰撞或测量rebound/settle。

| 场景 | 周期 / 终端命令 | 足端gap mm范围 | 接触点XY误差 mm | 足端最大法/切速度 m/s | 姿态 / 角速度失配 rad, rad/s | J Ns / E J / separating m/s | 实际path39 / terminal42最小margin |
|---|---:|---:|---:|---:|---:|---:|---:|
| STATIC | 20 / 18 | 4.348–4.349 | 0.0085 | 0.0000970 / 0.0000038 | 0.0000014 / 0.0000217 | 0.0001934556 / 9.678174e-09 / 3.898663e-05 | 0.0217405 / 0.0217405 |
| TRANSLATION | 20 / 18 | 4.348–4.349 | 0.0085 | 0.0000970 / 0.0000038 | 0.0000014 / 0.0000217 | 0.0001934556 / 9.678174e-09 / 3.898663e-05 | 0.0217405 / 0.0217405 |
| HEAVE | 20 / 18 | 4.346–4.347 | 0.0084 | 0.0000970 / 0.0000038 | 0.0000015 / 0.0000217 | 0.000193442 / 9.676806e-09 / 3.898695e-05 | 0.0217322 / 0.0217322 |
| ROLLPITCH | 20 / 18 | 2.950–5.783 | 1.9489 | 0.0009662 / 0.0037754 | 0.0086387 / 0.0052625 | 0.000190735 / 9.417685e-09 / 3.904861e-05 | 0.0147504 / 0.014752 |
| COMBINED | 20 / 18 | 3.399–5.322 | 1.0308 | 0.0006819 / 0.0025353 | 0.0059253 / 0.0035907 | 0.0001914613 / 9.486628e-09 / 3.903145e-05 | 0.0169969 / 0.0169969 |

五场景actual sampled constraint violation=0（原1e-8数值门），且所有实际terminal margins正。实际约束在0.005s小步起点及最终状态核对；完整候选路径另有原refined numerical coverage。采样与已验数值witness不推导全域formal ODE/libm、真实碰撞或不间断实际飞行资格。

Python独立读原request/result和完整source/任务trace，核对T、N20→1有效prefix、epoch/source/index/current/previous/request sequence、raw0/KKT、command=同结果u0、owner/feedback/意图、path/terminal正witness，再按独立小步RK4和long-double解析ZOH重放100个实际控制区间并核对39/42约束及杆臂p/v/R/omega、smooth/raw impact。包含855个执行后续候选coarse状态对照；最大独立误差8.11623685e-12，预算沿原值，无通过增加epsilon救援。固定目标r_DC的e_v与足端投影material-point速度分别比较，二者不可混为同一指标。

## 完整耗时与保留失败

API返回后的101次完整window调用（不含constructor、预测输入生成、外部feedback刷新及日志落盘）mean/P95/P99/max=8.218/21.691/33.907/50.289ms。完整包含候选复制/搜索、真实solve、原validator/coverage、owner资格与审计输出返回。100个保存solver请求mean/P95/P99/max=6.870/19.245/31.868/46.864ms。只有这些完整任务记录按此口径导出，其余unit calls不混入。

全部满足原1.0s离线开发门；完整50ms错期 **1/101**，realtime/WCET未通过。原前一完整内部计时记录50.105ms错期也保留；增加外部完整计时/移动输出不删除较慢记录，不重设门。真实延迟/执行残差/50ms qualification需后续处理。

首轮suite exit8：20新例5通过/15失败，原因fixture task/owner epoch=1对冻结request epoch=20260923；原身份门正确拒绝，先保存first_failure_sources/日志/不推进plant，再仅纠正fixture，request/mean/control/physics/gates不变，wrong epoch负例保留。epoch修正后20/20通过，独立参考因JSON输出字面量 .0001不合法失败；仅修正十进制前导0。

owner_repro先实际exit1/两例失败：更换owner时原owner仍eligible；新task接用已有active owner返回了真实command。pre_owner_fix_sources/XML保留，只在新task共享入口固定owner/拒绝已有active，最终同负例通过。独立Python随后发现固定r_DC的e_v与投影contact速度比较错误，最大差2.03e-5m/s；先记录independent_velocity_semantics_contract与原Python，再纠正参考公式，原C++/状态/命令/门不变，受影响独立入口exit0。最后新增完整API返回后计时和移动输出，从新的standalone_complete_final重建，全部10入口当前源码通过；不把中间9/10或补充包装写作最后10/10。

## 复现、保护与剩余工作

新RUN build/contact_window_task_20261011。见[指南§18](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，复现必须全新RUN/cases，已有输出独占禁止覆盖。当前GCC11.4、Eigen3.4、GTest1.11、CMake3.22.1、system Python3.10.12/NumPy1.21.5；原NMPC工具仍用pinned venv NumPy1.26.4/acados。无新增/升级依赖。原22门/configure/replay argv在regression.py及result/log；package_required_tasks.py包含source ROS+消息workspace、symlink-install/compile_commands、隔离build/install/log，且只跑审计33纯C++targets。已有unused parameter警告不改。

13文件白名单；11个历史证据树、范围外dirty/untracked、Git HEAD/branch/index和冻结baseline/qualified库前后SHA保护必须PASS，source_manifest_final/artifact_manifest_final/actual_facts_final/qualification_decision收口。原默认配置与所有失败历史保留，未stage/commit/push/reset/clean。

下一步预登记多机会/窗口内外/错失/等待与恢复的完整实际离线协议，复用本task运行冻结baseline同输入/同物理时段/同等待预算公平比较及必要消融；不能以本轮单T五场景、原名义消融或长期WAIT代替。独立恢复运动、实际连续路径资格、50ms、真实联合预测/执行校准/可信H、PX4唯一发布与采用/接管、碰撞/反弹/稳定性分别仍未最终验收。所有SITL/online takeover/dynamic descent/contact/formal capture/hardware禁令保持；现有未校准H0数据不用于安全概率或救援调参。当前 [[GOAL:CONTINUE]]。
