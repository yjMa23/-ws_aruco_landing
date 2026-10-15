# 五场景完整连续恢复与重新COMMIT协议

2026-10-12，编码前合同。范围仅为明确known-synthetic、ROS-free、ideal body-rate执行的离线集成；不授权SITL、接管或接触。

## 输入输出及假设

复用CONTACT_RECOVERY_HANDOVER和CONTACT_CANDIDATE_RESERVATION：原五个reference_scenario（STATIC、TRANSLATION、HEAVE、ROLLPITCH、COMBINED）的初态、previous、physical33及deck配置固定。坐标仍COM NED/FRD Hamilton，时间同epoch20260923、origin1000s。GT仅用于显式合成预测输入与独立plant/评价。输入球0.0001、thrust/rate误差0.001N/0.0001rad/s、生成库/容差/数值门不改。

原STATIC协议只参数化scene：1000.2s source OOD；故障调用无命令、无直接推进。独立执行器保持1000.15s实际已采用terminal命令到1000.22s，采用年龄不刷新。1000.202s恢复请求、1000.21s独立POSITION反馈，1000.22s才采用原native position控制。恢复目标仍NED [0,0,-0.38]m/yaw0，推力映射29.43N；没有随甲板运动调整目标。恢复实际上升至少0.05m且v_z<0，再按原50ms网格对齐/ACK/重新规划，T=start+1s。maximum WAIT0.5s、RECOVER0.8s、mission1002s全部固定。

五个正例须完整到各自固定T，不能只统计首条重新COMMIT。末态正gap是PRECONTACT，T耗尽仍RECOVER，不宣称DONE、触地成功或反弹/settle。所有场景输出完整request/result/source、adoption、owner转移、native输入输出、每个RK4实际状态/约束、完整API耗时及summary。另用原第六INFEASIBLE输入验证有限WAIT退出、零terminal输出/零task直接推进；不会替换为容易的失败输入。

## 实现与验收

不新增控制算法或修改已验证模块。将原测试中的连续协议提取为带scene参数的函数，原测试仍以STATIC调用；新standalone明确开启余量预留，五个参数化用例复用同函数。原STATIC actual trajectory/native字节须与上一已封存release相等。原nominal测试及其保留失败继续运行，不改变期望或删除门。

独立NumPy基于原公式重新生成各scene甲板、RK4/解析ZOH、point/path39/terminal42和20维几何区间下界；核对所有实际采用来自真实成功candidate/native输出，失败无候选/命令/直接推进。原门：path≥−1e-8、几何区间>0、实际terminal≥−1e-8、plant/metric≤1e-10、COM→B≤1e-12、native float≤5e-5、恢复预算、完整API≤1s。50ms miss另行报告，不用1s门替代实时资格。每场景原source先于求解生成，评价标签不回注规划。

若任何新场景失败，保留全部失败输入/日志/退出码，定位实际根因后在同输入与原门上修复；不改恢复目标、物理误差或deadline制造通过。原固定ROLLPITCH/冻结HEAVE、六场景/消融/history22门、window12门和纯C++包回归照常执行。

非零compute/adoption delay尚未资格化：本协议只有原恢复切换20ms保持，terminal计算/采用仍零延迟假设。后续须先建立延迟前缀的执行/预测覆盖，再授权消费延迟命令，不能用旧witness的request-time资格推断未来采用资格。真实H=0、联合registry EMPTY、runtime/formal=false；本协议不是公平baseline任务对照或最终方案验收。

## 同输入失败后的增量预留合同（编码前补充）

首轮五正例中TRANSLATION失败，STATIC/HEAVE/ROLLPITCH/COMBINED通过；原STATIC的trajectory/native字节与上轮一致。原19–23请求每次真实名义成功加4次成功预留求解，仍有负path下界（−1e-5至接近0）；迟迟不能绑定，原26请求随后cold raw2。全部原请求/source/尝试已冻结于translation_failure_inputs.json，不改变初态、运动、目标、球、固定T、预算或eta来救援。

仅新增显式候选策略extrapolate_reservation_increments，默认false，原预留算法保留。设b=max(L,0,h−coverage+eta)。已有正下界L时，在观察到新的扣量增长b−L>0后，额外预留同一增长量：Lnext=b+max(b−L,0)；L=0时仍为原b。这给下一候选留出一次已观察增长的空间，无新增调参常数、无增加4次预算、无降低任何约束。它仍是候选局部启发式，不宣称增长上界或收敛证明；最后真实求解和完整coverage继续原门。

新策略只在新矩阵显式请求；原10个冻结STATIC失败输入、原算法公式门及原名义对照仍保留。独立NumPy须复算非零L时的逐项公式、首次与原算法一致、下界只增不减/不确定性增大不减小；非法组合与非有限/overflow拒绝，无candidate/命令/直接推进。冻结首个TRANSLATION失败请求19须在同请求/source数据上额外重放；原26 cold失败单独保留，不能通过替换其输入宣称数值修复。

首轮INFEASIBLE新oracle错把软件WAIT预期延长到0.5s；原输入在0.05s时甲板位移1.25m使支持点超出原1.2m几何边界，原模块正确进入RECOVER。保留该错误预期/源/日志并按独立几何修正新oracle：原0时刻不可达WAIT，原0.05s硬几何RECOVER，原0.8s恢复超时ABORT；无物理推进，不计入连续plant成功率。角度独立配置按原公式degree*pi/180的运算顺序，修正1.5度表达式的一ulp误差，不放宽原逐值配置门。
