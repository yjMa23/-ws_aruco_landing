# 接触任务连续离线恢复切换协议

2026-10-11编码前合同。用户已明确允许独立执行模型在20 ms切换空窗重放故障前已采用命令，并要求单独记录风险。仅ROS-free显式合成离线；不解除任何SITL/接管/动态下降/接触/采集/实机禁令。

## 输入输出与假设

输入为原STATIC scenario/物理33参数/原初态、原window fixture与qualified offline backend、只读PX4位置/姿态内核及其默认YAML。COM G使用NED m/m/s、Hamilton FRD→NED q；输入u=[T(N),omega_FRD(rad/s)]，时间为原synthetic epoch20260923，绝对起点1000 s。计算/传输/采用在本离线协议视为同一时刻，另记录真实API wall time；此假设不是50ms/WCET资格。

重现原cycle0..4所有输入与候选：前两次尝试近端失败候选及1001，后续锁定1001，1000.2时只置原tail_or_ood=true。failed evaluate必须null command/evidence、撤销terminal资格、清generation，无plant调用。独立执行器仅保留自己的实际已采用记录[u,producer,adoption_time]；故障结果不得替换该记录。1000.2到1000.22持续采用1000.15的terminal命令。恢复意图1000.202、独立POSITION反馈sample1000.209/receive1000.21、native实际首次生成/采用1000.22分别记录，反馈不能提前宣称实际采用。

原解析ZOH动力学dx/dt=[v, g ez-(T/m)R(q)ez, .5 q⊗[0,omega]]；原独立RK4不裁剪，gap被事件分成1/1/8/10 ms，内部步长≤5ms。每个保持区间按exact ZOH对照原1e-10门、记录path39/terminal42及几何20维数值下界（非formal概率证明），持续状态/时钟无检查点重置。

原r_BG=[.02,-.01,.03] body B→COM G；native当前测量必须p_B=p_G-Rr_BG、v_B=v_G-R(omega×r_BG)、a_B=a_G-R(omega×(omega×r_BG))，alpha=0为保持段左极限，a_G=g ez-(Tprev/m)R ez。使用central shift_rigid_body_point，实际q始终来自plant。恢复目标为COM(.02,-.01,-.35)，预定level desired参考将其转换成B目标(0,0,-.38)，yaw0；native输出desired q独立于actual q。native归一化推力映射29.43N、原owner映射30N分别记录，重新冻结owner anchor用实际T/30，不混用两个标度。

## 恢复、再规划与失败边界

原task一直RECOVER并实际tick/watchdog；原0.8s恢复、0.5s WAIT、1002 mission预算不变。native每50ms一次（最后30ms对齐后续原50ms网格），恢复最多到1000.95；每次检查实际COM相对故障已上升≥.05m、vz<0及本次路径/几何通过。满足后下一原50ms网格之前1ms显式ack，才回WAIT；否则原恢复到期ABORT，无假的成功。再规划从新generation和实际状态/previous/native desired参考开始；固定新T为首个新tick+1s且必须<1002，连续两次确认与请求/反馈分离，之后锁定T。未到terminal命令采用前独立native保持恢复目标。T耗尽无qualified真实触地，进入RECOVER，失败tick无advance并结束本有限协议。任何实际gap≤0结束pre-contact域，不宣称触地成功或模拟反弹。

输出实际每次采用ledger、失败事件、模式事件、完整request/result/source包、积分步/所有margin/interval/完整耗时及summary。首/后续恢复命令沿原path39 gate评估，负值保留FAIL，不限幅、不改原输入/阈值；若已有失败仍可离线记录实际反例轨迹，但不ack或称其合格恢复。额外边界用例：无请求后新反馈不得采用native；人工中止不产生新命令或推进；缺失反馈/原恢复超时锁存ABORT；失败/无有效已采用记录不能假造hold控制。只验证软件协议，不证明真实唯一owner/消息/低层rate-loop/采用时钟。

## 验收

1. 原四段0.2s及故障状态与旧报告checkpoint逐分量≤1e-10，原失败不推进。
2. gap恰20ms、零遗漏/重置，每段held u等于实际1000.15采用u；单独报告gap位移、速度/姿态变化、路径/interval、旧控制年龄和风险。
3. 请求、反馈、采用严格分离；唯一执行producer，RECOVER→WAIT必须实际恢复≥.05m及原预算通过；重规划generation更新且不复用旧witness。
4. 原path39≥-1e-8、几何20>0、exact/独立Python plant和metric≤1e-10、central point≤1e-12；native同输入float32 oracle≤5e-5，原double FAIL保持。
5. 所有原失败/超时/人工中止零新命令/零直接推进。完整window12、NMPC22/预检6/固定ROLL/冻结HEAVE、审计后包级571 GTest/33targets回归实际执行，保存argv/env/exit/log/XML/SHA。失败一律如实保留；不把部分PASS称module-qualified或GOAL完成。
