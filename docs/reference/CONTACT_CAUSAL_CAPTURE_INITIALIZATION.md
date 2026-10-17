# 固定终点冷初值的因果制动策略

2026-10-15，实现前I/O、假设、推导、构建与验收。完整离线GOAL保持；原输入/actual previous、所有FAIL、baseline、dirty及暂存计划保护，不stage/commit/push，全部运行禁令不变。原20 inner约束消融负结果不改；对象是共同约束cost-only协议四项新数值失败与929.915134ms超时。

## 问题与必要条件诊断

原NoAtt ROLL tick276 attempt0（N10）实际raw2，100次SQP、QP累计9912次，最后互补残差.06863619332691515；原initial把实际previous的15.190097966194152N保持N10步，末位置向远离接触方向演化。raw2不是物理不可行证据，诊断iterate不得当候选、history或初值。其后N9/N8/N7的raw4也保持，不预设可行或不可行。

仅作独立诊断的必要集合：复用原四足均值给z_required/v_terminal上界及原Ez/Ev。以原previous率误差和原每步率slew外扩得M_k=min(1.5,abs(previous_rate)+error+(k+1)*(.15+1.15e-8))，Omega_k=norm(M_k)。原RK4阶段与终点相对步起点转角≤Omega_k*dt；累积theta_k=theta0+orientation_ball+sum_{j≤k}(Omega_j*dt+16e-8)。仅zero time ball且theta_last≤1rad应用，其他域不排除。Tlo_k=max(0,prevT−Terror−(k+1)*(3+4e-8))，Thi_k=min(30,prevT+Terror+(k+1)*(3+4e-8))。

a_i∈[g−Thi_k/m, g−Tlo_k*cos(theta_k)/m]进一步丢弃跨步推力耦合，是原候选必要superset。原RK4四采样w=dt*(1,2,2,1)/6、t=(k+(0,.5,.5,1))*dt。基准L=sum(w*alo)、P=sum(w*(h−t)*alo)；v0=min(initial_v_upper,V_terminal−L)，若低于initial_v_lower则空。否则B=V_terminal−v0−L，容量w*(ahi−alo)，按h−t降序贪心分配；z_upper=z0_upper+h*v0+P+额外收益+Ez。v0增大时目标非降（预算边际收益≤h），故取该v0是上界。仅正分离可排除；不能把未排除称可行。本轮若未提供独立必要证据，不将该诊断接入controller或扩适用域。

## 最小实现选择、I/O与公式

优先复用已存在的initialize_guess(braking_cold=true)，不新增搜索器、QP、依赖、物理参数或门。输入仍是原当前request、实际previous、已经通过原warm_eligible的历史；输出仅是非认证solver初始primal，所有对偶/历史清理及原RK4保持。仅显式fixed_step_nominal、无合法warm/same-request、N≥2时，从首次backend起使用已有制动冷初值；N1、默认MERIT及合法warm/same-request策略不变。warm失败后的原允许cold reset亦采用同一因果初值。首次已经采用制动初值时不再重复相同制动fallback；原raw非零清history/无candidate仍保持。

既有制动构造使用terminal active-N deck、原COM/FRD/NED与contact offset，目标gap .005m（原[0,.01]中点），不注入GT终点或伪造terminal state。令h=Ndt，s1=h²/2，s2=h³/3−h*dt²/12，D=h*s2−s1²>0；dp=目标COM位置−p0−h*v0，dv=目标COM速度−v0。加速度a_k=A+B*(h−(k+.5)dt)，A=(s2*dv−s1*dp)/D，B=(h*dp−s1*dv)/D，满足未限幅的离散双积分两端条件。推力投影到当前实际RK4推力轴；控制逐步截入原幅值及相对augmented actual previous的原slew交集，再用原RK4推进全部状态。投影/截断后不声称满足端点或可行，原39/42/KKT/动力学/严格gap/coverage/50ms仍为唯一获准门。保持原已登记策略，不新增校准概率说法。

## 验收与构建合同

1. 封存旧完整121有序实际结果及源码、库、config与binary SHA；N10 raw2/929.915ms及N9..7 raw4作为before，不单独fresh cold替代真实前缀。
2. 修改仅到共享initialize_guess调用、初始化标签及重复fallback防护；先从原失败实际队列形成修复验收FAIL，再改core。新库不codegen、不动原模型或门。
3. 新空Release目录复用contact_common_objective_offline、原121冻结输入与共同约束预检/库，完整顺序实际求解。前116 Bound不能静默丢失；原N6必要排除保持。四原失败须同输入/previous及真实有序history通过全部原门和完整candidate≤50ms，或独立必要不可行证明；否则如实保留未解决。全部请求耗时（含失败）统计，不靠增加timeout、反复重启或挑最短一次。
4. 独立检查初值由原request+现有公式+逐步原slew/RK4产生、零dual、实际previous逐字节相同；不能消费失败iterate。独立重放全部轨迹/39/42/submitted lower/coverage/曲率及明确矩阵留存范围。该有序冻结输入测试不是新独立controller cohort，也不是完整任务计时。
5. 相关solver初始化/故障清理、原gap/lower、window/owner、完整确认周期和三臂共同矩阵按影响范围回归，保存命令、env、退出码、日志及所有SHA；实际测试后独立重放，文档同步，持久封存并实际恢复后才能回收自身重复输出。全链路/上游/接触仍另验，不报ACHIEVED。

构建沿用GCC11/CMake3.22/C++17、Eigen/GTest/NumPy、原acados commit43354449192aa51557abda37d1bc17d907077354及原共同约束TRACKING库。依赖安装/构建方式见CONTACT_COMMON_CONSTRAINT_OBJECTIVES_BUILD，不升级依赖。精确新配置继承上轮corrected_replay_configure_actual.command.json，只改-S/-B/输出到新空目录，构建contact_common_objective_test，完整ordered CTest和独立Python读者用新路径。RUN build/contact_causal_capture_initialization_20261015；argv/env/退出码/log由run.py保存，源码冻结后才编译，实际计时不与编译/压缩并发。空间预检不足则保留所有FAIL并明确未封存，不用空脚本exit0当测试通过。

## 实际结论：未采用

首次制动cold实验完整121有序结果仍116 Bound/4数值失败/1必要排除，N10约930ms；并未解决QP互补残差。因此core改动已恢复原SHA，实验数据独立封存并实际恢复。最终采用的仅为CONTACT_STAGEWISE_CAPTURE_REACHABILITY中的必要界，不将提前制动或少一次重试称为修复。
