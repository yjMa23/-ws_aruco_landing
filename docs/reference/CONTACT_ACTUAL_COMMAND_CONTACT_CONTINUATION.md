# 实际命令驱动的连续接触代理合同

实现前冻结，2026-10-16。推进完整离线目标中的“实际采用命令→首次接触/反弹/有限驻留”，不开放SITL/在线/真实动态接触/正式采集/实机，不替换原失败输入或重新解释原Tc。仅新known-synthetic development实验；不把当前observed源转标known、不称未见controller或真实安全概率。

## I/O与唯一执行器

输入为原共同任务同一5m初态、33物理参数、完整immutable已声明offline预测、原一般机会/task/owner/NMPC和实际cache。预测来源与独立评价的GT路径保持原隔离。新执行器从任务最初状态开始，以ContactPostcaptureEvaluator逐步消费真正ADOPT的命令；首触前保留原ideal-rate/ZOH，触后保留13维实际p/v/q/omega和力矩动力学。禁止注入nominal候选、GT终点、投影/reset或触后把omega覆盖为rate指令。

原common源码/冻结baseline与旧运行数据不改；新生成器对该源码精确插入并记录before/after/SHA。控制和接触积分共用一个连续状态，不能先取旧日志末态再伪称闭环。控制器不读取四足力、GT motion phase或评价成功标志。原几何/39/42、50ms、预测球、原owner/binder门保持；实际穿越g=0后原precontact margin仅作为原值诊断，不删除负值。

## 捕获边界后的显式新续控

原task锁定的Tc仍为原值，正常耗尽后必须执行原RECOVER、20ms已有POSITION握手并确认，再ack撤销旧terminal资格。只有确有NMPC采用、因原固定Tc耗尽进入恢复且POSITION确认，才在同一状态进入新的test-only续控；其它失败继续原恢复/中止。新续控不复用旧witness当触后证书。

固定参考律为 `T_requested=m*g−0.1N, omega_requested=0`，不读GT或接触事件。0.1N仅为新未校准的offline控制参考，不是物理/安全参数或修复旧失败的调参。命令仍通过原slew_recovery_control，保留原box/slew及dt缩放；actual previous、序号、创建/采用时间和单一生产者逐次记录。原native/其它producer在此阶段不再采用；实际状态和cache不reset。阶段从原Tc起固定1s，按原50ms周期采用，首段握手后30ms，不能因未接触或未驻留延长。

这是独立离线续控实验，不宣称PX4已采用、真实POSITION模式或runtime安全。原Tc窗口（原时间误差半径）原封保留；Tc后才发生的首次接触必须标ORIGINAL_WINDOW_MISS。1s只是预登记观察/控制时长，不是新的放宽触地窗口。`landing_success=null`，即使代理驻留成立也不能把原任务改成着陆成功。

首轮边界测试已复现30N/30ms原governor的浮点减法越界，原binary/header/输入与FAIL保留。新续控仅在所得分量实际差超过原dt预算时向actual previous移动一个nextafter，并再次原值比较；仍不满足则无输出。此为收紧新命令，不加epsilon、不改原governor或旧FAIL。普通新target不使用test-control宏，原proposed的reserve_constraint_margins由公开输入字段显式启用，保留原约束预留。

首轮完整任务在1.1s原native请求出现14.803820375204086→11.64165170520544N，超过原3N增量；evaluator正确拒绝，原实际输入/状态/previous/源码/binary/失败全部冻结。新实验把同一原box/slew边界施加到所有POSITION实际采用（含正常native及恢复），冻结native算法/请求仍不改，requested与governed分别记录。NMPC已绑定命令不投影，仍由原门验证。对该完全相同失败状态/请求/previous先做直接反例→修复单测，再从原5m起实际闭环；不得用不同初态或首请求替代。此边界是共同执行模型的约束，不是降低安全门。

## 接触、事件与验收

完全复用原四足Kelvin–Voigt/摩擦/rate-servo evaluator及4000N/m、35Ns/m、mu=.5、epsilon=.005m/s、tau=.04s。首次接触来自实际最早closing零点，触后反弹/离开仍保留实际omega。主宏步.001s，预登记以同一实际命令schedule重放.0005/.00025检查原积分/能量/动量预算；不因FAIL改h、参数或窗口。每步输出实际13维状态、cache/old/identity、四足gap/速度/力、事件状态/时刻、13积分、原39/42、内部真实half-step序列和局部误差。

首触前仍为原ideal-rate模型：每次真实新采用可瞬时改变omega，因此必须显式保存该采用跳变的NED角冲量 `R*I*(omega_new−omega_old)` 与功 `.5*(omega_new^T I omega_new−omega_old^T I omega_old)`；完整守恒核验加入这些原模型的servo瞬时项，不能错误当积分器失守恒。首触后这些跳变恒零，actual omega只能由接触/rate动力学积分。新宏步用整数毫秒网格与原wire采用边界并集，避免累计浮点小残段；不移动采用或Tc。

反弹/驻留沿原evaluator定义：首触后全Fn=0且分离；连续.10s满足sumFn≥.02N、全部|gap|≤.002m、|vn|≤.01m/s、vt≤.02m/s、相对姿态≤.10rad、角速度差≤.20rad/s且footprint内。首次impact proxy与全过程支反力冲量分栏；原窗口外、未触、未驻留、数值失败全部单列，不把接触前恢复退出作为触地交付。

验收先静态FULL实际任务，再原五运动/三成本及共同基线的必要扩展；只按实际已跑scope报告。新增续控律单测覆盖非法参数/previous、box/slew/缩放和GT隔离；完整轨迹由独立Python读取真实恢复副本，重算原接触力/积分/event/first-touch/驻留和adoption身份，记录全体耗时mean/P95/P99/max/50ms。新实验的任何FAIL与旧FAIL并存。未见统计controller、观测域COMMIT、非对齐/像素上游及完整公平contact比较仍为总目标必做项。

## 冻结反例后的相对状态反馈续控

原固定偏置整任务已按原输入/actual previous完成，Tc处9.72989278297795mm与候选一致，但1s结束仍151.05480099185825mm、未触地。原输入、完整5m起点至末端状态/cache/private history、binary及NO_TOUCH分类封存保留；旧偏置实现和测试不删除。原因是接触前目标允许正gap，而原20ms恢复握手及推力slew产生离板速度，开环mg−.1N不能调节该速度。这不是NMPC积分失配，不调整Tc、.1N、1s、原门或接触物理。

修复为新显式静态水平甲板development续控策略：仍仅在原POSITION确认/ack之后，从相同实际x/cache续接，以已声明offline当前预测均值和当前实际p/v/q/IMU omega为输入。控制器无Fn/contacted/settled/GT-motion输入；只对静态、水平且有效的当前mean开放，其余返回无命令。此策略不外推动态同步、观测域接管或真实安全。固定偏置对照仍可复现。

设R为body→NED、D为deck-up→NED、n=D e3、l=r_bc−r_bg。相对接触中心rho=D^T(p+Rl−p_d)，相对速度nu=D^T(v+R(omega×l)−v_d)−omega_d×rho。取g=rho_z、gdot=nu_z。忽略静态近水平小臂旋转的加速度项，COM normal加速度为n·(g0 e3)−(T/m)n·R e3。新请求满足gddot=−wn²g−2wn*gdot−.1/m，因此

`T_req = m * [ n·(g0 e3) + wn²*g + 2wn*gdot + .1/m ] / [ n·R e3 ]`，rate_req=0。

闭环设计取临界阻尼wn=8/(已冻结1s)=8rad/s；这使无slew理想误差瞬态按(a+bt)e^(−8t)衰减，不是事后搜索增益。原.1N作为接触预载保留；自由阶段平衡g_eq=−.1/(m*64)，四足接触平衡总法向力约.1N、均匀压缩约.1/(4*4000)m。硬slew、实际旋转与非线性接触使上述线性分析不能直接充作资格，仍须同一完整输入/实际history的真实闭环与独立重算；不因FAIL改增益、时长或状态。

请求经相同POSITION原box/dt-slew边界再采用。预登记静态水平mean、n·Re3<−.5、g与速度有限及正有限T请求域；请求无效必须拒绝，不能对状态或接触结果裁剪。每次记录实际p/v/q/omega、完整当前预测mean、原请求/previous/governed及时间/source序号，独立Python重算全部公式。首先对原NO_TOUCH在POSITION ack的完全相同状态/previous做原偏置与反馈差异及非法输入单测，再从原5m开始完整重跑；Tc前必须与已封存NO_TOUCH轨迹及NMPC采用序列完全同一。输出首次接触、反弹、驻留原值，原窗口外接触仍为ORIGINAL_WINDOW_MISS，landing_success保持null。

## 同一实际命令时间表的积分收敛重放

反馈版本完整运行已实际触地/反弹，但最长采样驻留仅82ms<100ms，主验收明确FAIL；原Tc外首次接触和全部失败数据保持，不以调增益或延时换PASS。独立物理重放后另将原ACTUAL_HOLD_BEGIN/END按原顺序导出固定时间表；每段含实际u、previous、身份、起止时刻，保留原20ms握手的三个子段。该重放从同一最初13维状态开始，不从末态接入，不重跑/搜索controller，不重新反馈改变命令。

仅此静态水平输入，以原模型/接触参数和同一时间表，分别h=.0005、.00025s，保持原wire边界与全局整数网格；首触前记录每次actual rate采用的角冲量/功，触后不reset。每个小步保存13维实际状态、累计13积分、首触/接触状态和本步local error；全过程核原energy≤.001J、linear≤2e−9Ns、angular≤2e−5Nms、local ratio≤1。输出首次事件、反弹、采样驻留及全部采用边界。收敛门仍为h到h4位置1e−5m、速度1e−3m/s、q系数1e−4、omega.01rad/s及总normal impulse.002Ns；h2归一化误差不得大于h误差+1e−7。此为已采用schedule的积分检查，不能算新增controller cohort或把失败驻留改为成功。采样驻留还不是连续区间严格证书，事件所在步只计首触后的时间。
