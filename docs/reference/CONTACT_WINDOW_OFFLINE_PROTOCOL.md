# 多机会与有限等待的离线接触前任务协议

2026-10-11，编码前登记。复用 CONTACT_WINDOW_TASK、原固定request/qualified backend和独立continuous plant；只新增离线实验，不改原算法、约束、容差、默认配置或冻结baseline。真实H=0、联合registry EMPTY；不进行ROS/PX4、SITL、下降/contact、正式采集或实机。

## 输入输出与时间契约

输入沿原六场景initial COM NED p/v、Hamilton FRD→NED wxyz、上一实际[N,FRD rad/s]控制、原synthetic physical/deck参数与epoch20260923/origin1000。每个真实执行周期dt=0.05s，执行独立RK4十步0.005s，并核对原long-double解析ZOH；仅明确合成analytic source生成预测，全packet201点、四球各1e-4、rT=1e-3N/rW=1e-4rad/s、原whole界不变。task确认次数2、WAIT .5s、RECOVER .8s、绝对mission1002、scale30均沿原显式fixture，开发wall门1s不变。

输出逐事件task/owner/intent/observed mode、完整原request/result/source/序号、实际command/独立执行kind、x前后、实际39/42维margin、杆臂p/v/R/omega与smooth/raw impact，以及内部/完整返回后耗时。task失败事件command/evidence为空、实际执行数为0且x不变；不从失败result生成hold或恢复控制。WAIT/请求未确认时实际保持源必须已存在、POSITION已观测，使用此前独立approach实际输出。人工中止后不推进plant。

## 冻结实验及验收

1. 原STATIC/TRANSLATION/HEAVE/ROLLPITCH/COMBINED各完整1000→1001，共20周期。WAIT的候选集合为[本周期下一coarse端点,1001]，两个元素不能相同；首个短T真实失败后搜索1001。两个不同tick的1001正witness才COMMIT。之后列表换成可用替代T，task仍只求解锁1001，N递减且命令来自当次真实u0。前两周期独立approach保持，后18周期terminal；末实际状态在T按原39/42门核验。任何非预期失败保留全部trace并停止该episode，不更换输入制造PASS。
2. EMPTY_WAIT：没有候选，独立approach保持10周期至1000.5；下一tick有限WAIT→RECOVER，无command/无plant推进。全期原path门不得违反，不能以无限等待宣称成功。
3. OMITTED_FEASIBLE_OPPORTUNITY：与STATIC共同原初态/物理时段/WAIT预算，故障注入空候选列表。仅独立评价器在首次当前输入真实绑定T1001，保存正witness，绝不反馈给task；据此标签missed_feasible_opportunity=1，waiting_success=0。这是候选生成漏列的确定性负例，不是proposed优于baseline的统计样本或真实错失率。其执行与EMPTY_WAIT相同并在预算耗尽停止。
4. MANUAL_ABORT：原STATIC前三/四个已执行周期后1000.2人工中止，记录ABORT锁存、控制权撤销、此事件0命令/0推进。该episode的终止是中止，未达到T，终端成功与触地指标不可填0假值。
5. SOURCE_FAILURE：原STATIC执行四周期后1000.2注入tail/OOD，记录RECOVER和原source拒绝、history generation增加、0command/0推进。独立恢复源请求与post-request POSITION反馈、显式ack必须分别成功。**切换空窗1000.2→1000.22未模拟，不宣称整个任务恢复闭环或真实保持能力。** 将失败停止时actual状态作为明确post-feedback恢复检查点（synthetic checkpoint），然后1000.22起完整1s/20周期运行下述独立恢复controller。实际运动/控制范围/path39和非穿透必须核验，最终COM上升至少0.05m；终端接触42门照实报告，不作为恢复成功门。无恢复command回注NMPC、没有重新启用终端输出。
6. TIME_EXHAUSTED：完整STATIC在1001末态仍有positive gap，无实际touchdown确认；调用task严格进入RECOVER且无command/不推进，不刷新T或伪造DONE。within_planned_time仅表示执行终点等于计划T；actual_contact_inside/outside、landing_success、false_safe_contact均为null/NOT_MEASURED，不能从预测x_N或positive gap推断。

## 独立恢复检查点controller（仅实验执行模型）

输入实际COM z/vz、原质量m/gravityg、独立固定NED目标z_ref=-0.35m；STATIC近identity姿态域，目标来自固定恢复source，不使用deck未来或terminal结果。NED下z增加向下，实际plant严格使用z_ddot=g-(T/m)R_B(2,2)，下述PD适配按近identity的R_B(2,2)≈1设计，不能把近水平近似称精确PX4模型；完整实际旋转仍由独立plant积分/评价。定义a_z=-4(z-z_ref)-3v_z，T=m(g-a_z)，body rate=0。4的单位s^-2、3为s^-1。若state/target/physics非有限、姿态偏离identity超过0.02rad、原control bounds不满足，则无输出，不能裁剪或返回hover。原参数仅明确synthetic，未辨识PX4position loop。每个控制需原path控制幅度/差分及foot geometry符合；独立Python重算公式并独立积分，不能只靠POSITION intent/ack证明上升。

这个测试controller不安装、不接production，不改变任何baseline；恢复段的初态检查点/空窗不资格化，下一协议须解决连续执行和实际采用延迟后才能宣称完整联合恢复。

## 独立参考、构建和证据

新contact_window_protocol_test.cpp与test_window_protocol_reference.py在同一ROS-free standalone分别注册；已有22 task/70 owner/101 math GTest及2Python原入口继续执行。参考读取本轮实际原JSON，不调用controller/solver/evaluator实现；复用已独立Python SO3/contact解析ZOH/RK4参考，额外核对候选排名、稳定T、命令原u0、有限WAIT、中止/耗尽零推进、错失audit隔离与恢复实际公式/位移。实际每interval独立核对20个gap/footprint数值区间下界，保留UNRESOLVED不冒充formal。

原预算：实际RK4与解析状态/指标1e-10、candidate closure1e-8、原path/terminal允差1e-8、完整离线门1s不变；报告50ms misses，未通过不能宣称实时/WCET。完整6原场景/冻结ROLL与HEAVE/消融/warm/cold/reset/history的原22门与AGENTS symlink-build/纯C++package565/33按隔离输出回归。命令、配置、退出码、日志、source/artifact SHA及12历史树/范围外dirty/index/HEAD保护保存到新RUN，失败历史不覆盖。

公平Rule/Relative/PIRMPC同接口/同信息/同物理时段对照、必要新window/uncertainty/contact/attitude消融、未建模恢复切换、actual continuous formal误差界、真实校准和contact/rebound/settle仍为未完成工作。详见构建指南§19。
