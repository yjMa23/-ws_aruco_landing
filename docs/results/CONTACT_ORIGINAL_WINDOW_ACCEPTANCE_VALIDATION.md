# 原窗口采样评价拒绝验证

2026-10-16，RUN `build/contact_original_window_acceptance_20261016`，HEAD仍为80afcbc47f4ecd9c800cdb5285de90874e32ef41。合同/构建在实现前冻结，索引为CONTACT_ORIGINAL_WINDOW_ACCEPTANCE_EVIDENCE_INDEX.json。仅已见静态/FULL显式离线输入；本次没有修复真实首次接触窗口或连续驻留，GOAL ACTIVE。

原返回表达式抽取后实际编译/执行，窗口外首触加隔离用人工驻留时刻会错误接受，反例exit1保留。修复C++共享采样接受函数、Trace.finish/summary及独立Python规则：原零时间误差窗口、有限/缺失/顺序校验，不增加epsilon；summary显式输出sampled_contact_acceptance=false、continuous_dwell_qualified=false。人工驻留仅用于接受函数单测，不改原任务中的settled=-1。

新2项接受测试和原5项控制、4项完整时钟、3项物理数学测试共14项，在两套独立空目录构建分别全通过；独立Python两项边界检查两次通过。原15550帧时钟两套输出与父封存CSV逐字节一致，SHA585e4ff15a3b77498195582e41bfeed32c61b0aa8a487247ea9fa74c96e9ae50。校验脚本一次Path括号优先级错误的源码、exit1及log也保留，修复后通过，没有降低身份检查。

主controller从原5m初态实际完成15550步，主GTest仍exit1，不能称着陆。与原clock controller完整726文件比较：680文件逐字节同一（含600原预测来源、全部实际状态/控制/接触步）；39份求解/summary仅允许elapsed_s、backend_elapsed_s、cumulative_request_elapsed_s、post_task_export_s四个耗时字段不同；接触summary仅增加上述两个false字段，其余值同原。全部311次ADOPT事件逐值一致，其余6份正常耗时/进程文件完整保留。

原Tc=1014.55；实际首次接触1015.3136605033707，晚763.660503ms，反弹true、最长采样驻留82ms<100ms、settled=false、landing_success=null。Tc时四脚gap约9.73mm，raw path/terminal最小裕度仍为正。原时间误差半径为0、严格正gap捕获门与要求Tc首次物理接触的语义冲突已单独留证；用户选择前不擅自修改Tc/门/续控时长/接触模型。

新实际726文件已封存，并全部实际写出/fsync/重读恢复。当前Python对完整恢复副本实际重新积分/重算15550步、237首触后步；state最大误差1.65048e-13、force1.41088e-11、integral4.82577e-14、event1.74083e-13s、energy4.18497e-12J，原线/角动量与local error门均通过。path154/terminal15109个原负裕度步保留，首触后这些是原接触前约束诊断。独立采样接受false、连续资格false；数学重放pass不等于contact接受。

312周期，无构建/压缩并行，单位ms：

|范围|mean|P95|P99|max|超过50ms|
|---|---:|---:|---:|---:|---:|
|控制API|0.612630|3.178496|13.114480|24.443123|0|
|含实际plant/I/O|6.795390|9.454527|18.831156|30.150093|0|

完整各分组统计保存于independent_full_actual.json。范围不含像素/完整上游，不是WCET、未见controller或真实安全概率。生产核心、原common、全部冻结baseline/FAIL/唯一暂存计划保持；无stage/commit/push，全部运行禁令与GT边界保持。后续工作仅写NEXT：先明确捕获/物理接触合同，再实际闭合原首触/连续驻留和观测/未见/非对齐/上游/公平contact比较。
