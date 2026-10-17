# 首次接触事件分段后的驻留计时

2026-10-16，实现前合同。只修复离线评价计时，不改变controller、原Tc、1s、100ms门、噪声/不确定性球、物理模型或39/42。旧first-touch/rebound/82ms FAIL及全部原档案保持；不是接触成功修复，也不是连续区间资格。

输入为原ContactPostcaptureEvaluator成功步PostcaptureStep和原dt（秒，0<dt≤.005）。原输出precontact_duration_s为接触前时长：未触步为dt；首触步为事件右括界tau；已触后步为0。新增共享纯接口返回optional<double>：有效时仅可累加dt−pre_dt。失败record、非有限/越界dt或pre_dt、first且next未接触、已触非first却有pre_dt、未触非first且pre_dt≠dt均返回nullopt；不产生状态/控制/I/O副作用。

此前实际Trace与原postcapture测试按quiet?dwell+dt:0，在首触跨步内把tau也算为接触。若首触后条件持续满足，100个1ms步可在实际接触不足100ms时提前达标。用已全量独立复核的STATIC/FULL首触record及随后真实100个步长固定时间输入；clock-only单测仅令资格布尔为true以隔离计时，不冒充原实际quiet序列或替换原controller输入。原实际反弹导致不连续、最后82ms FAIL保持。

调用者只有quiet才累加共享时长，否则归零；非法时长拒绝本步评价，不推进累计簿记。C++实际Trace、独立schedule replay和原postcapture fixture统一调用共享接口。两个Python读者按同一字段关系独立实现、不调用被测C++；原力/状态/积分数学函数不改。原100ms与浮点比较预算1e−12不变。

验收：先保存旧源码、原首触记录及完整时间输入，记录旧规则可提前资格的反例；再覆盖未触/首触/已触、首触在步尾、所有非法入口。读取原完整实际时间序列重算旧/新采样驻留并交叉C++/Python；物理输入/next状态/控制/原FAIL不变。原3项接触数学回归、普通控制边界及第二空目录构建验证。完整原postcapture trajectories及完整controller仍需对应实际回归后才更新其资格；编译/时间单测不能代替。

这仍只改进宏步采样时钟。quiet由步末物理指标得出，尚无步内全部条件的连续证明；连续100ms资格、原窗口外首触、观测闭环和完整公平实验仍属未完成目标。仅ROS-free，所有SITL/在线/真实动态接触/正式采集/实机禁令保持。
