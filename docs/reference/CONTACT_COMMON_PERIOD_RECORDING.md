# 共同任务完整周期记录契约

2026-10-13，编码前冻结。仅补齐 explicit ROS-free 共同任务的真实wall timer记录，不改控制数学、输入、actual plant/native/owner、冻结baseline、源或门。旧封存的漏记录和所有FAIL保持，不能事后重建旧耗时；新实测也不是新held-out输入。

## 输入、范围和输出

精确前序实验是 `build/contact_seeded_history_common_20261012/configure.result.json` 的FULL、reservation/defer/fresh/fixed_refinement/nominal/slew_recovery/general/longest/cold全ON，continue_after_recovery和delayed_reentry均OFF，窗口maximum_attempts保持默认0，预测purpose保持默认KnownSynthetic。输入仍六canonical scene、八方法、3600个共同包、每包原20候选端点、33物理参数、原5m初态、600个20Hz周期与30s deadline。原.5WAIT/.8RECOVER/50ms/39-42/100iter/容差全部保持；GT只为明确离线源、sensor或独立评价，不进入在线控制。

原正常路径在control/native/owner/采用/深复制/小记录结束、下一actual ZOH积分之前关闭周期timer；原恢复入口包含已授权20ms旧缓存切换及首次native计算后关闭timer，再推进后续实际恢复。补充记录必须保持这些测量位置，不能在正常physical integration之后再次计时。每次controller tick只有一个`CONTROL_PERIOD`，最后实际ack、timeout以及native/adopt/advance的early stopped出口也须记录。任务后大JSON导出单列。

新增编译选项 `CONTACT_COMMON_RECORD_TERMINATION_PERIODS` 默认OFF，只在显式新实验开启；旧调用、旧缺录历史和旧输入都不变。实现使用每tick布尔标志与一次emitter，不创建通用scope框架。原close和正常结束复用同一emitter；原有完整50ms门保持，新增最后ack/timeout调用也经同一门。已因其他原因stopped的early出口只保存完整耗时，保留原failure原因且不产生额外physical动作。没有命令或physics可以由timer记录触发。

输出是实际新增周期event和完整 mean/P95/P99/max/miss，原控制轨迹/缓存/原始请求/result/失败/独立metrics都保留。收集全部周期不能用只测candidate/backend替代，也不承诺一般WCET或SITL/实机性能。

## 验收

新48必须实际运行一次并直接独立重放，不能用旧C++或编译成功替代。独立核查所有controller tick从1000、20Hz连续至实际最后调用且每tick唯一，normal与recovery原timer位置分别保持；存在提前物理停止时最后controller时刻与physical end time分别报告。原独立数学重放核全部actual步骤、native float、source、window/candidate/dynamics/KKT/39-42/约束/失败分类；新完整周期任一>50ms保留FAIL，不重复挑选或放宽门。

与旧48逐文件SHA对照输入、actual states/native/命令、请求/result：相同者可引用原588MB标准archive的精确member/bytes/SHA，普通恢复取原字节；不同者完整新增封存，并保存全部新timing和原FAIL。必须完整可恢复，不能只给已失效RAM路径或改名引用。此差异存储节省重复字节，不增加统计样本。defaultOFF源码回归须确认原控制分支与既有reentry/observed默认参数均保持。

本轮只允许ROS-free offline，禁止stage/commit/push、SITL、在线接管、动态真实接触、正式采集与实机。接触前终端及恢复成功不能称着陆成功，GOAL仍ACTIVE。
