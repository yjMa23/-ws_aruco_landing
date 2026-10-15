# 共同任务的命令采用边界与诊断导出分离

2026-10-12，编码前登记；仅ROS-free explicit known-synthetic development。上一RUN原48组、25完整周期FAIL/4 A-UNC raw2、15模型域退出、8预算到期及全部历史证据封存不改。新试验不重新分类旧FAIL，最终GOAL范围及原运行禁令保持。

输入仍为CONTACT_COMMON_MISSION原8×6、同5m初态/33物理/native/29.43映射/.05 ZOH/.005评价/30s预算、同coarse/dense源和误差、T1014.65。变化只在test-only记录方式：原默认入口同步序列化照旧；新增显式CONTACT_COMMON_DEFER_TRACE_EXPORT=ON，控制周期内持有每份请求/result的深复制，任务退出后才写大型JSON。复制、controller/owner/native及原小事件/native CSV仍计入完整命令预算。没有异步线程、production recorder或新依赖，不宣称真实系统可实时导出。

问题证据：原solver25中21raw0，但所有25周期在同步快照写盘后超过50ms；A-UNC四raw2 solver自身也超过50ms。将导出移出控制周期能够检验记录器导致的阻塞，但不保证其余NMPC步收敛或完整任务成功。

接口为immutable输入、原task输出和唯一采用缓存；记录器只复制数据/写证据，不持有plant/owner/命令消费权限。实际command存在时另复制原完整witness.request/solve，导出accepted request/result，不能将sanitized diagnostics晋升成候选。hot period>50ms原拒绝采用仍执行；失败API不返回新命令、不直接推进plant。原20ms恢复空窗仅由独立执行者重放已经采用的缓存，单列风险。任务结束后导出异常使测试失败，不补造控制或轨迹。

验收：先测试深复制及证据尚未写入时不会改动输入/plant，运行同一登记48组；共享源全部SHA和三基线actual/native/未提交trial与原数据比较，控制门不变；对新增terminal采用核对真实witness的u0、原N/T、预测动力学及实际独立RK4，核对owner请求/反馈分离、控制权/cache时刻及恢复20ms。保持source/杆臂1e−12、native5e−5、actual/margins1e−10，solver候选动力学原门单列。全部path/terminal负样本、超时、raw非成功与model boundary保留，不替换请求/扩大机会或预算。

输出controller完整周期、window API、solver/backend、post-task导出耗时分列，原timing边界与本轮不同，不能把新PASS覆盖原FAIL或称WCET通过。precontact指标条件于实际采用命令；actual_touchdown=false/成功率及false-safe=null，冲击代理不等于反弹/settle。A-UNC等未收敛仍须后续同输入资格；impact-only/tracking-only OCP消融、校准/上游完整任务/真实PX4与contact尚欠。

构建使用指南§30的独立空目录Release/compile_commands和原pins；源码改动仅common test/CMake/独立checker及文档。原standalone/固定ROLL/HEAVE/包级33纯C++回归、dirty/index/HEAD/PX4/旧archive保护和新RUN argv/env/exit/log/source/dependency/SHA继续。真实H0/联合EMPTY，无stage/commit/push、SITL、在线接管、真实动态下降/contact、正式采集或实机。

## 首命令锚点接线补充（第二次实现前登记）

第一次deferred实验48组全部执行、18独立恢复/15模型域/7超时/8预算到期，terminal采用0；保留该phase源码、请求和所有FAIL。full五场景实际确认接管后下一grid首命令，冻结缓存仍为前两个周期，间隔0.1000000000000227大于原0.1门。该拒绝不通过添加epsilon或重标旧时间修复。

新增默认false的CONTACT_COMMON_REFRESH_HANDOVER_ANCHOR仅显式deferred实验可开：上一tick原task状态WAIT且存在真实Bound时，下一确认tick仍处TERMINAL_READY/POSITION，先按原native/原目标/原dt真正生成并采用一次POSITION输出，然后冻结其真实creation/source和独立native reference，再按当前实际previous control调用原task。该tick不重复native更新，HANDOVER_REQUESTED之后仍只保持实际缓存并等独立BODY反馈。首原tick273请求、全部源/参数/初态/T不换；后续反馈/previous control变化为实际执行顺序变化，须独立重放且不能重分类第一phase失败。原基线每tick次序不变。

## 实测结论

最终82次terminal采用/819候选状态/173,995 actual小步已按原门独立验证，source/三基线/原25首请求字节相同；仍8完整超时、28原native恢复slew负样本。默认两个选项OFF保留原25含I/O超时；只移出I/O阶段的0采用和timestamp-gap拒绝保持。计时补齐后corrected/final111 actual文件逐字节相同，数字证据及后续阻塞见[验证报告](../results/CONTACT_COMMAND_BOUNDARY_VALIDATION.md)。任务后导出期间plant/owner/generation不变，不证明实际PX4、一般delay/WCET或contact资格。
