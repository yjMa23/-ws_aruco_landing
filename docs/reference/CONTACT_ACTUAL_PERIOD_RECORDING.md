# 实际完整周期的记录成本与有界文件写入

2026-10-16，实现前合同。父索引CONTACT_STATIC_ENERGY_DWELL_CERTIFICATE SHA=e6c9fd99c1be79fdaccc6a7f313c949e0ea81f11af14372452d941444e30ebcf。当前仅离线，不运行SITL/在线/真实动态接触/正式采集/实机；GT边界、旧Tc/39/42/50ms/.1N/1s/100ms/物理/全部FAIL不变。完整目标、观测一般窗口/owner/NMPC、未见/非对齐/完整上游/公平contact矩阵保持，不能把本模块当全链路完成。

## 问题、输入与边界

原STATIC/FULL旧默认actual任务有3个含actual plant与记录的周期超时：cycle240@1012为210.708249ms，261@1013.05为52.294275ms，272@1013.6为52.119831ms；该次312 API周期max25.024378ms、0miss不能覆盖它们。这与原IMPACT A-PRED COMBINED 54.448765ms是不同记录，均保留。原完整未截断case、600forecast、全部request/38 solver、15,550实际步/311采用及actual previous/private history、三失败周期的全部数值输入和输出冻结；不以首请求、恢复退出、换输入或重跑挑最好值代替修复。

原计时边界保持：循环原start至原PeriodTiming析构采样，包含控制API、全部实际plant推进、实际JSON/CSV记录；原API门仍独立50ms。原common_source_file预生成和task后OCP trace导出原位置保持，不把其误称完整像素上游。不能把原记录工作移到计时之外后宣称修复。

源码可见每1ms反复数值评价及大量ostream逐值序列化，普通ofstream可能在period内触发kernel write/文件增长。旧FAIL没有内部成本分段，不能直接认定是I/O或调度导致。先只作一次原已封存相同ELF、相同原5m完整任务的strace诊断（write/writev/fsync/fdatasync/open/close含耗时），此结果受ptrace扰动，**绝不作为时限资格**。按输出fd区分源准备、actual/contact记录和post-export，核数值/输入历史同一；记录额外FAIL。诊断后若需要内部细分，先写确切方案和验收，不连续重跑碰运气。

## 修复选择与验收

根据真实源码与一次分段证据选择最小根因修复。若采用预分配/驻留文件cache记录，必须先补精确方案：原字段/精度/顺序和record时点保持、记录数据仍在同一个period内写入文件cache，资源预分配在原循环start之前且全部setup/finish成本另计，声明原contract不等于每周期fsync持久时限；容量不足/资源失败必须留证拒绝，不能静默丢记录或改控制/物理。若采用数值或序列化优化，必须保持同一原浮点状态/命令/约束，逐字段审计舍入/表示，不以放宽比较预算隐藏变化。任何修复须在代码前补理论/构建，不能先采用后解释。

最终原失败三周期输入/actual previous/真实历史必须完全同一，并从原5m完成完整任务/独立复现。原legacy与当前normal策略至少两新空目录：源600/全部request同一、38 solver除原耗时同一、完整实际步/采用/接触物理同一；原旧Tc/物理失败分类不因日志优化改变。完整312周期原起止全部样本保存，要求API和含plant/记录均≤50ms；重复运行只为事前固定两空目录复现，不挑最好值。仍不冒称WCET、完整上游或未见测试。

独立验证完整原轨迹、三失败周期及源/采用/previous身份，完整恢复数据后原数学重放；相关原控制/数学/clock/窗口/能量条件证书与包回归，源码/依赖/ELF、命令/配置/环境/退出码/日志/全耗时mean/P95/P99/max和所有SHA封存后实际恢复。同步SYSTEM/NEXT及READMEs/OPERATIONS/HANDOFF，GOAL ACTIVE。

## 重复恢复缓存与数据保护

原空间不足先只回收6个本任务已完整恢复、逐727成员与canonical和archive核SHA相同的重复恢复payload；原canonical case、档案、FAIL、原恢复receipt和Git文件不变。完整恢复映射为本RUN/restore_cache_recovery_plan.json及restore_reclaimed_cache.py，恢复receipt保留原路径/原SHA。需要父模块的原完整恢复目录时必须按映射重建，不能因cache缺失误称原数据丢失或直接把receipt当当前全payload存在。缓存操作不计作算法/时限修复。

## 同步批量数组格式化方案（实现前追加）

一次原ELF strace完整任务保留原15550步/311采用和全部冻结输入，instrumented周期max34.941896ms、无新miss，最长write/writev仅124µs；这不能证明旧211ms根因是磁盘或宣称已修复。选取更小的同步用户态记录优化及新增CPU/调度可观测性，不采用移出period的缓冲/异步写入，不引入mmap/锁页/新线程。

原Trace与派生common每个数组用大量ostream num_put逐值转换（classic/defaultfloat/precision17）。在同一period内，将有限double/float（float保持先promote double的旧语义）用C++17 `to_chars(general,17)`写进固定4096字节栈块，满块同步out.write，仍写原ofstream，数据不延迟到任务之后。没有堆队列/可扩容日志/丢帧或新记录时点。辅助函数只有在classic locale、defaultfloat/precision17、无width/showpoint/showpos/uppercase/unitbuf、无tie和FE_TONEAREST时启用；其他类型/非有限/格式/locale/rounding一律返回原ostream路径，且在任何输出前决定fallback。原所有标点/字段顺序/精度/浮点原值必须逐字节相同。

C++工作草案[数值输出转换](https://eel.is/c%2B%2Bdraft/charconv.to.chars)规定general对应g、带precision使用C locale的printf式表示；不能仅依赖规范推断与本平台ostream字节相同，必须冻结原三失败周期的数值语料、IEEE边界/符号零/随机finite bits及回退格式测试，并用完整新任务全部原数字文件/请求/38结果除耗时逐字节/原字段复核。若无法维持表示则修正实现或使用原路径，不能改期望数值/负余量或接受门。

同时在原PeriodTiming构造处记录CLOCK_THREAD_CPUTIME_ID和getrusage(RUSAGE_THREAD)，在析构原cycle,now前缀写出后保持原wall采样点，再采CPU/上下文切换/缺页，追加CSV字段。原whole_s的起止/5个原字段含义和控制/50ms代码不变；构造采样开销计入原wall。CPU末样本稍后于wall，原始wall−CPU不裁剪，不能拿CPU时间替代墙钟或把采样顺序差当门限容差。Linux资源采样失败抛错保留FAIL，不默认为零。此观测用于分辨未来系统停顿，不能倒推旧3 FAIL的CPU/调度数据。

最小共享根因落点为actual_contact::array和actual emitter生成的common emit（原common源码不改）；所有实际数值/RHS/owner/搜索和actual previous/history不改。实际record仍同步发生在原周期内，文件增长与kernel写入仍在原路径；不能因此声称消除全部OS调度/文件系统长尾或WCET。修复/性能验收与原未知尾延迟原因分开报告，旧3 FAIL保留。

新增成本字段不得成为隐藏工作：原whole_s仍保持原采样点，另在资源采样及其CSV字段写出之后追加through_cost_record_s墙钟；它覆盖这些新增成本（自身最后标量/换行写出同计时记录的自包含限制）。最终两个墙钟口径都须≤50ms，原API独立门保持，CPU仅诊断，不替代墙钟。增加此更严格记录前的源码/ELF存before_cost_recording_column，未进行过最终完整资格运行。

独立读者合同：输入只含实际恢复case的原完整事件、11列原始CSV和恢复receipt；输出每种原分组的样本数/mean/P95/P99/max/miss及CPU/资源，50ms仅施加于API和两墙钟。资源计数应是非负整数，CPU有限非负；因采样先后不强制CPU≤wall，保留wall−CPU符号。数据错误必须拒绝，不裁剪/填零/删除周期。完整原数学/命令身份独立重算仍是另一项必需验收，不由成本检查替代。
