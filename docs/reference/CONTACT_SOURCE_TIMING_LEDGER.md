# 冻结预测源的完整耗时账本

I/O：输入为同一a513534e…cd4d协议下已完整结束的cal495或test500原有序index、每例receipt及literal、原命令/退出/log、四进程dispatch清单。只读解析primary/secondary完整601行timing.csv和sensor/producer进程exit，不生成观测、不运行模型或controller、不修改阈值。输出为全部binary64帧成本无损压缩账本、逐病例完整离线pipeline和进程成本、按role/scene/build/并发条件分组的mean/P95/P99/max/原50ms超时数及每个超时身份。

每帧四段(input_parse/producer/through_output/through_cost_record)沿原起止；不改变50ms，strict > .05才记超时，所有样本保留。每例必须完整601连续frame、finite/nonnegative、through_output≥parse+producer且through_cost≥through_output；按原计算操作逐项核原receipt统计。索引/receipt/archive/member/raw tar/原wrapper退出与log SHA必须相同，恢复凭证必须显示病例此前实际完整恢复和独立重放；本模块读取literal内存解码，不冒称再次逐例落盘。

分组：cal为原单病例串行；test由实际dispatch seed清单分四进程病例、原保留续接例、原串行前缀。串行指cohort并发度1，后台负载未受控；四进程阶段也发生本项目编译/数学重放，不是独占资源基准。允许明确标注mixed的整批描述统计，但不能用来证明controller/WCET或串行性能。所有process wall/user/system和评价/压缩恢复/恢复重放/整例/原wrapper elapsed完整分栏；批处理一例601帧，不将其25秒当单个控制周期，也不把平均/601当最坏周期。

本计时边界仍不含像素生成/检测、完整owner/NMPC/plant和真实采用。995统计pipeline成本不是完整上游控制资格；H0、runtime与真实安全概率不变，旧deadline FAIL不可被新统计覆盖。test必须原driver完整500/index通过后才开读，不能根据部分病例报告完整门。控制器保留100seed不生成。

验收：解析器单测覆盖最后帧/错序/缺行/重复/NaN/负值/非单调、严格50ms边界、已知线性分位数和并发组分类。实际两个完整cohort分别产生完整账本，先核原receipt再由输出账本独立读回，逐浮点字节SHA与全部分组统计一致。源码/命令/输出/FAIL封存、实际恢复、从恢复读者再读回校验；全部原输入/FAIL/Git/门保护，GOAL ACTIVE。
