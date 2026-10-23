# 完整原生频率森林与数值失败复现

2026-10-19。仅离线development数学部件，H0，完整Goal ACTIVE。复用原20前缀/120轴，未使用新cal/test或controller数据，不改变原误差球、5mm、Tc、50ms、39/42及baseline。

原RUN `build/contact_native_forest_20261019` 完整20自然终态exit1，112.747488s；全部树覆盖完成，但有29个原始数值失败。每个实际A/b逐字节SHA及原status均复现：15个phase、14个系数支持。确定性二次幂等价缩放恢复全部15个phase和1个支持；新phase证书严格证明3个频率分支为空，因此其中12个支持没有可行最优解。不能把这些调用重标为收敛。最后一个可行LP用既有HiGHS配置定位为基算术精度问题，同一100替换/1e-9算法的long double候选基21步求出认证上界0.0872461287446348；独立Fraction可行系数见证与该对偶界的gap为4.548119284474657e-14。该见证不是实际UAV状态。

最终RUN `build/contact_native_forest_equilibrated_20261019` 使用固定首观测参考、继承已认证cap/c-d范围后再细分，保留完整[.1,3]rad/s与原8191/depth15预算。原20输入重新冻结后全exit0，120轴完整，0个未解决phase/support查询；原始失败数值仍嵌入记录，未覆盖旧FAIL。全独立80位/Fraction通过：9,786节点、591排除证书、116,048支持证书、2,900,093行核验。原失败版本的完整独立读者也已exit0（仅证明其输出界保守，不消除数值FAIL）。38 C++、原4+递推1 Python通过；原3005/16080逐非时间字段回归同一。

新连续传递RUN `build/contact_native_forest_continuous_20261019`：另外2项名义身份损坏/正常测试、120条名义曲线检查、20输入逐字段传递通过；复用已资格连续构造及独立读者，4,000闭cell/4,020节点的六轴三导数、四球、R/omega/alpha及全cell脚点几何均通过。数学PASS后才访问原development GT，8,020点评价的18通道/四球/脚点预算均0违反。

| 场景 | 原30s内理想合格cell | 最小预算mm |
|---|---:|---:|
| static | 18 | 4.360310 |
| constant | 330 | 1.657801 |
| heave | 273 | 2.743711 |
| rollpitch | 155 | 3.227476 |
| combined | 227 | 1.462975 |

这些是理想对齐几何区间，未检验实际UAV可达性、完整终端状态/执行误差或接触。特别是static只在tick300得到tau=.02–.11s的90ms连续段，不能据此宣称足够长的接触可行窗口。完整窗口/执行与实时开发门仍未通过，未登记source或打开新cal/test。

1,093,284个原时钟字段已保存为`complete_timing_samples.csv.xz`，scope分别统计，不相加重叠计时。完整子进程解析/森林/求解/名义/JSON/flush/communicate的mean/P95/P99/max为3.543181/8.871391/9.856941/9.856941s，20/20超过50ms；压缩/fsync另列。最后case JSON自身写入在外层communicate内，native末timer在其之前。像素/观测上游、坐标时间、窗口/owner/NMPC/实际采用/plant/任务记录不在本模块计时范围，不能外推完整时限。

交付RUN `build/contact_native_forest_delivery_20261019` 的目录bundle具有独立源码/输入/元数据/ELF/vendor副本，闭合大raw使用普通硬链接保留数据本体。1115 base成员共383,163,800B以及73连续补充成员共18,191,701B均已逐成员实际写出/fsync/重读SHA。冷源码空目录构建、38 C++/7 Python、完整20数值、全数学及连续/GT均已exit0；9,926条原始记录的全部非时间字段相同，连续20compact/payload/独立报告/GT报告及errors逐字节相同。全部作业自然终态。成功冷raw另以3,924,424B无损计时覆盖层保存，20个176,706,344B原冷XZ均已从persistent base+覆盖层实际完整写出/fsync/重读，SHA逐字节同一；目录交付恢复完成后才回收成功冷重复literal，原FAIL/原20 literal不回收。原cold/cases路径需先按恢复入口物化，不假设文件仍存在。详见[复现入口](../guides/CONTACT_NATIVE_FREQUENCY_FOREST_REPLAY.md)与[证据索引](CONTACT_NATIVE_FREQUENCY_FOREST_EVIDENCE_INDEX.json)。

所有原FAIL/失败源码/ELF/矩阵/输入保留；最早reproducer的`all_retries_valid=true`历史字段实际表示“已分类或恢复”，不是29次缩放均成功，实际分类以独立报告为准。只读warm_rows的新后续缓存接口在原freeze之后加入工作树，原消费源码由bundle/frozen_original_source独立保存。最新工作树尚未进行最终全仓build/test；完整Goal仍须实际观测控制/首次接触/反弹/驻留、未见controller、公平实验及完整上游时限。
