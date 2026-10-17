# 原推力slew必要捕获验证

2026-10-15。HEAD仍为`80afcbc47f4ecd9c800cdb5285de90874e32ef41`，未stage/commit/push。**GOAL ACTIVE，完整离线未ACHIEVED。** 本模块原N6必要条件、所列实际/独立/相关回归与完整数据持久封存已完成，验收不外推全目标。 原FAIL、冻结baseline、dirty和原暂存内容保护；所有运行禁令保持。

## 新实现及原输入

[实现前理论/I/O/构建合同](../reference/CONTACT_THRUST_SLEW_CAPTURE.md)在编码前冻结。共享screen_vertical仅增加由原actual previous推力、3N/步slew及原1e−8 margin/memory误差导出的自由末速度位置上界，与旧末速度LP上界取min。RK4各阶段用整步姿态转动上界，并包含初始/逐节点四元数残差外扩。旧适用域、终端必要几何、Ev/Ez及原物理/39/42/strict gap/KKT/动力学/50ms门不变；没有改输入、Tc、solver、模型生成、误差球、历史许可或执行策略。

TRACKING A-ATT ROLL tick278、N6原request SHA：

`95bd640f23a7409d92badfde84022c49a620bc8b59db1f8af9e83e61fde9c211`

原actual previous推力`15.056125391721725 N`，时域0.3s；原历史没有已验证donor，nominal cold及bounded-braking cold均raw4。新测试先在旧core实际复现两次raw4和未排除（位置分离约−0.414mm），测试exit1保留；实现后同一原请求在solver前判必要不可达，backend/witness/命令均0，没有靠重新搜索、首请求通过或恢复退出替代。当前保守位置分离`0.014787114237507113 m`，独立70位Decimal分离`0.014787387376048378… m`。这是原nominal捕获集合的必要排除，不声称找到可行控制或真实着陆成功。

before core/接口原快照、实际before binary与FAIL保留；before新增测试源码回建副本明确标记reconstructed，按冻结旧测试主体与未改变的新用例反向回建，非事前源码快照。after编译前源码快照和执行前binary SHA独立保留，不混用两个版本。

## 实际与独立验收

- 原ROLL 15请求依原顺序和actual previous实际执行，无已验证donor沿用；14原门拒绝、最后1必要排除。全部request与原冻结字节一致；全部实际诊断/失败保留。
- 原121 TRACKING实际有序重放通过：100 Bound、20原门拒绝、1必要排除。四原N1和原负gap276仍有真实witness，未以raw0替代物理验收。相邻历史/previous许可、原完整coverage及所有外门保持。
- 全121原request按原归档manifest核SHA；实际bound逐项导出，37项在原适用域内，独立70位Decimal重建。前轮100个实际Bound正例全部未被误排除；必要排除恰为上述原N6。
- 独立重放120个实际solver请求的原物理/coverage和744个完整4N曲率事件，矩阵误差最大`4.2633e−14`。第121项独立重建必要排除、核原request字节、无solver result/witness，不将缺文件当通过。
- 新三用例覆盖原N6、原有序history、全部输入/正例及扩大p/v/姿态/previous推力误差球、降低previous推力的单调性；负/NaN/Inf误差和NaN previous拒绝。原N1因果性测试仍通过。
- 原六竖直负请求的实际与70位独立重放通过，原小LP10组顶点核对保持。350条独立RK4/初始与逐节点1e−8残差抽样、5600阶段检查通过；仅有限数学stress check，非未见controller cohort或全域formal证明。
- 当前源码实际12相关CTest全部通过：guard、uncertainty、approach coverage、rollout、candidate、原3D独立参考、window/协议及owner。未重跑整144组、原16组中的大恢复任务、NMPC22及包33/571/604，不把前轮结果归给当前源码。

独立重放不调用被测solver。开发/校准/未见测试分离和真实H0保持，本组均为已见开发回归，不是真实安全概率。

## 耗时边界

全121完整candidate调用（包含拒绝）mean/P95/P99/max为`8.977472/21.269294/24.428558/41.309903 ms`，>50ms为0；原N6在该有序重放中为`0.117122 ms`。120个solver报告和193个backend子调用的全部样本及mean/P95/P99/max/deadline另存`all_call_timings.json`。

这些仅为candidate API，未包含完整上游生成、controller协议、plant及任务后导出，不能外推当前共同矩阵/完整周期或WCET。前轮tick272完整周期22.825613ms/297周期0miss仍归前轮源码。

## 原门拒绝及存储状态

剩余20原raw0拒绝保持：18 terminal硬约束、2预留下界。只读独立末态检查定位到第27行（第2足法向速度上界）；两类分别为该行真实margin或预留下界不足。已核20项实际terminal stage的deck19/physical33与原request完全相同，flags为原NoAtt；cached inequality residual=0和实际第27行不一致的原因尚未确认，下一步检查generated约束值与缓存/最终迭代来源，不事先假定只需收紧容差。错误参数切片探针及修正记录均保留，不把探针错误称模型缺陷。

RUN `build/contact_thrust_slew_capture_20261015` → `/var/tmp/contact_thrust_slew_capture_run_20261015`。完整runtime64,505,568字节，整体SHA `9523baf140116458e80ff9280f06b47d90ed32c8b1fc45c03275d4bfba6fedad`，含2139文件/680链接、755,117,796逻辑字节。两个持久分卷已逐SHA核验，并从持久卷串联逐文件实际写入/fsync/重读核SHA、逐链接重建/readlink核验；不声称所有大数据同时落盘。

[证据索引](CONTACT_THRUST_SLEW_CAPTURE_EVIDENCE_INDEX.json)列明完整runtime、持久小证据和最终源码/元数据档案。两类metadata均从持久档案实际同时恢复核SHA。实际ENOSPC、失败索引片段、临时索引与别名阶段均保留，没有把RAM恢复冒充持久恢复。

存储解困只迁移已完整封存、实际恢复核SHA的自身副本：旧35份冻结副本全部从原metadata持久档案写入/fsync/重读核SHA，原访问路径原子指向相同内容的RAM缓存，原metadata保护；旧runtime第二卷逐字节复制到本RUN p2.bin并fsync/重读SHA后原路径以链接保留，原分卷字节/SHA不变。少量自身metadata移至本项目build/contact_thrust_slew_capture_store_20261015，原路径与SHA保留。当前新索引为普通JSON。具体archive/member/路径/SHA与恢复工具见索引；重启后先恢复RAM缓存再核旧输入，不假设缓存天然存在。任何失败输入字段、actual previous、baseline和旧档案字节均不改。新大数据仅在持久恢复验证后回收自身重复输出。

20拒绝的修复、当前三目标完整共同矩阵、观测长失效恢复/续接、新未见controller、非对齐时延/含上游完整计时及真正采用命令的首次接触/反弹/驻留仍未完成。额外持久空间仍有利于完整矩阵，异步请求保留；本模块已按上述精确副本迁移完成持久封存。运行禁令保持，不声明真实触地或着陆成功。
