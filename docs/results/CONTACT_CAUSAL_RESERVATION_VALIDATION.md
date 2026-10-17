# 固定入口预留因果性：冻结原 N1 验证

2026-10-15。HEAD `80afcbc47f4ecd9c800cdb5285de90874e32ef41`，工作树仍有原有修改，仅原高速匀速计划已暂存；本轮未 stage/commit/push。完整离线 **未 ACHIEVED，GOAL ACTIVE**。本报告只证明四个原失败请求在原门下修复，不声明完成新三臂144组、未见controller测试、实时接口或着陆。

## 根因与实现

[编码前合同](../reference/CONTACT_CAUSAL_RESERVATION.md)定义I/O、假设、公式及验收。旧共享advance对所有行外推lower。四个TRACKING Center N1的nominal raw0候选需收紧推力增量，但入口gap实际coverage仍约0.018；额外外推把固定x0的下界抬到其真实gap以上，产生下一次QP raw4。它是内层构造矛盾，不能解释为原物理不可行。

修复只针对第0节点纯状态行0…19、36…38：已有coverage大于既有`1e-7`预留余量时保留已提交lower。所有控制行、后续节点、terminal及未分辨通道沿原公式。旧lower必须有限、非负且不越界，所有lower保持非减；真实rollout仍通过完整39/42、strict gap、KKT/动力学和50ms原门。没有改物理参数、误差球、Tc、seed许可、donor许可、最大refinement次数或执行入口。NoAtt37/38仍按原消融映射。

修改可达共享调用者及其三个独立公式读者；没有新增参数、API或依赖。旧core先实际失败的映射用例、准确入口用例和一次编译类型错误均保留。映射用例注入coverage只用于隔离公式，不作为witness、命令或plant证据。

## 原输入和实际历史

从原封存核SHA后使用原121 TRACKING和2 IMPACT请求；原request及其actual previous逐字节保留，按原method/scene/sequence实际求解历史，不用fresh cold或换端点代替原失败。四N1结果如下，耗时为完整candidate调用，**不是含上游的controller周期**。

| 原请求 | request SHA-256 | 当前完整调用 ms |
| --- | --- | ---: |
| Center STATIC tick290 | `398c38aff1a601d59422f3fe9fb9ad86772f895c6461e78a2b21c995ff461787` | 0.844006 |
| Center TRANSLATION tick292 | `3da27753f0f8a6cd201300c120e02cd8bca938beb9de54195fe87e713e8e9358` | 0.784992 |
| Center HEAVE tick291 | `63b71318f3cde7879c43f905fdffdc3716510657a7f10763173afe55a9a33449` | 0.837626 |
| Center ROLL tick290 | `bda79ed9065b3c0ec8306492831e6c098f44d579bdbbdedee22d6f14a8c6e080` | 0.863108 |

四项均首轮`FIXED_STEP_NOMINAL_RESIZED_SHIFTED_PRIMAL`，再原同请求收紧`FIXED_STEP_SAME_REQUEST_VALIDATED_PRIMAL_COLD_DUAL`，两次raw均0、最终Bound；实际第一轮u与当前相邻已验证donor移位完全一致，RK4重建误差最大`1.11e-16`。原actual previous与当前实际donor最大差`2.997e-9`，仍在原`1e-8`许可内，没有放宽门；相对旧原donor初值的最大变化`1.289e-9`，因此不声称donor数值逐比特相同。最终同请求refinement的`warm_start_accepted=false`不表示替换首轮历史。

当前121项100 Bound、21 FAIL：A-ATT ROLL N6一项raw4；18 terminal硬约束、2预留下界raw0拒绝。原5 raw4和21 raw0的历史文件全部保留；本轮修复四N1，加上前轮原负gap276，不能把剩余FAIL算通过。IMPACT原tick271→272仍依实际previous不匹配而RESET_COLD，272一次求解，当前完整candidate调用22.197425ms。前轮完整共同周期22.825613ms及297周期0miss只归前轮源码；本轮未把candidate计时冒充完整周期复验。

全部原调用与每次backend样本另存`all_original_call_timing_samples/statistics.json`；下表单位ms，分位数按原全样本线性分位，不删FAIL。

| 臂/边界 | 样本 | mean | P95 | P99 | max | >50ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| tracking_only/complete_candidate_call_s | 121 | 8.921494 | 20.920224 | 23.459733 | 40.003132 | 0 |
| tracking_only/solver_reported_s | 121 | 7.168429 | 16.436788 | 19.321497 | 38.122877 | 0 |
| tracking_only/backend_reported_s | 121 | 6.591163 | 15.916931 | 17.997830 | 37.441003 | 0 |
| tracking_only/each_attempt_backend_s | 195 | 4.089901 | 10.242752 | 12.740865 | 37.441003 | 0 |
| impact_capture_only/complete_candidate_call_s | 2 | 33.927803 | 44.485144 | 45.423574 | 45.658182 | 0 |
| impact_capture_only/solver_reported_s | 2 | 29.898635 | 39.027611 | 39.839076 | 40.041942 | 0 |
| impact_capture_only/backend_reported_s | 2 | 28.496149 | 37.569757 | 38.376300 | 38.577936 | 0 |
| impact_capture_only/each_attempt_backend_s | 3 | 18.997433 | 21.670092 | 21.959490 | 22.031840 | 0 |

这些均不含上游观测/估计/预测、完整owner协议和plant，不能替代尚欠的完整周期验收。

## 实际测试与独立重放

- 新已注册因果性测试通过，覆盖保持旧lower、原terminal公式、控制失败继续增加、`c=epsilon`/其上相邻浮点边界、负/NaN/Inf/超大旧lower；旧core对应FAIL保留。
- TRACKING实际有序121请求及独立重放通过：10,500 coverage cells，最大独立误差`1.519e-11`；746完整4N维切线曲率事件，矩阵误差最大`4.264e-14`。独立读者明确断言四原N1及原276的实际witness，剩余21项按原拒绝保留。
- IMPACT实际2请求及独立重放通过：390 cells、23曲率事件。Center/held/NoAtt三映射实际测试及独立公式重建通过，未把该3公式样本声称为controller cohort。
- 新空Release目录实际构建并执行16项相关CTest，全通过，包含guard、approach coverage、rollout、candidate、window/协议、owner、可达性独立读者、原reservation及原五恢复场景的实际与独立重放。原十请求/source字节一致，20次实际solver；408步原reservation恢复及五scene的130次完整API统计另存。该相关组API max44.910057ms、0miss，仅该回归采样边界，非新共同矩阵/WCET。
- 当前109对象、737依赖、5实际binary、11运行库逐SHA记录。CMake新增测试注册后两个冻结binary与实际执行前SHA相同；准确差异有单独记录。原package图1263依赖逐SHA未变，helper不在该colcon构建图；原33/571/604结果保留，**本轮没有重跑这些包检查**。

全部命令、精确argv及相关构建/线程环境、退出码、日志及SHA见RUN；成功命令exit0，失败尝试保持原非零退出。独立参考不调用被测solver，不创建控制采用。开发、校准、独立测试分离保持；本组是已见开发回归，非真实安全概率。

## 证据与边界

RUN `build/contact_causal_reservation_20261015` → `/var/tmp/contact_causal_reservation_run_20261015`。原证据索引全部引用逐SHA复核；新运行数据、所有FAIL、源码、构建产物与恢复凭证见[证据索引](CONTACT_CAUSAL_RESERVATION_EVIDENCE_INDEX.json)，复现见[构建指南](../guides/CONTACT_CAUSAL_RESERVATION_BUILD.md)。大数据不纳入Git。存储不足时仅回收先前自身已封存且已实际恢复核SHA的精确副本，收据保留；原完整档案、原冻结输入、dirty文件及失败结果不删改。另确认前轮ENOSPC失败压缩片段逐字节等于其完整档案的前22,966,272字节，两次实际重建/fsync/读SHA后仅回收该重复片段占用；其原SHA/失败分类、完整原档案、重建脚本与凭证保留，新索引提供storage mapping，核旧索引须先按该映射重建或验证前缀。运行数据为两个持久分卷，整体97,383,148字节/3088文件/1,231,775,234逻辑字节；从两个持久卷连接实际逐文件写入/fsync/重读核SHA通过，不是从内存盘原副本验证。另有前两轮自身源码/派生CSV/元数据精确副本回收，先从对应metadata档案实际恢复核SHA，逐成员映射见索引，原完整档案及原失败输入/结果/日志不动。数据按单文件有界恢复，不声称全部同时落盘。

剩余一raw4和20原门拒绝、完整三目标共同矩阵、长视觉失效后的粗传感器恢复/连续续接、新独立controller cohort、非对齐时延/含上游完整计时、真正采用仿真命令的首次接触/反弹/有限驻留仍未完成。额外推力slew可达性计算仅开发分析，不是已验证排除证书。GT仍只用于传感器仿真、显式离线输入和独立评价；SITL、在线接管、真实动态接触、正式采集、实机禁令保持。接触前terminal不称着陆成功。
