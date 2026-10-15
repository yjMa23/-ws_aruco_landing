# 实际恢复后再次提交：有限离线验证

2026-10-13。本报告只资格化 explicit known-synthetic、FULL backend 的五原 motion 与四个故障输入，保留原30s mission、20端点、.5s WAIT、.8s RECOVER、50ms、39/42及全部数学/求解门。[理论](../reference/CONTACT_RECOVERY_RECOMMIT.md)与[构建](../guides/CONTACT_RECOVERY_RECOMMIT_BUILD.md)先于相应实现。专属记录在 `build/contact_recovery_recommit_20261013`；源码/实际请求/诊断/轨迹按每次真实构建分别冻结，不将随后并行 scope/observed 接线称作本次被测源码。

## 实际交付与范围

复用原 recovery governor、`acknowledge_recovery`、owner 状态机、实际 native 对象和已资格化 delay-prefix/receipt 接口。每次恢复入口保留原 native reset；ack/reentry 不额外 reset 实际状态、缓存、上一控制、reference、native积分或baseline。第一次实际 ack 后重新取得POSITION反馈、锚点、two-confirm与BODY握手，新的绝对Tc在首次采用前冻结；未采用 pending 不能成为 warm donor。

新增继续协议和延迟再提交均默认OFF。公共窗口 DTO 的软搜索预算默认0、offset默认0；本协议在恢复后的WAIT显式最多两attempt，逐tick保存原全20端点的 tried/untried/expired/无H原因，下一tick使用新source及实际x/cache重算。保存 `prepared_request` 的目的仅是精确取证：delay失败/成功都保留真正offset1/future-x0求解输入，外层原请求另存；深复制计入完整周期。原generator、模型、baseline和门不变，原锁与FAIL不撤销。

最终 `validation` 的9个GTest实际exit0，独立Python直接重放exit0。五正例都实际采用第二段terminal控制、到达第二个预先固定Tc并完成第二次实际恢复checkpoint/ack。以下时间是 absolute epoch1000s，并非物理首次接触：

| motion | 第一次Tc | 第二次Tc | terminal采用 | recovery采用 | actual小步 | recovery ack |
|---|---:|---:|---:|---:|---:|---:|
| STATIC | 1014.55 | 1015.75 | 30 | 9 | 3320 | 2 |
| TRANS | 1014.65 | 1015.95 | 35 | 10 | 3372 | 2 |
| HEAVE | 1014.60 | 1015.80 | 30 | 9 | 3330 | 2 |
| ROLL | 1014.55 | 1015.70 | 29 | 9 | 3309 | 2 |
| COMBINED | 1014.55 | 1015.70 | 28 | 9 | 3309 | 2 |

四负例均使用原STATIC初态/source，首次Tc1014.55、18个terminal采用。NO_OPPORTUNITY显式消费H=0.025s，保存全部20端点及其不在H原因，首次ack后无第二采用，.5s等待后再次恢复；MISSING_FEEDBACK仅执行原授权20ms旧cache，到1014.57停止physical execution，后续软件.8s watchdog单列ABORT；ACK_TIMEOUT保持实际原governor执行到1015.35、丢失ack后原timeout ABORT；MANUAL_ABORT在首次实际ack1014.8后中止，无第二采用。缺反馈的软件未执行时段没有画成plant实际运行。

合计29180个actual RK4/ZOH小步、224个terminal采用、77个recovery采用、13个ack、62个真实dispatch和62个receipt，2399个candidate状态独立核验。正常native段90个原path负余量样本单列保留；实际recovery、terminal及固定Tc的42门负样本均为0。所有actual足隙保持正值；`actual_touchdown=false`、`landing_success=null`、`real_H_s=0`、`wcet_qualified=false`、`goal_achieved=false`。

## 独立重放与实际失败

独立Python不调用被测binary/core/solver/plant，重算3000原输入source及201点dense表达、实际COM→body、native float、actual .005s RK4/exact-ZOH、reference传播、原39/42、几何区间、缓存唯一消费和generation/握手。它还重算每个delay前缀的当前实际cache→offset1预测、Decimal外向误差界、receipt的实际Ta状态包络与原source身份、candidate原动力学/KKT/39/42以及raw诊断初态与真正prepared request一致性。最大差异为：

| 核验 | 最大差异 | 原验收界 |
|---|---:|---:|
| source | 2.221e−16 | 1e−12 |
| actual plant | 4.774e−15 | 1e−10 |
| metrics | 4.806e−13 | 1e−10 |
| COM→body | 8.882e−16 | 1e−10 |
| native float | 7.451e−9 | 5e−5 |
| reference | 2.221e−16 | 1e−10 |
| candidate原数学 | 5.238e−10 | 1e−8，KKT另≤1e−7 |
| delay prefix | 2.221e−16 | 1e−10 |
| prefix外向界 | 8.527e−14 | 原含舍入预算 |

四组实际数据均保存，不能以最终9 PASS覆盖前组：

| 原组 | 实际退出码 | 独立退出码 | 实际结论 |
|---|---:|---:|---|
| development，无有界搜索/无delay | 8 | 1 | 四motion累计搜索超过50ms；HEAVE再次COMMIT但未第二采用，N18 cold raw4 |
| bounded，最多两attempt/无delay | 8 | 1 | 四motion真实两Tc/两恢复；HEAVE仍N18 cold raw4，无第二采用 |
| delayed，原delay-prefix/receipt | 0 | 0（读者修复后） | 五motion两Tc/两恢复，四负例通过；9最终出口计时遗漏 |
| validation，仅补新继续分支最终出口计时 | 0 | 0 | 同delayed输入/physics/实际命令，完整2813周期，9新增末周期 |

development累计完整周期最大66.606526ms、4个miss，solver单调用最大38.088507ms不能替代完整周期；bounded最大42.816648ms/0miss仍因HEAVE失败不通过。失败请求的原actual x0、previous/source/lockedT、result和SHA冻结在 `heave_original_failure_identity.json`。最终组仍有19个未采用的raw4冷失败及其完整诊断；只有原门产生的candidate允许进入pending/采用，绝不注入失败primal。

development故障日志曾输出非法JSON数字 `.025`：原字节及最初严格读者FAIL保留，独立forensic仅在解析内修正为0.025并记录每行原SHA；后续新组写正确JSON。delayed最初独立读者错误地要求外层offset0输入使用 `input_deck_nodes`，实际格式为 `deck_nodes`；保存该KeyError FAIL后只修读者别名，再独立exit0，不改任何actual输入或输出。首次隔离configure遗漏既有PIRMPC manifest的exit1也保留，显式恢复同SHA依赖后构建exit0。

## 完整耗时与回归

最终周期统计由实际wall timer产生，包含controller、native、owner、采用、pending/prepared-request深复制与小记录；任务后大JSON导出单列。逐tick核查全部controller调用（含9最终ack/abort出口）都有且仅有一个 `CONTROL_PERIOD`。旧组缺失周期不重建、不追认。delayed与validation的9段actual轨迹及9段native输出逐字节完全相同，validation只是新增末周期计时和新测时样本，不能当新的独立测试输入或held-out样本。

| 真实调用域 | count | mean ms | P95 ms | P99 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|---:|
| 完整周期 | 2813 | 0.886813 | 6.748219 | 20.322091 | 35.359242 | 0 |
| window | 294 | 7.986079 | 23.327210 | 26.063343 | 34.757543 | 0 |
| solver完整API | 275 | 6.342210 | 18.321026 | 21.525361 | 30.205301 | 0 |
| backend | 275 | 5.890210 | 17.293130 | 20.791585 | 29.400940 | 0 |

这是已列输入、Release/GCC11.4、tmpfs和这次主机条件下的有限实测，不是一般策略、实机实时性或WCET证明。未用重复运行挑选计时，首轮超时全保留。每次真实构建/采样/重放的argv、env、exit、日志与SHA均有独立记录。

相关回归复用冻结delayed源码：窗口23、协议7、owner状态机50、owner回归20、软搜索3、原捕获契约1，共104个GTest通过；窗口/协议各直接独立Python exit0。原机会恢复回归另隔离构建12个GTest exit0，包括五原motion的真实delay再提交、旧失败输入初始化与负例；其直接独立Python八组actual/negative重放exit0，原输入与所有FAIL检查通过。完整源码/依赖SHA保留，不把这些ROS-free结果代替用户要求的整仓colcon验收。

## 证据与未完成边界

所有development/bounded/delayed/validation实际raw及新失败、源快照、配置、binary、GTest XML、独立报告、命令/退出码/日志/保护manifest都应以标准tar.xz封存，逐成员SHA核对。3000个原source与既有持久archive逐字节一致，完整member/SHA映射在 `external_source_refs.json`，恢复从该原archive取原字节；旧baseline/生成库复用原精确SHA，不另复制。最终archive信息与恢复核验写入专属RUN，禁止仅给已失效tmpfs路径作为交付。

本模块尚未把真实模拟观测链、统计joint误差球接入再次提交；观测宽球是否产生非空窗口另由主任务负例验收。首次物理接触、impulse/rebound/settle的真实命令续段和surrogate独立评价仍欠缺，当前正足隙Tc不能称着陆成功。当前Goal仍ACTIVE，原SITL/在线接管/动态真实接触/正式采集/实机禁令全部保持。

最终有效标准archive在 `/var/tmp/contact_recovery_recommit_evidence_20261013/raw_evidence.tar.xz`，185,186,932B，SHA `789155e7fad31eeb7237388cb067905920aadc387c8679075dc3dd2468ca1c8f`。8903数据/配置/源码/回归成员共4,257,565,270B，另有manifest/helper两个元成员；真实逐文件解压写出、关闭后另读SHA全部匹配，3000原source恢复到四组12000路径也逐SHA通过，直接验证exit0。原preset9中断partial8,007,225B保留；preset6第二次临时盘ENOSPC exit1的partial141,561,856B完整copy/fsync到同目录 `failed_archive_partial.xz`，SHA `d223a7d0860069777fb5800a9e2b3f29c10d56adc1a1120aed9c679d40d1bea9`，科学raw不改。最终直接写持久盘exit0，不把失败partial称有效archive。`restore_raw_cache.py --destination`能从原标准archives恢复同phase/source文件名到新空目录，禁止覆盖旧raw；CMake对象按原源/config/dependency重构，不作科学输入。
