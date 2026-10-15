# 有限机会调度与Center冷预留共同执行验证

2026-10-15。状态：**BOUNDED_COMMON_SEARCH_REPLAYED_WITH_TWO_DEADLINES_AND_FIVE_NUMERICAL_FAILURES**。三目标库各48任务实际执行、原动力学/约束独立重放和新增调度独立核验完成。FULL/TRACKING本次完整周期超时0；IMPACT_CAPTURE_ONLY仍2次，TRACKING另有5个最终raw4，均按原输入冻结。**没有达到本模块“全组三臂无新完整周期超时”的目标，GOAL ACTIVE，完整离线阶段未ACHIEVED。**

先行I/O/假设/验收见[合同](../reference/CONTACT_BOUNDED_COMMON_SEARCH.md)，精确复现见[构建说明](../guides/CONTACT_BOUNDED_COMMON_SEARCH_BUILD.md)。RUN `build/contact_bounded_common_search_20261015`，实际目录 `/var/tmp/contact_bounded_common_search_run_20261015`。共享Candidate/window/solver/owner/native、原39/42/动力学/KKT/100iter/50ms门与生成模型不改；GT用途、数据分离和所有运行禁令保持，无stage/commit/push。

## 最小实现与保护

新增test-only `CONTACT_COMMON_BOUNDED_SEARCH`，默认OFF，要求完整一般端点生成和最长时域优先。开启时把既有每WAIT周期最多2次尝试及轮转扩展至首次搜索，保留pending优先重算、COMMIT绝对Tc、有限wait/recovery/30s预算和失败清history；同时显式打开已有Center cold-gap预留。只改变common runner选择与完整搜索记录，不生成外部候选、不放宽任何物理门。

每个规划调用仍生成并记录全部20端点，标出TRIED/UNTRIED/NO_TRUSTED_HORIZON、实际状态/原因/solver标志、offset和自然过期。未试不是不可行，未计算missed-feasible-window或真实false-safe概率。实际源3600文件/723600点三组与原输入逐字节相同；全部75个首solver request与前轮原请求逐字节一致。每组51份冻结baseline native/step/trial文件字节一致。三个实际链接库各54生成文件SHA不变；两新策略都属于同域development重放，不是新heldout。

## 完整实际任务与独立执行

| 目标库 | 实际执行步 | 接触前terminal采用 | recovery采用/步 | 恢复路径违规 | 完整周期数 | >50ms | 最大ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| FULL | 176712 | 450 | 125 / 1200 | 0 | 17059 | 0 | 42.243948 |
| TRACKING_ONLY | 176559 | 407 | 142 / 1379 | 0 | 17044 | 0 | 38.339781 |
| IMPACT_CAPTURE_ONLY | 176234 | 414 | 119 / 1148 | 0 | 17013 | 2 | 52.489204 |

总529505执行步、1271次接触前terminal采用、386次恢复采用/3727恢复步、12095候选状态检查。45次模型域退出、73次RECOVERED_NO_TOUCHDOWN、24次预算到期、2次完整周期超时拒绝全部保存。正常native路径149670负样本仍在，不能把恢复违规0扩称所有方法均满足所有约束。独立逐步重算source、实际命令/cache/唯一采用、ZOH plant、39/42及指标；最大plant差1.421085e−12、指标差7.275958e−12、native float差1.788139e−7，均符合原界。

## 两个完整周期超时与五个raw4

IMPACT A-PRED在ROLL/COMBINED的原首N20、tick271、now1013.55仍超时。每次只尝试1个端点，已经不是本周期遍历20个T造成；实际nominal加两次same-request refinement共3次真实求解。累计solver API为42.705177/44.164016ms，window为50.101745/51.757179ms，最终完整周期超过50ms而拒绝采用。两例均最终raw0、产生物理Bound，但不能当作控制采用或实时PASS。原请求/result另存 `remaining_deadlines_impact/`，逐SHA清单在同名manifest。

TRACKING最终481份solver诊断中476 raw0/5 raw4；FULL500及IMPACT462均最终raw0。另1271份accepted结果副本不混入1443个solver请求。5个raw4为Center STATIC/TRANS/HEAVE/ROLL的N1尾段及A-ATT ROLL tick278的N6，原输入/结果共10文件另存 `remaining_failures_tracking_only/` 与manifest，完整实际history仍在该臂档案。只有raw4与失败诊断事实，不据此推断不可行；失败仍无新candidate命令并沿原恢复路径。后续必须在相同request/actual previous/donor history上验证，不能换输入或晋升失败primal。

完整调度记录另有21个最终raw0但仍被原门拒绝的请求：18个terminal scaled hard constraint、1个raw negative support gap、2个reserved lower bounds。连同5个raw4共26个SolverRejected，另5个必要条件Unreachable；均在端点CSV、原request/result和 `solver_rejection_reason_counts.json` 中完整保留。raw0不是物理/控制PASS，没有把这些拒绝删去或称为不可行证明。

前轮13/14完整超时、六个已证明短域必要排除及更早全部FAIL均不覆盖。本次策略改变后续控制与选T，不能把新轨迹替换旧失败或从两组0miss推断全域实时。当前2超时和5数值失败都仍是待解决项。

## 完整耗时与端点数据

51116个完整控制周期含结束tick/迟到拒绝：mean/P95/P99/max=.314543/.197040/9.575141/52.489204ms，2次>50ms。window/solver/backend原样本数为1503/1443/1443；全部4389个子边界样本从持久档案重读，并逐臂核对原统计。原controller边界不包含上游sensor/estimator/source初始化、plant和退出大导出，不能称全链计时或WCET。

| 子边界 | mean ms | P95 ms | P99 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|
| window | 8.784271 | 26.955534 | 35.966782 | 51.757179 | 2 |
| solver | 6.840079 | 23.223193 | 30.804470 | 44.164016 | 0 |
| backend | 6.379588 | 22.834335 | 29.847969 | 43.288950 | 0 |

完整数据由 `metrics_all_144.csv`、`timing_episode_boundaries.csv`、`complete_period_samples.csv`、`planning_solver_backend_samples.csv`、`matrix.json` 和三个independent JSON索引；完整steps/native/events、request/result/实际状态/误差/约束与失败在三臂档案。`opportunity_accounting_all.csv/json`从档案重读30060个端点记录：1448 TRIED、28612 UNTRIED、1428个previous端点自然过期，逐臂与独立调度读者一致。未试可行性未知，没有强行补造失败标签。

## 验证范围、失败保留和封存

调度读者分别检查每tick完整20端点、正确预算/轮转/pending/Tc、自然过期、每个solver request身份，且自检拒绝6类篡改。最初读者误要求Bound成功原因非空、solver标志必须JSON boolean；原接口成功可空原因、runner使用0/1标志。按实际合同修正，失败原因仍必须非空，Bound仍必须有实际solver记录，原失败及一次重复日志路径拒绝保留；未改实际数据或物理门。

新空回归目录actual预算3 GTest与window任务回归共2 CTest通过；两组非法配置在common binary构建前拒绝。每臂period回归实际通过。共享math/低层与安全包按前轮90对象/707依赖/35binary/11库和77对象/1263依赖/33binary/30库逐SHA核对相同，明确复用前轮22及33/571/604证据，没有宣称重跑；本轮三个共同build各35对象/780依赖/2binary/10库、另新回归37对象/781依赖单独记录。精确Source snapshot、前后源码/命令/env/exit/logSHA全部保存，HEAD/index及既有dirty保护。

持久目录 `/var/tmp/contact_bounded_common_execution_evidence_20261015`：FULL档案251075592B、6082文件、SHA59e91c913ff70cea8a297f4ba724622243a6274df0ecfa88568cda87ae7db92e；TRACKING档案234574712B、5958文件、SHA71c1b1261a341ff5b2bea1029cb4b605506f1ac6d1b4615e2ec33c9b356f960f；IMPACT档案252506104B、5934文件、SHA875925b9b1297cbea54eaab99fba3e61de6a2d151835ecce97289c4c68e642fa；辅助回归/非法配置档案21308468B、725文件、SHAe2feb0c2a0ef67600d774f8c4c19909eefd1c9f07a80b37944e2f8e5e0620269。全部已按RUN逐文件实际写入/fsync/读SHA记录验收，采用有界逐文件恢复，不声称全量同时展开；最终metadata与 `seal_complete.json`为完整封存收据。只回收已封存且已实际恢复核验的自身重复副本，旧FAIL字节与原档案不改。

后续优先处理同原两个N20的重复求解开销和五个raw4；继续观测粗传感器恢复/续接、新独立controller test、非对齐时延、完整上游计时、实际命令首次接触与冲击后评价。原宽统计球导致的空robust捕获集不能缩球或改标known补齐。actual_touchdown=false、landing_success=null、realH0/runtime=false；GOAL ACTIVE，离线未ACHIEVED。
