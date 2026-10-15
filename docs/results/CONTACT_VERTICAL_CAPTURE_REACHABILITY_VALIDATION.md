# 竖直终端必要可达性与共同执行验证

2026-10-15。状态：**VERTICAL_CAPTURE_NECESSARY_EXCLUSION_VERIFIED_WITH_COMPLETE_PERIOD_FAILS**。原六TRACKING_ONLY A-ATT ROLL tick271、N6..1请求在输入不变时被新的必要条件提前排除；独立高精度参考通过，零backend/命令/plant。当前三臂144任务实际执行及全量独立评价完成，最终1272份solver诊断均raw0，但50849个完整周期仍13次超时。**GOAL ACTIVE，完整离线阶段未ACHIEVED。所有终端采用均为接触前结果。**

理论与I/O见[必要条件合同](../reference/CONTACT_VERTICAL_CAPTURE_REACHABILITY.md)，复现见[构建说明](../guides/CONTACT_VERTICAL_CAPTURE_REACHABILITY_BUILD.md)。RUN为 `build/contact_vertical_capture_reachability_20261014`，实际目录 `/var/tmp/contact_vertical_capture_reachability_run_20261014`。代码仅改变Candidate共享前置检查及其相关测试；原求解器、生成库、39/42约束、100迭代、KKT/动力学/覆盖/50ms门不改。GT用途、仿真资格及全部运行禁令不变，无stage/commit/push。

## 原失败输入与新增判据

旧3D位置球没有排除原六请求。新检查只在原zero-time-ball、upright RK4适用域内，由四足终端gap、法/切向速度、相对角速度及几何推导COM竖向位置下界与速度上界，再对原RK4四采样加速度作独立标量LP松弛。只在严格正分离时提前拒绝；不适用返回未排除，未排除不证明可行。非法和溢出不生成有效数值证据。结果独立于原3D球字段，拒绝沿原路径清history，不新增命令能力。

六原request/result及manifest已逐SHA复制至RUN的 `frozen_prior/`。实际新Candidate保留原x0、previous control、33物理参数、全部21源节点、T/N和variant。独立Decimal70从原封存请求重建必要集合，另以Fraction穷举N1/N2的10个LP顶点问题；保守方向通过。最小实际位置分离0.007903204717039257m，独立理想松弛分离0.007903562551194685m；本轮最终六次完整Candidate评价最大0.104097ms。没有把raw4本身当作不可行证明，没有将失败迭代用于新输入或初值。

新增5项实际GTest通过：原球未排除、同六请求无backend前置拒绝、hover N1..20与六种球扩大、倒置/非零时间球跳过、非法与速度空集、参考点偏移、适用域两侧及溢出。最初溢出测试误将N1的有限结果视为溢出，原输入/断言/FAIL保留；N6是另一个实际溢出边界用例。这里只验证数值域内的必要条件，不是全域IEEE/Eigen/libm形式证明或真实安全概率。

## 共同输入、原执行与消融

FULL、TRACKING_ONLY、IMPACT_CAPTURE_ONLY各8方法×6场景×原30s预算，使用原5m初态、33物理参数、.05s控制/.005s独立执行、四通道球、20端点和所有外层门；冷gap预留仍OFF。三组3600源文件/723600源点逐字节相同，每组51份冻结baseline native/step/trial文件与原证据逐字节相同。各54份生成文件不变，实际链接三种不同目标库已核SHA。计时实际运行期间无本轮编译或压缩并行。

| 目标库 | 实际执行步 | terminal采用 | recovery采用 | 恢复路径违规 | 完整周期数 | >50ms | 最大ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| FULL | 175407 | 360 | 100 | 0 | 16934 | 5 | 135.613561 |
| TRACKING_ONLY | 174813 | 309 | 98 | 0 | 16877 | 7 | 170.844052 |
| IMPACT_CAPTURE_ONLY | 176495 | 432 | 124 | 0 | 17038 | 1 | 52.092022 |

共526715执行步、1101次接触前terminal采用、322次恢复采用/3104恢复步、10482候选状态检查。独立执行结果为45次模型域退出、62次恢复结束、13次完整周期超时拒绝、24次预算到期。冻结native正常路径149670个负样本全部保留，不能将恢复违规0扩称所有方法均无违规。当前13个超时分布：FULL和TRACKING的五A-CONTACT，TRACKING A-ATT的ROLL/COMBINED，IMPACT A-PRED的COMBINED。

独立逐步重算source、actual native/唯一采用、ZOH plant、39/42和指标；最大plant差1.421085e−12、指标差7.275958e−12、native float差1.788139e−7。当前1272份实际solver请求诊断最终raw0，另1101份accepted结果副本不混入solver请求数。原六失败仍在旧档案；本轮前置判据使其无新solver诊断。旧14次超时和其他历史FAIL不覆盖。IMPACT本轮耗时改变了一个deadline终止分支，执行步与采用数因此不同，不能称全部轨迹与旧组相同或证明13优于14具有统计意义。

## 全部计时与数据

| 边界 | 样本数 | mean ms | P95 ms | P99 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|---:|
| 完整控制周期 | 50849 | .303483 | .182393 | 8.482848 | 170.844052 | 13 |
| window API | 1300 | 9.773599 | 31.000774 | 47.927510 | 166.106789 | 13 |
| solver API | 1272 | 7.504917 | 27.697883 | 47.462508 | 55.819188 | 6 |
| backend | 1272 | 7.045927 | 26.814311 | 46.227006 | 54.751676 | 5 |

完整周期含结束tick、迟到采用拒绝；上述是原controller边界，不含上游sensor/estimator/source初始化、plant和退出大导出，不能宣称全链计时或WCET。`complete_period_samples.csv`保存50849原始周期；`planning_solver_backend_samples.csv`从持久档案重建3844个子边界样本并逐臂核对原统计；`metrics_all_144.csv`、`timing_episode_boundaries.csv`、`matrix.json`及三组independent JSON保存每任务完整指标、误差、约束负结果与失败分类。全部steps/native/events、request/result/actual state和失败在各臂标准档案。

## 回归、保护与封存

原相关12项首次运行11通过/1参考读者FAIL；读者误用了固定.0001球，修正为读取原输入球后直接独立重放通过：400球域/8000解析capture draws、13实际记录/11实际solves/8 Bound。另两处旧GTest仅将同短输入的预期SolverRejected更新为有独立分离证据、无backend的Unreachable，原输入和其他门不改。原失败日志均保留，没有宣称原12项CTest整次退出0。新低层22项在新目录全部实际通过，固定ROLL、冻结HEAVE与零solve preflight也重新执行；安全包隔离构建、33审计C++/571GTest/604 colcon通过，0error/failure/skip。包构建首次中断在约75%，原退出码未观测；同源码、原命令在原隔离目录续建退出0。默认汇总日志ENOSPC、运行库环境缺失及记录脚本失败亦保留。

三个共同build各35对象/780依赖/2binary/10运行库；模块及低层当前90对象/707依赖/35binary/11库；安全包77对象/1263依赖/33binary/30库已记录，精确源码与运行库副本封存。HEAD与原index SHA保持；dirty/frozen控制源码未顺手更改。编译成功与单测结果没有替代上述实际任务及独立执行。

持久目录 `/var/tmp/contact_vertical_common_execution_evidence_20261015`：

| 档案 | bytes | payload文件 | SHA256 |
|---|---:|---:|---|
| full.tar.xz | 240912960 | 5722 | 86cf8c6e6bbe83944635e4d7097fc7e940dda675b812371f978039faa766a780 |
| tracking_only.tar.xz | 227997840 | 5562 | 553d830d35cf6d6e160abb1e38b17e52965b06fe4ebcea77602ee60cb24e2af0 |
| impact_capture_only.tar.xz | 278095496 | 6008 | 5ba4153a2bba8cf7fa5f6d3088e4ed5acc419f7e6c4aed0fbd8a66d5fbe955c0 |
| raw_module_evidence.tar.xz | 187272012 | 4185 | c11692cd42b2ac658cf7427dff3118177aa145c8b50d75dafa50492d04d95a65 |
| package_evidence.tar.xz | 13227244 | 1844 | 17b8afa4fd3aba4662ed15667d0b270a8dfd053c426ec7d2b7b31c9b565be75f |

以上全部文件实际逐文件写入/fsync/重新读SHA通过，采用有界逐文件恢复，未同时展开全量。中断的初次压缩部分档案及其SHA单独保留；重新压缩前后4185项manifest完全相同，仅压缩预设由6改3。仅在持久档案恢复核验后回收本轮case重复副本。原分区满时，已封存自身证据另作持久字节相同迁移，原逻辑路径仍可读；没有删除旧FAIL或更改冻结baseline。最终文档/命令/日志/源码/manifest另封于metadata；以RUN `seal_complete.json`为本模块完整封存收据。

## 剩余验收

继续修复当前13个完整周期超时和其他域的保留数值/协议FAIL，补齐长视觉失效后的粗传感器恢复、观测统计域的恢复后再次COMMIT、非对齐延迟/唯一消费者、完整上游计时、新独立controller test及实际命令续段首次接触/冲击后评价。原51.998mm位置球与5mm gap余量矛盾所导致的空robust集必须保留，不能缩球/改noise/扩gap/重标known或把仿真校准称真实概率。actual_touchdown=false、landing_success=null、realH0/runtime=false；GOAL ACTIVE，离线未ACHIEVED。
