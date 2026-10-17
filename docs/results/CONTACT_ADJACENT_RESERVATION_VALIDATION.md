# 相邻预留原输入验收与诊断容器移动

2026-10-15。RUN `build/contact_adjacent_reservation_20261015`，完整目标、全部门限和离线禁令保持，GOAL ACTIVE。当前只交付下面明确的开发回归 scope，最终源码的三成本144任务及恢复全回归尚未完成，不是完整离线 ACHIEVED。对应[理论/I/O](../reference/CONTACT_ADJACENT_RESERVATION.md)、[构建](../guides/CONTACT_ADJACENT_RESERVATION_BUILD.md)和[证据索引](CONTACT_ADJACENT_RESERVATION_EVIDENCE_INDEX.json)。

## 共享修正与原 FAIL

旧相邻 lower 直接搬入新的 held forecast。两个 N2 请求的固定入口 foot0 `g-L` 为 -0.0005546566400320002 / -0.0005543328417131343，入口状态不受当前控制改变；三种原初始化均 raw4，HPIPM raw2 是 MIN_STEP，不是物理不可行证书。修正只在原身份门允许时，以原 donor 节点计算新旧函数差；固定入口纯状态行保留当前 cold seed。未来四脚 gap 低侧使用既有 1e-7 正余量，严格 raw gap 门、39/42、KKT、误差球、物理参数及50ms均不改。

before 同一 harness 实际复现四目标 FAIL，两个原 raw0 末次 primal 仍由原验证器严格拒绝。after 先在目标之前关闭新 seed 策略以重建原私有 history，目标才启用新实现。59请求逐字节同原，55前缀的全部非耗时 initial/final primal/dual、参数、lower、初始化及 witness 同原。这个诊断开关只在专用测试构建中存在，不能据它推断正常完整矩阵。

最终源码下四目标如下；每个目标都有原实际有序 donor，而非 fresh cold 或重新搜索。

| 成本/场景/请求 | 原结果 | 新 raw / Bound | 完整 API ms |
| --- | --- | --- | ---: |
| FULL ROLLPITCH tick289 N2 | raw4 | 0 / 是 | 1.100739 |
| TRACKING ROLLPITCH tick289 N2 | raw4 | 0 / 是 | 1.083687 |
| FULL COMBINED tick286 N5 | raw0 后严格负 gap | 0 / 是 | 3.404992 |
| TRACKING COMBINED tick275 N16 | raw0 后严格负 gap | 0 / 是 | 7.664507 |

两份原负 gap iterate 的 C++ 最小值仍为 -2.905661822261152e-17 / -8.673617379884035e-19，负计数与拒绝原因保持。独立 NumPy 对浮点零符号的重算不替代原 C++ 严格拒绝。

## 原 IMPACT history 与新超时 FAIL

原 tick272 请求 SHA 为 `2fe74504d01f38a1c35889dc42ec52372199c640356e630630cd3fc3aa39c4b1`。额外从父持久档案实际恢复 tick271/272；tick271 用旧 seed 重建的 primal/dual/lower/参数/谱标量与原档案完全同，私有 donor 的 z/u 与原末次 iterate 精确相同。

首轮该诊断的旧策略 tick271 完整 API 为 **52.464244ms，GTest FAIL**；tick272 为24.652507ms。这个 FAIL 与原54.448765ms确认周期 FAIL 分开完整保留，不以其它运行覆盖。随后只将 refinement 合并处不再使用的 attempt 诊断容器从复制改为移动。相同原历史下，最终 tick271/tick272 为45.283450/22.213071ms，专项 GTest 通过；所有非耗时字段（含完整 cached matrices 与4N事件）逐项同首轮。四目标及全部59请求的118份诊断/witness也逐项同移动前。单次本机 A/B 不证明 WCET，也不证明全部时间差都由这一复制产生。

## 实际测试与独立重放

- 最终专用 FULL/TRACKING 各3 GTest及IMPACT过滤的1 GTest通过；IMPACT过滤不运行不存在于该输入组的负 gap fixture。全部61个原请求、56个原前缀与5个目标的作用域明确分开。
- 独立重算 cold seed、固定 donor 的 frame 差、入口 mask、正 floor 与实际第一 attempt lower，最大 transport 误差2.7755575615628914e-16；完整状态/控制、原39/42与严格 gap以及7470个连续覆盖小区间通过，最大独立误差8.75647991616102e-12。
- 89次完整4N导出事件独立重建，最大矩阵误差4.263256414560601e-14；另194次只有标量资格，不能称其稠密矩阵/KKT已独立证明。所有实际选项读回保持 cond_pred_corr=0、max_iter=100。
- 最终普通构建无 test-control 宏：原121顺序队列实际117 Bound/4必要排除，原100正例保留，完整 API 最大29.162654ms；独立轨迹/覆盖/4N/70位必要界重放通过。旧inner消融及其20 FAIL未覆盖或重新分类。
- 最终隔离 Release 包33 C++目标/571 GTest通过；colcon汇总604、0 error/failure/skip。仅 `_test$` C++范围，其它包/所有Python CTest未复测。

## 中间完整任务：不能当成最终源码矩阵

在最后一次 attempt 所有权移动之前，IMPACT组48完整任务和独立执行重放已通过：3600源与父档案同SHA，51份冻结baseline输出实际逐字节同原；500请求最终raw0，766 attempts中保留1个早期raw4。450终端采用的4275名义节点/实际lower也独立检查。

17063完整controller周期：mean/P95/P99/max为0.313975/0.197094/8.207494/43.344472ms，0个>50ms；原tick272为21.331433ms。15 PRECONTACT_MODEL_LIMIT、25 RECOVERED_NO_TOUCHDOWN、8 BUDGET_EXPIRED均保留，无触地。完整周期仍不含上游、plant和末尾导出；原生接近/baseline负约束样本保留，不把数值比较预算当严格物理证明。

该48任务是中间版本证据。最终源码的三成本144任务、相关恢复/连续接管回归仍未完成；开发、校准、未见controller测试及包含上游的完整耗时不能由这里替代。实际命令接 first-touch/rebound/finite-settle 的闭合也未完成，接触前terminal不称着陆成功。

## 封存、恢复与存储映射

before/after四目标、最终cohort、52.46ms FAIL、普通最终队列、包检查与metadata分别有持久档案和逐成员真实写出/fsync/重读SHA凭证，具体数值以索引为准。中间完整IMPACT用“父完整档案 + 新delta payload + 完整logical manifest”恢复；7022逻辑成员均实际恢复核验，不能仅凭delta声称完整可恢复。

所有原FAIL、原档案、请求/actual previous/history与冻结baseline原文件保留。已核验的自身成功诊断、轨迹或对象副本有逐文件回收映射；baseline的51个新副本以同SHA只读来源路径别名保留可读，原baseline不改。RAM活目录不是完整档案；重启后按索引恢复，不信缓存仍存在。视频是上一轮已核验执行日志的29.8秒离线可视化，未触地，不展示本轮未完成的最终矩阵。
