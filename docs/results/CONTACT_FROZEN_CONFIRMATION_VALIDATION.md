# 冻结确认周期与实际历史预留验证

2026-10-15。GOAL ACTIVE，完整离线未ACHIEVED。基于HEAD `80afcbc47f4ecd9c800cdb5285de90874e32ef41`，原交接索引27项SHA全部一致。没有SITL、在线接管、真实动态接触、正式采集或实机；actual_touchdown=false，landing_success=null，real_H_s=0。

## 实现与不变边界

原IMPACT A-PRED COMBINED tick272因actual previous与donor首控制不匹配而cold；nominal和两次同请求收紧共3次真实求解，完整周期54.448765ms。现在仅在原显式held cold-gap域，使用本实例相邻、完整原门通过的witness最后已提交lower，移位path并逐项max到当前重算seed；terminal原索引max。epoch/generation/purpose/physics/provenance/contract、request/source sequence、50ms相邻时刻、同Tc及N减1必须匹配。不转移控制/primal或证书；原previous不匹配仍RESET_COLD。失败/reset清历史，Center/NoAtt/默认关闭不变。

同时只计算曲率切空间已有非零前缀，仍保留完整4N维矩阵、原rho与特征值/PROJECT检查。Candidate同步累积实际诊断，最终为witness复制一次；失败诊断清candidate但保留attempts。所有原raw/KKT、动力学、strict gap、39/42、coverage、物理/误差球和50ms门保持。见[实现前合同](../reference/CONTACT_FROZEN_CONFIRMATION.md)、[构建](../guides/CONTACT_FROZEN_CONFIRMATION_BUILD.md)。

## 冻结原输入实际重放

原2份IMPACT tick271→272及121份TRACKING有序请求全部逐字节相同，actual previous保持原值，实例内按原顺序重新实际构造donor。未从旧成功轨迹或失败末态注入primal。

| 验证 | 实际结果 |
|---|---|
| 原tick272请求SHA256 | `2fe74504d01f38a1c35889dc42ec52372199c640356e630630cd3fc3aa39c4b1` |
| before未改源码候选 | 58.942386ms、3次求解，FAIL |
| 仅减少诊断复制 | 57.177955ms，FAIL |
| 仅非零前缀 | 52.155507ms，FAIL |
| 更复杂分块试验 | 55.474892ms，FAIL；未采用 |
| 实际相邻witness lower后 | 完整候选调用22.167278ms、1次求解，原RESET_COLD及拒绝warm原因保持 |
| 最终冻结wrapper再验 | 21.989218ms、1次；执行前记录binary SHA，非耗时字段与首次修复逐值一致 |

最后一项用于新增边界用例后最终wrapper/源码关联，不选择性覆盖首个计时或任何FAIL。原tick271输入不是tick272替代品。

TRACKING原负gap请求 `method_6_scene_4_tick_276_attempt_0` 的SHA为 `62e5e50dd96d3cdc3f67a8874fd6a1d601dd207e98bbced2eb4c4d97e180126e`；在原request/actual previous及有序实际donor下获得原门Bound，最终完整调用39.852026ms、1次求解。旧raw0负gap FAIL保留。

原5 raw4仍为FAIL，原21 raw0后拒绝中仍有20：18 terminal硬约束、2预留下界。独立数学重放不把这些结果改成PASS。四个Center N1的最后refinement将固定入口gap[5]的下界抬到当前不可控制位置之上，差额分别0.0003067284/0.0003020951/0.0003097150/0.0003031197；这是内层构造矛盾，不能称原物理不可行。A-ATT ROLL N6 raw4仍待处理。TRACKING生成库明确移除terminal24–41，外门保留，因此18次接触速度拒绝有真实负值，不能取消外门或把raw0当物理PASS。

## 原共同任务完整周期与执行

使用原全部600个COMBINED source/120600点、原初态/参数/机会/owner和执行模型重新执行A-PRED，tick272请求与原封存字节一致。一般20端点、两次软预算、pending/COMMIT及自然过期独立核验。真正采用18条terminal和5条恢复命令；3079实际小步、296次采用被消费，0未消费采用，恢复路径违规0，原正常native路径10个负样本保留。任务停止于1014.80s、RECOVERED_NO_TOUCHDOWN；独立重放171个候选状态。不是着陆成功，不是用恢复退出替代tick272修复。

tick272完整周期为 **22.825613ms**，包含controller/owner/采用边界；全部297周期如下。计时无并行编译、压缩或其他实验，仍不包含上游观测/估计/预测生成、plant及任务后大导出，不是WCET。

| 边界 | 样本 | mean ms | P95 ms | P99 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|---:|
| 完整controller周期 | 297 | 0.676875 | 4.175669 | 12.231331 | 48.162693 | 0 |
| window API | 21 | 8.976122 | 22.461345 | 41.832015 | 46.674683 | 0 |
| solver API累计 | 20 | 7.781389 | 20.530061 | 35.852923 | 39.683639 | 0 |
| backend累计 | 20 | 7.175822 | 19.224709 | 34.366479 | 38.151922 | 0 |

任务后导出0.797998075s，export_plant_advances=0。全部周期样本在common_period_focus.json；逐请求/attempt计时、命令、状态、约束、诊断与事件均封存。不能将该一项共同任务外推为原144组新矩阵均通过。

## 独立重放与回归

两组123冻结请求、10850个coverage cells、761次真实曲率事件通过原独立数学门；矩阵最大误差4.2633e−14、coverage最大差1.5187e−11。独立lower读者逐项重建原cold lower与实际相邻witness的移位/max；检查previous不匹配时初值仍为原previous控制冷重积分。最终wrapper输出与首次修复输出除耗时外所有字段逐值一致，binary执行前后SHA一致。

reset、非法请求清history、request sequence跳变三种边界均保持原cold lower。当前前缀版N1–20曲率/故障/独立参考及solver contract共4个CTest通过；相关guard/coverage/rollout/Candidate/window/owner及独立参考12项通过。隔离colcon安全包33个纯C++目标、571 GTest/604汇总检查零失败。没有运行Python/launch/flight集成或ROS节点；未宣称重跑旧低层22项全部资格。

所有中间FAIL保留，包括存储ENOSPC、CMake emitter重复配置、边界导出fresh guard错误、原reader固定cohort计数、重复guard输出路径及无匹配测试的无效调用。最终改为显式固定cohort、header已存在则逐字节相等才复用、边界独立导出，未改物理门或失败输入。无测试的exit0不算PASS。

初次donor wrapper构建期间发生test-only编辑，未把该次旧snapshot当最终精确源码关联；最终源码固定后重建wrapper、执行前记录binary SHA，并在新目录重放123原输入，执行后SHA相同，全部非耗时输出逐值一致。共同任务/核心源码保持原实际构建关联。

## 证据、保护与未完成范围

RUN `build/contact_frozen_confirmation_20261015` 指向 `/var/tmp/contact_frozen_confirmation_run_20261015`。见[新增证据索引](CONTACT_FROZEN_CONFIRMATION_EVIDENCE_INDEX.json)。原六封存档案、原失败输入及全部27项SHA保持；原dirty三文件和已暂存计划内容保持。index文件字节在只读Git检查后不同，原暂存blob `02efd60e30bb370f2637bcc89626634c3da2793b`逐内容核同，仍只有原计划已暂存；没有stage/commit/push，也未回写index以伪造字节一致。

新源快照、编译对象/依赖、实际运行库与三个原生成模型、命令/环境/退出码/日志，以及全部新旧FAIL由新RUN索引。大数据按成员实际写入、fsync、重新读取核SHA；逐文件恢复不等于全量同时落盘。工作区/home无可用空间，本轮副本迁往另一分区并核SHA，未删除旧证据。封存细节以最终receipt为准。

后续优先闭合四个N1构造矛盾、A-ATT raw4及20个剩余拒绝，再做三目标/完整共同矩阵回归；长视觉失效后的粗传感器连续恢复、未见controller cohort、非对齐时延、完整上游耗时、执行残差资格及实际采用命令的首次接触/反弹/有限驻留仍待验收。所有当前数据属于已见开发域，不能称真实安全概率。完整离线未ACHIEVED，全部运行禁令保持。
