# 命令采用边界、实际锚点与共同任务终端执行验证

2026-10-12。状态：**COMMAND_BOUNDARY_TERMINAL_ADOPTION_AND_RECOVERY_REPLAYED_WITH_FAILURES**。新增82次实际terminal采用、819个独立候选动力学状态、173,995实际小步及恢复重放；仍有8完整周期超时和28恢复路径负样本，控制/实时/最终GOAL验收仍未完成。上一轮48组全部FAIL及所有冻结基线保持。

理论与接口见[CONTACT_COMMAND_BOUNDARY](../reference/CONTACT_COMMAND_BOUNDARY.md)，构建见[指南§30](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。RUN `build/contact_command_boundary_20261012` 保存命令/环境/退出码/日志、源码阶段快照、依赖SHA、逐组CSV和归档索引；大raw封存于`/var/tmp/contact_command_boundary_evidence_20261012/raw_evidence.tar.gz`。`manifest_verification.json`为封存判据。没有stage/commit/push、ROS/PX4/Gazebo启动或真实飞行，真实H0/联合EMPTY及原禁令保持。

## 实现与原输入保护

仅修改common test/CMake/独立checker及文档，原算法类、native、节点/YAML、库、模型、solver门/maxiter、原失败输入均不改。

1. 默认OFF的CONTACT_COMMON_DEFER_TRACE_EXPORT：控制周期内深复制真实请求/diagnostics；有效命令还复制原witness.request/solve。任务退出后统一导出大型JSON，导出不持有控制权或plant引用。复制及原小事件/native CSV仍计入50ms，post-task导出单列；不能用新边界覆盖上一轮含同步导出的25FAIL。
2. 默认OFF的CONTACT_COMMON_REFRESH_HANDOVER_ANCHOR：仅上一tick WAIT有真实Bound、当前仍POSITION/TERMINAL_READY的确认tick，实际采用一次原native POSITION输出再冻结其真实时间及native参考，随后调用原task；该tick不重复native更新，BODY请求后只保持已采用缓存。修复原两周期缓存差`0.1000000000000227 > .1`的接线阻塞，不加epsilon、不重标旧时间、不改阈值。
3. 显式deferred模式补齐恢复首周期与迟到采用的完整计时记录。所有CMD仍经原50ms采用门，失败API无新command/直接plant；20ms恢复空窗仅独立执行者按已有授权消费真实缓存，source/creation/age与风险单列。

同原8×6：Rule/Relative/PIRMPC(.25)/full/A-UNC/A-CP/A-PRED/A-ATT；原五运动+25m/s不可行。共同5m COM(.04,−.025,−5)/v0/Rx(.005)Ry(−.007)/hover14.715，33物理/native默认/29.43映射/.05 ZOH/.005评价/30s预算；唯一机会带[1014.60,1014.65]/T1014.65和误差/.001N/.0001radps均不变。3,600原源文件/723,600节点逐字节同前；三基线actual/native/trial及原25个tick273请求共279项比较通过。后续previous control变化来自真实采用次序，不能称所有方法实际轨迹相同。

本轮所有数据仍为已使用运动的known-synthetic development，协议phase重复不算独立heldout样本、校准或安全概率。没有上游GNSS/相机/真实估计器、真实执行lag/碰撞/反弹模型或真实PX4接管资格。

## 保留的实现阶段和FAIL

| 阶段 | 实际小步 | terminal采用 | 恢复退出 | 超时退出 | 模型域/预算退出 |
|---|---:|---:|---:|---:|---:|
| 只移出大型导出 | 173,357 | 0 | 18 | 7 | 15/8 |
| 实际确认锚点corrected | 173,995 | 82 | 17 | 8 | 15/8 |
| 最终独立Release | 173,995 | 82 | 17 | 8 | 15/8 |
| 两选项OFF原入口 | 170,552 | 0 | 0 | 25 | 15/8 |

第一phase的原五首命令timestamp-gap拒绝和A-UNC等失败保持；不是移出写盘就通过。corrected和final的111份actual/native/trial逐字节相同，完整计时和diagnostics各自保留，独立数学验证采用final数据。默认入口仍原25超时，实际轨迹与原实验一致，不重新分类。第一次deferred恢复首native超时分支缺完整period记录，保留当时6个已记录完整miss及第7个API超时，不补造耗时；final计时已覆盖8个拒绝。

## 最终48组实际结果

| 方法 | 小步 | terminal采用 | 恢复退出 | 超时 | 预算到期 | 模型域退出 | 完整max ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| Rule | 22,880 | 0 | 0 | 0 | 1 | 5 | .181487 |
| Relative MPC | 22,867 | 0 | 0 | 0 | 1 | 5 | 1.709149 |
| PIRMPC | 22,870 | 0 | 0 | 0 | 1 | 5 | 1.632349 |
| full | 21,561 | 82 | 4 | 1 | 1 | 0 | 76.796969 |
| A-UNC | 20,413 | 0 | 0 | 5 | 1 | 0 | 281.368992 |
| A-CP | 21,215 | 0 | 5 | 0 | 1 | 0 | 18.349449 |
| A-PRED | 21,058 | 0 | 4 | 1 | 1 | 0 | 325.830659 |
| A-ATT | 21,131 | 0 | 4 | 1 | 1 | 0 | 78.982303 |

full五运动terminal采用18/18/10/18/18。static/translation/rollpitch/combined运行至原T1014.65后独立20ms旧缓存→原native POSITION恢复，于1014.90达到上升≥.05m且vz<0并ACK。HEAVE在1014.25/N8原请求raw2、完整76.797ms超时，实际只运行授权旧缓存至1014.27，无首次新native采用、没有伪造恢复完成。其请求SHA为`d76453ec082a2c8cb0f5677413709e99cfd6636f59e16ac2b4b594dc965c3084`，原warm/attempt/init/最后输出全部保存，不更换输入或通过改阈值救援。

222份当次solver diagnostics中215raw0/7raw2，完整超时8；另外A-ATT translation虽raw0仍未通过完整50ms。七原非成功请求在`trace_identity_and_failures.json`及`frozen_request_results.json`索引：HEAVE N8、A-UNC原四场景tick273及combined tick275/N18、A-PRED HEAVE tick274/N19。raw2不证明不可行，未清除或换样本。原A-CP及本轮外层coverage拒绝仍保留，不能从零terminal采用推断物理消融收益。

共16,698生成native、16,690采用native、82采用terminal；16,771采用被实际区间消费，8条生成未采用及1条零时长采用保留。零时长为原Relative combined下一碰撞trial立即拒绝，15份trial不提交。95个恢复空窗小区间按原缓存、唯一adoption/source时刻重放。全部actual足gap>0；full五运动最小actual gap .005368398469781106m，未发生真实接触或完成接触后稳定保持。

39路径负样本49,918：原native正常阶段49,890（不可行49,488/五场景402），新增native恢复28，最小恢复path−.4670403015204514；为四full恢复首命令的推力增量门违反。terminal及其20ms缓存空窗路径负样本0，min path分别.0006667676666687328/.026898837966185894。未剪裁控制、修改原Relative/native参数或丢弃负样本；恢复达到上升checkpoint不等于恢复路径约束资格通过。后续须在独立新算法/协议中处理该实际失败。

`metrics_actual_stops.csv`48行分别保存actual停止处p/v/R/omega、foot gaps、normal/tangent、J/E/separation、39/42、极值/等待/状态变化/耗时；`metrics_methods.json`汇总。指标条件于最后实际adopted command，零消费采用另存；沿途terminal拒绝样本173,932是诊断，不能混成路径违反。actual_touchdown=false，着陆成功率、实际触地误差及false-safe率均不可测；预测终端和冲击代理不等于真实触地、冲击、反弹或settle。

## 独立验证与计时

Python独立数学参考不调用tested binary/native/solver。final检查全部源/原输入identity、cache/旧控制/实际命令、COM→B、native float/history/reset、173,995 RK4和15trial、39/42及所有指标、819个有效候选状态；accepted文件再关联真实PLAN/ADOPT/u0与原N/T/KKT。命令参考由native q_d与已采用rate独立传播，保留原creation origin，不能使用测量姿态；normalized映射、首/后续时间差/推力/角速率/姿态跳变按原门检查。请求受理与后续BODY反馈分开，恢复.002/.010/.020事件及部分超时零新命令分别验证。

| 独立检查 | 最大差 | 原门 |
|---|---:|---:|
| 全部源/杆臂 | 2.220e−16 / 8.882e−16 | 1e−12 |
| native float | 1.788e−7 | 5e−5 |
| actual RK4 | 1.421e−12 | 1e−10 |
| 39/42和指标 | 7.276e−12 | 1e−10 |
| 命令参考 | 1.110e−16 | 1e−10 |
| 819候选状态 | 全部通过 | 原1e−8动力学参考门 |

deferred/default/final独立checker分别exit0；final验证运行218.293s。早期独立checker的浮点微区间barrier舍入和未采用首次恢复命令的分支错误保留源/日志，修正解释后检查全部实际数据；未改误差门或物理输入。

| 计时边界 | 数量 | mean ms | P95 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|
| 完整controller/owner/native/深复制/小记录 | 16,780 | .302894 | .160871 | 325.830659 | 8 |
| window API | 274 | 15.200022 | 24.951878 | 322.776720 | 8 |
| solver API | 222 | 16.191524 | 22.177237 | 317.061840 | 8 |
| backend累积 | 222 | 15.584339 | 21.180040 | 314.164560 | 8 |

大型JSON导出304份捕获、合计14.270952907s/最大单任务1.166114167s，全部在任务后；导出不改plant/owner/generation。小事件/native CSV仍计入hot边界。该新计时协议不等同于上一轮含同步导出的完整周期，也不证明实际实时执行、一般delay或WCET；8miss及其完整输出都保留。

## 回归、复现和封存

空目录Release/compile_commands、原pins、两个test-only选项ON：configure/build exit0，capture1/1及遍历48组fixture1/1。两选项OFF独立构建和原48fixture/独立重放通过；fresh ON/defer OFF非法配置实际exit1拒绝。原unit首次zsh未引用glob的shell exit1单列，没有启动runner；更正调用通过。

相关25入口20PASS/3FAIL/2NotRun/exit8：原WAIT重入锁/reset-fresh/native double全部保持；原vertical/bridge独立直接运行exit0但不改NotRun。原固定ROLL、冻结HEAVE实际重放exit0、preflight6/6、NMPC22/22（六scene/消融/warm/cold/reset/history）通过。安全33纯C++包571/33/raw604、build/test/results退出0，symlink-install/compile_commands；原warning保留，排除launch/flight/包Python测试。新82实际执行不替代上述旧门，旧PASS也不撤销新FAIL。

保护101,813历史记录、全部范围外dirty、Git index/HEAD、PX4 pin和原common归档。最终source/compiled dependency/每新external文件及tar成员SHA、review.patch、完整命令与失败phase源码由RUN封存，原证据不覆盖/清理/搬移。

下一步：优先在原HEAVE N8及其实际N9 donor上解决数值/50ms阻塞，保留全部历史及本轮失败；在独立恢复方案中约束实际首命令/连续路径，不能放宽门或修改冻结基线来隐藏28样本。impact-only/tracking-only消融、一般窗口生成、校准/执行残差/上游完整任务及真实PX4/contact/rebound/settle仍欠；禁令不解除，最终GOAL未完成。
