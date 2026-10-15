# 六原失败请求的 nominal 全步离线验证

2026-10-12，**SIX_ORIGINAL_NOMINAL_REQUESTS_FULL_STEP_VERIFIED**。当前模块通过；完整离线阶段 GOAL 仍 active。理论见 [原请求显式全步策略](../reference/CONTACT_NOMINAL_FULL_STEP.md)，空目录构建见 [构建说明](../guides/CONTACT_NOMINAL_FULL_STEP_BUILD.md)。

新 `use_fixed_step_nominal=false` 保持原 MERIT；显式 true 只使本次 nominal SQP alpha=1。cold/实际 validated-history 初值、原 Hessian/模型/codegen/库、100 次上限、raw/KKT/动态/四元数/path39/terminal42/收紧/coverage 门保持。失败清 history，不接受外部候选；lower-bound refinement 仍只凭完整 same-request validated primal 许可全步。

固定当前六原失败目标及每组273起的原前序请求，共31份；只目标开新策略，前序仍原策略重建实际 history。两组62份 request 与封存 JSON **逐字节一致**。原 A-PRED HEAVE raw2/100次及全部原完整周期 deadline FAIL 保存，不以本次结果重分类。

| 原目标 | 同输入原 MERIT candidate API ms | 新全步 candidate API ms | 新 nominal SQP 步数 | 新实际结果 |
|---|---:|---:|---:|---|
| A-UNC STATIC tick276/N17 | 58.206 | 12.555 | 2 | raw0、Bound |
| A-UNC TRANSLATION tick278/N15 | 58.995 | 10.087 | 2 | raw0、Bound |
| A-UNC ROLLPITCH tick277/N16 | 48.975 | 11.775 | 2 | raw0、Bound |
| A-UNC COMBINED tick276/N17 | 102.707 | 13.171 | 2 | raw0、Bound |
| A-PRED HEAVE tick274/N19 | 329.832 | 16.240 | 4 | raw0、原 CoverageRejected |
| A-ATT TRANSLATION tick282/N11 | 76.786 | 6.319 | 4 | raw0、原 CoverageRejected |

A-UNC 四目标各再经过2次 SQP refinement，所有 robust coverage 为正。A-PRED/A-ATT 的 solver 成功仍不能通过原外层完整窗口门，没有 witness 或新命令；不能据此宣称消融物理收益。表中是完整 candidate API，原 ROLLPITCH 的 controller/owner/native/深复制/小记录完整超时仍为历史 FAIL。本模块没有验证完整 controller 的50ms门或 WCET。

development 与独立空目录 Release 各2 GTest/2 CTest exit0。最终独立 Python 不调用 solver/native，重算1055候选状态、1300连续 coverage cells；动态最大5.111100258303747e−11≤原1e−8，coverage 公式最大1.4051426187104689e−14，通过原门。逐值验证实际 submitted OCP 参数：A-PRED为原首节点 ZOH，A-ATT solver仅依原变体跳过37/38，外层仍保留完整门；同时验证原39/42、非负收紧下界、控制记忆、KKT≤1e−7、全步 statistics alpha1、实际原 raw2及默认恢复。四足/等效接触状态、球传播和 Decimal curvature/原数值门复用旧独立参考。

补充独立检查确认所有实际 witness 的 z/u 与最后真实迭代逐值完全相同，exit0；首轮检查误要求N20候选显式active_steps键，既有JSON对N20省略该键，产生KeyError/exit1。已按冻结schema默认20修正检查，首轮失败日志和退出码保留；solver/输入/物理结果未改变。

新策略调用→非法四元数拒绝→默认 fresh/reset实际求解通过；默认 MERIT statistics 与原首请求逐值相同，失败初值和全步选项不泄漏。原 validated-refinement 空目录回归4 GTest/2 CTest exit0；原 N8 MERIT raw2和显式同请求 FIXED Bound保持，独立380状态复核通过。其余共同任务/solver22/window/包回归由主任务统一，不把重复回归当新独立样本。

证据根 `build/contact_nominal_step_20261012`：全部configure/build/CTest完整 argv、环境、退出码、日志 SHA、源快照、依赖 SHA、独立 JSON、实际结果和XML。raw development/Release/原 refinement 回归目录及归档索引见 archive_manifest.json；原失败输入只读引用，没有覆写、删除、stage/commit/push。新源码不触及冻结基线、native恢复、主runner、节点或YAML。

主任务需在新独立 RUN 开启默认 OFF 的 CONTACT_COMMON_FIXED_STEP_NOMINAL，在共同48输入/执行模型下完成完整时限、实际采用、所有轨迹/约束/失败与独立重放。新策略的全域收敛和新任务失败尚不能由六原请求推断。真实H0/联合EMPTY、SITL/在线接管/动态接触/正式采集/实机禁令保持；无触地、无着陆成功或真实安全概率结论。
