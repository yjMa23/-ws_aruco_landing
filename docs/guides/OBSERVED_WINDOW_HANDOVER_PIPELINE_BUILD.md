# 窗口交接流水线模块构建与有限反例

先读[理论合同](../reference/OBSERVED_WINDOW_HANDOVER_PIPELINE.md)。此入口只使用原
KnownSynthetic 测试渠道；不启动 Sensor/Source/reader、真实任务或完整评价器。
无新增依赖，沿用既有 GCC/C++17、Eigen、GTest、nlohmann JSON、acados/HPIPM/
BLASFEO 与 OSQP/OsqpEigen 固定版本及原生成的 FULL NMPC。

## 输入、原构建闭包和产物

在仓库根使用以下路径。`NEW` 是已封上一轮模块证据；新产物只写 `RUN`，
不覆写它的75个旧成员或任意原构建/失败数据。

```bash
NEW=build/contact_observed_static_20261028/endpoint_recovery_20261107/source_position_refinement_20261109/synthetic_window_z64_retry
RUN="$NEW/early_handover_pipeline"
PYTHONDONTWRITEBYTECODE=1 python3 "$RUN/build.py"
PYTHONDONTWRITEBYTECODE=1 python3 "$RUN/run.py"
PYTHONDONTWRITEBYTECODE=1 python3 "$RUN/build_safe_abort.py"
PYTHONDONTWRITEBYTECODE=1 python3 "$RUN/run_safe_abort.py"
```

`build.py` 从原实际 ON probe 的 `compile_command.json/link_command.json` 克隆完整
argv、cwd、includes和flags，只替换本次 driver object/output；Reservation ON 必须已启用。
复用既有 `on_build` 的未改 Window/OwnerSM/terminal math、原 snapshot和continuous
plant object及同一 NMPC 动态库。原100次迭代、NMPC四项NLP 1e-8、Source HPIPM四项1e-9及原全局认证1e-9门、约束和物理参数不修改。
每个命令/环境/exit/log及源、object、ELF、链接组件 SHA 落盘；构建不调用 solver。

`run.py` 只读取 `NEW/window_pair_input.json.gz` 中已严核的两份数学 packet，
以及原 actual401 fixture和完整rebase独审。验证输入SHA/实际状态、previous及33物理值，
不导入或执行 Source/reader。原值/原所有证书保持；仅负例明确标记的 Source资格或
consumer机会输入被故障注入，不能把其结果当原场景运行。

实际名义模型时序固定为 `1028.0` 首 Bound 后请求、`1028.001` 本地受理、
`1028.05` 新反馈/预测/第二求解及可能采用，固定 `T=1028.55`，原物理尾段
`T+1<=1030`。上一帧完整50ms只保持实际 previous，并显式记录
`UNQUALIFIED_HANDOVER_HOLD`；不使用首 Bound.u0，也不声称该路径有旧 Proposed证明。

每个case输出独立目录，保存全部真实求解attempt、每次原 Window状态/owner事件、
私有accepted request/result（仅原接口真实授予后）、命令采用缓存、实际10D推进与
解析ZOH对照。输出已存在立即拒绝，不能重复覆盖失败。

## 有限检验及解释

运行器只执行以下有界case：名义流水线，first H0，first坏Source，second H0，
second坏Source，ACCEPTED但缺rates反馈，以及second consumer机会缺失的API边界。
正例要求原两次Bound和真实采用后推进；全部负例不得采用新terminal命令。
对能由原API进入RECOVER的分支，记录原独立POSITION受理/反馈及显式ack；
soft失确认直接选择现有public abort，明确 `SAFE_ABORT_NOT_RECOVERY` 并停止，
不声称恢复或延续旧缓存。原初版BLOCKED标记/显式abort的实际阴性证据不覆盖。
`build_safe_abort.py/run_safe_abort.py` 仅换测试输出标记，控制流程与原abort逐字相同；
只重跑这一阴性case，汇总其与另外6个未改实际case。新稿恢复桥未编译/未运行，
记录为废弃草稿，不新增共享API或第二恢复计时器。
缺反馈的超时检验是停止物理后的软件watchdog反例，不能假称期间有安全连续推进。

独立复核应重新读取原请求/全部真实attempt、逐位绑定采用控制=当前private witness.u0，
对每段原 `.005s` RK4状态与独立解析ZOH比较，核原模式反馈严格post-request且仅在
下一20Hz tick到达，核真实 Source/物理门未被修改，并保留全部FAIL。
此报告仅有模块正例/有限故障边界；Source前缀、observed接线、13D/contact、完整功能
及50ms严格时序均仍待后续实际验证。不得据其准入完整运行。

## observed 原值反馈日志的有限构建

只改 `emit_observed_harness.py` 的日志和对应生成器测试；Source.a、Source头、独立Source reader、控制设置及共享Window/OwnerSM不变。先保存旧生成器/文档和失败测试，再新增原值日志。运行原 `test_entry_information_harness.py`、`test_harness.py`，从同生成器抽取实际refresh日志段编译纯OwnerSM有限probe，核一次原API/原时钟与所有字段、无position伪rates事件；最后仅重编最终生成harness目标。完整argv、cwd、环境、日志、退出码与源/产物SHA写入 `entry_information_integration_20261109/feedback_logging`。这些检查不调用Source/NMPC，不执行新闭环，也不替代独立全任务因果审计。
