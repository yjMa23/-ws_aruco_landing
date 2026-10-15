# 竖直终端必要可达性的离线复现

先读[精确合同](../reference/CONTACT_VERTICAL_CAPTURE_REACHABILITY.md)。复用原C++17/GCC11/Eigen/GTest、acados v0.4.0及TR/FULL qualified库、Python标准Decimal/Fraction/NumPy/PyYAML；不引入依赖或更改生成模型。

范围：`contact_terminal_candidate.hpp/.cpp`新增独立的竖直结果与静态必要检查，并在原Candidate完整prepare后、solver前调用；旧3D screen字段、默认求解器与所有门保持。新test-only入口复用原request snapshot reader与window fixture，从 `build/contact_objective_common_execution_20261014/remaining_failures_tracking_only` 逐SHA只读六份实际请求，禁止从失败末态造输入。newbuild/newoutput不可覆盖原数据。

先行旧API复现与独立标量prototype记录原六source/x0/previous/33phys/T/N/variant、原3D sphere未排除结果及原失败SHA。新边界/可行/单调/非法测试实际编译运行，独立Decimal从封存输入重建几何及贪心，穷举N1/N2标量LP顶点反查最大值。SOURCE当前目标/参数不变，shared helper所有调用者检查，新的continuous证明不作real probability。

配置从当前 `contact_objective_common_execution_20261014/configure_plan.json` 或原Candidate配置继承完整PACKAGE_ROOT/TERMINAL_LANDING_DIR/ACADOS_PREFIX/PX4/OSQP等，新的全量argv保存专属RUN。actual Candidate同六源若必要排除必须无backend诊断/命令；未排除者继续原backend并保留FAIL。正例必须复用原真实candidate/原物理与时间，不能缩球/改初态让测试绿。

相关原Candidate/3D reference/guard/Coverage/rollout/window/solver、同共同actual及独立重放、安全33目标colcon均需按当前精确源码重跑；包构建前确认没有publisher/system/fork/launch/flight。原输入、冻结baseline、dirty/index、所有FAIL保护。每个命令/env/exit/log/源码/依赖/运行库/完整轨迹与失败/完整计时SHA封存并实际恢复核验。SITL/在线/真实动态接触/正式采集/实机禁止，GOAL ACTIVE。

## 当前可复现入口

专属RUN为 `build/contact_vertical_capture_reachability_20261014`；由于原分区空间不足，其实际目录位于 `/var/tmp/contact_vertical_capture_reachability_run_20261014`。所有脚本从项目根目录运行，不能根据该符号链接的父目录推断项目根。`run.py`逐次保存完整argv、环境、退出码、日志SHA；日志采用新文件，拒绝覆盖。

`after_configure_command.json`为精确新模块配置，`common_configure_plan.json`为三臂配置，`terminal22_configure_command.json`为新低层回归配置。复现时复制这些argv，替换输出 `-B` 及各science工作目录为新的空目录。原六份输入已逐SHA复制到RUN的 `frozen_prior/`，可将 `ORIGINAL_OBJECTIVE_RUN` 指向此目录；其中的旧result只是失败参考，不能供求解初值。模块编译目标是 `contact_vertical_reachability_test`，在新的空输出目录直接执行该binary，再运行：

```bash
python3 src/aruco_precision_landing_cpp/test/contact_vertical_reachability_offline/test_vertical_reference.py \
  --prior "$FROZEN_PRIOR" --actual "$NEW_ACTUAL" --output "$NEW_REFERENCE_JSON"
```

三臂复用原各54份生成模型及实际三种目标库，固定原20端点、冷gap预留OFF、.05s控制/.005s独立执行、30s任务预算与全部外层门。每臂在相同tmpfs输出条件下实际运行 `contact_common_mission_test`，计时期间无本轮压缩或编译并行；随后单独运行period回归与 `test_common_mission_reference.py`。精确步骤见各 `*_actual/period/independent.resolved.json`。实际运行库、对象与依赖记录为各 `*_compiled_runtime.json`；三个54文件的模型身份核验见 `model_identity.json`。

低层回归先用原固定ROLL、冻结HEAVE和validated-prefix快照重新产生本轮replay/preflight，再显式设置原acados `LD_LIBRARY_PATH`、`ACADOS_SOURCE_DIR`，运行全部22项CTest。安全包采用 `package_required_tasks.py audit/build/test/results`，仅实际执行经审计的33个纯C++目标；不运行Python集成/launch/飞行入口。低层与安全包的数据不替代三臂实际执行。

`combine.py`输出144任务指标和全部完整周期样本；`timing_boundaries.py`从实际标准档案重新读取window/solver/backend样本，并核对每臂原统计。`arm_archive.py`、`seal_raw_module.py`、`seal_package_evidence.py`先保存manifest与不可覆盖的持久档案，再逐文件实际写入/fsync/读SHA；受空间限制使用逐文件恢复，不能宣称全量同时展开。只在档案与恢复核验均通过后回收本轮相同字节的case副本。最终文档、精确源码、失败日志和命令另作metadata封存；验收详情见[报告](../results/CONTACT_VERTICAL_CAPTURE_REACHABILITY_VALIDATION.md)。
