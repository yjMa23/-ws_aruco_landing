# 相邻预留重表达离线构建

先读AGENTS、[理论/I/O/验收](../reference/CONTACT_ADJACENT_RESERVATION.md)、SYSTEM14.51及原共同权重证据索引。只ROS-free离线，不启动节点/SITL/在线接管/真实接触/采集/实机，不stage/commit/push。

入口test/contact_adjacent_reservation_offline；Release、新空构建目录，PACKAGE_ROOT为当前包，CONTACT_CANDIDATE_RESERVATION=ON，ACADOS_PREFIX固定原readiness依赖树，TERMINAL_LANDING_DIR与COMMON_CONSTRAINT_PREFLIGHT绑定原FULL或共同约束TRACKING实际库。FROZEN_ADJACENT_INPUTS指定本RUN从父档案实际恢复的对应模型输入。CMake调用fixture emitter核原SHA并生成原有FrozenVariantRequest结构，不重新筛选机会或改变来源/状态/previous。

1. before core不改，先编译新harness并执行OriginalPrefixThenTargetMustBound；必须保存四目标严格FAIL及原prefix实际请求/私有witness。两原raw0 frozen-primal负gap单测应严格拒绝。所有I/O输出新目录。
2. 只改理论指定共享seed组合；记录before源，after独立目录重建同harness。专用test-control宏只允许目标前保留旧seed以准确重建原donor，目标启用与普通构建相同新代码。逐SHA核所有request，逐字段核原prefix实质history；after四目标完整Bound/coverage/API，所有旧FAIL保留。
3. 独立重算frame差/固定入口mask/floor/lower、完整轨迹/原39/42/严格gap/密集coverage/4N；相关边界、原121/IMPACT实际完整确认、三组完整实际任务和恢复/包回归都另用无test-control宏的正常构建，不得由特殊测试开关推断生产路径通过。
4. 整矩阵沿上一轮相同模型/执行/三成本/方法/门/全部记录合同；源和冻结baseline必须实际逐字节核同。新增实际轨迹、错误、约束、失败分类与全部controller/window/solver/backend/attempt/末尾导出耗时保存。controller计时仍不含未接入的上游，不能称全链路/WCET。
5. 若采用父档案同一成员+新payload delta，先保存每个逻辑文件的path/bytes/SHA/base archive/member，新旧payload逐成员真实写出/fsync/重读后才可回收自身重复副本。所有FAIL/原档案/dirty/sole staged计划保护，metadata与最终index自身输出分开以免循环hash。

run.py保存实际argv/env/cwd、log及exit；有失败修正必须另标签，不覆盖原数据。默认/tmp所在根盘已满，整个shell及Python均设置TMPDIR=/run/user/1000（或有足够余量的指定RAM目录）和PYTHONDONTWRITEBYTECODE=1。计时期间不并行构建/压缩/其他实际实验，等待同一已确认活句柄而非重启。所有依赖沿原版本，无安装/升级；最终包隔离Release及33 C++目标/571 GTest/604汇总的实际scope明确记录。

## 本轮实际阶段与重放入口

`before_*`为原四FAIL，`after_*`为首次seed修正，`moved_*`与`impact_history_moved`为最终attempt移动源码；`ordinary_moved_tracking`为最终无test-control宏的121队列。`impact_capture_only`完整48任务在最后移动之前，不能外推最终三组144任务。IMPACT原history首次52.464244ms前缀FAIL在`impact_history`；后续是不同源码的实际测试，不覆盖该FAIL，也不将A/B单次差异称WCET或唯一根因。

实际完整命令在RUN各`*.command.json`、`*_build_plan.json`；同名`.log`/`.exit.json`绑定退出码、耗时及log SHA。专用模块仅需Eigen/GTest、上述固定acados/模型、NumPy/PyYAML，不需ROS节点。普通包另需ROS2 Humble、已有ws_sensor_combined/px4_msgs，以及pinned OSQP1.0.0/OsqpEigen0.11.2；实际colcon命令和隔离路径在`package_*_actual.command.json`，范围为`--ctest-args -R '_test$' -j1`。

先按索引恢复缺失输入/库，再从仓库根在新的空build路径复现FULL专用模块，例如（路径来自索引，不安装或重新生成替代库）：

```bash
export TMPDIR=/run/user/1000 PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
project_root="$PWD"
frozen_root=/run/user/1000/contact_adjacent_reservation_20261015/frozen
recheck_build=/run/user/1000/contact_adjacent_full_recheck
cmake -S src/aruco_precision_landing_cpp/test/contact_adjacent_reservation_offline \
  -B "$recheck_build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPACKAGE_ROOT="$project_root/src/aruco_precision_landing_cpp" \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DACADOS_PREFIX="$project_root/build/terminal_nmpc_readiness_20260918/deps/acados" \
  -DTERMINAL_LANDING_DIR=/var/tmp/terminal_impact_ablation_qualified_20261012/FULL/generated \
  -DCOMMON_CONSTRAINT_PREFLIGHT="$project_root/build/contact_terminal_constraint_consistency_20261015/bound_full_preflight.json" \
  -DFROZEN_ADJACENT_INPUTS="$frozen_root/full" \
  -DADJACENT_INPUT_MANIFEST="$project_root/build/contact_adjacent_reservation_20261015/full_restored_inputs.json"
cmake --build "$recheck_build" --target contact_adjacent_reservation_test -j2
ctest --test-dir "$recheck_build" -R '^contact_adjacent_reservation_test$' --output-on-failure
python3 -B src/aruco_precision_landing_cpp/test/contact_adjacent_reservation_offline/test_adjacent_reservation_reference.py \
  --frozen "$frozen_root/full" --build "$recheck_build" \
  --manifest build/contact_adjacent_reservation_20261015/full_restored_inputs.json \
  --output "$recheck_build/independent.json"
```

TRACKING换成索引的共同约束TRACKING库、preflight、frozen/manifest。IMPACT原history仅有一个原前缀/目标组，没有本组负gap fixture；按`impact_history_moved_build_plan.json`配置并仅在cases目录执行`contact_adjacent_reservation_test --gtest_filter='*OriginalPrefixThenTargetMustBound*'`，如实际命令所示。两份原负gap严格拒绝在FULL/TRACKING组中独立验收，不人为制造IMPACT负例。

普通121入口仍为`test/contact_common_objective_offline`，配置/构建/实际CTest/独立命令见`ordinary_moved_tracking_*`；核compile_commands中没有`CONTACT_ADJACENT_RESERVATION_TEST_CONTROL`。最终完整三成本和恢复回归也必须无该宏。

## 恢复和当前缓存边界

先核新索引及每个receipt实际SHA。`cohort_runtime.tar.xz`含原四目标before/after、frozen FULL/TRACKING与首次普通队列；`final_cohort_runtime.tar.xz`含最终专用三个构建；`impact_history_fail_runtime.tar.xz`含新52.46ms FAIL与原IMPACT输入；普通最终队列及包/metadata各自封存。按manifest仅恢复需要的成员到新临时目录，写出/fsync后重读SHA，不能直接解包覆盖dirty工作树或已有输出。原输入可从cohort的`frozen/{arm}/`成员恢复到上述输入路径；当前源码/库的精确快照从metadata及父共同矩阵metadata恢复，固定生成器/库身份不变。

中间完整IMPACT的logical manifest对每个文件标明base/delta、bytes、SHA；base是父`contact_common_weight_matrix_20261015/impact_capture_only_runtime.tar.xz`，delta是本RUN `impact_capture_only_delta.tar.xz`。`seal_matrix_delta.py`的实际恢复凭证覆盖全部7022逻辑成员，必须保有这两个档案及manifest。`matrix_trace_copy_reclaim_*`、`success_copy_reclaim_*`列出已核验自身副本；baseline新路径的只读来源别名见`frozen_baseline_alias_verified.json`，原51份文件未改。RAM并非完整数据，不能因活文件缺失重新搜索或换输入。

后续三组完整任务与恢复应先按父manifest估算峰值存储。原恢复完整dataset约1.10GB，不能在余量不足时直接重复整组；若按既有独立GTest定义逐项执行，应保持输入/实际历史/执行模型/门/完整controller周期，分别保存源码、argv和完整数据，逐字节核共同输入后再合并统计。不得靠删FAIL、清原baseline、遗漏任务或并行压缩干扰计时来腾空间。
