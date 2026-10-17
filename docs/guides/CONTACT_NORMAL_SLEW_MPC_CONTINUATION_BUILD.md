# 法向slew/接触速度预测续控构建

RUN=build/contact_normal_slew_mpc_20261016，先读同名理论及父索引21f35b3200ec0cd4d9684e7aba42adef53f61818424d75851b49ff1038bb9e91；原134档案/所有FAIL保护。无新依赖：复用父GCC11/C++17/Eigen3、OSQP1.0.0/OsqpEigen0.11.2、固定acados和Python3.10/NumPy；独立KKT使用stdlib Decimal，不依赖CPP/OSQP重新求解。

新增test/contact_normal_slew_mpc_offline的普通C++请求类、QP/预测检查、只读生成器、GTest和独立Python数学验证。复用contact_physical_contact_offline的CMake/生成器；原生产、common、旧生成器/控制函数不改。Trace只增加默认false的normal-slew policy证据标记，和原geometric标记同时true则拒绝；三个旧输入字节逐项测试。独立实际读者新增明确NORMAL_SLEW_MPC分支，保持旧物理/常量公式；normal_slew_reference只独立检查新QP/尾部/预测，不给控制器返回结果。

实现前将父完整FAIL第一POSITION确认反馈、原初态及三种旧contact_input、模型和索引SHA复制至RUN/frozen_inputs.json和before.json，保留原actual previous/源序列。emit生成原common派生的新入口、初始化请求对象、每次update的完整NORMAL_SLEW_REQUEST证据以及原POSTCAPTURE_FEEDBACK_CONTROL；真实采用仍原governor/owner。理论常量/求解配置先在before中冻结，不改原YAML/ROS参数。

沿用父冻结configure所有-D参数（SDK前缀/模型/profile等），仅新-S/-B/runtime及冻结输入路径；两新空目录分别构建contact_normal_slew_mpc_test、旧actual/physical和原math/clock。OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1、TMPDIR=/run/user/1000、PYTHONDONTWRITEBYTECODE=1。先原冻结输入和边界单测，再用父run_actual.py原5m完整任务/空目录复现；controller计时不与构建/压缩/大重放并行。原finish旧Tc门保持，物理合同独立后评价。

保存未截断QP、所有实际控制/状态、13D独立物理与原门有符号余量。用父完整成员seal/restore配方（本轮新xz preset6、4MiB真实fsync/重读）封存新两全case，再以恢复数据作独立QP/控制/物理重放；完整mean/P95/P99/max、含plant/记录及失败全保留。原默认211ms记录FAIL仍未修复，不重跑挑最好值。

两个空目录模块构建覆盖新代码；原package源码/依赖未变时按文档复用父已隔离的3包build/install前缀、另开本轮log目录运行colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON及test/test-result，记录前缀与源码身份，称包回归而不称新空目录包构建。新模块不属于根package test，必须另跑。相关旧控制/数学/时间/窗口/原clock字节回归与独立后回归保持。SYSTEM/NEXT/README/OPERATIONS/HANDOFF与VALIDATION/EVIDENCE_INDEX同轮同步，无stage/commit/push。

固定中点首轮三项单测FAIL/status3后，先封存RUN/failed_midpoint_source_manifest.json及源码/二进制，再读CONTACT_NORMAL_REACHABLE_SLEW_WINDOW补充理论。新reachable_window_preregistration.json冻结N=3..18的解析KKT充分witness构造/选择规则和所有旧约束；没有改原输入/门或反复运行controller找时刻。新policy名NORMAL_REACHABLE_SLEW_MPC，Trace中记录target_rule而不伪造固定.45；原中点单测留独立Farkas否定证据。初次zero-rate在旧rate-slew内可达亦须验证。完整17位证据输出，原6位单测失败日志保留。两空目录按新构造实际编译/单测/全任务/恢复重放，原固定中点失败不覆盖。

新完整任务又产生原first-contact区间未解析FAIL后，先读CONTACT_STATIC_MONOTONE_CONTACT_INTERVAL。边界fixture位于新测试目录frozen_contact_boundary_failure.json，来自原实际失败最后一步而非重造初态；旧评价器存RUN/before_event_fix及SHA。仅在原locate深度20的未解析叶加STATIC/零rate/q位同一/非负且增长vz/严格正ga、gb的单调排除；原RHS/比较预算/20层/符号根/物理不变。emit按该fixture生成C++header作同一步/下一步连续根测试。重新配置两目录（execute_process生成头需要显式CMake配置），全任务写新输出，原RUN/actual FAIL保持；原27 fixture按父完整输入重跑/恢复/独立重放，不用新八fixture替代。

前缀实现审查FAIL另存prefix_discrepancy_before.json/before_prefix_fix；保留actual_after_event_fix的采样驻留数据，不当预登记算法验收。修复raw零请求后另开actual_after_prefix_fix，完整独立/相关测试按新二进制，不覆盖旧case。

实际可重复命令和产物：

```bash
R=build/contact_normal_slew_mpc_20261016
export TMPDIR=/run/user/1000 PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 "$R/configure.py" build
cmake --build "$R/build" --target contact_normal_slew_mpc_test contact_actual_evaluator_regression contact_event_dwell_test -j2
python3 "$R/configure.py" reproduce
cmake --build "$R/reproduce" --target contact_normal_slew_mpc_test contact_actual_evaluator_regression contact_event_dwell_test -j2
```

configure.py从原已封存冻结命令读取所有-D参数，完整展开argv分别保留于build_configure_argv.json/reproduce_configure_argv.json。不要在已有目录覆盖原执行；run.py使用独占创建命令/日志/退出码。run_actual.py --binary/--output/--filter用于独占新输出，主任务filter为NormalSlewMpcContinuation.StaticFullActualCommandsWithImpactSpeed；旧Tc finish故主任务仍exit1，不能忽略或把新采样驻留称原捕获门通过。最终正确前缀两轨迹为actual_after_prefix_fix/reproduced_actual；actual和actual_after_event_fix保留中间边界/前缀FAIL，不覆盖。

独立数学脚本test_normal_slew_reference.py显式接收--frozen RUN/frozen_inputs.json --unit-case RUN/prefix_fixed_unit --output 新JSON；检查原ACK矩阵/16候选80位KKT、精确有理数原固定中点Farkas及matrix/prefix/cache/late-first四拒绝，共6项。regress_current.py实际运行两空目录各17控制/边界+3原数学+10时钟及旧8+新6 Python；post参数独立重放后执行同一30+14相关回归。没有重构原物理公式/阈值。独立读者的auditor名称与原physics normal向量分开；原作用域和预测末端命令计数FAIL及修复前源码保留。

原九fixture×h/h2/h4使用prepare_fixture_run.py从原20261012完整archive提取9个输入，仅增加选择一fixture的生成入口，复用本轮已编译evaluator/plant。run_original_fixtures.py全部9实际调用/27轨迹，84原文件逐SHA/summary对象核验；另补本轮3数学测试产生且同原SHA的golden.json和原inputs_manifest.json作完整112文件数学输入。必须先完整seal/restore后执行test_postcapture_reference.py --cases 恢复目录/cases --output 新JSON。早期遗漏这两个元数据的FAIL保留。当前完整恢复位于restored_fixtures_complete/cases；不能使用缺golden的旧restored_fixtures作成功验收。

完整实际case先seal_case.py case prefix prior_manifest，再用父restore_case.py manifest 新恢复目录，必须全部727成员同时落盘/fsync/重读；以该恢复目录运行test_actual_contact_reference.py。新两全量和旧geometric全量各15550步独立重放，original正常范式/力/RK4不改；原旧参数/三策略输入字节单测及原27物理保持。所有中间FAIL按同一base+delta封存逐完整成员实际有界恢复，父档案不可只保留delta。
