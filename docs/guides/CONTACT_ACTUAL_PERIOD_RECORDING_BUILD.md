# 实际完整周期记录构建与验证

RUN=build/contact_actual_period_recording_20261016。先读同名理论、SYSTEM14.64和父索引，核当前实际源码/HEAD/sole staged及144档案。源码保持原common主文件与production core不改；任何新普通C++记录器仅限ROS-free offline harness，先理论/构建明确I/O、资源和失败合同再实现。

环境沿用父GCC11/C++17/Eigen/GTest/OSQP1.0.0/OsqpEigen0.11.2/acados固定依赖和原配置argv；OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1、TMPDIR=/run/user/1000、PYTHONDONTWRITEBYTECODE=1。无根权限/内核参数更改/后台CPU负载或新线程减小计时。原whole_s边界与API50ms代码保持。

第一步冻结原7字段各源SHA、旧ELF c224c27429eb1ce229992d95fe050c2776ab9580664ba96da1fc5ed850eabccd、旧三周期CSV/API和对应所有actual/contact子步/ADOPT源/previous。一次strace -f -ttt -T -yy -s 0 -e trace=write,writev,fsync,fdatasync,openat,close -- python3原run_actual.py --binary 原旧ELF --output 本RUN/before_instrumented --filter ActualContactContinuation.StaticFullActualCommandsDrivePhysicalContact，所有输出独占创建。原主GTest旧Tc仍exit1，instrumented时限不做资格。保留原strace与全部数据/日志/退出码，区分ptrace开销及真正syscall成本，不把当前未重现超时当根因修复。

回收自身重复恢复缓存前保存完整恢复映射并fsync，逐payload与canonical及archive核SHA，保留原receipt；单个cache做实际全量重建/逐成员复核再回收一次，证明helper可用。原case/FAIL/所有archive和dirty/staged不改。大数据不在Git中，完整重放须先恢复所需cache。

后续新CMake/生成器必须继承原固定configure选项与source600/profile；两个新空目录实际编译和固定完整控制任务，不启用test-control宏或改原队列/搜索。修复方案确定后追加完整命令/依赖/容量/错误测试/验证准则。new raw与父manifest按base+delta完整seal、全部成员实际fsync/重读后再full-restore作独立数学；压缩/构建/大独立重放不能和最终controller计时并行。所有setup/close/export以及整个进程耗时分开保存。

必须验证原legacy三失败周期的状态/u/old/source/actual previous和全部真实donor历史相同，完成全部312周期，不以首请求或恢复退出代替。最新normal策略和原数学/旧三策略metadata/clock/能量条件证书相关回归保持。根3包复用父已隔离前缀另开日志colcon build/test/test-result，不能冒称新空目录package构建。交付前同步事实源/待办/文档与证据索引，不stage/commit/push。

实际一次诊断选定同步precision17数组记录方案：新增test/contact_actual_period_recording_offline/precision_array_writer.hpp（C++17标准库charconv，固定4096栈块）与thread_cost.hpp（Linux clock_gettime/getrusage，无新库），修改shared Trace array与PeriodTiming，actual emitter只补数组emit委托和CSV追加列。原common CPP SHA/production/所有求解与物理源码保持。CMake继承normal_slew父模块并指定父同一frozen_inputs，两个空目录构建formatter普通GTest与原actual/normal/math/clock targets；原旧harness输入字符串/原输出字节必须保持。

格式测试在任何新完整controller前执行：三原失败周期所有float语料、IEEE极值/denorm/负零、100000 deterministic finite位模式、float提升、空/跨4096数组、整数回退、locale/format/rounding/tie/unitbuf回退、失败stream传播；Linux线程CPU/上下文资源采样检查。benchmark只用于测记录函数成本，不能冒充完整周期。两个原任务legacy与normal各从5m完整运行、各空目录复现（事前固定4次），计时不与构建/压缩/大独立重放并行。完整记录trace/thread CPU/new columns均保存，所有原5列/时限判定语义不变。若系统长尾仍现，保留而不继续重跑挑最好值。

CSV新增最后through_cost_record_s，原whole_s列/采样点不改；全周期验收同时核原whole_s及覆盖新增采样/成本记录的第二墙钟均不超50ms。其自身最后标量/换行在采样之后，明确保存记录边界。CMake execute_process生成头/入口需要显式重配置主目录，再构建；第二空目录直接按当前源配置。旧中间源/ELF保留，该中间快照时尚未运行首次完整资格；最终固定四任务及恢复独立重放结果见同名VALIDATION，不能用中间构建/formatter微测试充当任务结果。

独立成本读者只读取完整恢复后的11列CSV及CONTROL_PERIOD事件，不调用控制器或C++记录helper；核312有序周期、原时刻/布尔、两个墙钟覆盖关系、有限CPU与非负整数资源计数。输出all/pre-continuation/continuation/postcontact的API、原whole、新through-cost、CPU与带符号wall−CPU的全部统计，资源计数原样保留。原数学读者另独立运行，二者结果分开。成本读者的缺行/缺列/NaN/负或非整数计数/覆盖顺序/API超过整周期等损坏反例必须拒绝；不把缺数据读作零。

已执行命令以RUN/*.command.json及build_configure_argv.json、reproduce_configure_argv.json为精确记录；每步退出码/日志SHA均保存。工具链由capture_toolchain.py实测，CMake/GCC/GTest/Python沿用冻结profile，未新增依赖。普通offline CMake不依赖新ROS消息或运行中的仿真器。

```bash
# 在项目根运行；下列是已执行记录，复现应另建空RUN，禁止覆盖本次证据。
export TMPDIR=/run/user/1000 PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 "$RUN/configure.py" build
cmake --build "$RUN/build" --target contact_precision_array_test contact_actual_contact_test contact_normal_slew_mpc_test contact_actual_evaluator_regression contact_event_dwell_test -j2
python3 "$RUN/configure.py" reproduce
cmake --build "$RUN/reproduce" --target contact_precision_array_test contact_actual_contact_test contact_normal_slew_mpc_test contact_actual_evaluator_regression contact_event_dwell_test -j2
# 两构建的格式测试在完整任务前运行，完整任务仅执行预登记四次。
python3 "$RUN/run_fixed_four.py"
python3 "$RUN/verify_fixed_four_identity.py"
python3 "$RUN/seal_restore_replay.py"
python3 "$RUN/related_regression.py"
```

实际已完成的格式测试入口/过滤器见formatter_primary_tests.command.json和formatter_reproduced_tests.command.json，固定四任务full_*.command.json与raw actual.result.json保留主exit1，不把总控脚本期望捕获exit1记作物理成功。seal_restore_replay先5次完整封存逐成员实际写出，再4次同时全恢复并运行原数学读者与独立成本读者。相关原数学/clock落点为各build/policy/policy/actual/；正常控制与formatter在各runtime/。精确能量证书复用父原输入/ELF单独回归，不把新logger称能量算法修改。存储至少预留2GB（完整四raw+四restore+档案/构建，另留系统余量）；此前6旧cache回收依恢复plan重建，不删除canonical/原档案/FAIL。

包检查仍按AGENTS source两个setup后，复用父隔离prefix执行colcon build/test/test-result，新命令/环境见package_commands_offline_assets.json和package_environment_offline_assets.json。原始进程、deferred export及周期外未分配余量分列；当前未单独测setup/finish、未包含像素/估计上游，不能给这些部分虚报时限资格。最终验证见同名VALIDATION和EVIDENCE_INDEX；后续若扩展覆盖必须另预登记输入与验收，保留本次四固定结果及全部旧FAIL。
