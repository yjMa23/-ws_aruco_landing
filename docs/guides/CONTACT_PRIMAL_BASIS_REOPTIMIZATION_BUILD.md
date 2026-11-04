# 原始基重优化构建与实际验证

仅改共享reoptimized_support的显式新入口/私有循环分支、query_slot调用点和对应测试；所有调用者见Session.support/support_precise/新入口，不新增库或参数。沿查询槽既有C++17、Eigen/GTest与固定HPIPM/BLASFEO，-O2/-fno-fast-math/-ffp-contract=off，PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1；TMPDIR置新RUN/tmp，LD_LIBRARY_PATH置原固定PREFIX/lib。

在新RUN保存旧源码、12边形原输入和新增测试，先cmake -S test/contact_query_slot_offline -B RUN/native -DHPIPM_PREFIX=PREFIX -DCMAKE_BUILD_TYPE=Release，再cmake --build RUN/native -j2、ctest --test-dir RUN/native --output-on-failure。先记录旧失败，再修改共享循环；当前原始/对偶分支共用100预算和原外向证书。恢复旧source快照可核复现，禁止覆盖前轮raw/FAIL/源码。

补边界/100步/同向/不同slot及退化测试后，同原fixtures.txt.xz/fixtures.json.xz/reference_values.json.xz运行run_fixed.py与verify_fixed.py；全部16080证书与1680原1μm门必须通过，默认Session导出需与原16120条非时间字节同一。新增路径初基、pivots、status、完整后端与实际耗时都保留。冷源码重建/同输入/全独立数学通过后才交付有限算子。

完整source测试用新RUN及同原3005观测，先耦合C++，冻结实际源/ELF/输入，再run_stream、独立verify_stream；数学后仅原development GT。记录初始化及非初始化mean/P95/P99/max/50ms miss，包含原parse/append/predict/continuous/JSONflush，排除项沿原明确列出。若原始日志输出使用已有外部存储约定，必须保存logical/physical/SHA与恢复入口，不能因空间删除失败或把异步写入/未计入上游隐藏为周期通过。原30s/5mm/Tc/39/42/50ms及GT边界不变。

## 2026-10-30 冗余同法向反例回归

实现限定为共享 `reoptimized_support.cpp` 的原始比率候选选择及其 GTest；按理论中的逐位同 A、当前 b 不更强条件排除严格冗余的基候选，不改 Session 接口或其它求解器。实际第131帧入口和逐步诊断保留在当前 observed STATIC 运行根的 `source_numerical_recovery_20261030/kernel`；8条7维真实行可独立复现该错误，不借用最终最优基。先将新增 GTest 链接原库，保存 `NUMERICAL` 与意外后端调用的 RED，再改共享实现。所有新输出和 TMPDIR 位于同一 `/home` 文件系统，原失败和旧库不覆盖。共享最窄版已在本次新授权中执行上述红绿顺序，产物置于同根的 `renewal_20261030_134951`。

在已配置的查询槽构建树执行 `cmake --build <新隔离构建目录> --target reoptimized_support_test query_slot_test cached_basis_test native_support_test -j2`，然后 `ctest --test-dir <新隔离构建目录> --output-on-failure`。构建前提、编译标志和固定 HPIPM_PREFIX 沿上文。须保存构建/测试命令、源码、ELF与依赖库身份。单例再从实际初始行数214重建当前完整 P，追加其余40物理行，传入当时已有的 warm 行和原 q，核对原 RED 的 stop/pivots/primal/后端界逐值一致，并验证修复后原100步内结束及完整 P 证书。

局部单元通过不提供 Source 或任务资格；随后由同一原 Source-only 驱动有序重放0—131帧，保留完整持久状态，检查114与131反例和已保存前缀的独立数学。此次重放不推进 plant、不启动新的完整功能任务。完整功能与真实 strict 的前置条件、任务次数和资格仍由当前总任务合同分别验收。

本次沿用等价隔离构建树，实际构建五个target，另含 `observed_static_source_test`。fixture测试必须在对应原source目录运行；首次错误cwd产生的两项缺fixture失败保留，正确cwd后的原15+7+7项及Source8项全部通过，重优化15项另行通过，共52项。新反例还把重复面b向更强方向移动一ulp，核对它继续走原NUMERICAL/后端路径，防止保护误吞更强约束。完整独立Source读者一次完成132观测和21次发布；该读者不能被局部receipt或仅末帧比较替代。

## 2026-11-04 第148帧精确中点保护

复现入口与身份、输出位于原run root的 `source_repair_20261104`。独立构建副本只添加目标query诊断；0—148全部149观测一致、37次ready、148原失败已复现。真实8行GTest在原库上先失败，原更强RHS/近似法向的拒绝行为同时记录。实现前的数学条件见对应理论末节；不新增依赖、参数、精度策略或矩阵表示。

从仓库根目录建立新的空构建目录（以下目录已存在时另取新名，不覆盖证据）：

```bash
MPC_REPAIR_BUILD="$PWD/build/contact_observed_static_20261028/source_repair_20261104/isolated"
MPC_REPAIR_PREFIX="$PWD/build/terminal_nmpc_readiness_20260918/deps/acados"
cmake -S src/aruco_precision_landing_cpp/test/contact_query_slot_offline \
  -B "$MPC_REPAIR_BUILD" -DCMAKE_BUILD_TYPE=Release -DHPIPM_PREFIX="$MPC_REPAIR_PREFIX"
cmake --build "$MPC_REPAIR_BUILD" -j2
LD_LIBRARY_PATH="$MPC_REPAIR_PREFIX/lib" ctest --test-dir "$MPC_REPAIR_BUILD" --output-on-failure
```

该隔离构建不使用旧对象文件；C++17/GCC11.4、CMake3.22、Eigen3.4/GTest1.11/nlohmann3.10.5和固定HPIPM/BLASFEO沿原环境。执行原fixture测试时使用它们原source目录作为cwd。验收先要求原16项重优化（含新真实反例及其更强/近似边界）、query-slot及关联缓存/后端测试通过，再有序重放原0—148前缀并运行现有独立Source数学读者；重点核对114/131仍通过且148全部组tight。实际命令、退出码和证明结果另存，未运行不得记通过。完整任务仍遵守原4/4账本，不由局部回放增加或清零计数。

本轮实际结果与计数见[修复报告](../results/OBSERVED_STATIC_MIDPOINT_REPAIR.md)。完整离线程序在同证据根`integrated`新建，原构建缓存只用于读取固定依赖路径（ACADOS_PREFIX、HPIPM_PREFIX、CMAKE_PREFIX_PATH、PX4_SOURCE、NORMAL_SLEW_FROZEN_INPUT、Python3_EXECUTABLE、TERMINAL_LANDING_DIR），运行产物另置`integrated/runtime`。可复现的逐参数命令保存在`integrated_build_retry_commands.json`；首次遗漏PX4_SOURCE导致的配置失败另存，不覆盖。完整ELF仅构建，CTest显式选择source/normal/body/strict四个局部测试，避免触发完整任务计次。独立读者命令及回执保存在`full_green_reader_command.json`和`full_green_reader_result.json`。
