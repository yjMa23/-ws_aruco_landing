# 原逐位等价执行构建与完整成本验收

先读[理论与冻结门](../reference/CONTACT_EQUIVALENT_EXECUTION.md)。依赖、安装、来源、版本沿[原行展开BUILD](CONTACT_COMPLETED_ORIGINAL_FAMILY_BUILD.md)及其原物理/native链接：C++17/GCC11.4/CMake3.22/Eigen3.4/GTest1.11/nlohmann3.10.5、原pinned HPIPM/BLASFEO、Python3.10/Fraction/NumPy1.21.5/mpmath1.3.0，无新增依赖。

修改限test共享interval.hpp、completion.cpp、kernel中展开结果移动、physical owner日志拥有对象移动；新增contact_equivalent_execution_offline测试/实际probe/只读等价核对。旧默认路径数学和日志语义不变，Backend/native solver和生产控制不改。新probe沿原CompletedFamily，不加模型或调度选项，旧固定probe/CLI及证据保留。

RUN=build/contact_equivalent_execution_20261025→/var/tmp/aruco_equivalent_execution_20261025/retained_evidence/run_index，CACHE=/var/tmp/aruco_equivalent_execution_20261025，全部大构建/隔离/输入/实际/冻结留外置。

```bash
CACHE=/var/tmp/aruco_equivalent_execution_20261025
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_equivalent_execution_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
EQUIVALENT_EXECUTION_BUILD="$CACHE/development" python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_equivalent_execution_offline -p 'test*.py' -v
```

测试normal邻点全部指数边界/确定性随机位型/±0/次正规/NaN/Inf/四舍入模式/fenv及errno、原FTZ/DAZ拒绝；原map展开对照/重复目标/三rhs/溢出非法/不支持/时钟和generation；合成完整275和坏轴/非有限/陈旧/乱序/求解失败/超时及完整输出；比较器不能掩盖数学/状态/来源/次数变化。复制全部contact源码/小fixture到全新isolated/source/test，同文档独立配置编译和新旧读者/CTest；共享旧源/旧安全门11模块及全仓791零跳过。

前置通过后用原physical_data.prepared独立绑定全275/物理域/参考并fsync输入，禁止档案λ/point/L进入运行。冻结源码/ELF/库/flags/input和旧保护身份后唯一执行新等价probe，完整父创建/导入/DOM/全部工作/输出fsync/退出全计时。独立Fraction+80位两复制同raw核验，再与原c5e6a33 raw全非计时字段/类型/binary64逐位对照。任何门失败STOP/CLI锁定不调参重测；通过仍不得声称完整源/新窗/实际采用/闭环通过。原固定实验没有重跑。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION/EVIDENCE_INDEX，精确本地提交，不push/清理证据。
