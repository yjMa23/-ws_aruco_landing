# 原支持临时工作区复用构建合同

实施前读[理论/精确操作次序/完整门](../reference/CONTACT_SUPPORT_WORKSPACE_EXECUTION.md)。依赖安装/来源/版本沿[拥有重叠BUILD](CONTACT_OWNED_OVERLAP_EXECUTION_BUILD.md)：C++17/GCC11.4/CMake3.22/Eigen3.4/GTest1.11/nlohmann3.10.5、原pinned HPIPM/BLASFEO和Python3.10/Fraction/NumPy1.21.5/mpmath1.3.0，无新包。

精准修改test/contact_row_cone_offline/kernel.cpp的score残差栈承载和组内scratch使用、completion.hpp/.cpp输出复用重载；新contact_support_workspace_offline测试及原拥有/重叠probe。旧返回接口、所有浮点操作顺序和默认邻点保持，原solver/QR/生产不改。CMake沿contact_owned_overlap_offline依赖，不沿失败零实验根构建，不定义CONTACT_ZERO_NEIGHBOR_EXPERIMENT。

RUN=build/contact_support_workspace_20261025→/var/tmp/aruco_support_workspace_20261025/retained_evidence/run_index，CACHE同外置前缀，全部大构建/输入/冻结/实际/原始流保留。

```bash
CACHE=/var/tmp/aruco_support_workspace_20261025
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_support_workspace_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
SUPPORT_WORKSPACE_BUILD="$CACHE/development" EQUIVALENT_EXECUTION_BUILD="$CACHE/development/owned/equivalent" python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_support_workspace_offline -p 'test*.py' -v
```

先重载/旧接口逐位对比、失败立即失效/输出清空/别名拒绝/复用后恢复、2/7维与21项容量/正负零/溢出/非有限、缓存独立拥有/正负切换/新代清空，以及完整275/坏参考收齐前缀/时钟/旧安全门；预留输出连续复用单位分配计数可单测，不推时间。共享旧全部读者/旧源11模块、两树空复制隔离构建及全仓791零跳过。

前置全过后原prepared重绑完整275/spec/物理域/参考且保留绑定编码fsync成本，冻结源/ELF/库/input/flags与所有旧身份后唯一新必要实际。原Fraction+80位两复制和726非计时逐位同、原完整25/450等全部过；失败STOP不调容量/容器/顺序/Eigen/线程/精度/门重测或接完整源/cal/controller，保存小失败/全P来源夹具与全部原始证据。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION/EVIDENCE_INDEX，精确本地提交，不push。

当前有限组合已完成唯一完整执行，数学/逐位同而core25.346905ms>25失败并STOP/CLI锁定；两树34CTest/332GTest、最终47Python、13旧读者/11旧源安全门及全仓791通过，详见[验证与证据](../results/CONTACT_SUPPORT_WORKSPACE_EXECUTION_VALIDATION.md)。不调容量/容器/Eigen/线程/门或重跑实际，源50ms/完整新窗口/实际命令接触驻留恢复及总目标仍未验收。

构建入口补充：新Python继承原拥有/默认对照，必须显式给EQUIVALENT_EXECUTION_BUILD。首轮漏此环境的三个比较用例未启动，日志保留，补齐后重验；数学合同/唯一实际及门限不变。隔离复制同样将两个路径指向隔离build及其owned/equivalent。
