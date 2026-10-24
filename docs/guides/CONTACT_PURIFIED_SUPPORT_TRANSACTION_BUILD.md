# 就地稀疏证书现场事务构建

先读CONTACT_PURIFIED_SUPPORT_TRANSACTION。沿用C++17/GCC11.4/CMake3.22/Eigen3/GTest1.11/nlohmann3.10.5/Threads、原pinned HPIPM/BLASFEO与Python3.10/Fraction/NumPy1.21.5/mpmath1.3.0，无新依赖。

依赖来源/安装与pinned vendor恢复沿用[原native构建](CONTACT_NATIVE_SUPPORT_BUILD.md)及[物理插值构建](CONTACT_PHYSICAL_INTERPOLATION_BUILD.md)。系统依赖可通过`apt-get install build-essential cmake libeigen3-dev libgtest-dev nlohmann-json3-dev python3-numpy python3-mpmath`安装；实际版本、原库SHA和加载路径见RUN/host_and_library_identity及预执行冻结。无需ROS节点或模拟器运行。

新test/contact_purified_transaction_offline实现小型upper provider/原物理必要probe及独立角色检查。复用positive_dual固定核、physical.prepare/solve/物理曲率、Frame/Backend/CPJ/原几何。共享仅physical.solve默认空变换回调及Python端点/物理reader默认空upper_check，旧默认保持；不改Frame/Backend/solver数值体/控制代码。新probe输入同原physical源的全275白名单，无档案point/λ。

RUN=build/contact_purified_transaction_20261024，CACHE=/var/tmp/aruco_purified_transaction_20261024；全部构建/隔离/输入/冻结/实际raw/报告外置于CACHE/retained_evidence，RUN仅保留索引，所有旧证据不清理。

```bash
CACHE=/var/tmp/aruco_purified_transaction_20261024
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_purified_transaction_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
```

数据流：一次DOM/原Axis物化→固定12隔离owner→实际Backend.upper/原native验收→本次dual就地purify→明确实际Oracle权重→Frame边界非负/原残差和薄QR族→strict/phase→全六轴物理插值→旧200cell/新本cell原几何→完整合并输出/flush/fsync/退出。原raw/numeric/失败保持，provider失败只回原完整安全证书；时限/版本/原Backend失败仍拒绝，不能用失效缓存。

独立reader先验证原legacy native上界选择，再Fraction核本次purify/实际权重/同P/q/版本，继续原全成员/来源/严格点/原物理曲率和80位几何、全部线程/主时钟。每步单位/参考/噪声不改；原LP端点L不作物理轨迹下界。固定25ms/450ms、原5mm/.5mm改善、24/1100/550及1e−9/50e−6门，不用后处理档案/核耗时授资格。

先新单元/异常/默认同一/完整合成，再复制contact*源码/小fixture到CACHE/isolated/source空构建/测试；新旧读者、旧11模块/全部安全门和全仓三包791/0跳过。预执行保存源码/ELF/库/输入和父SHA、cache/flags/link/环境、保护身份，全部前置通过后才唯一实际本cell；后置两源只读同raw。失败STOP不重复运行或搜索参数；成功仍须完整200cell/源50ms/真实可达采用及原plant闭环。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS和VALIDATION/EVIDENCE_INDEX，精确本地提交不push。

2026-10-25实际已终态：30/30本次native产生非负紧致稀疏证书，24组/1100端点/550连续完整，必要几何4.992745mm；完整core51.232177ms>25，固定事务STOP，run.py主入口已锁定。以上构建/单元仍可复现，不能再次启动原现场试验；冻结的执行前runner仅作证据保留。独立读者可只读同raw：

```bash
export PURIFIED_BUILD=$CACHE/development
export POSITIVE_DUAL_BUILD=$CACHE/development/positive
export PHYSICAL_BUILD=$CACHE/development/positive/physical
export ROW_CHORD_BUILD=$CACHE/development/positive/physical/chord
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_purified_transaction_offline -v
python3 src/aruco_precision_landing_cpp/test/contact_purified_transaction_offline/verify_transaction.py --root "$PWD" --input "$CACHE/retained_evidence/frozen_execution/input.json" --actual "$CACHE/retained_evidence/actual" --output /var/tmp/purified_transaction_readonly_report.json
```

输出报告使用独占创建，文件存在须选择新报告名，不能覆盖历史证据。隔离构建同命令将source换为CACHE/isolated/source/test、build换为CACHE/isolated/build，Python相应指向新四个build；两树26CTest/254GTest和新26Python/旧20+20+27均通过。旧11模块显式worker/codec路径见RUN/validate_old.py及regression_environment.json；全仓791命令/环境/退出见package_incremental_commands/environment/progress.json及package_*日志，仅离线。首次断言/测试环境缺失日志保留并经最终完整回归替代资格，不重跑实际候选。
