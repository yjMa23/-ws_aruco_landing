# 方向相关原行非负换基构建与必要审计

先读[理论](../reference/CONTACT_DIRECTIONAL_DUAL_PIVOT.md)。依赖/版本/来源/安装及旧原native、物理BUILD沿[原行对提案BUILD](CONTACT_PAIRED_BASIS_PROPOSAL_BUILD.md)：C++17/GCC11.4/CMake3.22/Eigen3/GTest1.11/nlohmann3.10.5、原pinned HPIPM/BLASFEO、Python3.10/Fraction/NumPy1.21.5/mpmath1.3.0，无新依赖，不调用SciPy。本次仅test/contact_dual_pivot_offline，不改生产控制/共享Frame/Backend/solver/旧安全门。

RUN=build/contact_dual_pivot_20261025→/var/tmp/aruco_dual_pivot_20261025/retained_evidence/run_index，CACHE=/var/tmp/aruco_dual_pivot_20261025；大构建/隔离/输入/冻结/实际全外置保留。

```bash
CACHE=/var/tmp/aruco_dual_pivot_20261025
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_dual_pivot_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
DUAL_PIVOT_BUILD="$CACHE/development" python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_dual_pivot_offline -p 'test_*.py' -v
```

全275原P/版本/原q→全行缓存及单位盒基本证书→固定最多512次原行换基/全行reduced扫描→全部原行非负/box残差认证→1100提案/550真实物理插值→原完整200cell/同几何比较→CPJ编码/flush/fsync。初始/所有中止/慢样本全留，父严格L仅独立读者诊断。

先GTest已知2/7维最优/多原行合成/负q/未配对行/重复和负rhs/退化/数值停止保留合法界/零q/次正规/溢出/RNE/FTZ/错版/维度/期限；Python独立证书伪造/原输入时钟/全275/坏轴前缀、完整时钟门。空复制全部contact源码及小fixture，按同文档隔离构建和新旧测试；旧11模块/旧读者及全仓791零跳过。前置全过后冻结源码/ELF/库/flags/link/input/保护身份，唯一原275/1100必要开发，不重跑任何旧STOP。

独立Fraction+80位核证书/1100和550/原几何/全部时钟；两复制只读同raw，报告必须一致。固定z/roll/pitch≥90%父原173查询乐观覆盖、原5mm/.5mm、完整25/450，任何失败STOP不调参数/重测、不接现场Frame/源/正式cal/controller；通过也不能代替全局1e−9/连续50e−6/真正付严格L/必要native的另冻现场事务、完整200cell新窗/原因果源50ms/实际命令plant目标。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION/EVIDENCE_INDEX，精确本地提交，不push，保留所有证据。
