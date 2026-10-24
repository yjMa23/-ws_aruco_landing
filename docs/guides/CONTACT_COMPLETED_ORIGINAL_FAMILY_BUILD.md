# 原行族非负展开构建与必要事务

先读[理论](../reference/CONTACT_COMPLETED_ORIGINAL_FAMILY.md)。依赖安装/版本/来源沿[最新数值BUILD](CONTACT_DIRECTIONAL_DUAL_PIVOT_BUILD.md)、[物理BUILD](CONTACT_PHYSICAL_INTERPOLATION_BUILD.md)：C++17/GCC11.4/CMake3.22/Eigen3.4/GTest1.11/nlohmann3.10.5、原pinned HPIPM/BLASFEO、Python3.10/Fraction/NumPy1.21.5/mpmath1.3.0，无新依赖。

共享改动仅test内row_cone的原行展开及显式Frame参数、physical显式执行/必要证明字段、独立读者默认空family检查钩子。默认旧数值/来源/安全门与旧日志字段不变，不改Backend/solver/生产控制。新test/contact_completed_family_offline承载单位/实际probe/独立读者，小失败fixture；大证据外置保留。

RUN=build/contact_completed_family_20261025→/var/tmp/aruco_completed_family_20261025/retained_evidence/run_index，CACHE=/var/tmp/aruco_completed_family_20261025。

```bash
CACHE=/var/tmp/aruco_completed_family_20261025
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_completed_family_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
COMPLETED_FAMILY_BUILD="$CACHE/development" python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_completed_family_offline -p 'test*.py' -v
```

固定流程：原全P/q/spec/版本→真实native正权重发现族→原QR按目标P/q求signed t→当前原行局部反向或精确四行验证/惰性缓存→完整非负λ/原rhs和box残差认证→原按需严格L/全局1e−9→1100端点/550真实物理插值→原200cell及同参考5mm/.5mm→全部编码输出flush/fsync/退出。

先已知2/7维、精确单反向/四行/近零而非精确零拒绝、未支持族回原发现、重复原行合并/负值完整承载、溢出/非有限/错版/期限/RNE/FTZ/陈旧/乱序/新generation清空与旧默认回归；独立Fraction全P证书及元数据/来源伪造、全275合成及坏轴前缀/完整时钟。复制全部contact源码/小fixture到CACHE/isolated/source空构建同文档；旧全部相关读者/11模块/全仓791零跳过。

前置过后冻结源码/ELF/库/input/flags/link/原证据保护身份，再唯一原275/1100必要实际，原输入仍SHA407112a9…ff0ca，不含档案λ/point。两复制独立Fraction+80位只读同raw，报告须同一；完整25/450与upper129/native30/数学/物理任何失败即STOP不重测或调参数，不推广完整源/cal/controller。过门也仅必要开发，后续完整200cell新窗/原因果全源50ms/真实发布交接采用可达/命令plant及五场景未见公平仍须完成。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/验证和索引，精确本地提交，不push，全部原证据保留。
