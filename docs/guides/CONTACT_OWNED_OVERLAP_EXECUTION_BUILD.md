# 拥有模型与独立参考重叠执行构建合同

实施前读[理论/拥有关系/完整门](../reference/CONTACT_OWNED_OVERLAP_EXECUTION.md)。依赖安装、版本、来源沿[前一执行BUILD](CONTACT_EQUIVALENT_EXECUTION_BUILD.md)：C++17/GCC11.4/CMake3.22/Eigen3.4/GTest1.11/nlohmann3.10.5、原pinned HPIPM/BLASFEO和Python3.10/Fraction/NumPy1.21.5/mpmath1.3.0，没有新依赖。

精准落点test内row_cone kernel.hpp/.cpp、demand backend.hpp/.cpp、physical.hpp/owner.cpp的默认空owned_models强引用；新contact_owned_overlap_offline承载拥有/异常/时钟测试及原probe。旧默认副本语义/数学/日志保持，生产控制/solver/QR/误差球不改，不实现任何几何QR复用。新probe使原Axis成为const拥有对象，aliasing强引用传入同一模型地址，主线程计算独立原200cell参考并保留全部owner失败前缀。

RUN=build/contact_owned_overlap_20261025→/var/tmp/aruco_owned_overlap_20261025/retained_evidence/run_index，CACHE=/var/tmp/aruco_owned_overlap_20261025；全部大构建/冻结/输入/实际/读者证据外置保留。

```bash
CACHE=/var/tmp/aruco_owned_overlap_20261025
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_owned_overlap_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
OWNED_OVERLAP_BUILD="$CACHE/development" python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_owned_overlap_offline -p 'test*.py' -v
```

先测默认构造与Frame绑定仍深复制、owned强引用释放外层后可用/析构释放、错模型地址即拒绝、新generation换P清缓存与旧引用/错版/陈旧乱序/FTZ/非有限/solver失败/超时；新probe完整275/24/1100/550、坏轴保留十owner、坏baseline仍收齐十二owner后报错、原参考几何逐位相同、完整时钟含重叠全部主线程工作和实际输出。共享旧所有相关读者、旧源/安全门11模块和全仓三包791零跳过。空复制全部contact源码/小fixture，按本文档两树独立构建和新旧测试。

前置过后用原prepared绑定所有275/spec/物理域/参考并保留准备编码fsync成本，冻结源/ELF/库/input/flags及原保护身份。唯一新现场事务真正付原native/strict/所有分解/包络/完整参考及输出；两复制独立Fraction+80位重核、原逐位726比较，完整25/450等任一失败即STOP，不调共享/重叠安排/线程/顺序/精度/门限重测或接完整源/cal/controller。保存小失败回归和全外置证据，所有初始化/慢样本不得删；同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION/EVIDENCE_INDEX，精确本地提交，不push。

本合同已完成唯一必要执行和两树33CTest/324GTest、最终42Python及全仓791；原726非计时位型保持，但完整26.455644ms>25失败，固定CLI已STOP，不调共享/重叠重测，见[验证](../results/CONTACT_OWNED_OVERLAP_EXECUTION_VALIDATION.md)。不能报新窗/源50ms/接触目标通过。全部后续完整目标与原物理/GT/仅离线边界见理论。
