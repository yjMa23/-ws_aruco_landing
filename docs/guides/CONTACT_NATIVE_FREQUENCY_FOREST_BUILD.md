# 原生频率森林构建与验证

模块`test/contact_native_forest_offline`；先理论/冻结，再实现批量叶、森林/局部系数收紧、单元、原回归和原20前缀；数学独立PASS后才development GT评价。无新求解器/噪声/数据集或源注册。

沿用C++17、Eigen3.4、GTest1.11、固定HPIPM/BLASFEO及-O2 -fno-fast-math -ffp-contract=off/FE_TONEAREST；依赖安装/固定版本见CONTACT_NATIVE_HALFSPACE_RUNTIME_ENV和CONTACT_INCREMENTAL_HALFSPACE_SOURCE_REPLAY。新RUN记录实际compiler/library/header SHA；设置LD_LIBRARY_PATH=PREFIX/lib、PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、TMPDIR=新RUN/tmp。

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_native_forest_offline -B "$RUN/native" -DHPIPM_PREFIX="$PREFIX" -DCMAKE_BUILD_TYPE=Release
cmake --build "$RUN/native" -j2
ctest --test-dir "$RUN/native" --output-on-failure
```

输入只复制原retained_halfspace的20 input.json，另从原local_coefficient索引保留对照，不调用已见cal/test。实际输入文本将六轴的全部time/value/error传入原生完整树，不注入预先计算的分区/GT。原始输出逐case压缩保存，子进程自然终态后才独立核验；日志、命令、退出和失败输入open-x保存。全量时限包括树构建/phase/系数/refined矩阵/支持/名义拟合与完整输出，另列wrapper压缩成本；不能用单LP或append耗时代替全源。

独立Python采用mpmath80位区间和Fraction，从输入/节点身份重建实际binary64约束并验证所有用到的证书；测试损坏树、cap/行/dual/并集等。完整原20/120轴及冷重放实际恢复后同步SYSTEM/NEXT/README/OPERATIONS/移交和证据索引。完整控制闭环/全仓最终验收不由此模块替代。
