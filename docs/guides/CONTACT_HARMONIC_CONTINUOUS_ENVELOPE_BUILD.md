# 有界谐波连续包络构建

依赖原Python3/NumPy/mpmath，不新增库。先冻结理论/本构建和父预测输入SHA，可先实现、检查不读取父数据的纯多项式/余项数学。完整20数据运行前，必须核一遍系数收缩的同一完整独立报告/输出恢复及全部父证明链，另保存带报告SHA的`verified_parent_receipt.json`；父数学未通过不得运行完整数据或赋源资格。实际数据运行前冻结完整源码，禁止凭部分父日志构造通过凭证。

实现落点`test/contact_bounded_harmonic_offline/continuous_envelope.py`与对应独立读者/测试；仅读原支持/系数/频率叶。200cell用精确Bernstein权重范围与Hermite余项，无新LP/新seed/调参。复现预定入口：

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
MODULE=src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline
RUN=build/contact_harmonic_continuous_envelope_20261018
export TMPDIR="$PWD/$RUN/tmp"
python3 "$MODULE/test_continuous_envelope.py"
python3 "$MODULE/run_continuous_envelope.py" --run "$RUN"
```

数学/损坏证据检查通过后运行同20例，完整保留每cell有理区间、原支持/全名义字段和原始成本，输出封存/逐成员实际恢复后才运行独立完整20×200有理证明与201节点/内部GT回归。记录mean/P95/P99/max/50msmiss，并明确本模块不含识别/观测/窗口/求解/采用/plant，H0，无运行时或完整控制deadline资格。相关回归与git diff --check，文档/证据同步，不stage/commit/push。
