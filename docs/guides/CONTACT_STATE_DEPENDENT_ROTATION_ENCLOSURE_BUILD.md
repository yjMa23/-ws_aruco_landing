# 状态相关旋转外包络构建

沿用原Python3/NumPy/SciPy/mpmath，无新依赖。新文件位于 `test/contact_bounded_harmonic_offline`，父模型/输入/档案只读。先冻结理论/构建/原20输入/传感器噪声与四足/42约束源码SHA，再实现。所有临时文件写新RUN/tmp，不依赖根分区可用空间。

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
MODULE=src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline
RUN=build/contact_state_rotation_enclosure_20261018
export TMPDIR="$PWD/$RUN/tmp"
python3 "$MODULE/test_state_rotation_enclosure.py"
python3 "$MODULE/run_state_rotation_enclosure.py" --run "$RUN"
```

driver仅读取冻结父恢复副本与原前缀，不读取profile。新角度逐帧ε、逐叶对偶更新/排除/回退和完整输出无损保存；独立读者在输出封存后才读取GT。保留未通过的原方法、原四球及全部旧FAIL，原source/guard登记不改。计时把输入/集合更新/序列化、父识别成本和独立评价分开，给完整原始样本及mean/P95/P99/max/deadline。

测试与独立证书/GT/相关回归后更新SYSTEM、NEXT与操作入口，完整封存并逐成员实际恢复。这个纯Python开发模块不代替全仓构建/50ms或窗口/闭环验收，不stage/commit/push。
