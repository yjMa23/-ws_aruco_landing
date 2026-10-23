# 谐波系数乘积一遍收缩构建

复用原Python3/NumPy/SciPy/mpmath，不新增依赖。输入依赖为`contact_state_rotation_enclosure_20261018`的固定恢复副本与独立报告，以及其完整父树/58,304节点报告。先冻结理论、本构建、原数据/噪声/几何/42约束源码、父预测和独立报告SHA，再实现。

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
MODULE=src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline
RUN=build/contact_harmonic_coefficient_contraction_20261018
export TMPDIR="$PWD/$RUN/tmp"
python3 "$MODULE/test_coefficient_contraction.py"
python3 "$MODULE/run_coefficient_contraction.py" --run "$RUN"
```

driver固定原20输入/四进程、每原保留叶最多5LP/一遍收缩；不打开evaluation/profile/GT。保存每个phase/系数对偶、收缩box/幅值、支持/回退/认证排除和所有数值失败矩阵及前缀；原模板和数据只读。所有20结果落盘冻结并封存实际恢复后，再由独立读者核支持/余项/分区和原60GT，原开发域不扩展。

数学/异常/损坏证据检查、独立全叶核验、相关旧模块回归与git diff --check后同步SYSTEM/NEXT/README/OPERATIONS及VALIDATION/索引。计时保存完整原始样本，父求界/输入/更新/输出与完整控制周期明确区分。不借历史构建/预测独立测试称完整闭环；无stage/commit/push。
