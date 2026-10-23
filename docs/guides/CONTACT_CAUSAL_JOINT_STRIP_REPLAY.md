# 因果联合条带候选重放

这是失败候选的可复现记录，不启动controller/SITL，不登记H1。依赖沿用GCC11.4、C++17、Eigen3.4、GTest1.11、Python3.10/NumPy1.21/SciPy1.8/mpmath1.3；精确版本/库SHA见RUN的toolchain_runtime。实际flags为-O2 -ffp-contract=off、禁fast-math/FTZ、OMP/OPENBLAS各1。四组原始计时保留，禁止拿稀疏工作量宣称全链50ms通过。

先按索引核`original_development.tar.xz`及`verified_lifecycle.tar.xz`/manifest SHA，在新目录按repo相对路径合并。重复文件只在SHA同一时复用，不覆盖现有实验；原102成员与后续metadata均有实际写出/fsync/重读收据。空间不足只可按已核验只读共享恢复图复用自身同字节副本，不能假设RAM旧cache存在。原时间FAIL源码在time_failure_snapshot，GT首参考FAIL在evaluation_reference_failure_snapshot。

从恢复repo根或当前repo运行全新输出目录（MODULE/PARENT/RELATIVE可指向恢复代码的同SHA目录）：

```bash
MODULE="$PWD/src/aruco_precision_landing_cpp/test/contact_joint_strip_offline"
PARENT="$PWD/src/aruco_precision_landing_cpp/test/contact_strip_ellipsoid_offline"
RELATIVE="$PWD/src/aruco_precision_landing_cpp/test/contact_causal_harmonic_offline"
RUN="$PWD/build/contact_joint_strip_20261018"
REPLAY="$PWD/build/contact_joint_strip_new_replay"
mkdir "$REPLAY"
mkdir "$REPLAY/tmp"
export TMPDIR="$REPLAY/tmp" PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
g++ -std=c++17 -O2 -ffp-contract=off -I/usr/include/eigen3 \
  -I"$MODULE" -I"$PARENT" -I"$RELATIVE" \
  "$PARENT/strip_ellipsoid.cpp" "$RELATIVE/causal_harmonic.cpp" \
  "$MODULE/joint_strip.cpp" "$MODULE/export_development.cpp" -o "$REPLAY/export"
"$REPLAY/export" "$RUN/inputs/observations.csv" "$REPLAY/prefixes" prefixes
"$REPLAY/export" "$RUN/inputs/observations.csv" "$REPLAY/stream" stream
python3 -m unittest discover -s "$MODULE" -p 'test_*.py'
python3 "$MODULE/verify_development.py" --run "$RUN" \
  --output "$REPLAY/math_report.json"
python3 "$MODULE/replay_restored_evaluation.py" --source-run "$RUN" \
  --work "$REPLAY/evaluation_work"
```

数值生成与数学/评价预期exit0，表示完整数据/覆盖核验；`development_gate_pass`仍false，全部理想点和deadline原失败必须保留。最后入口只迁移历史协议的路径，SHA/真值/观测/模型不变，读取恢复数据，全部评价输出须逐字节同原。它不是新cal/test。12项C++的完整冷编译命令在cold_compile_unit/cold_unit_actual.command/exit/log；父576字节回归、原20/stream及全部独立命令亦逐项保留。

预测CSV前5列是episode/tick/origin/tau/motion_valid，随后v0..v74：0..17为六轴x/y/z/ψ/r/p的值/一阶/二阶名义量，18..53为同序上下界，54..62为coasting机体中的相对p/v/a，63..66为qwxyz，67..72为相对ω/α，73为理想gap预算m，74为严格<5mm标志。参数CSV以同一轴scale归一化，谐波e/h再乘该叶radius；非active叶保留最后严格K判空证书。journal中的snapshot_valid只代表样本/时间/数值条件，H始终0。

stream保存21锚与全快照FNV，未计算/声称每回调全201密矩阵；原20保存201点。独立核验覆盖全部输入计数/时序、20快照/排除/支持和所有导出名义运动/预算，没有逐一重放数百万内部更新。理论与建造步骤见[模型](../reference/CONTACT_CAUSAL_JOINT_STRIP_MODEL.md)、[构建](CONTACT_CAUSAL_JOINT_STRIP_MODEL_BUILD.md)，当前结论见[验证](../results/CONTACT_CAUSAL_JOINT_STRIP_VALIDATION.md)。
