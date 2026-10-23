# 因果相对谐波候选重放

本候选数学通过、捕获开发门FAIL；只用于离线重放，不注册H1或启动SITL。依赖为已有GCC11.4/C++17、Eigen3.4、GTest1.11、Python3.10.12、NumPy1.21.5、SciPy1.8.0、mpmath1.3.0，无新依赖。精确版本、动态库SHA、编译/运行argv/env与退出码保存在原RUN。

从repo根先按证据索引SHA核档案；在有足够空间的全新目录解开`original_development.tar.xz`及`verified_lifecycle.tar.xz`，两者按`repo/`路径合并，遇已有文件先核同字节再复用。tar含固定白名单相对路径，禁止覆盖现有实验。原53成员与后续metadata均已有实际写出/fsync/重读收据；恢复不依赖仅存在RAM的旧cache。原错误二进制`causal_harmonic_test`保留作FAIL证据，正确原二进制名为`causal_harmonic_test_math_fixed`；复现编译必须使用新输出名。

下面命令从当前源码独立新建输出，不覆盖原档案；也可把MODULE替换成解档后的同SHA源码目录。原输入复制在RUN/inputs，不需重造传感器或读取旧cal/test。

```bash
MODULE="$PWD/src/aruco_precision_landing_cpp/test/contact_causal_harmonic_offline"
RUN="$PWD/build/contact_causal_harmonic_relative_20261018"
REPLAY="$PWD/build/contact_causal_harmonic_new_replay"
mkdir "$REPLAY"
mkdir "$REPLAY/tmp"
export TMPDIR="$REPLAY/tmp" PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
g++ -std=c++17 -O2 -DNDEBUG -I/usr/include/eigen3 -I"$MODULE" \
  "$MODULE/causal_harmonic.cpp" "$MODULE/test_causal_harmonic.cpp" \
  -lgtest_main -lgtest -lpthread -o "$REPLAY/unit"
"$REPLAY/unit" --gtest_output="xml:$REPLAY/unit.xml"
g++ -std=c++17 -O2 -DNDEBUG -I/usr/include/eigen3 -I"$MODULE" \
  "$MODULE/causal_harmonic.cpp" "$MODULE/export_causal_harmonic.cpp" \
  -o "$REPLAY/probe"
"$REPLAY/probe" "$RUN/inputs/observations.csv" "$REPLAY/stream" stream
python3 -m unittest discover -s "$MODULE" -p 'test_*.py'
python3 "$MODULE/verify_evaluation_independent.py" --run "$RUN" \
  --output "$REPLAY/independent_evaluation_report.json"
```

最后一项只读原固定数据、独立重算全部评价与必要证书，预期exit0，表示负结果证明一致。以相同方式核冷输出预测/参数CSV字节与每帧全201摘要，计时字段另存而不要求相同。原完整argv可查`restored_stream_replay.command.json`、`independent_development.command.json`、`independent_evaluation_actual.command.json`和`cold_compile.command.json`；所有同名exit/log留存。

理论/I/O见[因果相对估计](../reference/CONTACT_CAUSAL_HARMONIC_RELATIVE_ESTIMATION.md)、[gap诊断](../reference/CONTACT_JOINT_ELLIPSOID_GAP_DIAGNOSTIC.md)、[必要排除](../reference/CONTACT_RELATIVE_PROXY_CAPTURE_EXCLUSION.md)，结果和计时范围见[验证](../results/CONTACT_CAUSAL_HARMONIC_RELATIVE_VALIDATION.md)。物理5mm、Tc、39/42、50ms、噪声、任务30s和全部历史FAIL保持；该候选不进入新cal/test。
