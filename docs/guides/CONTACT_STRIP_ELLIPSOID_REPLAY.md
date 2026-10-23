# 条带外更新重放

仅数学基础算子，无运行时或着陆资格。依赖沿用GCC11.4/C++17、Eigen3.4、GTest1.11、Python3.10标准库，未新增依赖。算术前提和精确实际flags在RUN/compiler_contract.json；当前构建显式禁FMA contraction，不得开启fast-math/FTZ/DAZ或改为非最近舍入。

从repo根按索引核`source_fixture.tar.xz`、manifest和最终lifecycle档案SHA，在新目录按repo相对路径解开；重复成员先核同字节，禁止覆盖原实验。源/数据档案及metadata都有逐成员实际写出/fsync/重读凭证，独立证书不需要旧controller/cal/test或GT。复现用全新目录：

```bash
MODULE="$PWD/src/aruco_precision_landing_cpp/test/contact_strip_ellipsoid_offline"
REPLAY="$PWD/build/contact_strip_ellipsoid_new_replay"
mkdir "$REPLAY"
mkdir "$REPLAY/tmp"
export TMPDIR="$REPLAY/tmp" PYTHONDONTWRITEBYTECODE=1
g++ -std=c++17 -O2 -ffp-contract=off -I/usr/include/eigen3 -I"$MODULE" \
  "$MODULE/strip_ellipsoid.cpp" "$MODULE/strip_ellipsoid_test.cpp" \
  -lgtest_main -lgtest -lpthread -o "$REPLAY/unit"
"$REPLAY/unit" --gtest_output="xml:$REPLAY/unit.xml"
g++ -std=c++17 -O2 -ffp-contract=off -I/usr/include/eigen3 -I"$MODULE" \
  "$MODULE/strip_ellipsoid.cpp" "$MODULE/export_fixture.cpp" -o "$REPLAY/export"
"$REPLAY/export" "$REPLAY/fixture"
python3 -m unittest discover -s "$MODULE" -p test_exact_reader.py
python3 "$MODULE/verify_exact.py" --input "$REPLAY/fixture/updates.csv" \
  --output "$REPLAY/independent_report.json"
```

预期11项C++、2项独立/损坏检查及576条精确证书全部exit0；输出updates.csv在原工具链下同原数值字节，timing.csv另存。原完整命令/日志在RUN的compile_unit、compile_export、fixture_actual、exact_independent、cold_*及相关回归各command/exit/log。原始耗时只覆盖此数学算子及局部导出，不称完整50ms或WCET。理论见[推导](../reference/CONTACT_STRIP_ELLIPSOID_OUTER_UPDATE.md)，结果见[验证](../results/CONTACT_STRIP_ELLIPSOID_VALIDATION.md)。
