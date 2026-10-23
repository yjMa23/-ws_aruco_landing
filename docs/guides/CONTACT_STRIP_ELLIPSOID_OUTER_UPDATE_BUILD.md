# 条带椭球外更新构建

先冻结[理论/I/O/证明](../reference/CONTACT_STRIP_ELLIPSOID_OUTER_UPDATE.md)。新test-only模块`test/contact_strip_ellipsoid_offline`，RUN=`build/contact_strip_ellipsoid_20261018`。沿用C++17/GCC11.4、Eigen3.4、GTest1.11、Python3.10，独立证书仅用标准库Fraction/CSV；不安装新依赖，不改生产Estimator/CMake或冻结baseline。TMPDIR必须在RUN/tmp，禁fast-math/FTZ，记录工具链/舍入及运行模式。

先实现六维区间基本算术/LDLᵀ、box、条带配方/安全膨胀及支持；再数学/异常GTest，固定数学夹具导出。夹具为64个单次一般SPD/深浅条带及8条各64次连续条带（总576次），含严格EMPTY与常数/数值回退。控制/GT不调用夹具参数。固定随机种子20261018仅决定数学测试输入，不属于未见controller数据。每次保留原/新shape上三角、中心、条带、β/K/D²、状态和支持方向/区间、更新耗时，不能只保存聚合结论。

独立Fraction读者不导入被测实现，逐条验精确配方、中心半径、半正定矩阵与支持；0容差用于精确有理证明，不能靠小负特征值容忍。确认全部数学/边界与所有576记录、源码/工具链/SHA/命令/退出/log后完整封存实际恢复，在恢复源码空目录重建、同夹具数值逐字节重放（耗时单列）并再次独立验证。同步SYSTEM/NEXT/README/OPERATIONS，本基础算子不通过完整Goal、模型选择、calibration、runtime或实际窗口。

```bash
MODULE=src/aruco_precision_landing_cpp/test/contact_strip_ellipsoid_offline
RUN=build/contact_strip_ellipsoid_20261018
export TMPDIR="$PWD/$RUN/tmp" PYTHONDONTWRITEBYTECODE=1
g++ -std=c++17 -O2 -I/usr/include/eigen3 -I"$MODULE" \
  "$MODULE/strip_ellipsoid.cpp" "$MODULE/strip_ellipsoid_test.cpp" \
  -lgtest_main -lgtest -lpthread -o "$RUN/unit"
"$RUN/unit" --gtest_output="xml:$RUN/unit.xml"
```
