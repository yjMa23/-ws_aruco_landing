# 因果联合条带候选构建

先冻结[理论与I/O](../reference/CONTACT_CAUSAL_JOINT_STRIP_MODEL.md)、原observations/frame_meta SHA、条带父576证书/源码及相对运动映射源码。新落点`test/contact_joint_strip_offline`，RUN=`build/contact_joint_strip_20261018`；所有输出新建。仅development，不读旧cal/test，不改baseline/guard/生产Estimator或真实运行开关。

依赖沿用GCC11.4/C++17/Eigen3.4/GTest1.11、Python3.10/NumPy1.21/SciPy1.8/mpmath1.3，无新安装。flags用-O2 -ffp-contract=off，禁fast-math/FTZ，TMPDIR在RUN/tmp，OMP/OPENBLAS各1。新增父算子batch支持API须仅缓存同输入shape的SPD验证，不改变单方向结果；先原11测试+576全值/精确证书回归，再使用新接口。当前原始数据和旧失败必须完整保留。

实现顺序：区间三角/提升与余项、坐标噪声/分通道历史、固定128叶三条带更新、连续联合支持/名义相对映射、探针与独立读者。数学测试先覆盖π/象限/端点、频率边界、低/高频真参数包含、因果与长失效的yaw单独重捕获、一般yaw/旋转机体、仿射odom偏差、非法输入/过期/模型不一致及回退不删叶。初版FAIL必须先保留复现再修改。

冻结实现后先原20起点全201点，再原3005帧全stream；21锚/快照与全密摘要须实际冷重放核同字节，不把摘要单独称原始密矩阵。独立数学/GT评价与原噪声支持检查分离，源码/原输入/二进制/计时/日志/退出/报告全封存实际恢复，从恢复代码空目录构建重放。原20和原30s内全部点保留，不以末尾预算外理想点/WAIT/安全退出当实际窗口。只在完整开发门通过后另冻新cal/test/controller协议。

普通编译沿用以下显式来源，不依赖ROS：

```bash
MODULE=src/aruco_precision_landing_cpp/test/contact_joint_strip_offline
PARENT=src/aruco_precision_landing_cpp/test/contact_strip_ellipsoid_offline
RELATIVE=src/aruco_precision_landing_cpp/test/contact_causal_harmonic_offline
RUN=build/contact_joint_strip_20261018
export TMPDIR="$PWD/$RUN/tmp" PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
g++ -std=c++17 -O2 -ffp-contract=off -I/usr/include/eigen3 \
  -I"$MODULE" -I"$PARENT" -I"$RELATIVE" \
  "$PARENT/strip_ellipsoid.cpp" "$RELATIVE/causal_harmonic.cpp" \
  "$MODULE/joint_strip.cpp" "$MODULE/joint_strip_test.cpp" \
  -lgtest_main -lgtest -lpthread -o "$RUN/unit"
"$RUN/unit" --gtest_output="xml:$RUN/unit.xml"
```

最终实际argv/env、工具链/动态库、所有原FAIL、原始成本/mean/P95/P99/max/50ms miss及恢复映射由证据索引列明。同步SYSTEM/NEXT/两README/OPERATIONS，完整离线/未见controller/全上游与公平contact未完成时保持GOAL ACTIVE，无stage/commit/push。
