# 因果谐波相对估计候选构建

先冻结理论/本构建、原3005 observation文件SHA、已验证坐标/时间及执行接口源SHA，再实现。沿用C++17/GCC11.4、Eigen3、GTest和原Python3/NumPy/SciPy/mpmath，无新依赖；Eigen/GTest沿用工作区现有声明。仅新建`test/contact_causal_harmonic_offline`，不改生产Estimator、guard或冻结source tuple。

```bash
MODULE=src/aruco_precision_landing_cpp/test/contact_causal_harmonic_offline
RUN=build/contact_causal_harmonic_relative_20261018
export TMPDIR="$PWD/$RUN/tmp"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
g++ -std=c++17 -O2 -DNDEBUG -I/usr/include/eigen3 -I"$MODULE" \
  "$MODULE/causal_harmonic.cpp" "$MODULE/test_causal_harmonic.cpp" \
  -lgtest_main -lgtest -lpthread -o "$RUN/causal_harmonic_test"
"$RUN/causal_harmonic_test" --gtest_output="xml:$RUN/unit.xml"
```

首次GTest与数学核验后冻结实现，再编译独立探针（同kernel，普通CSV输入/输出，不依赖ROS/GT）。严格使用冻结原observations.csv的available、时间、相对位置、q及机体位置/速度；不读取scene/profile来选择模型。先同原20 prefix的201点完整输出及joint shape，再运行3005原帧连续因果重放和故障/共同偏差检查；新cal/test不得生成。

原20保留完整预测/joint矩阵，完整stream保留全部原始输入、每tick状态/拟合参数/21锚/全201输出摘要与逐段耗时；若利用确定重放恢复更密输出，必须实际全量重放逐字段或摘要同一并保留恢复凭证，不能只存哈希而不检验可恢复性。报告明确像素/窗口/NMPC/执行/plant未覆盖。

独立Python不调用被测C++拟合，重建QR、频率搜索、完整旋转矩阵导数和joint Jacobian/shape，先数学/边界再开发GT误差评价。模块验收须同时包括单位/故障、独立、相关回归、干净输出目录复现、源码/命令/exit/log/版本/原始成本和档案逐成员实际恢复；更新SYSTEM/NEXT/README/OPERATIONS。H0、landing_success=null，全仓最终build/test与完整闭环不能由本候选代替，不stage/commit/push。
