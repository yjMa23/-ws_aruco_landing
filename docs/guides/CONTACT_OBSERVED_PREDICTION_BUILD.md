# 封存观测预测连续集合桥构建与复现

日期：2026-10-12。先读CONTACT_OBSERVED_PREDICTION_INPUT.md和CONTACT_SIMULATION_JOINT_INPUT.md。仅离线，不启动ROS/PX4/Gazebo，不安装新依赖，不stage/commit/push。

## 依赖和模块

使用已有GCC11.4/C++17、CMake3.22、Eigen3.4、GTest1.11及Python3.10(独立评价使用已有NumPy1.26.4)，来源为已配置系统包。无需acados、CasADi、ROS或新的Python包。模块在test/contact_observed_prediction_offline：C++ header提供无状态DTO/mean与连续球，executable读封存coarse CSV导出；Python入口核对封存身份/qualification、选固定identity并执行桥；独立Python评价不导入tested helper。

所有raw/build/归档用外部新目录，小日志/manifest放repo build。现sealed源为/var/tmp/synthetic_joint_trajectory_uncertainty_20261012/prospective/source；对应build/synthetic_joint_trajectory_uncertainty_20261012/independent_prospective.json含原逐文件SHA，qualification/calibration artifact仅可读。下面参数可改输出新目录，不能覆盖已有输出：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_observed_prediction_offline \
  -B /var/tmp/contact_observed_prediction_20261012/build -DCMAKE_BUILD_TYPE=Release
cmake --build /var/tmp/contact_observed_prediction_20261012/build -j2
ctest --test-dir /var/tmp/contact_observed_prediction_20261012/build --output-on-failure
python3 src/aruco_precision_landing_cpp/test/contact_observed_prediction_offline/export_observed_prediction.py \
  --source /var/tmp/synthetic_joint_trajectory_uncertainty_20261012/prospective/source \
  --sealed-result build/synthetic_joint_trajectory_uncertainty_20261012/independent_prospective.json \
  --binary /var/tmp/contact_observed_prediction_20261012/build/observed_prediction_export \
  --output /dev/shm/contact_observed_prediction_20261012/export
python3 src/aruco_precision_landing_cpp/test/contact_observed_prediction_offline/test_observed_prediction_independent.py \
  --export /dev/shm/contact_observed_prediction_20261012/export \
  --source /var/tmp/synthetic_joint_trajectory_uncertainty_20261012/prospective/source \
  --binary /var/tmp/contact_observed_prediction_20261012/build/observed_prediction_export \
  --output /dev/shm/contact_observed_prediction_20261012/independent.json
```

编码前先保存theory/guide SHA及协议；导出前保存全部实现/source SHA。每命令记录command、environment、process PID、exit_code、elapsed_s和log SHA。不可复用同名日志或输出救援失败。失败须保存完整原输入/输出与分类。

## 数据流和验收门

sealed SHA/qualification/domain→全995原coarse/gate检查→固定五最小test seed逐字节extract→C++无GT DTO/dense/20endpoint→独立解析评价→原估计器/相关回归→source/raw/归档SHA封存。大文件仅流式读取，不重复复制完整observations/predictions。

每selected episode必须601packet/完整30s、每packet20endpoint，supported合格201dense与21coarse，拒绝H0且无dense。21原格点逐值匹配预算1e-12，独立各元素数值门1e-12+2e-12|expected|，SO3使用测地rad。offgrid truth只评测，不进入builder。必须全量记录max误差/球、覆盖、origin拒绝原因、运动域失败、完整构建/export/evaluation耗时与文件身份。同packet再次导出字节相同；未来修改更早packet数据相同；任何NaN/stale/unknownartifact/坏suffix拒绝，无新命令/plant推进。

验收仅回答新观测源/连续传播/endpoint输入模块能否合法构造。空捕获负结果必须保留；controller、窗口成功、完整50ms和接触验收另行完成。real H=0/runtime=false/execution=false保持。
