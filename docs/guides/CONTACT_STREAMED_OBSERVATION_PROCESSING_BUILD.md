# 逐周期观测处理构建与验收

先读[合同](../reference/CONTACT_STREAMED_OBSERVATION_PROCESSING.md)。仅隔离ROS-free test模块；不修改生产核心、原approach/coarse harness、冻结baseline或包根CMake，不触发SITL/在线/实机。依赖与原coarse模块一致，额外编译现有deck_motion_estimator.cpp，无新依赖。原C++17/GCC11/Eigen3/GTest/OSQP1+OsqpEigen.11.2/acados/PX4来源、版本及固定profile按父构建和输入索引核对。

新增目录 `test/contact_streamed_observation_offline`。CMake复用父coarse子目录的数学/primitive，单独编译原estimator并生成新的harness：运行父确定性生成器到新build目录，再精确插入stream调用、一般机会及耗时日志。生成器保存原/新SHA和全部替换；不得原地修改父生成器或父build文件。重建Frame在任务循环中产生，父已装载预测只用于单独测试中的只读对照。

从repo根，以父RUN/input_contracts/contact_cold_common_execution_20261012_configure.process.json的全部-D选项配置新的空build，覆盖PACKAGE_ROOT、PIRMPC_PROFILE_MANIFEST为父同SHA复制manifest、OBSERVED_RUNTIME_DIR为新build/runtime。设置TMPDIR=/run/user/1000、PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1。配置源为新目录，构建target `streamed_observation_test`；完整命令须保存到新RUN/configure_actual.command.json及build日志。标准空目录复现不依赖父已编译对象。

验收顺序：先StreamedObservation边界/全3005帧单元入口（认证原export/proof环境），独立Python比较stream_predictions.csv和原source/predictions.csv的全部字段/数值，原1e−12预算不变；再原run_episode loader逐SHA验证原source/export/proof/GNSS，只替换binary路径，五scene顺序实际运行，每个新output必须不存在。原ObservedCoarseRecovery测试名保持以复用loader，不冒称父binary。原五数据均完整30s，未到原.5m TestHeight仍计未完成。

实际文件沿父whole-case manifest封存，增量必须保留所有base。独立验收增加新stream时间/一般机会：源身份、全部20原端点、精确覆盖集合、非资格/H0拒绝、原球和必要gap宽；new API包含update/predict/build，另保存事件/plant结束边界。所有FAIL、未见/延迟/像素上游/owner/NMPC和首次接触未完成项保持。交付前新空目录按此配方构建并验证；对父530个原src文件逐SHA检查，相关回归按实际改动执行，不冒称本轮colcon。

可直接复现配置与构建（先按父索引复原独立依赖及同SHA的input_contracts；新目录必须不存在）：

```bash
export TMPDIR=/run/user/1000 PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export CONTACT_STREAM_BUILD=/run/user/1000/contact_streamed_observation_20261016/reproduce
python3 -B build/contact_streamed_observation_20261016/configure_document_reproduce.py
cmake --build "$CONTACT_STREAM_BUILD" --target streamed_observation_test streamed_estimator_regression -j2
```

原输入必须先由父档案还原并逐SHA核验。设置CONTACT_SOURCE、CONTACT_EXPORT、CONTACT_PROOF、CONTACT_GNSS、CONTACT_GNSS_MANIFEST分别指向原development source、export、c70fab…proof、240dcf…GNSS及父gnss_source_manifest_final.json；不能另生成或重拟合。然后：

```bash
python3 -B build/contact_streamed_observation_20261016/run_source_units.py \
  --source "$CONTACT_SOURCE" --export "$CONTACT_EXPORT" --proof "$CONTACT_PROOF" \
  --gnss "$CONTACT_GNSS" --gnss-manifest "$CONTACT_GNSS_MANIFEST" --scene 0 \
  --binary "$CONTACT_STREAM_BUILD/runtime/streamed_observation_test" \
  --output "$CONTACT_STREAM_BUILD/source_units_actual"
python3 -B src/aruco_precision_landing_cpp/test/contact_streamed_observation_offline/test_streamed_prediction_independent.py \
  --reference "$CONTACT_SOURCE/predictions.csv" \
  --actual "$CONTACT_STREAM_BUILD/source_units_actual/stream_predictions.csv" \
  --output "$CONTACT_STREAM_BUILD/prediction_independent.json"
"$CONTACT_STREAM_BUILD/streamed_estimator_regression"
```

实际任务用同一loader参数，将入口替换为RUN/run_episode.py，output改为新的scene目录；--scene为0..4，每个任务都需实际二进制/输入SHA及独立重放。空目录复现至少实际执行静态完整30s，不能只编译或用全帧单测代替实际控制。全五主任务另外逐案完整恢复，再从恢复副本执行新period checker及原全量数学的逐字节身份/粗恢复独立检查。
