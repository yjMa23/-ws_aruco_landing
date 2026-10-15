# 模拟观测与独立预测残差构建

先读 [I/O、模型和验收合同](../reference/SYNTHETIC_OBSERVATION_PREDICTION.md)。依赖是已安装 C++17、CMake≥3.16、Eigen3、GTest、系统 Python3 和 NumPy；没有新增依赖。无需 ROS、PX4 或 Gazebo 运行。

使用唯一新输出目录，不覆盖历史 RUN：

```bash
TASK_ROOT=/home/j/ws_aruco_landing
TASK_BUILD=$(mktemp -d /tmp/synthetic_prediction.XXXXXX)
cmake -S "$TASK_ROOT/src/aruco_precision_landing_cpp/test/synthetic_prediction_offline" \
  -B "$TASK_BUILD" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build "$TASK_BUILD" -j2
ctest --test-dir "$TASK_BUILD" --output-on-failure -j1
```

CTest 同时运行原 `deck_motion_estimator_test` 和新数据生成/独立重放检查。残差、horizon统计、split身份与 SHA 输出到 dataset 中；test 经验 coverage 是本仿真模型的独立评价，不是 runtime promotion 或真实概率标定。manifest 记录 actual estimator 输出、失效与历史 trusted flag。
