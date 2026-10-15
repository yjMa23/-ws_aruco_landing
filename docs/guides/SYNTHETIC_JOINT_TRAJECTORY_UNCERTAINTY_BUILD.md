# 仿真联合网格轨迹资格构建

先读 [协议/假设/冻结预算/验收](../reference/SYNTHETIC_JOINT_TRAJECTORY_UNCERTAINTY.md)。仅复用已安装 C++17/CMake/Eigen3/GTest、系统 Python3/NumPy，没有新增依赖或 ROS/PX4/Gazebo 运行。

```bash
TASK_ROOT=/home/j/ws_aruco_landing
TASK_BUILD=$(mktemp -d /var/tmp/synthetic_joint_uncertainty.XXXXXX)
cmake -S "$TASK_ROOT/src/aruco_precision_landing_cpp/test/synthetic_joint_uncertainty_offline" \
  -B "$TASK_BUILD" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build "$TASK_BUILD" -j2
ctest --test-dir "$TASK_BUILD" --output-on-failure -R '^(deck_motion_estimator_test|synthetic_joint_uncertainty_math)$' -j1
/usr/bin/python3 "$TASK_ROOT/src/aruco_precision_landing_cpp/test/synthetic_joint_uncertainty_offline/qualify_joint_uncertainty.py" \
  --mode development --binary "$TASK_BUILD/source/synthetic_prediction_dataset" \
  --development /var/tmp/synthetic_observation_prediction_release_20261012/dataset \
  --dataset "$TASK_BUILD/development" --output "$TASK_BUILD/development_freeze.json"
/usr/bin/python3 "$TASK_ROOT/src/aruco_precision_landing_cpp/test/synthetic_joint_uncertainty_offline/qualify_joint_uncertainty.py" \
  --mode prospective --binary "$TASK_BUILD/source/synthetic_prediction_dataset" \
  --freeze "$TASK_BUILD/development_freeze.json" --dataset "$TASK_BUILD/prospective" \
  --output "$TASK_BUILD/independent_joint_uncertainty.json"
```

旧 development 只读，是已封存生成源而不是手工全局状态；先核验其源 config/episodes/observations/predictions/residual SHA，与既有 `build/synthetic_observation_prediction_20261012/independent_release.json` 相同。不读取旧 calibration/test拟合；新测试域在理论中先冻结。一次生成、一次replay、一次新test评价，数据/完整失败保存在新输出目录。新artifact的statistical scope和domain必须由后续新adapter显式校验，不能仅改旧guard枚举或real_H制造资格。
