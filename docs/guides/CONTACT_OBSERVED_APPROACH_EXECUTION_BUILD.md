# 观测接近的独立离线构建

日期2026-10-14。仅 test-only proposed，所有运行禁令保持，不stage/commit/push。先读[合同](../reference/CONTACT_OBSERVED_APPROACH_EXECUTION.md)。

依赖复用原 ROS Humble/Eigen/GTest/Python NumPy/PyYAML、已SHA登记的PX4 PositionControl/AttitudeControl、OSQP1.0.0/OsqpEigen0.11.2、acados及原generated FULL；不新增依赖。source/export/proof 输入复用 `CONTACT_CONTROLLER_PREDICTION_INPUT_BUILD.md` 的完整认证与封存恢复，不手工重造CSV。工具链/源pin从原 common 配置继承，新的构建在独立目录、输出不可覆盖。

```
python3 test/contact_observed_approach_offline/configure.py --previous-config <原configure.process.json> --build <新目录>
cmake --build <新目录> --target observed_approach_test -j2
python3 test/contact_observed_approach_offline/run_observed_approach.py --source <development-source> --export <development-export> --proof <原derived_development_proof.json> --binary <新runtime/observed_approach_test> --output <新actual>
python3 test/contact_observed_approach_offline/test_observed_approach_independent.py --export <development-export> --actual <新actual> --output <新independent.json>
python3 test/contact_observed_approach_offline/test_observed_approach_signal_independent.py --export <development-export> --actual <新actual> --output <新signal_independent.json>
```

以上命令从包根 `src/aruco_precision_landing_cpp` 执行，配置脚本继承完整原-D依赖路径；新日志记录解析后的绝对argv/env/exit与binary SHA。结果目录不存在才运行。actual 无ROS发布、解锁或SITL调用。

按合同检查五源、原初态、原球和物理参数、所有原源拒绝和长丢帧、完整/前缀失败、command前50ms门与全部结束计时、实际执行和独立连续39/42与积分、bootstrap单独标注、无cached越期。新unit非平凡分支必测；baseline/native/rollout等直接相关回归使用同构建。按AGENTS另运行全新目录colcon build/test/test-result，先审计所有_test$为无publisher/system/fork的纯C++入口，排除Python/launch/flight；参考RUN/package_required_tasks.py的完整setup/argv/环境与safe_package_audit.json。33原package targets与新proposed两test分别报告，不混同计数；保留所有旧baseline/ideal-double FAIL。

新源码/CMake/protocol/config/源SHA、actual和独立输出及所有FAIL归新RUN封存，并实际完整恢复逐SHA核验。报告只叙述实际范围，SYSTEM写事实，NEXT只保留未完任务。不得以编译/unit替代五实际任务或宣称ACHIEVED。统计上游生成和执行API边界分开；本控制API未包括此前封存的传感器/estimator/export生成耗时。
