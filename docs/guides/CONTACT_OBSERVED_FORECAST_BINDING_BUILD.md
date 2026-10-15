# 观测forecast绑定修复的复现

2026-10-13，编码前登记。[合同](../reference/CONTACT_OBSERVED_FORECAST_BINDING.md)。只修改共享observed_common_adapter.cpp的一处身份赋值；修复前adapter源码保存，原五source/proof和所有失败不覆写。C++17/GCC11.4/Eigen/GTest与已pin PX4 native/OSQP/原acados/FULL均复用，不增依赖。

ROS-free独立test target复用observed_common_source/contact_window_math；配置继承原cold共同的完整-D（PACKAGE_ROOT/PX4_SOURCE/OSQP prefix/reservation/acados/FULL），runtime指定新空目录。认证run wrapper先逐SHA核proof与完整export再选择ObservedForecastBinding测试，输出目录必须不存在。先old实际FAIL，再一行修复后新空build+actual；保存全部argv/env/exit/log、输入/201point/请求/result/coverage/源码与库SHA。source身份/均值/四球独立重放，不把compile或子solver成功当控制采用。原包/core未变，相关源/接口回归针对实际新adapter构建，不重新开展飞行。

实际复现：RUN/configure.py从原cold共同process.json取完整pin，传新空build/runtime；cmake --build <new-build> --target observed_forecast_binding_test observed_common_source_test -j2。run_observed_common.py --export <checked-original-five-export> --proof <original-derived-proof.json> --binary <new-runtime>/observed_forecast_binding_test --output <new-cases>认证源后仅选择ObservedForecastBinding。独立test_observed_forecast_binding_independent.py --before <immutable-old-failed-cases> --actual <new-cases> --output <new-report>；源4测试与原独立source reader另用新输出路径。所有完整argv/env/exit/log、source/input SHA及一行before/after保留专属RUN，50.026162ms FAIL不能用子solver/raw0替代。
