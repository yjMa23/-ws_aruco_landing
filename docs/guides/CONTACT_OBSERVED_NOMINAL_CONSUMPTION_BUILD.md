# 同源估计均值名义消费的构建与验收

2026-10-13，编码前登记。[用途合同](../reference/CONTACT_OBSERVED_NOMINAL_CONSUMPTION.md)及[调用者审计](../results/CONTACT_OBSERVED_NOMINAL_INTERFACE_AUDIT.md)明确输入、假设与验收。复用现C++17/GCC11.4、Eigen/GTest、Python/NumPy、原acados及已封存FULL库，不增依赖。

修改范围为guard的purpose/输出身份及源验证后的effective误差，candidate的purpose/witness与必要条件，general/delay/observed callback的用途透传。原源loader/统计artifact/21节点数学/原baseline/参数与门不改；未知或未注册用途仍拒绝。必要输出身份进入序列化和独立参考，不能只加枚举不更新调用者。

新增ROS-free test/contact_observed_nominal_offline，以原observed source和simulation-joint test fixture构建；新空Release/compile_commands目录，显式原ACADOS_PREFIX/TERMINAL_LANDING_DIR及reservation配置。先实际源接纳/用途差异/负例，再同源实际candidate与独立数学重放；每个失败有独占目录，不覆盖已有FAIL。保存完整argv/env/exit/log/source/library/input SHA。

相关回归覆盖guard、Full source9、general/window/owner/rollout/candidate与delay；公开core有变化后新snapshot安全33目标571。未修改的terminal22独立证据以实际原30编译单元/662依赖SHA等价核对复用，不重跑不扩大资格；新用途单独实际求解及完整独立coverage验收。采样完整50ms边界时暂停压缩/构建/重重放，不以solver单调用或测试通过代替共同任务交付。编码前版本另存RUN；实际新模块结论见[验收](../results/CONTACT_OBSERVED_NOMINAL_CONSUMPTION_VALIDATION.md)，不以Bound掩盖50ms FAIL。

## 本轮实际复现

全部argv/env/exit/log SHA保存在RUN同名process/result/log；每次换新空build与输出路径，禁止覆盖旧FAIL。标准源fixture为既有first_actual_dense.csv，SHA9de1a7ad3b484e340d06b24374bcf32cbcc17fb724dcf3edcc4efc8f0b14c54f，来源校验记录为旧消费RUN/persistent_first_actual_fixture.json。原proof必须SHA bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b。

```text
cmake -S src/aruco_precision_landing_cpp/test/contact_observed_nominal_offline -B <new-build>
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
  -DPython3_EXECUTABLE=/usr/bin/python3 -DCONTACT_CANDIDATE_RESERVATION=ON
  -DACADOS_PREFIX=<pinned-acados> -DTERMINAL_LANDING_DIR=<sealed-FULL-generated>
cmake --build <new-build> -j2
env CONTACT_JOINT_FIRST_ACTUAL_DENSE=<checked-first-dense>
  ctest --test-dir <new-build> -R '^contact_observed_nominal_test$' --output-on-failure
python3 src/aruco_precision_landing_cpp/test/contact_observed_nominal_offline/test_observed_nominal_independent.py
  --cases <new-build>/cases --source <checked-first-dense> --output <new-report>
```

共同五任务secondary源入口为test/contact_observed_nominal_offline/common；设置OBSERVED_RUNTIME_DIR=<new-runtime>、PACKAGE_ROOT=<package>、原PX4_SOURCE及CMAKE_PREFIX_PATH=<pinned-osqp1.0.0/OsqpEigen0.11.2>，并传上述acados/FULL及原共同选项。本轮精确完整配置在RUN/common_clean_configure_complete.log及configure_common.py；原PX4 HEAD2ba5840a19ab00f92ce66ee5c09060745d3c6725和冻结profile检验不可跳过，参数完整来自既有cold-common configure.process.json。COMMON_CONTINUE_AFTER_RECOVERY=OFF，此任务未到terminal。运行run_observed_common.py（先auth export/proof/hash）--binary <new-runtime>/observed_nominal_common_test --output <new-cases>；它仅选择ObservedNominalMission。独立reader test_observed_common_independent.py加--observed-nominal及--build <new-common-build>/observed、同export/新cases/新output。原Full默认reader协议不改，另用原档案恢复cases回归。

包按AGENTS原ROS/Humble/px4_msgs setup及显式pinned OSQP后，新空colcon symlink-install/Release/compile_commands；先审计33纯C++目标并验证实际CTest选择逐名一致，随后colcon test -R _test$与test-result。本轮详细命令与选择在RUN/package_required_tasks.py、package_ctest_selected.json及package_required_build/test/results记录，不运行launch/飞行或业务Python。
