# 恢复后同请求冷初始化复现

2026-10-14。先读[合同](../reference/CONTACT_RECOMMIT_COLD_INITIALIZATION.md)，只运行ROS-free offline测试。

依赖沿原recommit/window/math/terminal snapshot的Eigen/GTest/GCC11.4/acados pinned v0.4.0/FULL generated库与同PX4/OSQP pins，不升级。新独立构建使用原完整-D配置的PACKAGE_ROOT/ACADOS_PREFIX/TERMINAL_LANDING_DIR等，记录实际argv、环境、退出/log/SHA；原档案与输入不可覆盖。

```
python3 build/contact_recommit_cold_initialization_20261014/restore_original_requests.py
cmake -S src/aruco_precision_landing_cpp/test/contact_recommit_cold_offline -B <新空build> <原记录的全部-D依赖参数>
cmake --build <新build> --target recommit_cold_test -j2
```

配置时先按SHA恢复完成manifest验证，再由emit_original_requests.py只读导出全部实际prepared/outer请求及lower，不改输入或补future。新binary在新空output目录运行，输出MERIT/FIXED实际两组，比较原request和真实initial、失败末态禁止复用。配置/emit错漏必须保留失败，不更改原JSON。后续策略实现与共同任务命令按实测结果补全，不能只把此处命令运行到compile就称交付。

相同physics/39/42/原误差球/时域/30s预算/完整50ms、原warm contract和独立数学门必须验证。最后按照AGENTS独立安全colcon build/test/test-result并逐目标确认无ROS发布/flight启动。全过程实际命令/源码/依赖与输入SHA、所有FAIL、完整actual/独立/计时归新RUN，标准archive实际完整恢复逐SHA。SITL/在线/正式采集/实机仍禁，GOAL ACTIVE。

追加已实现协议：目标recommit_cold_test分别在新目录运行RecommitCold.*及RecommitColdBoundary.*；目标recommit_outer_test运行RecommitOriginalOuter.*，须从原source_time构造201节点并为offset1按原球传播，不能用future request time替换origin。两个test_recommit_*_independent.py复核nominal与outer，所需identity/sources/actual路径和完整参数见RUN。

共同执行按原configure_validation.result.json的全部依赖/continue/delayed flags加CONTACT_COMMON_RECORD_TERMINATION_PERIODS=ON，全新PACKAGE_ROOT和PIRMPC原manifest；ctest只选contact_common_recommit_test，再直接原test_recommit_reference.py --build <新build> --prior-cases <原SHA source恢复目录> --output <新报告>。原30s/20points/WAIT/RECOVER等不改。安全colcon照RUN/package_required_tasks.py完整setup与33-target audit执行。低层terminal22按原current_regression_configure参数、全部工作目录改为新owned路径，运行环境须含LD_LIBRARY_PATH=<原acados-prefix>/lib，保存配置失配/缺环境所有FAIL。源码/依赖pins和完整实际解析argv都在专属RUN，不能复写旧fixture/输出。

## 持久证据恢复

主差异档案、package和首次失败的不完整压缩件位于 `/var/tmp/contact_recommit_cold_initialization_evidence_20261014`，准确SHA与依赖见[实际报告](../results/CONTACT_RECOMMIT_COLD_INITIALIZATION_VALIDATION.md)。必须同时保留原 `/var/tmp/contact_simulation_joint_consumption_20261013_raw_evidence.tar.xz`（SHA93638d...）。差异manifest按完整路径/字节/SHA记录所有payload、内部别名及原归档成员引用，恢复器实际逐文件校验，拒绝已有目标目录和不相等归档；不会使用tar的任意路径解包。

```text
python3 build/contact_recommit_cold_initialization_20261014/delta_archive.py restore --destination /absolute/new-empty-evidence-directory
```

目的目录需不存在且有至少2.74GB数据空间及目录开销。该命令保留全部 `raw/`、`run/` 文件和恢复验证记录；不可把首次失败partial当完整归档使用。本次实际执行的是不带destination的逐文件写入/fsync/重读SHA验证：12316逻辑文件全部通过，但未同时在一个目录保留全量。完整保留分支本次未作全量同时恢复测试。package同样实际逐文件验证1112文件。新完整复现必须用新build/output路径，解析后的原argv/env/exit/log、源码、原/新FAIL及固定输入都在RUN和归档中，不覆盖历史结果。
