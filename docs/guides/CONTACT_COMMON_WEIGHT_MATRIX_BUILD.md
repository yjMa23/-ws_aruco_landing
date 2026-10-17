# 共同约束三组成本完整离线构建与重放

先读[理论/I/O/验收](../reference/CONTACT_COMMON_WEIGHT_MATRIX.md)、[当前报告](../results/CONTACT_COMMON_WEIGHT_MATRIX_VALIDATION.md)、AGENTS及[续接清单](../plans/CONTACT_OFFLINE_COMPLETION_HANDOFF.md)。只做ROS-free离线，不stage/commit/push，原运行禁令和GT边界保持。

RUN为build/contact_common_weight_matrix_20261015；完整参数在configure_plan.json，每条真实命令的argv/cwd/env、退出码与日志分别为*.command.json、*.exit.json、*.log。使用GCC11/CMake3.22/C++17、既有Eigen/GTest/Python/NumPy/PyYAML、原pinned acados/HPIPM/BLASFEO，无新增依赖。生成器旧消融默认行为不改，TRACKING共同约束库必须绑定原72点preflight；FULL/IMPACT复用已核同约束库。

新空构建目录/run/user/1000/contact_common_weight_matrix_20261015/{full,tracking_only,impact_capture_only}只是运行缓存。实际三臂均Release，沿前轮reservation/defer/fresh anchor/fixed-step/recovery/general opportunities/longest horizon/termination recorder/bounded search/cold gap选项，显式COMPACT_SUCCESS_EXPORT=ON、COMMON_CONSTRAINT_PREFLIGHT指向对应原资格文件。COMPACT要求DEFER；preflight必须pass/common flag/实际库SHA一致，三类错配置都有真实非零拒绝日志。不要覆盖旧cases或使用重复择快。

执行顺序：

1. move_units_actual与move_unit_reference_actual检查返回诊断所有权转移、外raw0拒绝/早期raw4保留、原对象与所有其它字段不变；完整/compact两个move_confirmation实际原任务及两种独立读者逐项核同。首次dense tick271实际deadline FAIL保持原样，不作为同一性PASS。
2. 各臂原contact_common_mission_test一次实际运行全部6×8任务，时间试验不并行其它实验、构建或压缩；库/源/门/实际previous及实际donor保持原版本。每个原输入队列和全部旧FAIL保留。
3. test_common_mission_reference.py --build <arm> --output <新文件> --command-boundary --slew-recovery --general-opportunities独立核所有3600源/723600点和真实执行。test_common_retention_reference.py只在保留矩阵范围重建4N谱，其余成功副本只核标量；不能外推全事件全矩阵。audit_matrix.py检查每tick唯一覆盖并输出全部period/window/solver/backend/各attempt样本；verify_baseline.py实际读取51份原始baseline输出核同；collect_failures.py冻结所有真实非Bound请求及有序原历史索引。
4. seal.py <arm> <arm>封存每臂完整运行目录，持久档案fsync，逐成员在RAM真实写出/fsync/重读SHA。它是有界逐成员恢复，不代表所有数据同时解包。所有FAIL和完整轨迹均在持久档案；仅在全部独立读者、baseline比较与恢复收据通过后，reclaim_steps.py回收此次RAM大steps副本。每个源/request、求解FAIL矩阵、events/summary仍原位。恢复完整目录可在空间充足的新目录解包对应tar.xz，成员前缀就是arm/；以payload manifest逐文件核SHA，绝不能覆盖旧FAIL目录。
5. 共同源与冻结baseline跨三组比较；输出144任务指标、全部计时样本与原始失败分类，再同步SYSTEM/NEXT、两README、OPERATIONS及handoff。实际二进制、对象、依赖和动态库SHA保存到binary_object_dependency_manifest.json，最终metadata/source另封存、实际恢复；索引与自身seal日志另存以免循环hash。

历史.o/.a与ELF派生重复缓存都先封存并实际恢复，再按原路径→SHA成员映射回收；不涉及源码、原baseline输出或历史FAIL。ELF恢复按own_prior_elf_manifest.json的member/原path/mode执行，编译缓存恢复按own_compiled_cache_manifest.json原路径执行；所有payload在本RUN持久档案，RAM不是唯一证据。

范围仅已见开发域的共同输入/执行模型、共同约束三组成本及原方法消融；旧inner约束消融另保留。接触前terminal/恢复结束不代表着陆成功；真实H/WCET/安全概率均未qualified，完整目标保持GOAL ACTIVE。剩余验收统一见NEXT §10。

本轮补充：nominal_candidate_reference.py从各自完整持久档案读取全部actual accepted witness，默认无显式lower按源码清零；不依赖已回收的RAM成功副本。新恢复读者用--bounded-search-from-start且要求实际CMakeCache=ON，旧默认不改；恢复view的cache symlink见related_reader_view_delta档案。原I/O失败与新完整执行的比较只允许已证实的原scene2未flush流精确字节前缀，完整旧流必须完全相同。旧部分档案/工具与错误期望不覆盖。

隔离包检查按package_build_command.json及package_test_command.json，source /opt/ros/humble/setup.bash和ws_sensor_combined/install/setup.bash，显式固定OSQP1.0/OsqpEigen0.11.2/px4_msgs前缀及Release/Python3，--base-paths和--packages-select仅aruco_precision_landing_cpp，--symlink-install到新独立/dev/shm目录。33个C++ _test$与colcon test-result604项实际通过；未称全部workspace或所有Python CTest通过。没有启动ROS/PX4/Gazebo。package_checks档案保留原build/install symlink与所有原log/XML；重跑须按记录在新目录重新构建，不能把旧绝对symlink当可移植安装。
