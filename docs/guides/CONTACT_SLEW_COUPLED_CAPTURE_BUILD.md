# 跨步slew必要捕获离线构建

先读[理论/I/O](../reference/CONTACT_SLEW_COUPLED_CAPTURE.md)、[报告/限制](../results/CONTACT_SLEW_COUPLED_CAPTURE_VALIDATION.md)、[索引](../results/CONTACT_SLEW_COUPLED_CAPTURE_EVIDENCE_INDEX.json)及AGENTS。只ROS-free离线，不stage/commit/push，所有运行禁令保持。

GCC11/CMake3.22/C++17/Eigen/GTest、固定acados43354449192aa51557abda37d1bc17d907077354及原HPIPM/BLASFEO不变；当前共同约束TRACKING生成库SHA3efd995ccd4657b0e1015d3703bf2e7e982aeaf4c2c3a3199b6bdbbe4874d50f，必须绑定原72点preflight，canonical/math生成器和39/42等门不改。SciPy1.8仅已安装的离线定位工具，不是生产或新增测试依赖；独立资格读者只用标准库Decimal/Fraction与已有轨迹数学依赖。

RUN build/contact_slew_coupled_capture_20261015，真实完整命令/env/cwd在*.command.json，退出码在*.exit.json、日志*.log。before/after配置从前轮fixed_configure_args.json继承，只换新空-B；当前test/contact_common_objective_offline入口生成原121 header并校验库/preflight。原before实际完整队列须先记录N9/N8断言FAIL，再改共享helper，after新空Release构建contact_common_objective_test并运行contact_common_objective_ordered_test。输出不能重用旧cases，首次验收不带采集器且不与编译/压缩并行。

依次验证：
1. after_ordered_actual，原117 Bound保持、4必要排除无backend；保存每次完整API样本而非只报平均。
2. after_independent_trajectory_actual，以原frozen_v2/tracking_only逐SHA核输入/实际previous，完整轨迹/39/42/strict gap/lower/coverage/4N曲率重放；prior117_witness_identity_actual从前轮持久完整矩阵档案核初值、primal/dual/lower完全同一。
3. contact_frozen_history_test的OriginalN6ThroughN9MustBeExcludedBeforeBackend与AllOriginalInputsAndExpandedBallsKeepConservativeBounds。最终guard_input_bounds_actual只导出真实guard准备后的末态球/全部121界；test_coupled_reference.py --frozen ... --bounds ... --output 新文件进行70位Decimal和243个精确小顶点比较，actual_guard_four_separations_identical.json再核与原ordered四分离逐位相同。首轮手工末态球探针单独保留，不作为实际guard输入。
4. 原9 C++targets/201 GTest与3 Python相关回归。独立reachability及frozen history读者读取新coupled公式；原stagewise CLI只重放旧算法/旧档案。旧reader先FAIL后修正，所有原日志不覆盖。
5. mission新空common mission构建沿用前轮显式共同任务选项，运行contact_frozen_confirmation_cycle_test。period_focus.py核原tick272 SHA和297完整周期；test_common_mission_reference.py --frozen-confirmation --command-boundary --slew-recovery --general-opportunities验证实际命令/plant/恢复。600源从原持久runtime逐成员实际恢复和新源字节比较，不信赖已归档RAM活路径。
6. 各完整runtime/metadata持久封存，先实际逐成员恢复核SHA再回收自身精确成功副本/编译缓存。相关/mission的大成员在RAM有界恢复，原完整档案在HOME持久fsync；首次HOME恢复ENOSPC空退出JSON及部分成员前缀映射有专门收据，不能把空JSON当退出0。所有索引需递归核旧存储映射，不能依赖RAM跨重启。

完整矩阵采用共同约束三组成本，旧inner消融及全部FAIL保留。当前模块不代替新144矩阵、未见controller、观测粗恢复/异步时延/上游耗时或真正触地/反弹/驻留验收；完整离线GOAL ACTIVE。
