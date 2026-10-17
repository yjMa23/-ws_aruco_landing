# 因果原始位姿拟合离线构建

RUN=build/contact_coherent_translation_fit_20261016。先读同名理论、AGENTS、SYSTEM14.65及父索引。保存父索引/production/原stream/估计器/sole staged SHA与原五development输入/认证proof。原source须通过Source深复制和manifest/source SHA校验；未读取cal/test，不改变任何原数据或统计artifact。

实现落点仅test/contact_coherent_translation_fit_offline：独立TranslationFit与wrapper，复用原streamed_observation和原config2门，不修改其实现；GTest导出两个完整CSV（base/new）及样本/系数/计时原始记录。C++17/Eigen3/原GTest/Python3/NumPy依赖沿用父配置，无新依赖。两空目录通过add_subdirectory继承streamed模块，只编译新单元及相关stream/estimator targets；原固定-D argv从coarse_recovery/input_contracts读取，保存当前配置/编译/链接与实际ELF。

先普通数学和异常反例，随后同五源的完整3005帧开发重放，两空目录复现并保留全部无效帧。数据只写新目录，拒绝覆盖；完整计时不与构建/压缩/大独立任务并行。新模型H0/NOT_CALIBRATED不得伪标旧proof合格，所有控制/plant/旧捕获门/球不变。没有actual controller任务，不冒称本次完成真实采用或上游时限。

按base+delta literal完整封存输入、两个均值CSV、全部拟合系数/原接纳/耗时后，实际写出/fsync/重读核SHA再完整恢复；独立Python只从恢复后的观测/系数/输出重建，不导入C++helper。保存全部逐点四通道误差及每运动/τ/支持与失败统计，按理论中两项max门决定开发候选去留。失败也必须完整封存，不迭代改门或只保留变好场景。

相关原stream 3、投影1、估计器11与原新数学测试均保存XML。根包按AGENTS两个setup后复用已隔离prefix执行build/test/test-result，记录prefix复用。最后同步SYSTEM/NEXT/HANDOFF/两个README和OPERATIONS，保存依赖/源/ELF/metadata与所有父档案SHA，独立复核当前索引后方可交付；不stage/commit/push。当前HOME空间较小，优先复用已验证共享输入，按容量安排有界恢复，不能删除canonical/FAIL或假设RAM永久存在。

实际工具链/参数记录见toolchain_verified.json、两份*_configure_argv.json及每步.command/.exit/.log。以下为已执行命令；复现应复制RUN辅助脚本到新空目录并保持原source/proof SHA，禁止覆盖本次证据。

```bash
RUN=build/contact_coherent_translation_fit_20261016
export TMPDIR=/run/user/1000 PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 "$RUN/configure.py" build
cmake --build "$RUN/build" --target coherent_translation_test streamed_observation_test streamed_estimator_regression -j2
python3 "$RUN/configure.py" reproduce
cmake --build "$RUN/reproduce" --target coherent_translation_test streamed_observation_test streamed_estimator_regression -j2
python3 "$RUN/prepare_inputs.py"
python3 "$RUN/run_development.py" build
python3 "$RUN/run_development.py" reproduce
python3 "$RUN/seal_restore_replay.py"
python3 "$RUN/apply_development_gate.py"
```

首次完整开发重放之前补充了through_output_s列，两份此前源码/ELF保存在before_output_cost，实际最终测试所用重建命令为build_*_output_cost.command.json。时间从该帧stream.next之前至base/candidate/trace字段写出后采样；自身最后成本字段/换行在采样之后。原Source全量装载在帧边界之外，实际binary进程耗时包含装载；这些纯模型数据未冒称controller时限。

新候选CSV中的legacy_horizon/legacy_trusted是原base诊断字段，不是新模型资格，独立trace恒H=0/NOT_CALIBRATED，候选DTO没有原联合proof/球。独立读者从恢复的source_proof.json硬绑定四个原development输入SHA，读取6输入/7输出完整恢复receipt，逐原接纳样本NumPy重算，不导入C++helper。开发accuracy gate不通过时显式exit1并保留，不给候选新cal/test/H1。

回归套件名为DeckMotionEstimatorTest.*；原错误DeckMotionEstimator.*选中0项的XML/exit1保持，related_remaining.py只补正确套件和第二份相关回归。相关原stream完整3005帧测试已含姿态/旧预测污染/clock反例。独立后5数学、根三包791结果与原prefix复用命令另存。当前两项开发误差门均失败，候选仅作为研究失败证据保留，现有控制器不改，GOAL ACTIVE。
