# 滤波位置截距对照构建与验证

RUN=build/contact_filtered_intercept_ablation_20261016。先读同名理论/AGENTS/SYSTEM14.66和父索引。冻结父索引、理论、构建、原估计器/stream/旧raw候选及Git保护项SHA后再实现。只新增test/contact_filtered_intercept_ablation_offline普通C++17/Eigen/GTest模块，不修改原production/stream/统计proof或冻结数据。

新CMake继承streamed_observation parent，继续使用原coarse_recovery/input_contracts的固定-D选项和原profile_manifest；两个空目录build/reproduce编译filtered_intercept_test、streamed_observation_test、streamed_estimator_regression。原GCC11/CMake3.22/GTest/Eigen/Python3/NumPy/Matplotlib与原OSQP/acados依赖不变，保存完整argv/编译依赖/链接/实际ELF。OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1，TMPDIR=/run/user/1000，PYTHONDONTWRITEBYTECODE=1。

先数学/异常测试与原3005帧全量对照，再固定两次完整development计算，不与构建/压缩/大独立任务并行。输出新candidate_predictions.csv与intercept_trace.csv及GTest/进程记录，共6文件；原baseline读父已认证CSV，不生成/修改旧文件。trace阶段时间在原stream开始前计，through_output包含同步CSV/trace，最后自身成本字段/换行在采样后；loader/进程startup另计，不冒称controller或完整上游50ms资格。

原6个proof_inputs按父manifest/archive全量实际恢复到新RUN；新两6文件case literal base+delta完整封存，逐成员实际写出/fsync/重读后再次全量同时恢复。独立Python不导入C++helper，从恢复的原KF current位置重算全部队列/系数/shift，核全部预测与未改的列、原支持/失效和四通道开发误差。新候选H0/NOT_CALIBRATED，在事前双max门判断去留；失败显式exit1、全部输入/输出/旧FAIL保留，不额外搜索或改门。

相关原stream3/投影1/估计器11两套、独立后新数学，以及AGENTS要求的父隔离三包build/test/test-result保存命令/XML/退出码。旧6个缺失恢复cache仍按14.65恢复plan；另7个恢复缓存已与canonical共用inode，路径/全字节/SHA/receipt保持，只能按不可变证据读取，不原地写；需要独立副本用父split_shared_restore.py，新实验始终新目录。

交付同步SYSTEM/NEXT/HANDOFF/两个README/OPERATIONS，封存当前源/依赖/ELF/数据/全部日志与SHA，实际恢复并独立复核索引；不stage/commit/push。当前HOME约1.1GB，使用父输入档案与有界恢复，不能删除原canonical/FAIL/档案。完整目标不以本开发对照替代。

首份build_primary exit2来自同一源码行放了多个GTest异常宏，导致__LINE__生成标签冲突；before_build_fix保留原测试源码/错误日志。只将这些宏拆到独立行，不改算法或验收。第二份构建也在修复前读到旧测试行并保留同一exit2；两份分别以build_primary_fixed/build_reproduced_fixed补齐，未运行开发候选前修复；最终源/ELF按成功构建快照核验。

实际工具链见toolchain_verified.json；配置/编译/链接精确argv和每步环境/退出码/日志SHA均在RUN。以下是已执行记录，复现须复制辅助脚本至新空RUN、先按父档案恢复完整原source/export/proof并核其SHA，禁止覆盖本次证据；新6文件proof_inputs仅用于独立数学，不替代C++ loader所需的完整原export。

```bash
RUN=build/contact_filtered_intercept_ablation_20261016
export TMPDIR=/run/user/1000 PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 "$RUN/configure.py" build
cmake --build "$RUN/build" --target filtered_intercept_test streamed_observation_test streamed_estimator_regression -j2
python3 "$RUN/configure.py" reproduce
cmake --build "$RUN/reproduce" --target filtered_intercept_test streamed_observation_test streamed_estimator_regression -j2
python3 "$RUN/prepare_inputs.py"
python3 "$RUN/run_development.py" build
python3 "$RUN/run_development.py" reproduce
python3 "$RUN/seal_restore_replay.py"
python3 "$RUN/apply_development_gate.py"
```

当前源码宏拆行修复后的实际成功命令为build_primary_fixed/build_reproduced_fixed（初次两exit2不覆盖）。完整开发数据只执行事前固定两次；Source loader先逐SHA校验父source/export/derived proof，拟合不读profile。输入封存引用父相同字节成员，仍实际逐成员写出和完整同时恢复；两新输出各6文件同样保存base/delta及实际恢复凭证。

独立读者只从恢复的原KF current p和status/available重建相同历史/QR/shift，严格核原v/a/q/w/alpha、57545行位置、支持/invalid、3005行H0及全部成本，GT解析式只用于开发误差。当前两项max门均失败，accuracy gate exit1，未开始新cal/test或controller。related_regression正确使用DeckMotionEstimatorTest.*，两套4+11和独立后5通过；根三包791 tests复用父隔离prefix。新模型H0、全离线目标ACTIVE，原球/原门及全部FAIL保持。
