# 当前可行基原始回退必要开发构建合同

实施前读[唯一差分/数学边界/固定必要门与停止](../reference/CONTACT_FEASIBLE_BASIS_PRIMAL_FALLBACK.md)。依赖沿CONTACT_CAUSAL_COST_DIAGNOSTIC_BUILD和原QuerySlot：C++17/GCC11.4/CMake3.22/Eigen3.4/GTest1.11/nlohmann3.10.5、pinned HPIPM/BLASFEO、原独立Fraction/mpmath读者，无新包。

精准修改test/contact_query_slot_offline/query_slot.hpp/.cpp支持显式默认false实验参数；已有Session/prepare接口可复用，不新建池/缓存架构或改原pivot数学。新test/contact_feasible_basis_primal_offline承载原始/对偶差分单元、同P原193方向成对probe、严格证书/成本读者和小反例。原共享默认路径、源/安全门和旧所有probe必须回归，所有被选/未选支路及RHS/append后检查开销均记录。

RUN=build/contact_feasible_basis_primal_20261025→/var/tmp/aruco_feasible_basis_primal_20261025/retained_evidence/run_index；全部大源码/构建/冻结/实际/基线外置保留。先2/7维差分及异常/错P/FP/原solver失败/超时/输出源标识、原全部旧源安全门、两树空复制构建/原791。然后原物理P与当前basis_direction精确绑定2738方向，冻结源/ELF/库/input/flags及旧保护身份后唯一成对原语事务；不使用档案基/旧dual/点，cold两模式同状态，完整25/450ms/50%native及原1e−9/全部输入/证书门全过才允许再冻因果源集成。

原193成对事务的系数方向在最终current P上，明确不同于实际cap前旧RHS，不把它当新的251源或与旧warm290直接比性能。源新P的全部物理推导、完整源50ms/初始化/长失效恢复、共同参考连续新窗/真实延迟可用长度/可达性及控制实际接触闭环仍独立验收。任何失败STOP，不调槽/方向/检查次数/秩/精度/线程/门或重跑；同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION/EVIDENCE_INDEX，精确本地提交不push，保留所有原证据。

当前仅事前合同，尚未实现/执行，完整离线目标未完成。

## 已执行与复现边界（2026-10-25）

当前实现/唯一真实实验已经完成并STOP，结果以CONTACT_FEASIBLE_BASIS_PRIMAL_FALLBACK_VALIDATION为准。上面的“仅事前合同”是冻结时状态，不是当前事实；不得重复固定真实事务。当前可复现构建、单元与只读证书核验，原冻结可执行代码仅作证据。

依赖及实际两树配置：

```bash
export HPIPM_PREFIX="$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados"
export LD_LIBRARY_PATH="$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}"
export PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
# TEST_SOURCE 是完整contact*目录的两份独立副本之一，CACHE_DIR为外置空构建目录。
cmake -S "$TEST_SOURCE/contact_feasible_basis_primal_offline" -B "$CACHE_DIR" -DHPIPM_PREFIX="$HPIPM_PREFIX"
cmake --build "$CACHE_DIR" -j2
ctest --test-dir "$CACHE_DIR" --output-on-failure
python3 -m unittest discover -s "$TEST_SOURCE/contact_feasible_basis_primal_offline" -v
```

预期35CTest/340GTest和14Python。实际development_source与isolated_source各复制仓库test/contact*完整内容（排__pycache__/pyc），根依赖support_workspace→owned/equivalent/completed/dual/paired/initial/deferred/purified/positive/physical/chord/witness/cohort/journal/owned_source/persistent_direction/observation/initialization/joint/persistent以及原forest/incremental/reoptimized/cache/native。相同代码的两份probe ELF逐字节相同，GTest带路径的ELF不据此类推。

旧证书和旧源回归完整环境、相对目标路径及逐模块命令在RUN/check_old.py；development与isolated均执行普通和--shared两组，各363/207项零skip。全仓必须先source /opt/ros/humble/setup.bash及原ws_sensor_combined/install/setup.bash，再执行RUN/package_ready/validate.py中保存的colcon命令；791通过。仅构建测试，不启动ROS节点。package首次未加载环境导致导入错误，原失败结果在package/failed_test_results保留。

唯一原真实事务的程序/输入/库/环境命令在RUN/actual_command_runtime_ready.json；此前copyfile漏执行位在execve处失败，0B前缀保存，runtime_ready用copy2建立相同字节副本且验证X_OK后首次执行。原CPU1s和父3s保持，baseline−9/截断、候选649.204558ms、共同前缀36个质量差异全部失败，不能重跑凑齐或挑快。当前run.py入口明确STOP。

只读复核：使用两树read_pair.py --input指向冻结input.json、--actual指向runtime_ready/actual、--output指向新的外置报告。reader_repair版本明确保留截断位置、完整前缀和缺失部分null；数值证书公式/1e−9/成本/预算不改，完整成对pass_math=false。两个报告SHA见EVIDENCE_INDEX。16384B原P/query45夹具仅独立数学回归，不调用LP；所有原流/失败/初冻/后端/慢样本保留。
