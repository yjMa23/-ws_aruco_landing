# 当前严格见证选择构建

先读CONTACT_CURRENT_WITNESS_CHOICE，理论先于代码。共享改动仅test/contact_demand_witness_offline/backend.cpp/.hpp与对应单元；不改WitnessBank/物理P/原solver profile/持久current_ready与support_current。新增test/contact_current_witness_offline用于完整P回归、有限pair probe和独立读者，复用上一cohort的CPJ/数学原语。

GCC11.4/C++17、CMake3.22、Eigen3、GTest1.11、nlohmann_json3.10.5、原pinned HPIPM/BLASFEO、Python3.10；后置旧回归NumPy1.21.5/mpmath1.3.0，不新增依赖。RUN=build/contact_current_witness_20261024，CACHE=/var/tmp/aruco_current_witness_20261024；所有构建、隔离源及冻结副本/原始输入输出放CACHE。retained_evidence永久保留，RUN仅日志/索引/摘要。源码盘空间小，不把大树/ELF复制进源码盘，不删旧证据。

仓库根：
```bash
CACHE=/var/tmp/aruco_current_witness_20261024
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_current_witness_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
```

先只写共享新合成用例，在旧Backend构建并固定预期FAIL；保存源/输出，再最小修正、跑全链旧源/异常/时钟/证书测试。新夹具回归从上一19324B真实反例读取，明确Mock，物理全P不删行；仅加重复box适配原回调布局，不将归档回调接入真实probe。新pair执行输入白名单只含原P、两个q及常数/身份，不含旧point/dual/phase。独立Fraction和整数读者重核原行/box、候选来源、原strict/numeric、非负残差和最终gap；两复制源报告一致。

空复制树严格同命令隔离构建和新单元，全部旧cohort及owner/传输/持久方向/批量/按需/初始化/原持久/日志读者回归、全仓三包791（原ROS/OSQP环境），不启动节点。前置合格后冻结源码/ELF/库/输入/SHA，唯一新pair；完整启动/解析/构造/候选核验/所有上界下界/输出及慢样本全保留。原6进程36组STOP不重跑。结果与原历史分开，更新SYSTEM/NEXT/HANDOFF/两README/OPERATIONS，精确本地提交；不push，不提交CSV/build/install/log/大型原始证据。

新最终Python验证：
```bash
export WITNESS_BUILD="$CACHE/development"
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_current_witness_offline -p 'test_*.py'
```

实际新pair已正常结束并锁定run_pair.py CLI，不重跑。只读verify_witness.py使用--root/--input/--actual/--output，verify_integer.py使用--input/--actual/--output；audit_taylor_ceiling.py按其独立BUILD重核原z六组564及200cell，无新native。最终22CTest/213GTest/21Python两树及全仓791通过，全部实际/读者终态。旧CMake作用域、Python通名导入及磁盘满空报告原失败均保留；独立只读delivery报告/冻结执行树与原始证据在外置retained_evidence，RUN仅索引。完整源/窗口/命令接触未获资格，详情VALIDATION/EVIDENCE_INDEX。
