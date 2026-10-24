# 模型owner隔离构建合同

先读CONTACT_OWNED_SOURCE。共享修改限persistent_axis新增显式Ownership及局部输出封装，默认行为保持。新test/contact_owned_source_offline含严格owner合并器、普通GTest、独立进程worker/时钟协调及只读原P/稀疏证书/全时钟读者。复用原Builder、Support、CurrentStateTaylor、Frame及按需Backend，不新增solver/profile或线程化原生库。

编译环境沿GCC11.4/C++17/CMake3.22/Eigen3.4/GTest1.11/nlohmann3.10.5/OpenSSL3/Python3.10，pinned HPIPM/BLASFEO；显式HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados、LD_LIBRARY_PATH=$HPIPM_PREFIX/lib，Release O2/Wall/Wextra/Werror/禁fastmath/FMA。十二worker均单原生线程，独立FP/回调/槽；任何异常都不能发布局部有效全局结果。

RUN build/contact_owned_source_20261024，代码前冻结HEAD/理论/BUILD/共享源。源码盘余量60MiB，新编译缓存置/var/tmp/aruco_owned_source_20261024（根分区余6.7GiB），不删除旧缓存/证据；源码/完整测试日志、实际ELF/flags/link/运行库身份、原始输入/无损输出和最终索引保留本仓RUN。空复制源可用临时编译缓存重建，冻结产物足以不依赖临时obj复现。

先缺API/owner协议和合并失败用例，再实现；新旧普通测试、空复制源及原Python/三包791通过后才一次有限实际协议。保存全部启动/退出/超时/原始输入、初始化/旧帧和发布时钟/模型散列，不重复原固定194或串行670。真实观测→完整父结果50ms和前沿25ms不变，不能只统计worker/核函数。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS与结果索引后按已验收里程碑精确提交，排除CSV/build/install/log/大档案，不push。

实际前澄清：固定十二owner按完整population序号均分，generation随yaw重捕获递增。同一次真实20Hz使用原已见251输入（193前沿+194..250尾部审计阻塞/长失效/重捕获），不在193截断成本，不新增正式资格数据。固定50/25ms门不改，完整raw审计与必要结果时钟分列，原始全部保留。

时钟协调器run.py以原251输入逐帧20Hz发送；先单独prepare.py白名单提取方向元数据，运行端不读原P/点/λ档案。进程startup先记账、无观测预热；每周期49ms工作+1ms发布预留，所有50ms超时保留。原生单线程数通过/proc/PID/task实测。一次actual目录必须不存在，禁止覆盖重跑。

构建与验证命令（在仓库根执行；不启动ROS节点）：
```bash
RUN=build/contact_owned_source_20261024
CACHE=/var/tmp/aruco_owned_source_20261024
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_owned_source_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_owned_source_offline -p 'test_*.py'
```
空复制源：将test整树无缓存复制到CACHE/isolated/source/test，以同样命令构建其contact_owned_source_offline到CACHE/isolated/build并运行19个CTest；新旧Python回归在两树执行。三包原791使用索引中的package_incremental_commands.json和完整ROS/OSQP环境，等效隔离生产树已完整构建，增量检查不启节点。

磁盘实际前处理：源所在/home分区只余50MiB，原194 JSON.xz本身33MiB，251加重复Builder不可保证放下。此次原始实际输入/时钟/无损stdout全部保存在CACHE/retained_evidence/actual，RUN/actual只作索引软链接；此目录是外置保留证据，不属于可删除编译缓存。不删/移动任何旧失败或证据。必要输出、压缩、flush/fsync及该实际存储路径全部计费并记录，不能与旧另一文件系统成本混为公平加速。

最终16 Python包含四个零LP原生IPC错误探针（乱序/重复、未来时钟、NaN、无当前模型查询）；这些探针从未构造Axis或重跑实际251。两树均显式设置OWNED_WORKER_TEST_BINARY=$PWD/$RUN/frozen_execution/owner_worker、OWNED_WORKER_TEST_DIRECTIONS=$PWD/$RUN/directions.json及上述LD_LIBRARY_PATH，再执行unittest；不设置时仅该四项skip，不能用skip记录充当最终通过。数值源固定实际仍只有一次，原生C++执行后保持不变。
