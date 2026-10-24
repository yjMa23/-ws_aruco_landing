# 可续初始化构建

先读CONTACT_RESUMABLE_INITIALIZATION。精确共享落点仅native_forest_offline/forest.hpp/.cpp与persistent_forest_offline/persistent_axis.hpp/.cpp：Builder拥有原循环状态，solve_axis同步wrapper；Axis默认同步，显式defer及initialize_step/initialized，逐叶初始化contract，原数学body不重构。新test/contact_resumable_initialization_offline放CMake/普通GTest、原194 paced driver与独立读者/时钟异常测试。先写缺API/状态测试，再改实现。

依赖C++17/GCC11.4/Eigen3.4/GTest1.11/nlohmann3.10.5/OpenSSL3与既有pinned HPIPM/BLASFEO；CMake Release，O2/禁fastmath/禁FMA、FE_TONEAREST/MXCSR原门。显式HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados，运行显式LD_LIBRARY_PATH=$HPIPM_PREFIX/lib。无新依赖、线程内solver或节点；父feeder/collector仅观测与记录。原Snapshot历史构造在实际第100帧，不能提前用未来输入初始化。

RUN build/contact_resumable_initialization_20261024。代码前冻结理论/BUILD/四共享文件。新/旧整条普通C++测试与当前源Python/默认194回归，空复制整个test源含fixtures、相同显式依赖Release重建；实际前保存源码/编译头依赖/ELF/ldd/输入SHA。默认回归194仅一次；paced可续194仅一次，实际输入/所有计时/错误/慢样本/输出/退出保留，任何失败不重跑翻案。父从实际启动计时；feeder按CLOCK_MONOTONIC 50ms周期发送、原观察物理时钟保持；actual输入编码及进程输出/fsync均计费。每帧原payload与发送/接收/发布身份分别保存，no COMMIT/H0硬字段。

独立只读事件literal/原冻结时间mask/完整原数学、wall-clock与初始化节点/phase/保留叶/合同覆盖核验；新物理字段不能随意加入mask。全仓规定环境同已隔离三包build/test/test-result新日志，791测试；无SITL/Gazebo/实机命令。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS与结果索引，精确提交排除CSV/build/install/log/大证据，不push/reset/clean/删除证据。


已完成终态：默认194及paced194各实际一次，collector入口锁定，禁止重复。默认源物理37112记录同原且完整数学通过；paced1372快照事件同原，节点544/叶275/phase1088/step831，第156完成，观测→完整接收max39.718560ms/0miss。快照已旧2802.595108ms，193每轴78条未追平；仅初始化原语通过，source/adoptable/fullgoal=false。

实际Release构建：`cmake -S src/aruco_precision_landing_cpp/test/contact_resumable_initialization_offline -B NEW_BUILD -DCMAKE_BUILD_TYPE=Release -DHPIPM_PREFIX="$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados"`，`cmake --build NEW_BUILD -j2`，随后显式 `LD_LIBRARY_PATH="$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ctest --test-dir NEW_BUILD --output-on-failure`。根CMake对全部子目标显式O2/-Wall/-Wextra/-Werror/禁fastmath/禁FMA。空复制整个test含相邻模块/fixtures已两树验证125 GTest，不称外置pinned库已内置。

新26 Python只读单元：`PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_resumable_initialization_offline -p 'test_*.py'`。完整paced复核：`PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_resumable_initialization_offline/verify.py --root . --actual build/contact_resumable_paced_20261024 --baseline build/contact_current_state_capture_prefix_20261019 --output NEW_REPORT.json`；用新独占输出，仅读实际旧数据，不启动source/solver。只读报告同时校验实际IPC输入/原观测SHA/所有时钟/全1372事件，baseline参数必须原7c5186…b971捕获流，不能换成待测源自证。

实际源码/头依赖/flags/link/CMakeCache/ELF及ldd运行库身份保存在两个before_execution及frozen目录，复制源在主RUN/isolated；后置仅读者测试/924B真实夹具和collector锁定，四共享C++与编译provider未改。嵌套export_proposals的CMakeCache在上级实际build目录，必须向workspace内父目录定位，不能假定在ELF同目录或回退别的workspace。helper按明确文件加载，避免全局sys.path改变导致verify同名模块混淆。
