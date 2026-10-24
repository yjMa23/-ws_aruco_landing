# 批量追加构建合同

先读CONTACT_BATCH_OBSERVATION。共享修改只persistent_axis.hpp/.cpp新增append_many，旧append不动；复用现有Support/Session多行append及ProposalSink，不加新抽象/依赖。新test/contact_batch_observation_offline含普通GTest、必要配对probe、只读原行/时钟读者与驱动。先写缺API/异常用例，再实现。

工具链沿GCC11.4/C++17、CMake3.22、Eigen3.4/GTest1.11/nlohmann3.10.5/OpenSSL3、Python3.10与既有pinned HPIPM/BLASFEO。显式HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados，运行LD_LIBRARY_PATH=$HPIPM_PREFIX/lib；O2/-Wall/-Wextra/-Werror/禁fastmath/禁FMA、原FE_TONEAREST/MXCSR门保持。新CMake add_subdirectory当前可续初始化模块，全部旧125链重建。源空复制整个test含fixtures/相邻模块、相同显式pinned依赖完成隔离构建，不依赖旧obj。

RUN build/contact_batch_observation_20261024，代码前保存理论/BUILD/两共享文件/HEAD。实际前保存全部编译源/头、ELF/ldd/flags/link/CMakeCache/原194输入及当前原数学报告SHA，实际仅一次配对；保留初始化、全部失败/超时/输入/输出/实际退出。模型275/78观测是原输入派生，不生成新cal/test。输出完整P仅当配对最终193，必要证书/版本/原失败字段全部保留；不缩球/改噪声/先验/频域。

先完成新旧GTest及旧Python，必要配对再独立逐矩阵/逐新行/证书/连续窗核验；任一门失败保留反例并锁实际runner，不改阈值/调参重跑。全仓规定环境同已隔离生产树三包build/test/test-result新日志，无节点。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS与结果索引，精确本地提交排除CSV/build/install/log/大档案，不push/reset/clean/删除证据。

实际构建命令（仓库根、NEW_BUILD为新目录）：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_batch_observation_offline -B NEW_BUILD -DCMAKE_BUILD_TYPE=Release -DHPIPM_PREFIX="$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados"
cmake --build NEW_BUILD -j2
LD_LIBRARY_PATH="$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ctest --test-dir NEW_BUILD --output-on-failure
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_batch_observation_offline -p 'test_*.py'
```

预期14 CTest/133 GTest、新20 Python；完整复制整个test（含相邻模块与fixtures）至隔离源目录，重复同一构建/测试命令。新库无额外依赖。旧Python分别discover persistent_forest25、resumable_initialization26、joint_proposal_witness17、prediction_journal6；额外source_cost_breakdown22通过。后者三项overlay测试按源码父目录查找历史冻结10文件，隔离树应将test_prepare_source.py的FILES从build/contact_lossless_proof_source_20261019/frozen_source/repo/src/aruco_precision_landing_cpp/test逐字复制到隔离ROOT下同路径，并逐文件核SHA；具体接收目录与SHA在RUN/isolated_original_overlay_inputs.json。不得改旧测试、旧冻结文件或全局依赖来通过。

唯一实际配对已完成并因43.351659ms>25ms、95ms<Tc100ms停止；run.py命令行已锁，禁止重跑。before_execution保存锁定前原命令、ELF及依赖身份；actual目录完整保留。可用当前只读读者复核，不启动producer/solver：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_batch_observation_offline/reader.py --root . --actual build/contact_batch_observation_20261024/actual --output NEW_REPORT.json
```

读者严格绑定原194输入、275个原state100、原1372初始化事件及当前完整P；逐物理行80位余项、所有非负λ/Fraction残差补偿、原失败门、RHS/cap/稳定box、完整200cell和全部连续区间。仅原固定计算耗时键可异，signed-zero/类型/时钟/版本/H不屏蔽。数据是旧开发回归；不授未见资格。process全parent保留两份真实初始化、全部支持/诊断全P/连续包络/编码输出/压缩fsync与退出，不等于必要输出新源成本，也没有真实发布/交接/命令采用时钟。

全仓验证复用已隔离生产树，精确命令/环境与三次退出在RUN/package_incremental_commands.json、package_incremental_environment.json、package_completion.json；source /opt/ros/humble/setup.bash与原ws_sensor_combined安装环境后执行三包colcon build/test/test-result，791测试。共享C++和原append在真实后不改；仅只读读者/测试/788B反例、运行入口锁定与文档更新，版本另封存。
