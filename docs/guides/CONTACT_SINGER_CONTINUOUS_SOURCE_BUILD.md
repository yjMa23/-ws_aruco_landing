# Singer连续源及窗口接入构建

工作目录项目根；RUN=build/contact_singer_continuous_source_20261016，物理/var/tmp/contact_singer_continuous_source_20261016，build链接与索引记录，避免/home余量过低。C++17/Eigen3/GTest、原固定acados backend/工具链；Python3/numpy/scipy/lzma/tarfile，无新依赖。环境TMPDIR=/run/user/1000、OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1、PYTHONDONTWRITEBYTECODE=1。

1. 冻结before_source_sha256/git/staged、parent index/全部原required archive/补充SHA、原kernel/全artifact/表/协议；写理论和本构建后实现。
2. 新test/contact_singer_continuous_offline包含固定calibration_bounds.hpp（逐值复制artifact，生成器及SHA保留）、continuous_source.hpp、新C++测试/完整二进制export/独立Python数学。只依赖已有source kernel，不改原估计/控制/物理。
3. 按父configure.py相同-D配置两个全新目录，顶层新CMake继承原source/stream/coarse/common/window/terminal依赖。先builder数学GTest+解析profile资格+连续独立重放，再冻结qualification/derived proof；只修改guard hpp/cpp和trajectory hpp/cpp四文件增加精确源tuple。
4. build/reproduce实际编译continuous_source_test和continuous_export；完整原五development及cal/test两个case_index.jsonl各首末，共9个完整episode，严格原coarse/frame_meta文件及身份SHA。两套导出、GTest和独立replay的命令通过RUN/run.py独占命令/日志/退出文件记录；严禁覆盖失败输出。全部样本timer覆盖输入读取+builder+输出+机会/实际binder测试，记录它没有包含producer/像素/plant。此模块不能声称完整上游/未见controller。
5. guard、trajectory、terminal、window、Source/估计器相关C++及Python回归；正式包colcon build/test/result按AGENTS环境，原包prefix复用或新构建如实记录。
6. 六公共文档+VALIDATION/EVIDENCE_INDEX同步，全部源/编译依赖/实际ELF/数据/命令/日志/退出封存，逐成员写入/fsync/重读并从恢复输入独立重放。大成员逐完整episode有界恢复，跨/home与/var/tmp持久路径明确；原baseline/FAIL不回收，不stage/commit/push。最终seal/review输出另补充防自SHA循环。

包回归使用新的隔离Release目录（标准-O3，不启fast-math或放宽数学/安全门），不改旧791前缀或封存ELF。先source /opt/ros/humble/setup.bash和~/ws_sensor_combined/install/setup.bash，原osqp/OsqpEigen前缀；colcon --log-base RUN/package_logs build --base-paths src --build-base RUN/package_build --install-base RUN/package_install --symlink-install --executor sequential --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=原固定前缀，然后同目录colcon test、colcon test-result --verbose。完整实际argv/env/工具链写RUN/*.command.json。新prefix持久写HOME新store，绝对路径映射记录；实际占用以检查点决定，不覆盖原前缀。
