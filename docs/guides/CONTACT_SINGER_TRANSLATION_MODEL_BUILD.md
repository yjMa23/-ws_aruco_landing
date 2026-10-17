# 因果Singer平移模型离线构建

运行根为项目目录，RUN=build/contact_singer_translation_model_20261016；新源码仅test/contact_singer_translation_offline，不触及生产/原stream。先保留preregistration和理论SHA，再实现。依赖沿原离线CMake继承Eigen3/GTest/acados/原streamed_estimator，C++17；Python3/numpy/scipy/lzma为当前系统已有工具，不新增依赖，实际版本写toolchain.json。

1. python3 "$RUN/run.py" authenticate python3 "$RUN/prepare_inputs.py"。按c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5核原全部source/export，输入只用development；配置/argv写盘。
2. python3 "$RUN/run.py" configure_primary python3 "$RUN/configure.py" build；构建cmake --build "$RUN/build" --target singer_test singer_export -j1。再用reproduce空目录独立配置、构建；原-D依赖来自已封存coarse恢复configure合同，configure.py记录展开全部argv，禁止隐含新增库。
3. 在source_environment.json环境下分别运行singer_test（独立数学/拒绝/因果/clock）。python3 "$RUN/run_models.py" build和reproduce，对六固定候选各完整3005帧；stdout全CSV流式无损xz，不截断，记录解压字节数/SHA、进程退出、完整log、每帧KF状态/协方差/耗时及全进程含加载压缩耗时。避免磁盘紧张生成重复raw，解压流逐行核SHA后重放。
4. 新test_singer_reference.py --run RUN/primary和reproduced --inputs RUN/proof_inputs，独立SciPy完整重放六候选、原baseline匹配、四通道误差和全分位数；不读取新/旧cal或test。apply_gate.py根据预登记八通道门输出退出0或1，失败同样封存。
5. 每个build执行原stream4+estimator11回归，再后置数学测试；沿已隔离三包prefix执行colcon build/test/test-result，791项为历史全部离线包测试，不声称新空目录包构建或未见controller。
6. 输入和两套输出封存tar.xz，逐成员真实写出/fsync/重读后全数据恢复；独立重放恢复文件（保留压缩全CSV可完整无损读取），比较两个独立build均值字节。封存当前源码/文档/ELF/命令/环境/退出/原FAIL与父索引/档案SHA，审计原dirty/暂存/全部冻结源码。元数据包和自身封存日志分开索引，避免自SHA循环。

验收：6候选×2×3005完整帧，原base所有浮点/接纳同一；所有mean/P独立重算<=2e-9，两build数据相同；所有四通道/21tau/支持与不支持全误差/统计/耗时交付。模型开发是否合格独立于数学重放是否正确。模型-only耗时不等于完整上游/控制周期。全离线GOAL仍ACTIVE，所有旧FAIL和禁令保持。

实际顺序澄清：execute_development.py在两套model生成后，先seal_case/restore_case（6输入与31+31输出），再运行独立reader。首次摘要int64失败保留在independent_primary/execute_development，以resume_development.py仅继续primary_fixed及reproduced独立重放、分类门与回归，不重跑model；所有命令展开与退出以同名command/exit/log为准。run_models.py中的完整CSV使用流式xz并保存解压SHA；复现时使用与本RUN不同的新输出目录，不覆盖任何已有FAIL。
