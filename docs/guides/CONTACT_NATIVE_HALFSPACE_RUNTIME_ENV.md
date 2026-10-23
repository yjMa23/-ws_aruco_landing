# 原生支持运行环境补充

2026-10-19，数据运行前。HPIPM的libblasfeo为传递依赖；显式设置LD_LIBRARY_PATH为既有acados/lib，不能只靠可执行文件RUNPATH。首次缺路径的exit127/日志保留；修正环境后7数学/异常通过，未改后端profile。测试夹具初版同一行多个EXPECT_THROW造成label冲突，exit2和原源码保留，分行后通过；core实现未因此改动。

命令从项目根运行，设置HPIPM_PREFIX为build/terminal_nmpc_readiness_20260918/deps/acados的绝对路径。配置：cmake -S src/aruco_precision_landing_cpp/test/contact_native_support_offline -B 新RUN/standalone -DHPIPM_PREFIX=该路径 -DCMAKE_BUILD_TYPE=Release。构建cmake --build 新RUN/standalone -j2；测试在LD_LIBRARY_PATH=该路径/lib、OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1、TMPDIR=新RUN/tmp环境运行native_support_test。完整argv/env/exit/log在RUN的独占记录。恢复时应使用恢复prefix/lib，不改系统库搜索路径或.bashrc。
