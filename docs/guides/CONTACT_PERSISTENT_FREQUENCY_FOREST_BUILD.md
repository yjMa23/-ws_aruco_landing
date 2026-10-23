# 持续频率森林构建

模块test/contact_persistent_forest_offline，复用native_forest、query_slot、native_continuous及原Interval，C++17/-O2/-fno-fast-math/-ffp-contract=off/FE_TONEAREST。固定Eigen/GTest/nlohmann-json/OpenSSL与pinned HPIPM/BLASFEO沿原完整森林构建说明，不新增第三方依赖。query槽从18扩为实际需要的22并增加prime；旧18槽反馈版本源码/ELF/数据已在contact_query_backend_basis_20261019独立归档/全冷验证，不能覆盖其FAIL与旧接口快照。

新RUN/tmp，设置PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、TMPDIR=RUN/tmp、LD_LIBRARY_PATH=PREFIX/lib。cmake -S src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline -B RUN/native -DHPIPM_PREFIX=PREFIX -DCMAKE_BUILD_TYPE=Release；cmake --build RUN/native -j2；ctest --test-dir RUN/native --output-on-failure。通过前不运行完整新数据流。

只复制已核验的原3005 frames及原20 input.json，记录SHA。流式逐帧向C++传入；算法只见当期/过去观测。原bootstrap/收紧/phase日志保留，每帧包括append/系数/支持/名义/连续cell/理想几何与完整JSON flush时间，wrapper压缩/fsync另列，仍排除像素/对齐上游、窗口/owner/NMPC/plant。输出需预先检查容量，不删除历史FAIL。

先原单元与新增测试，冻结实际消费源/输入/ELF，再执行全5×601帧，保存所有原始输出；独立读取器验证20快照全部证书和每个实际剪枝/cap事件及输入因果性，相关回归/恢复源码冷流重放/文档同步后交付。H0/未见与控制接线没有被该组件替代。
