# 查询基缓存构建

模块test/contact_query_slot_offline，依赖原reoptimized_support/固定HPIPM/Eigen/GTest/Interval，不新增第三方依赖。先冻结理论/本说明，再增加只读warm_rows和包装器，原support函数不改变。C++17、-O2 -fno-fast-math -ffp-contract=off、FE_TONEAREST及同固定1e-9/100参数。

设置PREFIX为已核验pinned acados，RUN为新空build目录，LD_LIBRARY_PATH=PREFIX/lib，PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、TMPDIR=RUN/tmp。cmake -S src/aruco_precision_landing_cpp/test/contact_query_slot_offline -B RUN/native -DHPIPM_PREFIX=PREFIX -DCMAKE_BUILD_TYPE=Release；cmake --build RUN/native -j2；ctest --test-dir RUN/native --output-on-failure。

新增单元先验证缓存/追加/方向及异常，后冻结原开发输入进行实际流/每个证书独立读取/相关回归；记录prepare/append/query、数值回退、证书、实际whole及输出成本。旧forest已恢复源码不受新工作树只读接口影响。冷恢复、文档及全模块接线完成前不宣称该部件已交付或完整source通过。
