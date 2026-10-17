# 因果Singer预测生产者构建

工作根项目目录。RUN=build/contact_singer_prediction_source_20261016，源码test/contact_singer_source_offline。依赖沿原离线C++17/Eigen3/GTest/原streamed_estimator，不新增库；Python3/numpy/scipy/lzma用于独立重放和无损封存，具体版本/原配置-D/编译/链接命令全部保存。先完成理论与prospective_protocol.json并封存SHA，再实现；本模块不执行新cal/test生成。

1. python3 RUN/run.py verify_parent python3 RUN/verify_parent.py；核父75bcab42a296377212bbf21ec8cddede7ab6ceade91b95363c6753736f40cdad、均值e228f69f…、父164档案与补充bc72b7119f6c5d8229e09b9bdf1b3b97dda65e6d1d6b28bca3b2a011a1ad92c3及原1449源码。存储只合并逻辑manifest/完整restore_receipt一致、已有canonical同SHA/mode的恢复缓存，所有路径保留，计划/拆分helper和实际split/fsync/重读/复共享验证保留。canonical/archives/FAIL字节不改。
2. prepare_inputs.py核c70fab89…原全部source/export并复制6证明输入，独立新目录。configure.py build/reproduce展开继承原coarse配置-D及frozen baseline manifest，CMake构建singer_source_test/source_export、原streamed_observation_test和streamed_estimator_regression；两个空目录构建，-j1，TMPDIR=/run/user/1000，OMP/OPENBLAS=1。
3. source_export --input RUN/proof_inputs/observations.csv --output NEW_DIR，对两build各完整3005帧只跑一次。生成coarse.bin/dense.bin/frame_meta.csv/timing.csv/summary，二进制含固定显式little-endian头/每帧长度及20 double(mean tau/p/v/a/q/w/alpha)，不把struct padding写盘。每条有效21/201点，失效0；frame_meta保留age/status/count/support、H0。实际格式头/endianness/sizeof(double)验证失败则拒绝。不依赖旧Source proof的载入，但原观测/接纳/均值同一必须实际比对。压缩在进程结束后用Python lzma固定preset3，完整原字节SHA和解压SHA记录，不改变period起止。
4. seal_case.py封存输入与两输出，restore_case.py恢复全部文件/fsync/重读，再test_source_reference.py独立从原观测/父选定CSV验证全部21字段、KF与201连续均值、支持/缺失和四通道条件界；所有均值/误差/条件界/计时分位统计交付。GTest覆盖身份clock原拒绝、reinit/缺测、连续均值、非法后缀/参数、条件四球，独立后置回归。
5. 两套原stream4+estimator11、父Singer7数学/clock（沿冻结源码）、父隔离三包colcon build/test/result791；实际所选数目需XML/结果校验。同步六公共文档与本模块VALIDATION/EVIDENCE_INDEX。源码/依赖/ELF/配置/命令/日志/全部退出/所有新旧FAIL及元数据封存，逐成员实际恢复，独立核164父档案/新档案和保护Git。

验收范围为新producer/连续条件数学/原开发同一性与记录路径，不是新校准或controller资格。前瞻协议seed/规模/原噪声/门与数学选择全部冻结，后续另生成cal、封存artifact、再揭示独立test；原统计球/旧空窗不覆盖，GT仅sensor simulation或独立误差评价。
