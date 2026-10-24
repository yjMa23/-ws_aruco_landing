# 批量积压观测证据索引

主目录 `build/contact_batch_observation_20261024`，真实配对仅actual一次；所有文件本地外置保留，源码只收小型回归夹具。结果见CONTACT_BATCH_OBSERVATION_VALIDATION；理论CONTACT_BATCH_OBSERVATION，命令CONTACT_BATCH_OBSERVATION_BUILD。

| 证据 | 位置/身份 |
|---|---|
| 代码前HEAD/理论/共享文件与冻结字节 | before_implementation.json、before_source/ |
| 缺API/开发构建、未设运行库失败及修正 | configure*.log、build*.log、development_ctest.log、development_ctest_ready.log |
| 两树14 CTest/133 GTest | ctest_ready.log、isolated/ctest_ready.log；development/及isolated/native/ |
| 初14、最终20与旧回归 | python_*.log、isolated/python_*.log；失败日志不覆盖 |
| 原冻结overlay10文件隔离副本SHA | isolated_original_overlay_inputs.json；RUN/build/contact_lossless_proof_source_20261019/ |
| 实际源/头/ELF/ldd/编译链接/命令与环境 | actual/before_execution.json、actual/frozen_source/、actual/frozen_build/ |
| 原194完整输入 | actual/frames.json；SHA1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade |
| 实际完整输出，含两份初始化/全P/支持/200cell/全部计时 | actual/native_raw.jsonl.xz；SHA8e62361eb14d3110da75838175c3caa24add5ccf0d7794855a069fdf5d858fae |
| 完整进程退出/parent/summary | actual/process.json、actual/stderr.log、actual_driver.log |
| 独立快速全字面配对 | literal_pairs_independent_fast.json，822模型对/6事件与预测对/200cell |
| 全行/证书/版本/窗口独立复核 | independent_report.json、isolated/independent_report.json；reader_v3.log及隔离同名日志；两报告同SHA8da6fbe46a8ca8488b46381b2a60636a9e52ca26b67e03e68423b2b2b21c617f |
| 旧读者拒绝/当前版本 | reader.log、reader_v2.log、reader_versions/、reader_versions.json；不重跑producer |
| 原append逐字节与执行后编译源/头 | cpp_and_old_append_identity.json，613文件不变 |
| 全仓规定环境三包791测试 | package_incremental_commands.json、package_incremental_environment.json、package_completion.json、package_build/test/test_result.log |
| 真实小型失败回归 | test/contact_batch_observation_offline/fixtures/serial_bulk_cost_stop.json.xz，788B，SHAd962b95c4128b3e39ec985d1f202435630b9362cedb88744e70e378fdd79cf60 |
| 最终源/文档/读者/日志身份与完整状态 | completion_final.json（保留首版completion.json及公式简写展开记录） |

独立原state100绑定 `build/contact_primal_stream_20261023/inputs/battery.jsonl` SHA6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12；原初始化绑定capture_prefix原流SHA7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971。旧193矩阵、支持670和全部失败/冻结基准不覆盖。已见数据仍回归；没有实际发布/交接/采用或接触驻留资格。
