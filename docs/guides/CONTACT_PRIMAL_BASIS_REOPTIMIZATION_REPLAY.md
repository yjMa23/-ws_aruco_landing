# 原始基源、算子与数据恢复

当前证据目录：`build/contact_primal_basis_20261019`（有限算子/FAIL/default回归）、`build/contact_persistent_forest_primal_20261019`（完整流/全数学/GT）、`build/contact_primal_basis_delivery_20261019`（隔离恢复/冷重放）、`build/contact_reference_anchor_bias_20261019`（仅开发诊断）。全部原作业均已终态，原RUN采用独占输出，禁止原地覆盖重跑。

交付目录的bundle/restored/native指向`/var/tmp/contact_primal_basis_delivery_20261019`，原完整source raw在`/var/tmp/contact_persistent_forest_primal_raw_20261019`；有限算子两份closed raw已实际物化在原算子RUN/closed_raw_materialized，历史外部路径仍以链接读取同一SHA。迁移时必须按physical_storage_mapping和closed_operator_raw_relocation_receipt带上真实文件，或者将bundle物化为新目录，不能只复制HOME中的链接。bundle_manifest列每个文件SHA/大小/权限，source_vendor_input_actual_restore与cold_literal_actual_restore分别证明实际恢复，不是目录存在检查。

以恢复bundle/repo为工作根，按[构建说明](CONTACT_PRIMAL_BASIS_REOPTIMIZATION_BUILD.md)用恢复vendor/acados与新空RUN/native配置、构建、ctest，预期65项C++通过。环境必须设置LD_LIBRARY_PATH=恢复vendor/acados/lib（含pinned HPIPM及BLASFEO），以及PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、TMPDIR=新RUN/tmp。所有原argv/环境/退出/日志在对应command.json/exit.json/log。

有限算子先复制相同fixtures.txt.xz/fixtures.json.xz/reference_values.json.xz及verified_input_receipt到新RUN，冻结实际源/ELF SHA，再运行`run_fixed.py --run NEW_RUN [--raw-output NEW_RAW_PATH]`、`verify_fixed.py --run NEW_RUN`，预期0/16080证书/1680参考，原1μm门不变。默认Session回归原16120非时间字节保持；原始12边形FAIL代码/输入/实际ELF在before_fix和before_fix_binary，不能替换失败记录。

完整流用相同inputs/frames.json及20 prefixes；冻结当前实际生产者源码与ELF，再`run_stream.py --run NEW_RUN [--raw-output NEW_RAW_PATH]`，预期0/3005帧/20快照。raw所在分区需原100MiB起始储备，metadata及raw各8MiB保留线；新外部路径变化仍保留全部native/wrapper成本。`verify_stream.py --run NEW_RUN --output NEW_RUN/independent_report.json`前冻结读者/输出SHA，预期0。bootstrap独立数学复用的父证明依赖为旧完整native森林证据，交付含原5个100-prefix及父清单，全部20原案/29原数值失败仍由CONTACT_NATIVE_FREQUENCY_FOREST_EVIDENCE_INDEX指向原独立包保留；需要重新验父全20时一并恢复该包。父证明不能由新H0声明代替。

数学通过后才按evaluation_protocol恢复相同五个development profiles，执行`evaluate_development.py --run NEW_RUN`，预期6594+8020检查0违反；它不提供新controller测试。原4项test_verify_stream.py损坏检测也应通过。

冷源码/输入恢复和实际全流步骤在算子RUN/cold_source_replay.py；原实际执行cold_source_replay_actual为0。冷source普通41782条输出完全一致后复用base数学/GT，详见cold_math_reuse_after_base_complete。恢复冷raw使用已恢复`replay_cold_stream.restore(base, overlay, target, expected_sha)`，base为包内完整原流，overlay为交付RUN/cold_timing_literals.xz，SHA及108690220B在cold_stream_report。原始970893个时钟字面量、cold CSV和所有FAIL保留，临时成功literal已在实际写/fsync/重读后回收。最终bundle/metadata恢复收据及证据索引应一并迁移。

当前源非初始化ready仍837/2183超50ms，static理想段仅75ms；恢复或编译通过不等于完整离线闭环通过。原5mm/Tc/50ms/39/42/noise/baseline及新cal/test/controller门保持，H=0。
