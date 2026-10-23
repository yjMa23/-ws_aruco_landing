# 无损证明日志复现

先读理论CONTACT_LOSSLESS_PREDICTION_PROOF_JOURNAL、BUILD、VALIDATION及EVIDENCE_INDEX。以下从项目根目录执行，使用新输出目录；不改旧封存RUN。完整源的数学/GT与交付闭合状态以索引和真实exit凭证为准，不能重启尚运行的作业。

系统依赖仍是Ubuntu工具链C++17/GCC11、CMake3.16+、Eigen3、OpenSSL、nlohmann_json3.10.5、GTest1.11、Python3.10及已有mpmath/numpy；无新增包。原系统依赖缺失时使用现有项目依赖安装说明，vendor使用本次冻结的既有HPIPM/BLASFEO库，不下载或更换版本。构建临时文件使用有空间的磁盘，曾失败的完整命令/退出码都在RUN。

```sh
mkdir -p /tmp/contact_journal_replay_tmp
export TMPDIR=/tmp/contact_journal_replay_tmp
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
frozen="$PWD/build/contact_lossless_proof_source_20261019/frozen_source/repo"
cmake -S "$frozen/src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline" \
  -B /tmp/contact_journal_replay_build -DCMAKE_BUILD_TYPE=Release \
  -DHPIPM_PREFIX="$frozen/vendor/acados"
cmake --build /tmp/contact_journal_replay_build -j2
export LD_LIBRARY_PATH="$frozen/vendor/acados/lib"
ctest --test-dir /tmp/contact_journal_replay_build --output-on-failure
python3 -m unittest discover \
  -s "$frozen/src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline" -p 'test_*.py' -v
python3 -m unittest discover \
  -s "$frozen/src/aruco_precision_landing_cpp/test/contact_prediction_journal_offline" -p 'test_*.py' -v
```

实际新目录隔离构建/105 C++/25+6读者退出0凭证位于contact_lossless_proof_source_20261019。默认不带参数仍是原后验乘积JSON源，`--current-state-taylor`为原Taylor JSON，新增`--current-state-taylor-cbor-proof`仅改变完整日志表示。stdin仍是原逐行观测JSON。convert_prediction_journal提供`--encode`/`--decode`，坏输入退出1、保留完整前缀；仅magic的format-level EOF不证明任务完整。

已验收194数据恢复：保留原contact_current_state_capture_prefix_20261019的base及619成员payload/恢复链。本次覆盖层和协议在新prefix RUN中，交付工具同时封存了原白名单恢复函数，不依赖临时编译目录。指定新目录且留至少100 MB空间：

```sh
python3 build/contact_lossless_proof_prefix_20261019/delivery_tools/contact_prediction_journal_offline/restore_journal_stream.py \
  --protocol build/contact_lossless_proof_prefix_20261019/cbor_restore_protocol.json \
  --output-dir /tmp/contact_journal_restored_cbor
python3 build/contact_lossless_proof_prefix_20261019/delivery_tools/contact_prediction_journal_offline/restore_journal_stream.py \
  --protocol build/contact_lossless_proof_prefix_20261019/ordinary_restore_protocol.json \
  --output-dir /tmp/contact_journal_restored_json
```

协议按自身目录解析相对路径；验证base/overlay/converter SHA和固定时间键白名单。恢复实际写出、fsync并重读校压缩SHA，报告位于新目录restore_receipt.json。本次两条命令均已在全新目录实际成功，凭证另存原RUN；仅成功重复副本已回收。原始缓存虽迁至/var/tmp，恢复不依赖该缓存或/tmp跨重启存在性。旧base如缺失，先按原619 payload manifest恢复，不重新计算模型或修改覆盖层。

完整源同理使用新source RUN的restore_protocol.json和delivery_tools工具，decoded+wire实际物化需要约956 MB外加余量；当前原始流与恢复作业并存时可按restore_staged_actual.py分两阶段实际核验，先留下decoded成功恢复凭证再回收该重复副本，随后用SHA相同原decoded重建wire。不能在未成功恢复核SHA前回收原始输出。完整数学只消费实际物化的decoded流；完整GT仅在其数学通过后运行prepare_GT_after_math.py，再执行冻结读者evaluate_development.py。

源/collector原始命令、环境、ELF身份、输入freeze和所有exit/log在各RUN。记录完整相等、source耗时或前缀数学均不授予trusted horizon/控制权，也不证明整个50ms周期或接触成功。本轮禁止stage/commit/push，SITL/在线/实机未开启。

完整数学与后置GT已终态通过，见最新VALIDATION/索引，不等待/重启37339或12782。要另跑实际源，先准备全新直接位于项目build下的RUN：

```sh
python3 build/contact_lossless_proof_source_20261019/delivery_tools/prepare_logging_replay.py \
  --run build/contact_journal_new_replay --mode cbor
python3 build/contact_journal_new_replay/collect.py build/contact_journal_new_replay
```

输入/ELF/collector都会核SHA，准备不需要临时raw缓存。收集器保存所有proof packet；必须保留全部输出和收尾，不能以关闭记录达到时限。json模式是同一Taylor源的旧JSON表示。默认无参旧product入口仍按default regression流程重放，不能混同两个物理输出类型。恢复及重复数据处理须按协议实际校SHA，未新运行的准备目录不得当通过记录。

整包恢复使用主delivery_bundle.tar.xz及recovery_supplement.tar.xz，两份身份见最新索引。主包有一个正常tar硬链接；首次seal_delivery.py的普通文件限定已留下预期失败，不能把该旧脚本当最终恢复入口。先将补充解到一个工具目录，并把主包放在其build/contact_lossless_proof_source_20261019下，使用补充提供的修复工具/协议向另一个全新目录恢复：

```sh
python3 build/contact_lossless_proof_source_20261019/delivery_tools/restore_codec_bundle.py \
  --output-root /tmp/contact_codec_restored_repo
```

该入口先核两份SHA，tar硬链接按实际独立文件写/fsync/重读，逐成员验证mode；1344成员56.47 MB已真实恢复，通过恢复工具/ELF边界/converter检查。主包及补充里的文档/索引各自是preseal快照，根最新索引附最终闭合凭证。三个旧base不重复放进metadata包，按manifest给出的原prefix/current/product父交付恢复；完整decoded/wire各有真实恢复凭证，不能将临时缓存当唯一依赖。核byte的成功重复目录可在持久留下凭证后回收，旧base/FAIL保持。
