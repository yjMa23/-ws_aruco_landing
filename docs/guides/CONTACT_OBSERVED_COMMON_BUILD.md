# 观测源共同执行构建与验证

日期：2026-10-13。先读CONTACT_OBSERVED_COMMON_EXECUTION.md。先实现独立source reader/adapter，再与两个shared common runner的owner协调最小接线；任何完整50ms actual采样前停止其他重CPU实际采样/归档工作。

复用已有C++17/GCC11.4、CMake3.22、Eigen3.4、GTest1.11、Python3.10/NumPy1.26.4及既有pinned acados/BLASFEO/HPIPM/OCP libraries。冻结baseline profiles/header和同一native模型从现common CMake获得；不用安装新依赖或新solver门。不启动ROS/PX4/Gazebo。完整build/raw用新shm目录，executable放可执行/tmp路径；原source archive和freeze依赖只读。

source持久档案：build/contact_observed_prediction_20261012/raw_evidence.tar.gz，SHA=f7ad505a1449e5dfbf49862d135cf26bf589412b50605990e25d73d5f6a0b0da。derived proof：同RUN/derived_continuous_proof.json，SHA=bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b。当前raw只读根/dev/shm/contact_observed_prediction_20261012/export，全部SHA绑定在原export_result.json中；重建时从原archive提取raw/export，逐文件SHA校验后使用，不修改archive/source。

模块落点test/contact_observed_common_offline：immutable source reader、FrozenVerticalInput/current feedback adapter、ContactWindowInput/packet/trajectory adapter、实际20任务入口、loader身份校验和独立source/actual重放。shared core新增purpose/domain/proof由其owner单独实现；未完成新trajectory合同前不能给旧known=true填observed mean以救援编译或测试。

以下入口复用旧configure.process.json的pinned依赖路径/构建选项，替换-S/-B并显式给runtime目录；该JSON不包含控制输入或GT，新的配置保存全部实际argv。完整actual命令只在core新合同就绪、普通source测试通过及重CPU协调后执行：

```bash
python3 src/aruco_precision_landing_cpp/test/contact_observed_common_offline/configure_observed_common.py \
  --prior-config build/contact_cold_common_execution_20261012/configure.process.json \
  --build /dev/shm/contact_observed_common_20261013/build \
  --runtime /tmp/contact_observed_common_20261013/bin
cmake --build /dev/shm/contact_observed_common_20261013/build \
  --target observed_common_source_test observed_common_execution_test -j2
python3 src/aruco_precision_landing_cpp/test/contact_observed_common_offline/run_observed_common.py \
  --export /dev/shm/contact_observed_prediction_20261012/export \
  --proof build/contact_observed_prediction_20261012/derived_continuous_proof.json \
  --binary /tmp/contact_observed_common_20261013/bin/observed_common_source_test \
  --output /dev/shm/contact_observed_common_20261013/source_checks_exact_coverage
python3 src/aruco_precision_landing_cpp/test/contact_observed_common_offline/test_observed_common_source_independent.py \
  --export /dev/shm/contact_observed_prediction_20261012/export \
  --actual /dev/shm/contact_observed_common_20261013/source_checks_exact_coverage \
  --output /dev/shm/contact_observed_common_20261013/source_independent.json
python3 src/aruco_precision_landing_cpp/test/contact_observed_common_offline/run_observed_common.py \
  --export /dev/shm/contact_observed_prediction_20261012/export \
  --proof build/contact_observed_prediction_20261012/derived_continuous_proof.json \
  --binary /tmp/contact_observed_common_20261013/bin/observed_common_execution_test \
  --output /dev/shm/contact_observed_common_20261013/cases
python3 src/aruco_precision_landing_cpp/test/contact_observed_common_offline/test_observed_common_independent.py \
  --build /dev/shm/contact_observed_common_20261013/build \
  --cases /dev/shm/contact_observed_common_20261013/cases \
  --export /dev/shm/contact_observed_prediction_20261012/export \
  --output /dev/shm/contact_observed_common_20261013/independent.json
```

新RUN recorder保留argv/env/PID/exit/log SHA。编码前先存本theory/guide和固定样本/方法/预算SHA。建立普通source/feedback回归再actual；失败原输出保留，不换seed/初态/门限或失败输入重采样寻优。

验收顺序：sealed archive/bundle/source SHA→完整3005origin reader→21/201/20endpoint映射→非零age当前estimate与真实freshness→原缺trackerhold/reset→新scope guard/generator/window/candidate→3baseline+P-FULL同源20 finite actual→完整native/plant/约束/时间独立重放→相关冻结回归→源/差异raw/完整復原SHA封存→文档同步。新共享输入只存引用/身份与必要差异，不重复保存201×3005 dense源。模块构建或C++通过不替代actual/独立实验交付。

实际复现必须使用新空输出目录；原source_checks*包含三次错误测试期待的FAIL，不能覆盖。source_checks_exact_coverage是修正原期待后的4/4结果，不改变源数据或门。所有actual构造只从sealed mean/33参数直接填forecast，不调用known-synthetic make_request后覆盖。actual共同20为真实预算负结果，见CONTACT_OBSERVED_COMMON_VALIDATION.md；相关bridge/vertical各1个原逻辑FAIL未修，不称全部回归通过。最终档案采用标准tar.xz preset6；差异档案依赖原source tar.gz与其完整SHA/restore map，原source不重复存。

持久归档路径为/var/tmp/contact_observed_common_evidence_20261013/raw_evidence.tar.xz，标准tar.xz/preset6，SHA=da47eddd28484188d968d01f32ed6ceb7e4fa6a9a3ba0c4d8fbdaa12f6489f1c，81,556,452B/370逻辑成员。source export仍依赖原f7ad505…tar.gz；读取原Source时先按其manifest全SHA核验。build/contact_observed_common_20261013/persistent_archive_manifest.json保存完整成员落盘→重读SHA结果，external_artifact_manifest.json是全path/bytes/SHA复原表。

本轮仅自己的科学raw RAM重复缓存已经持久/全成员复原核验后回收，不修改原观测Source目录。恢复同名科学缓存（默认目录必须不存在）：

```bash
python3 build/contact_observed_common_20261013/restore_raw_cache.py \
  --report NEW_EMPTY_RESTORE_REPORT.json
```

该恢复只恢复raw科学数据，不覆盖代码、当前RUN metadata或原Source；重建build按本指南前述新空路径配置。RAM整目录ENOSPC发生在压缩已完成后的restore，原exit1/log及43条full/prefix cache字节映射由restore_failure_ledger.json和持久restore_failure_metadata.tar.xz保存；未用完整输入替代partial FAIL。随后改为逐member落盘/重读SHA/回收验证副本，全370个逻辑路径闭合。
