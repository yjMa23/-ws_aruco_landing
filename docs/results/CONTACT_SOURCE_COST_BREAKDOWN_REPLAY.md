# 固定251成本诊断证据重放

权威结果为CONTACT_SOURCE_COST_BREAKDOWN_VALIDATION、同名EVIDENCE_INDEX与SYSTEM §14.129。主RUN为build/contact_source_cost_breakdown_20261023。所有命令均只离线；不重启旧完整3005、Bernstein或任何旧handle。

本轮实际顺序与完整argv/退出/log SHA保存在RUN：prepare、configure_control/profile、build_control/profile、scope_clock_amendment和两次最终build、ctest_control首次依赖查找FAIL及pinned-runtime通过、ctest_profile通过、driver_control/profile、module_units、actual_control/profile、decode_control/profile、independent。故障前缀、原输入、全部slow样本均保留。

模块在src/aruco_precision_landing_cpp/test/contact_source_cost_breakdown_offline。BUILD规定固定源/私有HPIPM/BLASFEO/C++17/浮点选项。prepare_source只在全SHA/严格锚点核过后生成新隔离副本，拒绝覆盖已有输出；禁止改旧ELF。COST_ENABLED=0/1是侧账开关，实际运行均为--current-state-taylor-cbor-proof、CONTACT_COST_PROFILE指向新独占文件。LD_LIBRARY_PATH显式为原冻结vendor/acados/lib，必须核同SHA。

原trace解码使用contact_lossless_proof_source_20261019/convert_prediction_journal，在线collector只解trajectory包，完整proof原wire保留，离线decode另计时。collector外层wall包含最终sidecar/report/CSV/fsync与worker退出；不是像素至命令采用的控制链时延。

现有证据只读独立核验可用以下命令，OUTPUT必须是新不存在路径；运行实际约101s，勿与source时限相混：

```sh
python3 -B src/aruco_precision_landing_cpp/test/contact_source_cost_breakdown_offline/verify_cost.py \
  --run build/contact_source_cost_breakdown_20261023 \
  --original-decoded build/contact_source_cost_breakdown_20261023/original_prefix.jsonl.xz \
  --output OUTPUT
```

重新执行source必须另建RUN，先复制冻结合同/显式修订，再冻结生成源、工具、ELF、输入和环境，沿原顺序保存全部新wire/close/失败。不要覆盖已存在control/profile或用重跑挑选更快样本；旧数据只作回归。冻结receipt及原manifest的逻辑绝对路径保持原字面；跨根恢复需显式路径映射并绑定原SHA，不能无记录改写或把当前根路径的原文件当恢复读者输入。

交付包名单、实际恢复逐SHA/mode/fsync/reopen及外部依赖边界见EVIDENCE_INDEX的delivery字段。该恢复证明文件身份；不等于干净机资格、50ms源、3850在线取得或完整观测控制链。源码包含当前构建所需小型依赖链，系统编译器/Eigen/JSON/GTest/OpenSSL等按外部依赖回执准备。postseal的root状态文档和分析可能比PRESEAL快照新，以root索引明确版本为准，包不回写。
