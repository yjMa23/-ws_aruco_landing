# 连续原始支持停止证据索引

RUN：`build/contact_primal_stream_20261023`。原始输入、失败、冻结baseline均保留；不push或删除证据。理论/构建见`docs/theory/CONTACT_CAUSAL_JOINT_SUPPORT.md`与`src/aruco_precision_landing_cpp/test/contact_primal_stream_offline/BUILD.md`；结果见同名VALIDATION。

| 证据 | 内容/身份 |
| --- | --- |
| `protocol_before_implementation.json` | 固定门，SHA04696b72eb9bca57f0fafe4d452bc7f0c809cebfa54c4057a7a3a23aa5f61f60 |
| `../contact_joint_source_design_20261023/{phase,support,proof}_review.json` | 实现前三独立读者 |
| `preparation_before_execution.json`、`unpublished_contract_policy_before_preparation.json`、`preparation_child_exit.json`、`preparation_receipt.json` | 原完整行/观测/24未发表收缩上下文，275原模型逐值回归 |
| `inputs/screen.jsonl` | 6组120方向，SHA52e3d8225fc5b93289d212ce1cb2d5828128d95dfc75eedc5e34a1f49231bcec |
| `inputs/battery.jsonl` | 2182组/15340支持/1088phase，仅准备，SHA6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12 |
| `frozen_screen/before_execution.json` | 首次实际前148源码/ELF/依赖/输入/读者冻结，SHA26ec8afbabd8e4d850195c1dc13920fe603781adf70c601e22d9b094e3b7eb50 |
| `frozen_screen/joint_probe` | 实际ELF，SHA7a9464fc349d2e86e0d25b0af87c9d9393306dbb47488178f155fabd0206307c |
| `first_screen/{command,exit}.json`、`raw.jsonl` | 唯一实际120，raw SHA5fad981a4b5f71114c44cfa889af4baf8957bf7f9b882150d0dcc58ae2af2ca6 |
| `frozen_lower/before_execution.json`、`independent_lower_once/{method_before_execution,completion,lower_witnesses}.json`、`lp_raw/*`、`attempts.jsonl` | 独立36LP+84旧点，lower SHA408e55fc1ce6a8f4cea102c026efd6d343dcc3fb935fd24c6a8b0faecaa74456 |
| `first_screen/certificate_pending_lower.json` | 缺L阶段正确拒绝，不替代最终读者 |
| `first_screen/independent_report.json` | 最终120证书/117紧致性、STOP；所有输入前后SHA一致 |
| `first_screen/stop_independent_review.json` | 独立120下界/原raw/旧证书/加权余量复核，SHA190ec8acf0556733c325d579e395c7af2195e596020f1784b9fa79c0fdb9bd69 |
| `first_screen/gap_diagnostic.json` | 3真实反例及旧证书逐值诊断，SHA73e7a9df44b0e030064509a77ffc8be418f0af937769299956b1ff6ff2a4d46e |
| `first_screen/exact_basis_diagnostic.json` | 评价侧固定原基精确符号/全行点，未新producer/LP，SHA5c8d56f5a5303fa12785009fc052d35451291d22b287d6486bea8b6b5689b104 |
| `parser_and_kernel_review.json`、`*_units.*`、`all_dev_*`、`isolated_*`、`shared_rebuild_faults.*` | 读者/异常、原源回归与隔离构建测试，首次失败同存 |
| 仓内`fixtures/model107_guard_gap.json.xz` | 最坏实际反例18KB，不依赖大型实验即可重放严格拒绝 |

`first_screen`之后没有完整电池、成本配对、源或新资格结果。`battery_reader_method_draft.json`是已停阶段草稿，不是已实现/已运行的全电池读者。需要原外置大输入时按准备器/独立读者中的固定SHA取原路径，不把稀疏pool当完整约束或从归档重造缺失witness。

恢复包与全仓构建的最终收据在后续封存增量中登记；主包不含大型旧输入或原build/install/log，具体外置声明以MANIFEST为准。

全仓最终增量：`colcon_completion.json` SHA52411f6582e2c614522e742ae36b6b1e9e47eb5014e4a48e5829957059b5ee58；`colcon_dependency_recovery.json`绑定既有solver配置/文档。首次原命令exit1，显式原依赖前缀第二次build/test/result全0，3包791测试零失败。`postseal_colcon_supplement`独占收据包含已封主包之外的顶层命令/退出/日志；不回写主包文档snapshot。

主包已实际封存：`joint_support_stop_checkpoint.tar.xz` 10,354,400B，SHAa9e444b23104fe2aeb79605506d5716091db48ffa4c24c0fffe8e4d3ea4ba8d7；1038 payload+MANIFEST共1039文件/99,990,913B，全部独占写/fsync/重开逐SHA/size/mode恢复，原payload未变。`archive_execution/package_restore_receipt.json`及MANIFEST（SHA4dd7dd03e251ac422c7c764b36c9ea3dbd9b4580afc5d1b546a6bb0aedbc4934）记录真实恢复。包内文档为封存快照，根后续colcon/最终审查状态作为独占增量，不回写主包。

恢复后的最终验收：`restore_completion.json` SHAf455b0cbe9b63d7d4d31456c467879948a9c650a1151966292e68d2119b02d54，真实恢复源码/复制vendor重新Release构建，8/8 CTest与52 Python通过；全部payload再次逐SHA/mode核未变。`restore_external_dependencies.json`明确系统依赖外置且ldd链接实际恢复私库，非干净机。`postseal_colcon_supplement.json` SHA55f2bb8c685cf9c97d014557f7b68adabfe73c853663c1964f2d476cfdf82e09绑定16份全仓命令/退出/日志。恢复未运行新LP、实际120、完整battery/成本/source，STOP保持。
