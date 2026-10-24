# 当前严格见证与表示上限证据索引

入口SYSTEM §14.158、NEXT开头；[选择理论](../reference/CONTACT_CURRENT_WITNESS_CHOICE.md)、[选择BUILD](../guides/CONTACT_CURRENT_WITNESS_CHOICE_BUILD.md)、[上限理论](../reference/CONTACT_MARGINAL_TAYLOR_CEILING_AUDIT.md)、[上限BUILD](../guides/CONTACT_MARGINAL_TAYLOR_CEILING_AUDIT_BUILD.md)、[验证](CONTACT_CURRENT_WITNESS_CHOICE_VALIDATION.md)。

RUN `build/contact_current_witness_20261024` 是外置 `/var/tmp/aruco_current_witness_20261024/retained_evidence/run_index` 的索引；整个retained_evidence永久保留，不作为缓存清理。所有实际/独立读者已退出，无待轮询worker。

- `theory_before_code.sha256/.time`、`ceiling_theory_before_code.sha256/.time`：两个独立范围的编码前合同。
- `retained_evidence/before_fix`、`before_fix_identity.json`、`before_fix_binary.sha256`、`reproduce_before_fix.log`：旧共享源/ELF及两个先复现的选择失败；`shared_fix_test.log`、`ctest_phase_guard.log`与隔离对应日志记录最终原生22CTest/213GTest。
- `retained_evidence/before_import_fix`、`configure*`/`build*`/`python_ready.log`：CMake父作用域及Python模块名遮蔽的原始失败，不覆盖。
- `inputs/input.json`：仅原186/rev34完整384行/spec/171样本/原时钟和两个q/c，未带旧点/λ/phase；`inputs/preparation.json`保留270.055724ms静态准备。
- `frozen_execution`：唯一新pair执行前源码/ELF/cache/flags/link/编译命令；`before_actual_execution.json`/`after_actual_identity.json`核2204文件执行后不变。
- `actual_command.json`/`actual_exit.json`、`actual/raw.cpj`（15648B/SHA dc40df97f62cd2f1f2b1993137c13c449dfbcbbb90ea76d51963bfcc9fb469bc）、`native.stderr`/`runner.json`/`launcher.json`：完整冷启动/全部调用/实际输出fsync/退出。2.178124/5.371189/33.203471ms各边界分明，不是源50ms资格。原六进程实验未重跑。
- `independent_delivery_report.json`与`independent_isolated_delivery_report.json`：同SHA24f51fe9b412206c33ececb53a2f708610492ec5757d93d98beb536bb7869d63，原全行/box/来源/严格点/残差/gap1.44e−11及完整时钟；`integer_*delivery_report.json`另一种算法，同SHA530cffcc2c28519bd56a1b814902a4e61f4d73d1e0278f83582778ceb38ddd87。
- `marginal_ceiling_report.json`及隔离同名：同SHA65208b16e448757ab398c52095011c79d8d890e13e1a6be9c37ff87f23699f8f，重核原z轴94叶/6组/564证明及全部200cell，固定表示的乐观窗口上限140ms；不是新候选窗口或物理不可行证明。
- `python_ceiling*delivery.log`：新最终21 Python/两树，无跳过；十个`*_regression.log`保留旧20/16/13/20/20/23/26/17/25/6回归；`package_*`全仓791/0跳过，无节点。
- 首轮`independent_report.json`等空文件及读者退出120保留，`index_relocation.json`记录95索引文件迁移/逐SHA不变；delivery仅重新读取同raw。`completion.json`/`evidence_inventory.json`列最终范围与身份，未删任何旧证据。

当前只通过共享根因修正及有限单叶门；未产生完整新源/窗口/实际采用/接触驻留。原约5m/30s/5mm/Tc100/39或42/solver/物理接触/GT合同与所有旧STOP保持，完整goal=false。
