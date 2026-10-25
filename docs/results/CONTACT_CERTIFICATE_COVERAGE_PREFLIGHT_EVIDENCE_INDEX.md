# 证书覆盖与收缩中性审计证据索引

事实见[VALIDATION](CONTACT_CERTIFICATE_COVERAGE_PREFLIGHT_VALIDATION.md)，事前[理论](../reference/CONTACT_CERTIFICATE_COVERAGE_PREFLIGHT.md)与[BUILD](../guides/CONTACT_CERTIFICATE_COVERAGE_PREFLIGHT_BUILD.md)。RUN=build/contact_certificate_coverage_preflight_20261025，是/var/tmp/aruco_certificate_coverage_preflight_20261025/retained_evidence/run_index的原样软链接；大报告/源码复制/原日志只在外置证据保留，不进入git。

| 证据 | 位置或身份 |
|---|---|
| 代码前合同/文件保护 | RUN/theory_before_code.json、两个合同原件、protected_before_code.json（1419文件）、protected_after_math.json |
| 原完整事务与输入 | build/contact_global_position_publication_20261025；原input407112a9…ff0ca、owner7f68ab15…127021、raw42fe84cf…58df7、两报告8ddbc0a8…39ed9；未重跑或修改 |
| 首次/修复后读者 | RUN/read_once.py、read_repaired.py、四个*_report.json、*_reader_clock.json、*_launcher.log；报告均4439783B/7c1e485e…9ab03a |
| 两组冻结源码 | 外置缓存development_source/isolated_source及development_repaired_source/isolated_repaired_source，RUN/source_frozen_before_audit.json、repaired_source_before_audit.json（各1157身份） |
| 导入失败 | RUN/initial_basis_unit.log及bootstrap_import_sources；basis_import_repair_unit.log |
| 混合系数失败/根因修复 | RUN/mixed_coefficients_reproducer.log、mixed_coefficients_before_repair/coverage_polynomial.py、mixed_coefficients_repaired_unit.log；四报告同SHA |
| 小型真实回归 | 源码fixtures/single_family_stop.json.xz，45416B/SHA4a4921504abaac8c43e788d05f116a9b004f761480775d57baa4ce1460194b1c；RUN/extract_fixture.py、fixture_receipt.json |
| 新模块交付 | RUN/new_delivery_tests.json、两*_delivery_unit.log、workspace_fixture_unit.log；各26项 |
| 两目录相邻旧回归 | RUN/old_regressions.py、old_adjacent_regressions.json及六*_regression.log；各23+26+42=91 |
| 两目录旧证书/源安全 | RUN/check_old_final.py、四old*_pass.json、48模块日志；各363+207=570 |
| 原三包 | RUN/package_bash/validate.py、commands/environment/progress/completion及build/test/test-result日志；791全过，无runtime启动 |
| 交付完整清单 | RUN/delivery_evidence_inventory.json、delivery_source_manifest.json、protected_delivery_check.json；不含自指清单 |

所有错误、初次结果、旧源码、原输入/完整actual/冻结baseline都保留。报告没有新source资格、采用钟或完整任务成功；未记录的因果覆盖安排是UNKNOWN，不以null当0，不将未见数据标签授予既有开发或回归。
