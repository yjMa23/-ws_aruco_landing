# 后端基反馈重放

工作目录为仓库根。证据RUN为`build/contact_query_backend_basis_20261019`；固定输入在fixtures.txt.xz/fixtures.json.xz/reference_values.json.xz，代码、vendor、实际ELF与首次失败回归在original_reference.tar.xz。不能以当前22槽头文件替换档内18槽源码。

先校验original_manifest.json的archive SHA，解压到新空目录，再逐member核对SHA、大小与权限。完整历史恢复步骤为RUN/archive_replay.py，实际执行记录在archive_actual.command.json/log/exit.json；脚本采用独占输出，原RUN已完成，禁止直接对它重跑覆盖。original_actual_restore.json与restored_proofs.json记录实际恢复和全重放结果。

恢复repo内以vendor/acados作为HPIPM_PREFIX，沿[构建说明](CONTACT_QUERY_BACKEND_BASIS_FEEDBACK_BUILD.md)配置新空native目录；cmake --build、ctest预期0/29 C++。恢复的run.py记录环境/argv/退出；将同输入复制到新RUN并冻结新ELF SHA，再运行`run_fixed.py --run NEW_RUN`和`verify_fixed.py --run NEW_RUN`，二者预期0，16080证书/1680参考、最大宽化0；批50ms不能假定通过。原/冷独立报告分别在原RUN和restored/repo/build/contact_query_backend_basis_cold_20261019。

supplement_manifest.json与supplement_actual_restore.json覆盖原档生成后新增的冷结果收据及文档；原始日志、全部失败、原输入和原档仍保留。迁移交付应带整个证据RUN，不能仅复制报告或只复制源码。
