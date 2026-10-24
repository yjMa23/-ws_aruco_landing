# 模型所有权隔离证据索引

主RUN `build/contact_owned_source_20261024`。理论 `docs/reference/CONTACT_OWNED_SOURCE.md`，构建 `docs/guides/CONTACT_OWNED_SOURCE_BUILD.md`，结论 `CONTACT_OWNED_SOURCE_VALIDATION.md`。

| 证据 | 位置 |
|---|---|
| 编码前HEAD/理论/BUILD/共享源 | before_implementation.json、before_source/ |
| 实际前序号均分/代际/251尾段澄清 | before_actual_protocol_clarification.json、before_owner_protocol_clarification/；冻结理论另含49+1ms时钟规则 |
| 初次构建/异常类型回归失败及修复 | build_ready/rebuild日志、ctest_ready.log、build_final_ready.log、ctest_final_ready.log |
| 两树19 CTest/191 GTest | ctest_final_ready.log、ctest_isolated_ready.log；构建目录/空复制源在/var/tmp/aruco_owned_source_20261024/development、isolated/ |
| 新Python初9/夹具后12/最终16（含零LP原生IPC异常探针）、旧七模块两树 | python_*ready/delivery*.log、python_contact_*.log |
| 实际ELF/项目源/头/flags/link/cache/ldd/883文件身份 | frozen_execution/、before_actual_execution.json、actual_command.json、after_execution_identity.json |
| 原251输入 | actual/frames.json，SHAb983eb64065b9e9a3ac7a701de0b2e24e117f43204328fde16d8c244bbd5dbe4；前194同原1f23…3ade |
| 无P/旧点/λ的必要方向输入 | directions.json、actual/directions.json；从原02df…49921f白名单准备 |
| 全部观测/初始化/迟到/恢复/原始诊断 | actual/axis{0..5}_owner{0..2}.jsonl.xz，合并器merge.jsonl.xz；总36443780B；每流SHA在evidence_inventory/independent_report |
| 启动/20Hz发送/worker与父解码/发布/退出全时钟 | actual/setup.json、receipts.jsonl、publications.jsonl、clock.json、各stderr及actual_process_exit.json |
| 两独立完整数学/版本/时钟读者 | independent_report.json、independent_isolated_report.json，同SHAad0d18edcf42083f2ecb22dc38c409c2fc32748f32beb008f67b412f83fbd1cb |
| 只读链路成本/193编码字节审计 | cost_diagnosis.json、encoded_byte_audit.json；不是额外source执行或CPU归因 |
| 真实小型失败回归 | test/contact_owned_source_offline/fixtures/current_deadline_failure.json.xz，22756B/SHA4d31b74b…46ab4f3 |
| 三包791及完整环境/命令 | package_incremental_commands/environment.json、package_completion.json、package_build/test/test_result.log |
| 原append/append_many与运行后原生源身份 | cpp_and_append_identity.json |
| 全证据与最终身份 | evidence_inventory.json、completion.json |

/home源分区只有50MiB，未清理任何旧证据。RUN/actual软链接到 `/var/tmp/aruco_owned_source_20261024/retained_evidence/actual`；retained_evidence是外置保留证据，禁止作为编译缓存清理。原始输入/全部无损输出/时钟在该处，实际ELF/源码/元数据留RUN/frozen_execution。使用实际存储路径计时，不与旧另一路径成本作公平加速结论。

唯一实际251已结束，十二worker及合并器全exit0，无旧进程待轮询。第193仅3/12 timely，查询未启动，不填25ms或窗口改善通过；runner已STOP。复制源独立读者只是只读重复核验，未重跑producer。全部旧STOP、已见回归身份及离线禁令保持，完整goal仍false。
