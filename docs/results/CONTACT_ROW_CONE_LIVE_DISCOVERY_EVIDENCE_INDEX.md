# 原行族真实发现停止证据索引

事实SYSTEM §14.147，唯一当前任务入口NEXT。RUN `build/contact_row_cone_live_discovery_20261024`。真实backend仅一次回放且已STOP，当前run_live.py入口锁死；不重跑旧670、5500/源或caltest。

| 内容 | RUN位置 |
|---|---|
| 代码前理论/BUILD及更正依赖冻结 | `before_implementation.json`、`before_implementation_ready.json`、`before_implementation_final.json`、同名/ready md、`dependency_draft_before_inspection.md` |
| 唯一实际前源/头/ELF/依赖与输入 | `actual/before_execution.json`、`actual/frozen_source/`、`actual/row_cone_live_probe`、`actual/input.json` |
| 输入严格剥离及独立评价分离 | `actual/prepare.log`、`prepare_process.json` |
| 全部原始实际raw/部分输出/失败/成本门 | `actual/stdout.cbor`、`stderr.log`、`process.json`、`gate.json`、`independent.log`、`actual_driver.log` |
| 实际前开发/空复制源28 GTest/20+14 Python | `ctest_ready.log`、`python_original.log`、`python_live_final.log`、`isolated/`对应日志与构建/头来源 |
| 首合成测试三失败 | `ctest_initial.log`、`python_live_initial.log`、`python_live_phase.log` |
| 同raw零新调用前缀/负值/旧正证书/成本 | `failure_and_prefix_audit.json`（首不含事务细分版保留）、`failure_and_prefix_cost_audit.json`、`isolated_final/failure_and_prefix_cost_audit.json` |
| 最终18只读/合成live Python | `python_live_with_fixture.log`、`isolated_final/python_live_with_fixture.log` |
| 最终reader树与原native源码同一 | `isolated_final/source/`、`same_compiled_native_sources.json`；native仍原isolated/build ELF |
| 全仓三包791新重验/规定环境 | `package_incremental_commands.json`、`package_incremental_environment.json`、`package_completion.json`、`package_test_result.log`及build/test新日志 |
| 版本可取及最终绑定 | `protected_versions_available.json`、`completion.json` |

完整SHA/16052B原失败夹具/计时口径见VALIDATION。最终合成和同raw只读重核见[复核命令](../guides/CONTACT_ROW_CONE_LIVE_DISCOVERY_REPLAY.md)。前缀数学通过不生成缺失native summary、不替完整670/120固定L或时限资格；原第12组失败和316.586960ms始终FAIL。源码只在实际后增加只读审计/fixture/tests并锁runner，C++原语/物理/门未变。所有原输入/失败/冻结基准/外置原件保留，提交排除CSV/build/install/log/大归档，不push，不启动节点。
