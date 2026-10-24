# 原行族适配与精确复用证据索引

事实SYSTEM §14.146，当前唯一入口NEXT。RUN `build/contact_row_cone_support_20261024`，各真实回放仅一次，原参考成本FAIL不重跑；仅用新输出路径进行同raw只读复核与合成测试。

| 内容 | RUN位置 |
|---|---|
| 两份代码前理论/BUILD/SHA | `before_implementation.json`、`before_exact_reuse_implementation.json`、`exact_reuse_code_before.json`及四份md |
| 首准备失败，零native | `actual_screen/prepare.log`、`before_preparation.json`、`prepare_process.json`、`frozen_source/`、`screen_footer_reproduction.log` |
| 原参考唯一670/成本FAIL | `actual_screen_ready/input.json`、`stdout.cbor`、`process.json`、`gate.json`、`before_execution.json`、`frozen_source/`、`row_cone_probe` |
| 只读重算原重复调用次数 | `reuse_census.json`、`reuse_census.log` |
| 旧实现先复现重复计算 | `reuse_reproduction.log`、`reuse_reproduction_build.log` |
| 新实现唯一同670/必要门PASS | `incremental_actual/input.json`、`stdout.cbor`、`process.json`、`gate.json`、`before_execution.json`、`frozen_source/`、`row_cone_probe` |
| 逐类型/浮点位同一 | `incremental_actual/identity.json`、`identity.log` |
| 同raw两独立精确读者 | `incremental_actual/independent.json`、`incremental_isolated/actual_independent.json`及日志 |
| 最终开发/隔离构建测试21 GTest/20 Python | `incremental_ctest_ready.log`、`incremental_python_ready.log`、`incremental_isolated/{ctest_ready.log,python_ready.log}`及configure/build日志 |
| 测试缺环境错误保留 | `incremental_python_missing_environment.log`、`incremental_isolated/python_missing_environment.log` |
| 旧实现仅合成fixture生成凭证 | `synthetic_reference_receipt.json`、`synthetic_reference_input.json` |
| 全仓三包791/规定环境命令 | `package_sourced_commands.json`、`package_sourced_completion.json`、`package_sourced_test_result.log`和build/test日志 |
| 固定Git树14原VRX blob | `vrx_offline_asset_provenance_verified.json` |
| 版本可取/最终绑定 | `protected_versions_available.json`、`completion.json` |

当前原始输入/两个raw/独立报告完整SHA及计数见VALIDATION。独立读者命令，输出名须新建：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_row_cone_offline/verify.py --input build/contact_row_cone_support_20261024/incremental_actual/input.json --raw build/contact_row_cone_support_20261024/incremental_actual/stdout.cbor --fixed-lowers build/contact_primal_stream_20261023/independent_lower_once/lower_witnesses.json --output build/contact_row_cone_support_20261024/independent_new.json
```

旧参考合成fixture位于`src/aruco_precision_landing_cpp/test/contact_row_cone_offline/fixtures/`。隔离构建须复制新模块及其相邻依赖头，环境ROW_CONE_PROBE指向相应树新构建ELF，详见两份BUILD。该模块未进入生产CMake。不得以已付oracle筛选冒充完整源50ms/新窗口/真实可达采用或plant接触驻留成功；完整goal保持ACTIVE。精确本地提交排除CSV/build/install/log/大型归档，所有失败/输入/冻结基准保留。
