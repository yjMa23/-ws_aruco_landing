# 有限机会共同执行复现

先读[合同](../reference/CONTACT_BOUNDED_COMMON_SEARCH.md)。复用原C++17/GCC11/Eigen/GTest、acados v0.4.0、三个原54文件目标库、Python标准库/NumPy/PyYAML及原ROS-free common构建；不新增依赖或重新生成模型。

只改 `test/contact_common_mission_offline/CMakeLists.txt` 和 `contact_common_mission_test.cpp` 的test-only显式选择、已有2次预算和搜索accounting；共享Candidate/window/solver/owner/native不改。新独立调度读者复用已有common数学reference，并额外逐source/事件重建端点与offset；自检必须拒绝删端点、错误轮转/过期、超预算、错误TRIED分类。原actual独立读者另跑，不能用新accounting reader替代。

新RUN `build/contact_bounded_common_search_20261015`，实际目录 `/var/tmp/contact_bounded_common_search_run_20261015`；统一由项目根执行。继承前轮 `contact_vertical_capture_reachability_20261014/common_configure_plan.json` 的完整argv，仅新-B目录并显式添加 `-DCONTACT_COMMON_BOUNDED_SEARCH=ON`、`-DCONTACT_COMMON_COLD_GAP_RESERVATION=ON`。原20端点、.05/.005、30s、所有ball/caps和门不改；配置/生成文件SHA/完整依赖保存。本轮3实际计时必须相同tmpfs输出、顺序执行，计时期间无本轮编译或压缩并行。

每组先配置/编译common和period目标，记录真实对象/依赖/实际链接库；执行48任务与period回归，再分别运行原 `test_common_mission_reference.py` 及新的调度读者。输出144任务指标、全部完整周期与window/solver/backend原样本、完整steps/native/events/request/result/错误分类；冻结baseline每组51文件与原证据字节一致。相关窗口/既有预算行为使用原测试，新的包级源码若未改变，仅在1263已验证依赖/实际对象/库SHA逐值相同的范围内明确复用前轮安全33/571/604，不声称重新运行。

每个命令由RUN run.py记录argv/env/exit/logSHA；所有原FAIL、dirty/index与冻结baseline保护，无stage/commit/push。全新raw输出不可覆盖已有数据。空间不足时先核不变持久archive SHA及已实际恢复记录，再逐文件核本轮自身重复副本，才允许回收。原失败字节永远保留。三档案与最终源码/文档/日志封存后必须实际写入/fsync/读SHA验证；所有结果限离线接触前，GOAL仍ACTIVE。

当前调度读者为 `test/contact_common_mission_offline/test_bounded_search_reference.py`，先运行 `--self-test` 验6类篡改，再传 `--cases <新build/cases> --output <新JSON>`；原common执行读者另跑。原Bound成功结果允许空reason，solver标志采用既有0/1或JSON boolean；失败原因须非空，Bound须有真实solver记录。`first_request_identity.py`独立核75首请求字节，`aggregate_search.py`从持久档案重建完整端点CSV。完整周期和子边界用 `combine.py`、`timing_boundaries.py` 重读核统计，不补造旧耗时。

精确新空回归配置在RUN `regression_configure_command.json`，只实际执行 `contact_common_search_budget_test` 和 `contact_window_task_test`；两个非法配置及所有失败命令/退出码另存。原低层/安全包复用范围和逐SHA证据见 `source_boundary_and_regression_reuse.json`。本次结果仍2完整超时/5最终raw4及其它原门拒绝，见[结果报告](../results/CONTACT_BOUNDED_COMMON_SEARCH_VALIDATION.md)；复现应保留FAIL，不调整断言或门限追求全绿。
