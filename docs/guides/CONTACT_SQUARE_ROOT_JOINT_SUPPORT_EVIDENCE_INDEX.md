# 平方根联合支持证据索引

2026-10-24，结论见`docs/results/CONTACT_SQUARE_ROOT_JOINT_SUPPORT_VALIDATION.md`：120数学通过、66.794145ms超25ms，固定候选STOP；不是源50ms/窗口/命令/接触成功。无需等待/重启真实worker，不重复原6/120或单线性步。仅离线，全部旧失败/原输入/基准保留。

理论`docs/reference/CONTACT_SQUARE_ROOT_JOINT_SUPPORT.md`、BUILD/IMPLEMENTATION/SCREEN位于本guides目录。实现`src/aruco_precision_landing_cpp/test/contact_square_root_joint_support_offline`，只引旧Problem类型/Interval头，不调用旧certify/solver、无ROS/GT。系统工具链与完整构建/复制源/命令见BUILD。真实数据只作已见回归。

RUN=`build/contact_square_root_joint_support_20261024`（证据外置、不进git）：

- `before_implementation.json`、`before_implementation_final.json`、`implementation_contract_before_code.json`、`probe_contract_before_code.txt`、`BUILD.initial.md`、`SCREEN.before_code.md`：代码前合同。
- `first_compile_failure`：两次原错误源码/日志，不覆盖。`build_complete.log/tests_complete.log/ctest_final.log`及`python_screen_tests.log/newton_synthetic_boundary.log`：前置实际构建测试。
- `synthetic_complete.jsonl` SHA f00e013b0be761aead945d691f9b56140ff06df2cd9316201cf38f415a98fa98、`synthetic_complete_report.json`：8批22支持/6下界/4Newton解析。
- `isolated`、`isolated_screen`：复制源与相邻头、全新CMake/构建测试/合成读者，非链接原build；`isolated_screen/source_manifest.json`为筛选前源清单。
- `actual_recorded_affine/before.json/input.jsonl/stdout.jsonl/stderr.log/execution.json`：一次线性步原件；两份`independent_report.json/isolated_report.json`同SHA b8468b239f77de20bcc3383331e60609c6a06158dd596dd21071b12aa221fbd5。无LP重放。
- `actual_screen/preflight.json/before.json/stdout.jsonl/stderr.log/execution.json`：一次原六模型筛选；raw1320219B/SHA8979c08ff8874e964a49c50ad6eb0bf5585fa99903af46351df9f6e255bb2aea、execution SHA6e70f0b814ec659961b2e3b33dd4d40375677c47b5136ac7e1f497e675319851。两份独立报告同SHA58f38774154b782927b28ba723a1a5aba45f698f61ed271bc1b685864cc881c2，均exit1/数学真/成本假；`actual_screen_driver.log`及`isolated_reader.log`记录真实退出。不能把native0改称资格通过。
- `readonly_cost_census.json`：仅由最终iteration和固定循环计1387分解/2774rhs及真实分段时钟；0新solver，不是stage profiling。
- `postscreen_build.log/postscreen_ctest.log`及隔离同名文件：最终26 GTest；`final_python.log/isolated_screen/postscreen_python.log`：23 Python含4新只读真实投影；原筛选前19项日志不改。
- `frozen_document_versions/receipt.json`：保留单线性步/筛选时的10份理论/构建/CMake/测试版本并按原freeze SHA核同一。线性步后只新增screen target/BUILD附录的两份旧版以删除明确后加段重建，逐原SHA验证；其余为字节复制（含新增恢复测试前的batch_test），不伪称实际提前复制。源码数学六文件从线性步至实际screen逐SHA不变；后续新增已见夹具/测试和结论文档，并仅收紧两个cpp的环境拒绝mask，数值算法/profile不改。
- `prepare_vrx_offline_assets.py/log`、`vrx_offline_asset_provenance_verified.json`及`package_commands.json/package_*log/package_progress.json/package_completion.json`：按AGENTS另建三包colcon。14份现成VRX资产按固定7609d1bd90ce7edb29d040a082f949e8b089c864 Git tree/blob与大小/SHA核验后复制；依赖既有ROS、传感器及固定OSQP/OsqpEigen前缀，未启动节点。已完成build/test/test-result全0、791 tests/0 errors/0 failures/0 skipped，原日志保留，不用colcon替代新standalone测试。
- `pre_rounding_guard_fix`保存SSE舍入漏拒的原两cpp/测试及失败复现；`guard_fixed_*`和隔离同名文件是最终26 GTest/23 Python、8进程与解析数学验证。原6/120/单线性步不重跑。`actual_recorded_affine/frozen_affine_probe`从原隔离ELF按原SHA复制；`actual_screen/frozen_screen_probe`从`reconstructed_original_screen`按原源新构建、原349824B/SHA7feda2f12cccfbbb11140942807b29fd2a0b1ab41f508828af50270d0694ba73逐字节匹配后保留，原receipt明确这是后置重建而非提前复制，无实际执行/LP。
- `completion.json`：本里程碑最终明确文件清单/SHA和退出状态；不绑定编译器/CTest滚动scratch，不另称归档恢复或干净机器验证。系统头/运行库的精确SHA在before，作为外置已声明依赖；原输入/固定L与旧诊断trace的SHA及原路径在SCREEN/BUILD。全部原件仍保留。

小型已见git夹具：`fixtures/synthetic.jsonl.xz`（合成）、`recorded_affine.json.xz` 13648B/SHA05bde49f4fa92a3cb85165e3c3743480550e4eb8e2559d9868a89c2d0e653c59、`screen_cost_stop.json.xz` 56696B/SHA002ecbb01fbfb133349f218d3099cc8b2d60647ce7171d7b570d55f36abe4634。真实线性回归还只读相邻旧`contact_batch_interior_diagnostic_offline/fixtures/case0_llt_failure.json.xz`，20792B/SHA849847cacdbab718d94c1d67d6e810a871ee7348642f0dc6231a5e327f57a3c9；复制源最终23测试须一起声明复制该文件。没有把原1.3MB实际raw或build/install/log提交。
