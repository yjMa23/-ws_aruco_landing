# 原生联合间隙收紧重放

最终source test/contact_native_gap_offline，RUN build/contact_native_gap_20261019。先读理论/BUILD/INPUT_ALIGNMENT/RATE_FRAME及VALIDATION。依赖现有GCC11.4/CMake3.22/C++17/Eigen3/GTest1.11、Python3.10/NumPy1.21/SciPy1.8/mpmath1.3，不新装库或用ROS/solver。代码、核心四源/头、Python import闭包、实际最终frame_inputs及初始两代输入已入literal。

physical位置均在/var/tmp/contact_native_gap_20261019：native为构建、data/aligned_inputs为未消费旧输入、frame_inputs为最终、raw_storage为原始输出/耗时、archives为字面档案、restored为实际恢复。RUN链接/索引保留全部SHA。移交必须带索引外置件，不能只复制HOME。按original_manifest核archive SHA/成员/mode后逐项安全解到新空目录核SHA；154成员已实际恢复，其中已验证旧输入及原成功raw的恢复副本可按receipt回收，原件和literal不删除。

在恢复repo根、新RUN/tmp（不要覆盖原RUN），设置PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1、PYTHONPATH=''、TMPDIR=新RUN/tmp，按archive_replay.py顺序：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_native_gap_offline -B "$RUN/native"
cmake --build "$RUN/native" --target native_gap_test contact_uncertainty_tightening_test contact_uncertainty_probe export_native_gap -j1
ctest --test-dir "$RUN/native" --output-on-failure
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_native_gap_offline -p 'test_*.py'
```

复制最终frame_inputs、verified_input_receipt和implementation_freeze；按archive_replay.py为新source/实际binary创建benchmark/independent协议，不能伪造旧binary SHA。然后：

```bash
python3 src/aruco_precision_landing_cpp/test/contact_native_gap_offline/run_export.py --run "$RUN" --binary "$RUN/native/export_native_gap"
python3 src/aruco_precision_landing_cpp/test/contact_native_gap_offline/verify_native_gap_results.py --run "$RUN" --output "$RUN/independent_report.json"
```

预期8060记录、32240 gap区间、8060×39/42参考/分量核验、16124矩阵回归，原/冷非时间结果相同；7新C++/5Python及原回归均exit0，完整独立约75s（是离线验证，不是在线成本）。原本输入抽取/父字段核对若重跑，需要另按父continuous模块索引恢复完整父20；本冷重放从已经独立核验的实际紧凑输入开始，不假称重证父820694证书。

verified_lifecycle叠加冷raw/全部实际耗时/最新文档及收据，completion_receipts最后叠加；每档案均有逐成员actual restore凭证。新冷binary原字节也入metadata；旧时间csv只在原/冷所有字段同一以外另存，不能说全部raw字节同一。源码没有注册新H/proof或改旧控制器，所有点仍构造几何证据，不是原5m实际闭环/接触驻留或全50ms。

最终delivery_replay_supplement在completion_receipts之后叠加，含冷重放实际消费的frame_inputs三文件及最终退出/log；因此恢复原冷记录的全部输入路径不依赖原/var/tmp，所有SHA按补充manifest验证。
