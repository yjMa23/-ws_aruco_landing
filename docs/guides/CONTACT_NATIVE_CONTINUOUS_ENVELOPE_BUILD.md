# 原生连续包络构建与验证

执行顺序：冻结父输入/源码 → 实现原公式 → 单元 → 20 全量 → Fraction 独立核验 → 冷构建重放 → 同步文档。每步保留实际命令、log、退出码；旧 RUN 不覆盖。

模块位于 `src/aruco_precision_landing_cpp/test/contact_native_continuous_offline`，仅 C++17、GTest 和已验 header-only Interval，无 ROS/新依赖。工具链沿用父原生 gap 的 GCC/CMake/GTest；精确版本在 RUN 工具链记录。Python 仅标准库及父精确 Fraction 参考，不参与原生 kernel 计时。

在仓库根目录，选全新 RUN：

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
mkdir -p "$RUN/tmp"
cmake -S src/aruco_precision_landing_cpp/test/contact_native_continuous_offline -B "$RUN/native" -DCMAKE_BUILD_TYPE=Release
cmake --build "$RUN/native" -j2
ctest --test-dir "$RUN/native" --output-on-failure
python3 src/aruco_precision_landing_cpp/test/contact_native_continuous_offline/make_inputs.py --run "$RUN"
python3 src/aruco_precision_landing_cpp/test/contact_native_continuous_offline/run_export.py --run "$RUN"
python3 src/aruco_precision_landing_cpp/test/contact_native_continuous_offline/verify_native_continuous.py --run "$RUN"
```

输入来自 `build/contact_joint_continuous_20261019` 已完成独立核验的 20 个快照与连续结果；只提取 anchor_error、derivative_caps、nominal_amplitudes 和名义 roll/pitch rate，使用 Fraction 到 binary64 向外转换并留原有理数。先核父输入/output SHA 与独立 PASS，禁止读取 evaluation/GT 文件。输出为每例全部 200 cell、四球和逐例计时；控制、窗口、plant、cal/test 不调用。

验收依理论文档，不以单元或编译成功替代全量数学/冷重放。原/冷原始数据和完整源码按 manifest 封存，所有成员实际写出/fsync/重读后才报告可恢复。全仓构建/测试仍属于整个 Goal 的最终交付门，本模块不代替它。
