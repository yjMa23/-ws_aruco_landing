# 驻留参考逆动力学离线构建

从冻结工作树根执行。Ubuntu 22.04 系统包 g++-11（11.4）、Eigen 3.4、nlohmann-json 3.10、Python 3.10、NumPy 1.21.5 与 coreutils。等效隔离环境可用 `apt install g++-11 libeigen3-dev nlohmann-json3-dev python3 python3-numpy coreutils` 配置。Python 读取冻结 JSON 和 SHA 清单，解析参考并向仅包含原评价入口的 C++ 子进程送有限点。无 ROS、求解器和生成模型依赖。该子进程的 previous 参数等于当前虚拟点命令，仅满足 evaluator API 的入参约束，真实首步 slew 保持 UNKNOWN。

1. 确认本目录及相邻合同目录的输入 SHA。理论文档给出坐标和力学公式。
2. 构建仅点态的 C++ 原评价桥，Python 通过 stdin/stdout 传递有限参考点。
3. 运行有界测试。静态力残差 ≤1e−10 N，解析与独立有限差分误差 ≤5e−8（SI），原 evaluator 的逐项误差 ≤1e−10（SI），人工固定 0.02 rad 非零 roll 的必要条件被违反。原 quiet 布尔值不应用数值容差。
4. 生成并核对 41 点 JSON 和精简摘要。用同独立目录重新生成并逐字比较。报告未执行任何实际运动。仅在 >=512 MiB 可用时执行；所有证据与日志合计 ≤16 MiB，writer/review 分别 2700/900 s，每 UTC 日 ≤24 任务，本阶段最多 2 tasks/1 revision。

```bash
P=src/aruco_precision_landing_cpp
D="$P/test/contact_dynamic_support_reference_offline"
OUT=build/contact_dynamic_support_reference_wrench_20261202
RUN=$(mktemp -d "$OUT/reproduce.XXXXXX")
df -Pm "$OUT"
sha256sum -c "$OUT/inputs.sha256"
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC TMPDIR="$PWD/$RUN" timeout 180s g++-11 \
  -std=c++17 -O1 -Wall -Wextra -ffunction-sections -fdata-sections -Wl,--gc-sections \
  -I/usr/include/eigen3 -I"$P/include" -I"$P/test/terminal_nmpc_offline" \
  -I"$P/test/contact_postcapture_offline" "$D/point_evaluator.cpp" \
  "$P/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp" \
  "$P/test/terminal_nmpc_offline/terminal_continuous_plant.cpp" \
  "$P/src/terminal_nominal_model.cpp" -o "$RUN/point_evaluator"
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC OPENBLAS_NUM_THREADS=1 timeout 60s \
  /usr/bin/python3 -B "$D/test_reference.py" "$RUN/point_evaluator"
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC OPENBLAS_NUM_THREADS=1 timeout 60s \
  /usr/bin/python3 -B "$D/reference.py" "$RUN/point_evaluator" "$RUN"
cmp "$RUN/points.json" "$OUT/points.json"
cmp "$RUN/summary.json" "$OUT/summary.json"
sha256sum -c "$OUT/SHA256SUMS"
```
