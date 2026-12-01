# 滑移驻留参考离线构建

从冻结工作树根执行。使用 Ubuntu 22.04 的 g++-11（11.4）、Eigen 3.4、nlohmann-json 3.10、Python 3.10、NumPy 1.21.5 和 coreutils。隔离机器可用 `apt install g++-11 libeigen3-dev nlohmann-json3-dev python3 python3-numpy coreutils` 配置。输入清单指向当前工作树及同级冻结审查目录。依赖说明沿用固定参考；无 ROS 或求解器依赖。

1. 校验输入 SHA 和至少 512 MiB 可用空间。writer 2700 s、reviewer 900 s、UTC 日 24 任务、证据 16 MiB，本阶段 2 tasks/1 revision。
2. 在 /tmp 编译冻结点态桥。Python 从冻结配置取模型及限制，以 0.5/0.25 ms RK4 积分 400/800 步，取 41 个共同点。原点态桥每次最多 43 点，仅调用 evaluate 和 sampled_quiet。桥里的 previous 参数是 API 占位。
3. 检查收敛、逐足力和状态导数、水平静态对照以及原布尔门。输出 JSON、精简报告和源/产物 SHA。原门失败是诊断结果，须随报告交付。

```bash
P=src/aruco_precision_landing_cpp
D="$P/test/contact_dynamic_support_moving_reference_offline"
OUT=build/contact_dynamic_support_moving_reference_20261202
df -Pm "$OUT" /tmp
sha256sum -c "$D/inputs.sha256"
RUN=$(mktemp -d /tmp/contact-moving.XXXXXX)
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC TMPDIR="$RUN" timeout 180s g++-11 \
  -std=c++17 -O1 -Wall -Wextra -ffunction-sections -fdata-sections -Wl,--gc-sections \
  -I/usr/include/eigen3 -I"$P/include" -I"$P/test/terminal_nmpc_offline" \
  -I"$P/test/contact_postcapture_offline" "$P/test/contact_dynamic_support_reference_offline/point_evaluator.cpp" \
  "$P/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp" \
  "$P/test/terminal_nmpc_offline/terminal_continuous_plant.cpp" \
  "$P/src/terminal_nominal_model.cpp" -o "$RUN/point_evaluator"
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC OPENBLAS_NUM_THREADS=1 timeout 60s \
  /usr/bin/python3 -B "$D/moving_reference.py" "$RUN/point_evaluator" "$OUT"
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC OPENBLAS_NUM_THREADS=1 timeout 60s \
  /usr/bin/python3 -B "$D/test_evidence.py" "$OUT"
sha256sum -c "$OUT/SHA256SUMS"
```

产物使用独占创建。复核时可在 OUT 内建立独立子目录，将最后一个 Python 参数指向该子目录，比较两个 JSON。
