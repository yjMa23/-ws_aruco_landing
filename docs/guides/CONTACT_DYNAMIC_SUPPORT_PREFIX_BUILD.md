# 连续净空离线构建

从工作树根执行。采用 Ubuntu 22.04 软件包 g++-11、libeigen3-dev（3.4）、nlohmann-json3-dev（3.10）、python3（3.10）、python3-numpy（1.21.5）、python3-scipy（1.8.0）及 coreutils。可在隔离 Ubuntu 环境以 apt install 安装这些包。

    P=src/aruco_precision_landing_cpp
    D="$P/test/contact_dynamic_support_prefix_offline"
    W="$P/test/contact_dynamic_joint_witness_offline"
    OUT=build/contact_dynamic_support_prefix_20261202
    mkdir -p "$OUT"
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC timeout 180s g++ -std=c++17 -O3 -shared -fPIC -I/usr/include/eigen3 -I"$P/include" "$W/model.cpp" "$P/test/terminal_nmpc_offline/terminal_continuous_plant.cpp" -o "$OUT/libwitness.so"
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 timeout 60s /usr/bin/python3 -B "$D/test_prefix.py"

冻结 C++ 网格按持有段输出双端点。Python 新约束加在原支撑进入目标、约束及 CENTER 种子上。确定性测试检查解析余项、采样漏检、法向速度符号、切换行归属、四足导数界及两条封存序列。矩阵指数独立检查点值。唯一求解由独占尝试记录锁定，100 迭代与 180 s 双界；另外以独立命令读取候选并核验原路径、足迹、冲击、最早根和支撑门。资源门为 512 MiB 空闲、16 MiB 证据上限。失败保留原结果、停止主配对。

已消费的唯一求解调用为 `timeout 200s /usr/bin/python3 -B "$D/candidate.py" solve`，沿用上面的隔离环境变量。原样保留其尝试与迭代记录。验证调用为 `timeout 120s /usr/bin/python3 -B "$D/candidate.py" verify`，报告独占写入。现有证据目录中可只读复核：

    sha256sum -c "$OUT/inputs.sha256"
    sha256sum -c "$OUT/SHA256SUMS"
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 timeout 60s /usr/bin/python3 -B "$D/readback_roots.py" | cmp - "$OUT/root-readback.json"

复算网格、编译库仅读固定模型。库重建需使用独立输出位置，以保留证据目录内封存产物。
