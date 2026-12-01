# 有序首触离线构建与复核

从工作树根运行。采用 Ubuntu 22.04、g++-11、Eigen 3.4、nlohmann-json 3.10、Python 3.10、NumPy 1.21.5、SciPy 1.8.0 和 coreutils，来源为 Ubuntu 软件包。隔离环境中可用 `apt install g++-11 libeigen3-dev nlohmann-json3-dev python3 python3-numpy python3-scipy coreutils` 安装。

    P=src/aruco_precision_landing_cpp
    D="$P/test/contact_dynamic_support_ordered_offline"
    W="$P/test/contact_dynamic_joint_witness_offline"
    OUT=build/contact_dynamic_support_ordered_20261202
    mkdir -p "$OUT"
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC timeout 180s g++-11 -std=c++17 -O3 -shared -fPIC -I/usr/include/eigen3 -I"$P/include" "$W/model.cpp" "$P/test/terminal_nmpc_offline/terminal_continuous_plant.cpp" -o "$OUT/libwitness.so"
    sha256sum -c "$OUT/inputs.sha256"
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 timeout 60s /usr/bin/python3 -B "$D/test_ordered.py"

冻结 C++ 模型按保持段输出网格。先验证原反例和端点符号，再冻结方法身份。唯一求解使用相同隔离环境，运行 `timeout 185s /usr/bin/python3 -B "$D/ordered.py" solve`。尝试文件独占创建，记录初值、每次主要迭代和退出状态，内部限制 100 次迭代及 180 s。已有求解证据时仅可复核。用相同环境运行 `timeout 120s /usr/bin/python3 -B "$D/ordered.py" verify`，结果独占写入。复核从保存的指令独立计算物理余量并调用冻结连续核验。准入失败保留 STOP 和原始结果。预算为空闲至少 512 MiB，日志和证据最多 16 MiB。

已有记录时按下列命令只读复核注册、归档及候选结果。原 prefix 测试额外验证持有切换两侧的导数，以及独立矩阵指数点值。

    sha256sum -c "$OUT/registration.sha256"
    sha256sum -c "$OUT/SHA256SUMS"
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 timeout 60s /usr/bin/python3 -B "$P/test/contact_dynamic_support_prefix_offline/test_prefix.py"
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH="$D" timeout 120s /usr/bin/python3 -B - <<'PY'
    import ordered
    model, start = ordered.load_model()
    path = ordered.OUT / "B.candidate.json"
    assert ordered.readback(model, start, path) == ordered.entry.load(
        ordered.OUT / "B.verification.json")
    print("Saved-candidate readback matches")
    PY

如需重新编译冻结模型，编译输出另选空目录以保留封存库。
