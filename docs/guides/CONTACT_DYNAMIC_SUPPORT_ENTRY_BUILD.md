# 首触支撑进入有界离线构建

使用 Ubuntu 22.04、GCC 11 C++17、Eigen 3.4、nlohmann/json 3.10、Python 3.10、NumPy 1.21.5、SciPy 1.8.0、GNU coreutils。依赖来自 Ubuntu 的 g++-11 libeigen3-dev nlohmann-json3-dev python3 python3-numpy python3-scipy coreutils。复用冻结构建接口与原评价器。以下命令从工作树根运行，所有输出写入指定证据目录。

    P=src/aruco_precision_landing_cpp
    D="$P/test/contact_dynamic_support_entry_offline"
    W="$P/test/contact_dynamic_joint_witness_offline"
    OUT=build/contact_dynamic_support_entry_20261201
    mkdir -p "$OUT"
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC timeout 180s g++ -std=c++17 -O3 -shared -fPIC -I/usr/include/eigen3 -I"$P/include" "$W/model.cpp" "$P/test/terminal_nmpc_offline/terminal_continuous_plant.cpp" -o "$OUT/libwitness.so"
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    timeout 60s /usr/bin/python3 -B "$D/test_entry.py"
    timeout 200s /usr/bin/python3 -B "$D/entry.py" solve "$OUT"
    timeout 120s /usr/bin/python3 -B "$D/entry.py" verify "$OUT"

数据从封存实际 CENTER Tc 和旧命令进入 C++ 逐节点网格，再由一次 SLSQP 生成 B 序列。独立读回从磁盘重算全部命令和连续前缀，以 ≤1 µs 的最早根括号检验新旧门。根或求解不通过即停止主配对，保留迭代与原因。复核仅重读并使用新报告名，尝试标记独占写入。准入必须经独立本机审查，且 A 单次运行须重现历史非计时对象才能继续 B。证据 ≤16 MiB，空闲 ≥512 MiB，writer ≤2700 s，独立复核 ≤900 s。

本次求解已经消耗。独立读回复用原候选和已构建库，只执行 `verify "$OUT" --report B.independent-verification.json`，随后比较两份验证报告。构建说明中的求解命令用于记录实际操作。捕获请求草稿尚无获准运行入口。
