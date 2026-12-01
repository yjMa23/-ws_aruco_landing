# 联合首触见证离线构建与复核

工具链为 Ubuntu 22.04 系统包 g++、libeigen3-dev、nlohmann-json3-dev、python3、python3-numpy、python3-scipy、python3-matplotlib 和 coreutils。C++17，Eigen 3.4，Python 3.10，NumPy 1.21.5，SciPy 1.8.0，Matplotlib 3.5.1。使用已有依赖和 Agg 后端，无联网安装、ROS 或仿真。先核对冻结 SHA 和原始交接，再编译独立共享库。搜索写候选、逐迭代状态和约束余量。验证器从磁盘重读实际序列、重构连续前缀、检查最早根和物理门。每臂独占创建尝试标记，复核仅执行测试和验证，禁止重跑已消耗的搜索。

从指定工作树根执行以下命令，证据目录保留所有文件。

    set -eu
    D=src/aruco_precision_landing_cpp/test/contact_dynamic_joint_witness_offline
    P=src/aruco_precision_landing_cpp
    OUT=build/contact_dynamic_joint_first_touch_witness_20261201
    mkdir -p "$OUT"
    sha256sum --check "$D/pins.sha256"
    test "$(df -Pm . | awk 'NR==2 {print $4}')" -ge 512
    test ! -e "$OUT/libwitness.so"
    g++ -std=c++17 -O3 -shared -fPIC -I/usr/include/eigen3 -I"$P/include" "$D/model.cpp" "$P/test/terminal_nmpc_offline/terminal_continuous_plant.cpp" -o "$OUT/libwitness.so"
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
    export MPLCONFIGDIR=$(mktemp -d /tmp/joint-witness-mpl.XXXXXXXX)
    timeout 60s python3 -B "$D/witness.py" test "$OUT"
    timeout 390s python3 -B "$D/witness.py" search "$OUT"
    timeout 120s python3 -B "$D/witness.py" verify "$OUT"
    timeout 60s python3 -B "$D/plot.py" "$OUT"
    du -sb "$OUT"

预期两臂各有一份真实交接核对、一次搜索和一份连续判定。回归覆盖几何、时间导数、过零、早于名义根、非法命令及无效状态。验证根宽≤1 µs，连续前缀和括号内原门均闭合才记录见证。证据≤16 MiB。

本机工具链实测 GCC 11.4.0、nlohmann/json 3.10.5、GNU coreutils 8.32。共享库只连接系统 C++ 运行库，绑定冻结 C++ 源及 pin SHA 清单中的配置。搜索使用 SciPy 默认有限差分、SLSQP ftol=1e−10，几何重复行与保持段内完全相同的盒/slew 重复行仅在搜索矩阵中去重。完整路径行由独立重读生成。逐足冲击在 0.795 s 对尚未排除的四足施加，根区间只对仍可能先触的脚施加；名义右端延拓只用于根括号及固定目标。各数据行的数组索引定义在 model.cpp 和 C++ 冻结 evaluator。record 在每次 SLSQP 调用前独占写 attempt.json；初猜、major iterate 和返回序列另行保留。

已封存搜索位于上述 OUT 下的 evaluation 子目录。复核使用新报告目录，直接重读候选，不重复调用 search。例如在上述环境中执行：

    RUN="$OUT/evaluation"
    REPORT="$OUT/independent_report"
    timeout 60s python3 -B "$D/witness.py" test "$RUN"
    timeout 120s python3 -B "$D/witness.py" verify "$RUN" --report-dir "$REPORT"
    cmp "$RUN/verified/comparison.json" "$REPORT/comparison.json"
    timeout 60s python3 -B "$D/plot.py" "$REPORT"

作为隔离构建检查，可将共享库输出改到新目录，用同一命令重编，比较 SHA 并以该库执行 test。要直接用新库验证，将 inputs.json 和两臂 candidate.json 只读复制或硬链接到新目录，作为 verify 的输入目录。验证不启动原 CLI 或生成求解库，也不读取旧轨迹未来状态作为候选输入。证据根同级的初次失败文件来自 SLSQP 前准备错误，evaluation 才包含两臂实际调用。报告中 0.8 s 值为名义根右端延拓，不显示为实际观测。原配对模型样本与图独立收录在[诊断说明](../reference/CONTACT_DYNAMIC_FIRST_TOUCH_REACHABILITY.md)。
