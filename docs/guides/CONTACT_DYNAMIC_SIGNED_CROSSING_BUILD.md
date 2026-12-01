# 解析首触数值内余量离线复核

使用 Ubuntu 22.04 已有的 C++17 离线共享库、Python 3.10、NumPy 1.21.5、SciPy 1.8.0、Matplotlib 3.5.1、GNU coreutils。系统包来源和库构建沿用[上一阶段指南](CONTACT_DYNAMIC_JOINT_FIRST_TOUCH_WITNESS_BUILD.md)。本阶段使用其 SHA 固定的共享库，无新增依赖或安装步骤。SciPy 使用空间旋转和矩阵指数，Matplotlib 使用 Agg。

从任务工作树根执行。保留至少 512 MiB 可用空间，证据加日志≤16 MiB。

    set -eu
    D=src/aruco_precision_landing_cpp/test/contact_dynamic_signed_crossing_offline
    OUT=build/contact_dynamic_signed_crossing_20261201
    mkdir -p "$OUT"
    test "$(df -Pm . | awk 'NR==2 {print $4}')" -ge 512
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
    export MPLCONFIGDIR=$(mktemp -d /tmp/signed-crossing-mpl.XXXXXXXX)
    sha256sum -c "$D/pins.sha256"
    sha256sum -c src/aruco_precision_landing_cpp/test/contact_dynamic_joint_witness_offline/pins.sha256
    timeout 60s python3 -B "$D/regression.py"
    timeout 60s python3 -B "$D/run.py" seal "$OUT"
    timeout 120s python3 -B "$D/run.py" verify "$OUT" "$OUT/verified"
    timeout 60s python3 -B "$D/plot.py" "$OUT/verified"
    du -sb "$OUT"

先冻结理论和身份，再编写指数、死区、早根、竞争脚和门反例，然后实现 crossing.py 的校正、几何和终端判定。run.py 负责封存和汇总，plot.py 只读报告。每臂独占创建尝试标记，校正只执行一次。复核只执行 pins、回归和 verify，改用同一 OUT 下新报告目录，用 cmp 比对 comparison.json。成功须有可靠异号、根宽≤1 µs、连续前缀、原物理门及原截止。复核≤900 s，里程碑由 ChatGPT 裁决。
