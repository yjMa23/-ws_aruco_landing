# 固定命令因果配对构建与独立复读

使用 Ubuntu 22.04、GCC 11 C++17、Eigen 3.4、nlohmann/json 3.10、Python 3.10、Matplotlib 3.5 Agg 和 GNU coreutils。依赖来自 Ubuntu 系统包，复现机可安装 g++-11 libeigen3-dev nlohmann-json3-dev python3 python3-matplotlib coreutils。原 nominal model、连续 plant、甲板轨迹、postcapture evaluator 直接编入 test-only runner。无需 ROS 或求解库。

1. 在指定工作树根验证所有 pins、原 JSONL 请求、原交接及最后采用缓存。核对候选的其余 63 个控制标量与末段推力修正，验证原时钟、冻结参数和限幅。构建新目录下的 ROS-free 可执行文件，负例不执行主配对。
2. 两臂同次登记后，在唯一主试验目录依次执行。每行立即落证据，失败仍保留。检查 512 MiB 可用空间、24 UTC 日次、2700 s 写入上限和 16 MiB 证据上限。主试验开始后只允许只读复算，不能替换主记录。
3. 复读用 Python 从原数据核对采用链、实际时间、事件归属、逐足支撑、积分和两档驻留覆盖。用同尺度白底英文 SI 图表示实际采样及冻结预测。复读预算 900 s。主结果可能是具名负例。要求每臂恰好一个结局，时间不越合同截止，所有原始记录和散列保全。

从工作树根运行，产物位于指定 OUT。脚本按模式分开预检、唯一主试验和复读。

    D=src/aruco_precision_landing_cpp/test/contact_dynamic_causal_pair_offline
    OUT=build/contact_dynamic_causal_pair_20261201
    timeout 240s bash "$D/build.sh" "$OUT"
    timeout 60s python3 -B "$D/experiment.py" preflight "$OUT"
    timeout 120s python3 -B "$D/experiment.py" seal "$OUT"
    timeout 120s python3 -B "$D/readback.py" "$OUT" "$OUT/review"
    MPLCONFIGDIR="$(mktemp -d /tmp/causal-pair-mpl.XXXXXXXX)" timeout 60s python3 -B "$D/plot.py" "$OUT" "$OUT/review"

本机独立审核以封存 SHA、预检和新目录只读复读为入口。Git 操作与 ChatGPT 里程碑裁决在本阶段之外。

## 已封存配对的复核命令

主试验已消耗。在工作树根核对以下证据，使用新子目录生成报告。构建实际使用 `env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC` 的新编译目录，编译命令见 build.sh。实际工具链版本和链接闭包记录在 `compile.*/build.log` 中。直接链接原 `ContactRelativeState` 与 `deck_plane_geometry` 提供的几何函数。NumPy（Ubuntu python3-numpy 1.21 系列）用于只读独立代数计算。依赖记录和冻结文件 SHA 均纳入证据索引。

    D=src/aruco_precision_landing_cpp/test/contact_dynamic_causal_pair_offline
    OUT=build/contact_dynamic_causal_pair_20261201
    REPORT="$OUT/independent_review"
    sha256sum --check "$D/pins.sha256"
    sha256sum --check "$OUT/SHA256SUMS"
    timeout 120s python3 -B "$D/readback.py" "$OUT" "$REPORT"
    timeout 120s python3 -B "$D/audit.py" "$OUT" "$REPORT"
    cmp "$OUT/review/comparison.json" "$REPORT/comparison.json"
    cmp "$OUT/review/capture_audit.json" "$REPORT/capture_audit.json"
    export MPLCONFIGDIR="$(mktemp -d /tmp/causal-pair-mpl.XXXXXXXX)"
    timeout 60s python3 -B "$D/plot.py" "$OUT" "$REPORT"
    timeout 60s python3 -B "$D/detail_plot.py" "$OUT" "$REPORT"

日志中的 `START` 是实际 Tc，`ADOPT` 是边界上实际接收的命令及其前驱，`STEP` 记录接受步，`STEP_FAILURE` 仅为失败试探，`END` 为最后接受状态。原 13 维积分次序为四足法向冲量、外力 NED 冲量、外力矩 NED 冲量、控制功、甲板功、耗散。JSON null 表示缺证或字段不可用。未触及反弹出现在负例与独立读回分类中，主试验保留本次实际观测。独立命令、几何、模型力、采样覆盖和对照图均由封存数据推得。项目根 README、包 README 和操作指南仅核对现有入口，文件编辑限用户指定范围。
