# 动态首触后支撑闭合离线复验

从工作树根目录执行。Ubuntu Jammy 工具链为 Python 3.10、NumPy 1.21.5、Matplotlib 3.5.1，发行版依赖可用 sudo apt install python3 python3-numpy python3-matplotlib coreutils 安装。无需 ROS 或原评价器可执行文件。需保留冻结输入与相邻工作树中的只读合同、验收与远端回执。

独立程序先核对最多 64 条 SHA pins 与原 manifest，再检查采用链和实际事件。用封存状态、控制量和原参数复算各时刻力、力矩、运动学、quiet 与闭合预算。端点量误差限 1e−10 SI，反馈命令误差限 1e−11 SI。输出逐步样本、精简 JSON、负对照日志、英文 SI 同尺度图和封存清单。复验隔离于 /tmp 并对科学产物做逐字节比较。

    suite=src/aruco_precision_landing_cpp/test/contact_dynamic_postcontact_support_offline
    out=build/contact_dynamic_postcontact_support_20261201
    scratch=$(mktemp -d /tmp/postcontact-review.XXXXXXXX)
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC MPLCONFIGDIR="$scratch/mpl" timeout 2700s /usr/bin/python3 -B "$suite/run.py" "$out"
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC MPLCONFIGDIR="$scratch/mpl" timeout 900s /usr/bin/python3 -B "$suite/run.py" "$scratch/readback" --compare "$out"
    (cd "$out" && sha256sum -c SHA256SUMS)

作者运行限定 2026-12-01 UTC 当天。启动与封口检查磁盘余量至少 512 MiB，证据上限 16 MiB。输出目录必须全新，失败目录保留。仅执行本配对的只读分析。

作者封口附带首次开发失败时，向作者命令追加 --development-failure PATH；复验以封存的 development_failure.log 核对历史文件身份。source_snapshot.tar 含本诊断脚本、pins 与 4 份任务文档，便于在与当前工作树分离的环境核对生成来源。执行收据记录工具链、时钟和耗时。报告的图使用 Agg 与随 Matplotlib 提供的 DejaVu Sans，PDF 去除生成时戳，SVG 带固定散列盐，PNG 为 300 dpi。证据 SHA 覆盖逐足样本、诊断、原件身份、图、测试、开发失败和源码快照。独立复验用新输出目录。
