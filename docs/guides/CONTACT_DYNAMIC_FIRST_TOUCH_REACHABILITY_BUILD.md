# 动态首触闭合离线复算

方法和坐标见[技术说明](../reference/CONTACT_DYNAMIC_FIRST_TOUCH_REACHABILITY.md)。Python 3.10（系统 python3，标准库）负责验证 SHA、读取 JSONL、解析材料几何、诊断预算和 CSV/JSON。绘图使用本机 Ubuntu 22.04 的 python3-matplotlib 3.5.1（Agg，系统已有）。无需编译、联网或安装软件。输入是原 portable-runtime 证据、工作树中对应源码及两份独立 review，外部 review 目录由参数传入。从当前工作树根运行，输出用新目录；下述隔离复核通过 Python 隔离模式、临时 matplotlib 缓存且只读取封存工件。

```bash
set -eu
D=src/aruco_precision_landing_cpp/test/contact_dynamic_reachability_offline
INPUT=build/contact_window_rl_interface_20261201/portable-runtime
OUT=${REACHABILITY_OUT:-build/contact_dynamic_first_touch_reachability_20261201}
REVIEWS=../ws_aruco_landing-bfd6d961/build/chatgpt_codex/reviews
MPLCONFIGDIR=$(mktemp -d /tmp/contact-reachability-mpl.XXXXXXXX)
export MPLCONFIGDIR
timeout 30s python3 -I -B "$D/test_analyze.py"
timeout 30s python3 -I -B "$D/analyze.py" . "$INPUT" "$REVIEWS" "$OUT"
timeout 30s python3 -I -B "$D/plot.py" "$OUT"
```

输出文件均以独占创建方式写入。重跑可将 `REACHABILITY_OUT` 设为证据目录下新的子目录；相同输入的 JSON/CSV 可以逐字节比较。归档只做原位散列，不解压执行。

预计每臂 18 terminal u0、20 capture ZOH、200 个捕获样本，达到原截止且碰撞量空。预接触有状态锚点复算绝对误差 ≤3e−11（m 或 m/s）；捕获按原数组输出并独立核对端点和有限差分连贯性。捕获固定足区间梯形速度残差 ≤0.0001 m/s、累计绝对净位置残差 ≤5e−6 m，包络切换残差单列；它们是诊断回归预算。输出 `diagnosis.json`、`samples.csv`、`commands.csv` 及同版 SVG/PDF/PNG。JSON 提供预测与观测、预算、运动学、散列和复算误差。离线方法不调用控制、求解、plant 积分或仿真。
