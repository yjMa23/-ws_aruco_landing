# 进入桥接离线构建

从冻结工作树根运行。Ubuntu 22.04 使用 g++-11、Eigen 3.4、nlohmann-json 3.10、Python 3.10、NumPy 1.21.5 和 coreutils。准备隔离环境可用 `apt install g++-11 libeigen3-dev nlohmann-json3-dev python3 python3-numpy coreutils`。无需 ROS。设置空环境、UTC、单线程 BLAS，临时二进制放入 /tmp。

校验输入 SHA，再读取归档起点、接收链、原事件和首个捕获采用边界。冻结场景及模型提供当前节点与解析局部导数，真实 previous 提供原盒。独立公式求几何、力、导数和符号极值，再用原 evaluate 核对两臂分别 16 个盒角、实际采用、投影命令。验收使用 1e-10 SI 点态误差，兼顾归档时钟换算的舍入。六个人工正反例覆盖中心对齐、过期窗口、未接触、未签发、缺 previous 与非法状态。参考表仅在事后比较。writer 2700 s、reviewer 900 s、UTC 日 24 任务，最多 2 tasks/1 revision，证据 16 MiB，工作区及 /tmp 至少 512 MiB。

```bash
D=src/aruco_precision_landing_cpp/test/contact_dynamic_support_entry_bridge_offline
OUT=build/contact_dynamic_support_entry_bridge_20261202
mkdir -p "$OUT"
timeout 2700s bash "$D/build.sh" "$OUT"
sha256sum -c "$OUT/SHA256SUMS"
```

输出包含两臂原始行号与行 SHA、原门失败、范围、请求及投影比较、测试、源和工件清单。复核可指定 OUT 下新建的子目录，独占创建证据。

写入者首轮 CENTER_RELATIVE 已完成原评价器调用，处理输出时的类型错误导致返回值未留存。写入者修复后通过 `preserve-writer-budget` 参数跳过该臂的原点重跑。静态正例需要抵消偏心 COM 上的预载力矩，平衡点伺服请求因此有非零分量。

已归档独立目录的 CENTER_RELATIVE 原响应及两臂 `arms.json`、`summary.json`，位置为 `$OUT/independent-recompute/`。归档核验只读取现有缓存，重建两臂 18 点请求 SHA 并核对原响应、冻结输入、身份、盒、解析区间及诊断。查阅 `verification.json` 可定位来源及误差，使用 `sha256sum -c "$OUT/review-files.sha256"` 校验当前清单和阶段文档。根目录 `arms.json`、`summary.json`、`writer-attempts.txt` 及 `writer-*` 历史清单记录原写入者交付。此归档仍须独立本地复核和 ChatGPT 里程碑裁决。
