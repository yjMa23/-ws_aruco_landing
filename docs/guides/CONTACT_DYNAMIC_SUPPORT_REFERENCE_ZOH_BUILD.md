# 动态驻留参考离线构建与验收

在工作区根目录运行。使用 Ubuntu 22.04 的 GNU C++ 11、Eigen 3、nlohmann JSON、Python 3.10、Matplotlib 3.5 和 GNU coreutils。发行版包安装命令为 `sudo apt install g++-11 libeigen3-dev nlohmann-json3-dev python3 python3-matplotlib coreutils`。实验本身使用已有工具链和隔离 /tmp 构建。

```bash
bash src/aruco_precision_landing_cpp/test/contact_dynamic_support_reference_zoh_offline/run.sh
```

脚本核验所有输入 pin，提取唯一初值并写入允许的证据目录。在干净环境编译 C++17 runner，链接原 nominal model、continuous plant 和 postcapture evaluator。运行器先在 check 模式验证原 quiet、首条请求与原参考相差至多 1e-10 SI，以及身份、时钟和输入反例。预登记包含源文件、输入、ELF 哈希及一次运行预算。原始 ADOPT/STEP/END 日志由唯一的 run 调用生成。独立 Python 回读从日志中复算逐样本门、连续采样段与违反点排除上界，并绘制 PDF/SVG/PNG。SHA256SUMS 封存产物。读回复核可以单独执行 `/usr/bin/python3 -B src/aruco_precision_landing_cpp/test/contact_dynamic_support_reference_zoh_offline/readback.py build/contact_dynamic_support_reference_zoh_20261202`。
