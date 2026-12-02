# 独立离线构建与复核

从指定 worktree 根目录执行。输入来自固定 SHA 清单中的旧归档；新目录中的 C++17 CLI 读取 JSONL 并产生逐请求 JSONL。Python oracle 直接解码同一 binary64 输入，独立计算高精度姿态、路径、几何、时钟及指令见证，逐行与新旧归档对照。构建及归档输出写入指定 build 目录下的全新运行子目录。

验证环境为 Ubuntu 22.04、GCC 11.4、nlohmann-json3-dev 3.10.5、Eigen 3.4.0（仅旧反例对照二进制使用）、Python 3.10、mpmath 1.3.0 和 GNU coreutils 8.32。系统依赖来自 Ubuntu 软件包。mpmath 来自 PyPI，也可使用 Ubuntu 提供相同版本的 Python 包。

```bash
sudo apt-get install g++ nlohmann-json3-dev libeigen3-dev python3 python3-pip coreutils
python3 -m pip install mpmath==1.3.0
```

无 ROS 或运行时控制依赖。构建使用 `-std=c++17 -O2 -Wall -Wextra -Werror -fno-fast-math -ffp-contract=off`，编译期校验 binary64 与无扩展精度求值，运行期校验最近舍入及次正规数保留。脚本设置 `LC_ALL=C` 和 `PYTHONDONTWRITEBYTECODE=1`。足点和执行器盒来自固定合成配置，原 4 mm、2 mm 和 100 ms 门来自固定合同。

```bash
src=src/aruco_precision_landing_cpp/test/contact_dynamic_window_support_numerical_domain_offline
out=build/contact_dynamic_window_support_numerical_domain_20261202/reproduction
timeout 2700 bash "$src/check.sh" "$out"
cat "$out/tests.log"
sha256sum --check "$out/source.sha256"
sha256sum --check "$out/results.sha256"
```

每次选用新的输出目录。验收检查固定输入哈希、82 条原请求及每臂 954 个候选、全部新旧差异、独立高精度外包与逐条排除见证、已知旧反例及域边界。主要工件为 `grid.jsonl`、`frozen-witnesses.jsonl`、`differences.json`、`preparation.json`、`sealed-contact-observations.json` 和 `verification.json`。任一虚假排除均使复核失败。独立审核运行预算为 900 s。
