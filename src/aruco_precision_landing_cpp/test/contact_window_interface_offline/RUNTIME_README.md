# 冻结窗口运行包 contact-window-offline-20261201

本包提供 CONTACT_POINT 和 CENTER_RELATIVE 两臂的离线 JSONL CLI。两臂用同一 wrapper 源码分别以 Release 构建，各自加载冻结的生成求解库。随包 `manifest.json` 单列 launcher、真实 ELF、五个项目库、原场景和源码闭包的 SHA-256。两臂生成清单及生成依赖锁用于追溯冻结工件。配对 runner 若用 launcher 启动，配对 manifest 的 `binaries` 字段记录 launcher SHA，真实 ELF 以包 manifest 为准。

## 环境与命令

首支持平台为 Ubuntu 22.04 Linux x86-64。宿主需要 `/lib64/ld-linux-x86-64.so.2`、glibc 2.35、提供 GLIBCXX_3.4.29 / CXXABI_1.3.9 的 libstdc++、libgcc_s 和 OpenSSL 3 的 libcrypto.so.3（OPENSSL_3.0.0）。项目运行库在包内。Python 3.10 用于契约和配对，matplotlib 3.5.1 用于配对绘图。绝对最低 CPU 指令集要求为 UNKNOWN，异机与其他平台兼容性为 UNKNOWN。使用冻结 ELF 无需编译器、ROS、PX4、Gazebo、CasADi 或 renderer。

在新目录解压后，从包根目录执行：

```bash
sha256sum -c SHA256SUMS
SO=libacados_ocp_solver_terminal_landing.so
CP=./CONTACT_POINT
CR=./CENTER_RELATIVE
CP_LIB="$CP/lib/$SO"
CR_LIB="$CR/lib/$SO"
CP_SHA=b73525a8abdba0d863a5c78e00ab57a616afc419e1d4cf2b4d3e0913552224e7
CR_SHA=25d62ae848f497c8d97463d99555a0e6eb2ffe2bd92df24a3601236a7d9667a8

timeout 30s python3 -B contract_test.py "$CP/contact_window_cli" "$CP_LIB" "$CP_SHA" example_init.json
timeout 30s python3 -B contract_test.py "$CR/contact_window_cli" "$CR_LIB" "$CR_SHA" example_init.json

RUN=$(mktemp -d /tmp/contact-window-pair.XXXXXXXX)
MPLCONFIGDIR="$RUN/mpl" MPLBACKEND=Agg timeout 90s python3 -B run_pair.py example_init.json "$RUN/pair" \
  "$CR/contact_window_cli" "$CR_LIB" "$CP/contact_window_cli" "$CP_LIB"
```

应用以 `"$CP/contact_window_cli" "$CP_LIB" "$CP_SHA"` 启动一会话（或用 CR 对应三项），先发一行压缩后的 `example_init.json`，再发送 `{"action":"query"}`。从活动 QUERY 读取当前 `query_id`，发送 `{"action":"execute","decision":"WAIT","query_id":"当前令牌"}` 或在 `commit_feasible` 时发 `COMMIT`。每条请求占一行，收到响应后再发下一条。stdout 每请求一条 JSON，诊断读取 stderr。原进程上限为 128 条请求，进程退出码与 episode 状态分开。终态返回实际状态及时刻，匹配身份的后续调用重复同一终态。固定候选过期或无安全支持动作时锁存 `ABORT`。加载器使用包内路径并禁用 ELF 的旧 RPATH，CLI 按实际路径与所传 SHA 校验求解库。

## 单位与能力

| 项目 | 范围 |
|---|---|
| 时基 | epoch origin 和初始决策均为 1000 s。其他 epoch origin 返回 `UNSUPPORTED_TIMEBASE`，不建立 episode。Tc 与 deadline 使用原校验的 50 ms 格点。冻结例 Tc=1001 s，原 deadline=1002 s，seed=0。 |
| 状态 | COM local NED 位置 m、速度 m/s，机体角速度 FRD rad/s，Hamilton wxyz 表示 FRD→NED，推力 N。预报 deck-up→NED。 |
| QUERY / WAIT | 已知解析合成预报、一个固定 Tc。合格 WAIT 真实推进 50 ms（10 × 5 ms），最多 10 次；无安全动作或到期封口。预览保留求解失败原因和原始状态码。 |
| COMMIT | 原两 tick 确认、实际 Task/合成 owner 与原安全门。旧令牌失效。 |
| 物理触地窗 | null。真实预报、校准不确定性、具体首触脚冲击约束尚缺。 |
| 独立合成捕获 | 只验证至两臂 TIMEOUT，双臂无首触。动态首触后能力仍待验证。 |
| 使用范围 | 确定性离线软件候选。搬运同一对不增加独立科研样本。 |

`material_at_epoch.json` 给出冻结 init 在 1000 s 同刻的法向、甲板原点及偏置材料点 p/v。偏置以 deck-up 表达，`p = p_D + R_D r`，`v = v_D + R_D(ω_D × r)`。查询输出向量均以 NED 表达。
