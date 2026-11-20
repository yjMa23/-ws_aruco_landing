# Observed STATIC预留构建与无损证据读取

本说明记录本次构建/I/O修复。它不授予新的Source、任务或实时资格。全部数学、物理、初态、seed、30秒模型时长以及1e-9门保持；实际状态见[SYSTEM](../reference/SYSTEM_OVERVIEW.md)。

## 构建合同

observed STATIC固定请求increment extrapolation，必须显式启用原有`CONTACT_CANDIDATE_RESERVATION`。共用terminal模块仍默认OFF；observed入口在缺少该功能时configure阶段拒绝，避免数小时后第一次ENTRY才失败。不要把请求改为false规避该合同。

依赖沿用已封GCC11/C++17、CMake3.22、GTest1.11、Eigen3、Python3.10、NumPy/mpmath、OpenSSL、原acados/HPIPM/BLASFEO、OSQP/OsqpEigen及PX4源码头文件；没有安装或升级依赖。精确工具链、库SHA和原完整argv见本次`build_processes.json`与`dependency_snapshot.json`。禁止重新生成另一版landing库或更改原NMPC的100次迭代/四个1e-8 NLP容差。Source原四个LP容差及全局端点门仍为1e-9；此前把NMPC容差写成1e-9是文档笔误，代码未调参。

从仓库根目录设置原已存在的冻结产物路径，在**新的空build目录**配置：

```bash
repo_root="$PWD"
deps_prefix="$repo_root/build/terminal_nmpc_readiness_20260918/deps/acados"
osqp_prefix="$HOME/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2"
px4_source="$HOME/PX4-Autopilot"
landing_source="/var/tmp/terminal_impact_ablation_qualified_20261012/FULL/generated"
normal_input="$repo_root/build/contact_normal_slew_mpc_20261016/frozen_inputs.json"
next_build="$repo_root/build/observed_static_reservation_fresh"

cmake -S src/aruco_precision_landing_cpp/test/contact_observed_static_offline \
  -B "$next_build" -G "Unix Makefiles" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DPX4_SOURCE="$px4_source" -DTERMINAL_LANDING_DIR="$landing_source" \
  -DNORMAL_SLEW_FROZEN_INPUT="$normal_input" \
  -DACADOS_PREFIX="$deps_prefix" -DHPIPM_PREFIX="$deps_prefix" \
  -DCMAKE_PREFIX_PATH="$osqp_prefix" \
  -DOsqpEigen_DIR="$osqp_prefix/lib/cmake/OsqpEigen" \
  -Dosqp_DIR="$osqp_prefix/lib/cmake/osqp" \
  -DACTUAL_CONTACT_RUNTIME_DIR="$next_build/runtime"
cmake --build "$next_build" -j2
ctest --test-dir "$next_build" --output-on-failure
```

此处构建全部注册测试目标，再运行CTest；归档与释放的两个新增测试也已注册。这里只构建与测试，不运行完整任务、不登记次数或发送任何实机命令。若冻结路径不同，应使用本地已封快照实际路径及SHA；不能通过创建空ACK/input替代。必须检查实际`compile_commands.json`/`flags.make`的reservation宏和源文件。部分common选项的cache值并不等同于最终target定义，不能只看cache推断运行行为。

本次主线实际137项受影响Python检查通过，完整冻结参数配置OFF按预期1/ON为0。首次根命令漏传既有`NORMAL_SLEW_FROZEN_INPUT`的两次失败保留，不作为构建门RED/GREEN。上述检查不替代本轮最终新数学版本的fresh构建、仓库测试及Source资格。

## 存储授权与证据表示

CLI只在已有canonical case/command与哈希预检匹配时复用原`budget_for_case`授权；无command的旧CLI维持原默认cap，不新增任意扩大cap参数。原根receipt走原完整成员核验，外部receipt仍限制在精确授权的SOURCE_ONLY根及case。

新`source_archive.py`只支持**从创建开始即声明临时raw表示的新SOURCE_ONLY资格case**。必须由同一个可信唯一controller按严格顺序创建capability、运行原producer并实际观察自然0、封退出观察与完整prefix、逐文件gzip/全流比对原字节及SHA/CRC、封物理manifest，然后在原件释放前复核producer/无receipt并持久化gzip父目录，最后才允许数学reader。producer失败或旧/已有receipt的case不能释放raw。不要对历史case运行该流程。

永久gzip和manifest保留原逻辑路径/decoded字节数/SHA，receipt仍只使用原三字段物理引用；解码必须实际到EOF核CRC、decoded大小/SHA，再由原Source数学逐帧重算。原始decoder、完整P、上/下界与1e-9门没有因为表示压缩而跳过。表示相等不是数学资格。

当前仅组件及原严格引用消费者完成检查，真实新prefix的controller/driver/inventory集成、完整reader和实际外层封口仍待执行。不要直接套旧manager创建同一目录，或以新SHA继承旧Source证明。每次最终准入都须用实测压缩前后规模、峰值占用和两分区实际余量，同时覆盖完整功能、独立评价、完整strict及视频；不能假定strict提前失败来挪用预留。

具体合同、失败保留及组件证据见`build/contact_observed_static_20261028/endpoint_recovery_20261107/source_archive_candidate_20261109/`；本次实际整合与检查见`prerequisite_build_storage_integration_20261109/`。这些build目录是本次证据，不要覆盖重跑。
