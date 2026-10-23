# 当前状态 Taylor 预测源开发记录

2026-10-19：显式新模式已实现并执行完整 development 流；完整数学核验与其后置development GT均已通过；原默认与隔离新模式冷重放及两份精确冷数据实际恢复均已通过。当前 H0，完整源门和离线 Goal 均未通过。标量核的先行独立验证见 CONTACT_CURRENT_STATE_TAYLOR_KERNEL_VALIDATION，理论与构建合同见 CONTACT_CURRENT_STATE_TAYLOR_FORECAST / BUILD。

Axis::predict 的第三个显式参数及 exporter 的 `--current-state-taylor` 选择新模式，原默认三锚和 `--rhs-only` 路径保留。每个活叶只在最近观测处查询 p/v/a 的六个正负支持，当前下上界、物理 J 和 reference 时钟分别记录；未来三锚由共同二次参考及积分余项外推。200 个整区间直接外包误差，四球和脚点几何复用原公式。初始化/18槽 prime、频率域、预算、噪声、5mm/Tc/50ms 和控制约束不变。GT 未进入实现、输入或选择过程。

`build/contact_current_state_source_20261019`：构建、10组/94个 C++ 测试、25个读者测试、三个 CLI/输入安全拒绝均符合预期；冻结源码和交付 vendor 的独立构建、94个 C++ 与25读者测试也通过。初次隔离配置 exit 1 是旧112文件数值清单遗漏两个 CMake 目标依赖，已按原交付清单校 SHA 补齐；原日志和更正收据保留。一次清单命令遗漏 LD_LIBRARY_PATH 的 exit 127 及 shell 未引用通配符的拒绝均未当作测试通过。

完整原3005帧原生执行 exit 0，253.520s；2199帧 ready。raw 606322100B，SHA `cead1aa49b5dee2680bd5ade8b77f0495a85a6d264a7b8d0ac7af4a96530ec9a`。196个源码/读者/合同成员已实际复制校 SHA，raw 已另行真实写出、fsync、重读校 SHA；只回收核验成功的新重复副本，原 raw 保留。

以下为输出诊断，尚不能替代完整数学资格或可达窗口：五场景最大理想段依次约110/380/710/205/925ms。静态仅帧193达到Tc，段长约110ms、最低理想预算3.345605mm；该帧 source through-flush 为363.566341ms。它不是实际采用/plant 计时，帧193的独立整cell证明及前缀GT现已通过，见CONTACT_CURRENT_STATE_CAPTURE_PREFIX_VALIDATION；连续控制证据仍未完成。

完整原始耗时在 timing_samples.csv，summary 使用线性分位数、50ms严格超时：

| 样本 | n | mean/P95/P99/max (ms) | deadline miss |
|---|---:|---|---:|
| 全部 |3005|84.119 /287.120 /442.525 /2563.464|1329|
| ready且非初始化 |2184|106.973 /302.845 /451.852 /684.099|1294|
| 初始化 |15|909.057 /2546.481 /2560.068 /2563.464|11|

范围含 native 解析、追加、初始化、收紧/全部支持、参考、200cell/理想几何和帧 JSON flush；最终 timing record/父读者压缩/fsync 另由 wrapper wall 记录。缺像素/观测上游、坐标时间对齐、窗口/owner/NMPC、实际命令采用和 plant/contact，不能称完整50ms通过。原product与新模式的运行背景不同，本表不作公平速度对照。

完整独立数学：`independent_math_actual`终态0/2972.527s，21381687个消费物理行、767414个支持、36067个消费dense证书、431次严格phase排除和72000个整cell检查通过；1742个原无效后端记录保留且未消费。185940个RHS版本均检查，70316624是producer更新行计数，不能当作全部独立消费行数。后置GT终态0/49.082s，6597锚点+8020连续评价点，五场景包络/四球/脚点/ideal false-safe违反均0。原handle40321已终态，不再等待或重跑。默认新ELF对旧product raw的3005字面回归在 `build/contact_current_state_default_regression_20261019` 已终态0/371.495s、386263条非计算耗时记录全部相同；其620023456B精确冷流实际恢复0/170.454s。只用交付vendor的独立新模式冷重放在 `build/contact_current_state_cold_20261019` 已终态0/276.324s、386263记录字面同原，606349396B精确冷流实际恢复0/163.197s。它们与数学核验并行，只用于字面回归，不作为公平耗时样本。不得重启已终态的冷重放/恢复标签，数学/GT通过仅限本版本及development，不表示源门/控制通过。

复现核心命令（各输出目录须为新目录；完整实际argv/env/依赖SHA和退出码见RUN）：

```bash
DELIVERED_ACADOS_PREFIX="$(pwd)/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados"
cmake -S src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline -B build/taylor_source_replay/native -DCMAKE_BUILD_TYPE=Release -DHPIPM_PREFIX="$DELIVERED_ACADOS_PREFIX"
cmake --build build/taylor_source_replay/native -j 2
LD_LIBRARY_PATH="$DELIVERED_ACADOS_PREFIX/lib" ctest --test-dir build/taylor_source_replay/native --output-on-failure
```

准备原3005帧须使用 make_inputs.py 并核原20前缀及父数学凭证，再按本RUN冻结实现/独立协议。run_stream.py 增加显式 `--current-state-taylor`；verify_stream.py 必须终态通过后才能执行 evaluate_development.py。冷重放使用明确原生参数的冻结runner及完整物理时间不屏蔽规则。上述命令只构建模块，不代表全仓构建/测试已做。

完整3005数学和后置GT已完成，全源879成员交付/恢复和交付目录实际ELF重放均已完成；静态194前缀已另外完成数学后GT与619成员实际恢复。当前无新cal/test/controller、无源注册/控制采用/完整5m到接触驻留/长失效恢复，也未通过未见controller、失配、五场景公平实验或完整上游耗时。保留原球、旧源、全部FAIL及原六dirty文件；本轮不stage/commit/push。

完整交付闭合：source_bundle_manifest/closure校验879成员，874份代码/metadata共55510434B实际写出/fsync/重读；5份共享大raw均有独立真实恢复凭证。交付内部原ELF/private vendor另做194帧37112记录字面重放0/12.577s，33971388B精确冷流实际恢复0/9.124s；准备工具current/default及非法mode拒绝通过，879原封存成员在上述操作后仍逐SHA相同。见CONTACT_CURRENT_STATE_TAYLOR_SOURCE_REPLAY。
