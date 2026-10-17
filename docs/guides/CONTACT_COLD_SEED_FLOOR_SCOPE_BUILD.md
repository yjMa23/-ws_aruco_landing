# 零附加预留分支回归构建

先读AGENTS与[理论/I/O/验收](../reference/CONTACT_COLD_SEED_FLOOR_SCOPE.md)。使用contact_reference_transport_common_20261015的原正常三成本数据/逻辑档案/实际恢复凭证，原FAIL保持。仅ROS-free离线，不stage/commit/push，不改任何物理、误差、39/42/KKT/严格gap/50ms或搜索门。

1. 冻结FULL原scene2八请求、原source/result/retention、事件与actual previous；再冻结其它成本所有原FAIL及实际history。先核source0470862…、实际库/common72点preflight、实际binary/对象/依赖，原正常144数据不因之后修复覆盖。
2. C++17/Eigen/GTest及原固定acados/三个common库，无新依赖。专用test/contact_cold_seed_floor_scope_offline按manifest生成原有FrozenVariantRequest结构，用原window fixture和snapshot/rollout。每目标独立GTest输出目录，重建其全部原前缀；before同core实际FAIL，after只在目标启用新floor作用域。原历史/全部矩阵/耗时/退出码独立保存。
3. test-control仅编译在专用math target。原adjacent harness默认使用新作用域，旧seed前缀开关语义不变；新测试可单独保持旧全局floor前缀。任何正常完整任务与恢复/包构建均无test-control宏。原before/after文件与命令不覆盖。
4. 独立读取原request/source/cold seed/实际lower，重算disabled分支、old>0首次外推与terminal gap区间；重放实际候选轨迹/严格gap/39/42/连续coverage/可读稠密4N。发散的原失败4N读者FAIL不升级为成功，不放宽其预算。
5. 同一最终源码在全新目录执行原四目标与IMPACT donor、121、三个成本完整48x3和相关capture/period/search/恢复/包；先核输入/库不变，再核全部实际执行与统计。原三成本normal数据包括FAIL不叫验收通过，独立trace完整性通过不等于controller成功。完成后封存/逐成员实际恢复核SHA并同步文档；全离线总目标仍需上游/未见域/异步/实际接触驻留闭合。

所有shell TMPDIR指定有余量的RAM目录、PYTHONDONTWRITEBYTECODE=1；计时OMP/OPENBLAS各1线程，不与编译/压缩/其它实验并行。run.py保存完整argv/env/cwd/log/exit/SHA。存储优先按SHA复用父archive/member，所有逻辑成员实际恢复后才回收自身重复副本；必要的cache转移需逐文件真实写出/fsync/重读SHA、原路径同字节可读及明确映射，原档案/FAIL字节与baseline不改。

## 2026-10-16已执行入口与恢复

当前源码ccd7678的普通任务使用RUN子目录 `scoped_floor`，原0470862三成本数据仍在父RUN，各自source/command/exit分开。原始完整配置在每个 `*_build_plan.json` 与 `*_configure_actual.command.json`，包含固定acados/common库、所有既有编译选项和72点preflight；没有新增依赖。普通三成本均已新空Release构建、实际执行48任务并独立重放。FULL实际入口示例为：

```bash
export TMPDIR=/run/user/1000 PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
RUN=build/contact_reference_transport_common_20261015/scoped_floor
DATA=/run/user/1000/contact_reference_transport_common_20261015/scoped_floor
python3 -B "$RUN/run.py" full_matrix_actual ctest --test-dir "$DATA/full" \
  -R '^contact_common_mission_test$' --output-on-failure
```

命令标签及目标目录必须新建，不能覆盖已有结果；实际完整argv/env/cwd见同名command记录。53编译源/40对象/binary/compile_commands/ldd在 `full_actual_binary_before_run.json`。独立执行按 `full_physical_actual.command.json` 完成后，才运行 `full_nominal_after_physical_actual.command.json`；原提前启动名义读者的失败单独保留。另有 baseline、audit、retention 实际命令，统计/误差/约束和原始全部耗时见[阶段记录](../results/CONTACT_REFERENCE_TRANSPORT_COMMON_VALIDATION.md)。

`floor_scope_runtime.tar.xz` 的全部成员均为字面文件/链接，manifest逐项给出原名和SHA。当前FULL logical manifest则逐项给出prior archive/member或本轮delta；恢复时校验所有archive SHA，按每行member重建file/mode或link，再核完整文件SHA。原before/after前缀副本与FULL成功诊断/轨迹已在实际恢复后回收，重读者不能直接依赖现有部分缓存。

scoped_floor封存使用标准tar.xz preset9，只有压缩表示变化；原preset6脚本和配置差异留证。7022逻辑成员均已经实际写出/fsync/重读SHA，非全量同时展开。当前三成本144任务、原目标/121、capture/period/search、固定线程九恢复与隔离C++包均已在本轮源码实际/独立验收；具体边界和全部FAIL见当前结果报告，旧版本结果未替代本轮证据。

## 重复JSON的完整字节保存合同

2026-10-16，编码前补充。当前原四目标/原IMPACT历史的383个JSON已从父final_cohort档案实际读取，与新61次调用的输出逐字节比较，只有四类数值耗时字段不同。为保存全部新耗时和矩阵，并容纳后续完整恢复实验，允许将这些已证明相同的非耗时字节引用到父成员，另存新耗时的原数字字符串。

输入为父成员完整bytes、新实际输出完整bytes及各自SHA；只识别JSON数字属性 `elapsed_s`、`backend_elapsed_s`、`cumulative_request_elapsed_s`、`complete_call_s`。编码必须先验证JSON、保持属性顺序和所有其它字节完全相同；不进行浮点重打印，不处理字符串内的同名文本。非耗时任一字节不同则保留完整字面文件。输出manifest记录父archive/member/SHA、新文件完整SHA/长度与顺序数字字符串；其余文件仍为标准tar.xz字面成员。父档案不改，所有原FAIL不重新分类。

恢复将新数字字符串逐一替入父bytes，其余字节原样复制；每一逻辑文件必须实际写出/fsync/重读核新完整SHA，并与仍在的原实际输出做完整bytes比较。再对恢复后的三套cases重新运行独立数学读者，不能仅靠编码器自称无损。自检覆盖负零/指数、数字长度变化、嵌套字段、字符串内同名文本和非耗时变化拒绝。只有上述全部通过才回收自身重复副本；这只是可逆存储表示，控制输入、迭代、完整失败矩阵及真实新耗时不变。

## 九个恢复场景的有界重放合同

编码前I/O补充：完整恢复数据约1.10GB，超过当前可用缓存。沿用共同执行合同的逐既有GTest运行方式，同一新空Release binary/flags、原初态/previous、原五场景和四故障逐项运行；计时期间不并行编译、压缩或读者。每项单独目录，保留全部输出和冷进程差异。完成封存、实际恢复与独立检查后才回收自身副本。

独立 `test_recommit_reference.py` 新增可选 `--only-case MODE SCENE`，仅接受原9个组合 `(1,0..4),(2..5,0)`。省略参数仍重放原完整9项；指定时只读取该项600源包和该项执行数据，其余公式、逐事件/命令/previous、50ms对齐prefix、39/42、恢复确认/超时/中止检查与预算均不改。输出明确列出选择范围，单项不得称完整suite。构建侧使用原CMakeCache、原参数文件的同SHA别名；重复共同source先核字节同。

验收必须汇总9个不同组合，逐项实际退出码及独立重放通过，归并全部周期/dispatch/receipt/采用/恢复和拒绝计数；任何缺项或失败保持未完成。对非法组合验证拒绝且不读取执行数据。不把已见、50ms对齐场景扩展为未见controller、异步时延或观测粗恢复资格。

## 原IMPACT私有历史下的完整确认周期

编码前I/O/验收补充：普通新矩阵tick271/272的request与冻结原件同字节，但前缀迭代诊断不同，不能由此证明原私有donor完整周期。保留该对照FAIL；原61调用专项只证明候选完整API。

隔离contact_original_confirmation_offline复用原common工程、600源/5m初态/唯一plant及完整controller。生成harness只增加测试符号，并在原周期计时开始前设置策略：cycle<272保留原相邻策略，cycle>=272采用当前策略。生产源码和normal harness不改；不注入状态/previous/GT端点，不改搜索预算或任何门限，状态仍由实际采用命令积分。开关只进入专用测试数学库。

实际核对tick271/272请求SHA、原prefix及target非耗时诊断/私有witness/lower/参数/完整矩阵与原专项同一，证明原actual previous/有序donor；再检查完整controller周期含结束调用<=50ms、完整执行独立重放及诊断保存。历史不符或周期失败均保留，不以normal通过代替；上游观测估计预测计时另待闭合。
