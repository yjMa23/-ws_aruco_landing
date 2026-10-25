# 原因果成本诊断构建合同

实施前读[诊断范围、计时嵌套及停止门](../reference/CONTACT_CAUSAL_COST_DIAGNOSTIC.md)。依赖沿CONTACT_LOSSLESS_OWNER_JOURNAL_BUILD：GCC11.4/C++17/CMake3.22/Eigen3.4/GTest1.11/nlohmann3.10.5、pinned HPIPM/BLASFEO及Python3.10/原独立读者，无新第三方包。诊断仅修改外置冻结副本，仓库已有数学/默认C++不改。

新test/contact_causal_cost_diagnostic_offline包含受SHA与唯一锚点保护的副本生成器、局部RAII计时头、诊断协调器、分段读者与测试；原source根为build/contact_lossless_owner_journal_20261024/frozen_execution/source。RUN=build/contact_causal_cost_diagnostic_20261025→/var/tmp/aruco_causal_cost_diagnostic_20261025/retained_evidence/run_index，CACHE同外置前缀。先保存原源/工具链/命令/输入身份，生成instrumented_source；只插入原两个support调用点和result_json/certificate_record/worker sink/emit诊断，不复制或重写算法。已有默认ELF不可覆盖。

生成副本后以原contact_owned_journal_offline CMake根、相同Release/O2/fno-fast-math/ffp-contract=off和HPIPM_PREFIX独立构建，原单线程环境OMP/OPENBLAS=1；两份空复制按相同方法构建。先测试错SHA/重复锚点拒绝、不完整补丁无产物/诊断计数溢出或非法输入失败、异常RAII/嵌套时钟及计数、原输出数值/类型/2与7维/codec/源码身份和所有旧源安全门，以及全仓791零跳过。

之后冻结新ELF/源码/flags/库及原保护身份，唯一251诊断父按原20Hz发送原观测，仅不发送frontier/merge查询；全部12worker/启动/初始化/尾段/重捕获/原码流与必要控制包实际输出、压缩flush/fsync退出留证，未执行查询等为null。先重核所有原数学/当前P/版本与全251数值事件，然后两复制读者核分段范围、support/native/构造与callback/emit嵌套次数、CPU/wall和全部时间，不以插桩速度授原25/50ms门。

结束后依同次真实分段冻结一项有限源内方案；任何身份/数学/计数/覆盖错误STOP，不调插桩粒度/线程/门或重复执行。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION/EVIDENCE_INDEX，保留所有失败/输入/冻结baseline/外置证据，精确本地提交不push。不启动SITL/Gazebo/实机，不接触真实控制。

当前唯一真实251模型诊断已完成，CLI已STOP；两树21CTest/206GTest、最终24Python、旧9模块及全仓791过，数值/事件保持原251/275P。详见[验证](../results/CONTACT_CAUSAL_COST_DIAGNOSTIC_VALIDATION.md)；不重跑或授源/窗口/完整目标资格。

## 实际构建入口与归档补全

历史执行快照保存了数学源码/入口CMake/ELF，但没有保存18个上游CMake和两个旧GTest矩阵/来源文件。生成器仅从实际前记录的Git 91eed4f4e3234443e8ad337c7c30cbbc8babc5cf精确恢复这些缺失文件，记录每个Git输入SHA；不替换已存在文件或数学源码。需要本地Git2.34.1对象，沿原依赖Ubuntu22.04的git/g++/cmake/libeigen3-dev/libgtest-dev/nlohmann-json3-dev/libssl-dev（安装命令sudo apt install上述包）；HPIPM/BLASFEO仍指定原已构建prefix，不下载/升级。

```bash
CACHE=/var/tmp/aruco_causal_cost_diagnostic_20261025
FROZEN=$PWD/build/contact_lossless_owner_journal_20261024/frozen_execution/source
MODULE=src/aruco_precision_landing_cpp/test/contact_causal_cost_diagnostic_offline
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
python3 "$MODULE/prepare.py" --repository "$PWD" --source "$FROZEN" --output "$CACHE/instrumented_source_recovered"
cmake -S "$CACHE/instrumented_source_recovered/$MODULE" -B "$CACHE/development_recovered" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development_recovered" -j2
ctest --test-dir "$CACHE/development_recovered" --output-on-failure
CAUSAL_REPOSITORY=$PWD CAUSAL_FROZEN_SOURCE=$FROZEN CAUSAL_COST_BUILD=$CACHE/development_recovered python3 -m unittest discover -s "$MODULE" -p 'test_*.py' -v
```

生成目标必须全新，不覆盖现存证据。隔离复制新模块/原Python依赖后，从同一原frozen与固定Git对象独立生成isolated/instrumented_source，构建到isolated/build，环境CAUSAL_COST_BUILD相应指向该目录。所有原测试fixture与原CMake同时恢复，不能用skip代通过。最初缺CMake的配置日志、GTest浮点宏initializer_list类型修正和缺矩阵fixture的两树失败日志全部保留；修复仅为完整构建/测试资料及测试类型，不改原数学/诊断粒度/门，实际251尚未开始。

旧Python源/传输/恢复9模块必须显式OWNER_JOURNAL_CONVERTER=$CACHE/development_recovered/journal/convert_owner_journal、OWNER_JOURNAL_WORKER=$CACHE/development_recovered/journal/journal_owner_worker、OWNER_JOURNAL_DIRECTIONS=$PWD/build/contact_lossless_owner_journal_20261024/directions.json、OWNED_WORKER_TEST_BINARY=$CACHE/development_recovered/journal/owned_source/owner_worker及相同OWNED_WORKER_TEST_DIRECTIONS；不允许native测试skip。单元会执行既有合成/异常程序，不能将其称为重跑原251源。

启动前运行闭包补充：原快照还缺CPJ独立解析器等Python依赖，第一次launcher在import处退出，coordinator.run未调用、actual目录不存在、worker/观测/初始化均未开始。保留该启动失败及原冻结目录。生成器另从同一91eed4f固定对象补齐缺失的版本化Python，不替换任何已存在源；生成instrumented_source_runtime_complete后，CAUSAL_INSTRUMENTED_SOURCE指向它，新增导入单测用Popen禁止器确认加载期间零进程。完整前置测试环境还须设置CAUSAL_INSTRUMENTED_SOURCE。首次真实251必须在这些导入通过、重冻runtime_repair后才启动；不计为已运行过一次模型而重跑，不改变数学/计时粒度/门。

最终完整生成器还从同一固定Git恢复481个原快照未收录的版本化Python文件（仅CPJ运行依赖进入运行导入，其余作为固定依赖闭包留存）；共18CMake+2旧数据+481Python，所有116个已存在源码/构建/fixture字节同两树通过构建。最终模型使用runtime_repair工具/完整源码与初冻同一组ELF/库；仅有一次模型251，首次import失败无actual目录/worker。运行入口现已STOP，历史实际命令和修复前/后冻结均保留，复现证据用read_cost.py只读，不能再发原运行命令找时间。
