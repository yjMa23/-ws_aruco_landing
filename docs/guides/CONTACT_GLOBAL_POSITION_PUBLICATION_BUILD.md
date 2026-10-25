# 全轴位置发布完整必要事务构建

先读CONTACT_GLOBAL_POSITION_PUBLICATION；两文件在新候选实现之前冻结。新增test/contact_global_position_publication_offline，复用原Frame/Backend/完整非负证明、现有CPJ writer及原几何，默认源/共享solver不改，不导入旧失败transaction重跑。冻结时只有理论/构建合同；当前唯一固定193事务已完整执行并因core/owner成本门STOP，见CONTACT_GLOBAL_POSITION_PUBLICATION_VALIDATION/EVIDENCE_INDEX。

RUN=build/contact_global_position_publication_20261025，外置路径/源码/证据在开工时独立固定；不得覆盖CONTACT_GLOBAL_PHYSICAL_PUBLICATION_PREFLIGHT或旧actual。只读原input407112a9…ff0ca/映射7f68ab15…127021的物理输入，禁止读取旧λ/基/点/误差界给producer。旧raw只供独立fair-baseline/读者比较，不能塞入查询缓存或预付当前p/v/a。

固定12原Backend分区→6全轴Frame的显式全成员映射/强拥有→每轴四个当前/未来位置组→1100全部叶端点证明→1088全部系数提案→本次物理函数逐cell p/secant-v/物理-a与区间外Taylor→完整200cell/四球/脚点5mm/原baseline run→原完整数学及成本门。优先小组合，不搭新的调度/插件/表示架构；最多12并发的有限两波任务，不搜索线程数。12owner区间包括冷准备开始至所属全轴全部工作结束的等待/协调/复制/输出，6轴费用另列，不减出等待后报快。所有冷prepare和P复制在core内。

先写2/7维完整P/box/残差/负项完整展开/方向常数/全轴紧致与局部支配对照、跨owner错误映射/q/版本、strong拥有生命周期、健康/非空/新代/异常锁存、无LP coefficient proposal、线性null频域、物理弦驻点/原cell边界/secant导数/full200、陈旧/乱序/nonfinite/期限/solver失败/全部前缀记录/坏轴仍收齐其它owner、缺量null/不授资格、父CPU与wall时钟的测试。独立Fraction+80位证书/物理/几何读者，两个新空build/源码复制、相关旧570与791零失败跳过；共享代码若不得不变，覆盖旧默认/源安全门及相关原位型。

只有所有前置测试通过后冻结ELF/源码/库/loader/flags/input/映射/父包装器/独立读者，一次固定193（CPU1s/父3s）。数学run160且增50、core25/parent450/12owner10.290698ms/native60及全部完整义务门都必须同时过；失败STOP/小夹具/全部慢样本保留，不改H/网格/阶数/精度/门/线程再跑。完整因果50ms及真实采用/可达性另冻，见过数据只回归，不追加正式cal/test，不生成controller或近甲板任务。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION/EVIDENCE_INDEX后按验收里程碑精确本地提交，不push或删除任何旧失败/输入/基线/外置证据。完整离线目标ACTIVE。

## 已实现的复现入口与环境

实现使用C++17/GCC11.4.0、CMake3.22.1、GTest1.11.0、Eigen3/nlohmann_json3.10.5、原固定acados前缀中的HPIPM/BLASFEO；Python3.10.12/mpmath1.3.0。均为项目既有依赖，未新增安装或升级。具体pinned ELF/库/loader/编译选项以本RUN冻结清单为准。新模块仅组合原Frame/Backend和原snapshot几何；链接旧demand_publication静态库只使用snapshot，不执行已STOP的旧transact。原模型P汇齐复制、完整同P/spec/版本重绑及两波线程启动全部在core内；Owner内的Backend/拥有P私有，单次消费锁存，不能通过重用对象把前一静态事务当冷启动。

在仓库根目录设置任务目录变量（不可覆盖系统HOME/CODEX_HOME），以下目录须是不存在的新构建目录；已有目录/日志保留。HPIPM_PREFIX指向原已冻结的项目依赖，不使用系统新solver或改变其100iter/四1e−9：

```bash
GP_SOURCE="$PWD/src/aruco_precision_landing_cpp/test/contact_global_position_publication_offline"
GP_PREFIX="$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados"
GP_BUILD="/var/tmp/aruco_global_position_publication_20261025/your_new_build"
cmake -S "$GP_SOURCE" -B "$GP_BUILD" -DHPIPM_PREFIX="$GP_PREFIX"
cmake --build "$GP_BUILD" -j2
LD_LIBRARY_PATH="$GP_PREFIX/lib" ctest --test-dir "$GP_BUILD" --output-on-failure
GLOBAL_POSITION_BUILD="$GP_BUILD" LD_LIBRARY_PATH="$GP_PREFIX/lib" PYTHONDONTWRITEBYTECODE=1 \
  python3 -m unittest discover -s "$GP_SOURCE" -p 'test*.py' -v
```

预期新产物为global_position_publication、global_position_probe、global_physical_probe、global_transaction_test、global_physical_test；嵌套原依赖的测试也全部运行。固定193当时入口为global_position_probe INPUT MAPPING NEW_JOURNAL_DIR；冻结run_publication.py/父包装器已执行唯一必要事务，当前CLI STOP，不要直接手工重跑旧或新actual。--synthetic仅接受显式synthetic且≤12叶，不能用它执行275模型固定193；physical_probe仅接受≤12叶显式数学单元，不启动LP/controller。独立读者verify_position.py读取固定input/mapping及actual，全部非负原行/box/full rhs/方向/严格L/原1e−9/1100+1088/200cell/原球几何和包括等待的12owner费用都核验；其文件/命令证据由RUN索引保存。所有新日志逐记录flush，父执行器保留CPU/超时前缀并对主流及全部18分区/轴流fsync，缺业务/时钟保持null，不把只读验证耗时当源费用。

本模块最终两树38CTest/379GTest、交付23新Python/638旧回归和原791通过；完整run160/增50数学过，core85.295005/owner62.462777ms未过原门，全部actual与FAIL夹具保留，源/采用/控制资格不授。下一只见NEXT的CONTACT_CERTIFICATE_COVERAGE_PREFLIGHT/BUILD，不更改本固定合同或重跑救门。
