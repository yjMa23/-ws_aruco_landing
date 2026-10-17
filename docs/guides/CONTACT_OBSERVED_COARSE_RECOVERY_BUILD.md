# 观测粗恢复离线构建与验收

先读[理论/I/O/验收合同](../reference/CONTACT_OBSERVED_COARSE_RECOVERY.md)。仅离线，全部原禁令和dirty/sole-staged/baseline/FAIL保护保持，不stage/commit/push。

依赖沿用ROS Humble/Eigen/GTest、原OSQP/OsqpEigen/acados/generated FULL、PX4 native headers及Python NumPy/PyYAML；新增复用项目已有gz-math7/GnssSensorModel，不安装或升级依赖。源在test/contact_observed_coarse_recovery_offline；原common/approach/production文件不改。传感器生成器单独链接moving_deck_sim/src/gnss_sensor_model.cpp，控制器目标只链接测量reader、已有GNSS guidance/geodetic与原native/math，不能链接GNSS sensor或调用truth生成器作控制反馈。独立plant的GT仅评价。

从包根或repo根运行，命令显式记录绝对source/build/output路径。隔离构建继承build/contact_cold_common_execution_20261012/configure.process.json的全部-D依赖和pin，设置新OBSERVED_RUNTIME_DIR到可执行RAM路径；构建只选observed_coarse_recovery_test、observed_gnss_export和所需纯数学测试。TMPDIR=/run/user/1000、PYTHONDONTWRITEBYTECODE=1，计时OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1，计时期间不并行编译/压缩/重放。

传感器先生成gnss.csv并保存noisy YAML/config/source binary/SHA；同输入第二独立运行必须字节相同。原development loader预检source/export/proof逐SHA，GNSS CSV单独SHA传入并深复制；每次主任务只选一个既有development scene，输出不存在才运行。5项依次完成实际→独立重放→封存→真实恢复后可回收自身重复输出，最终以5项集合聚合，单项不冒充完整五项。原source/export不复制或改写，控制器不读取未来GT。

独立读者不调用被测C++/generator充当数学参考，重算sensor坐标/噪声、消费时序、阶段、native float与投影及原Coverage、唯一plant/39/42和全部时间。原approach代码与baseline源SHA相同且默认构建无新开关；相关GNSS/handover/native/coverage C++与独立回归按实际源范围报告，按AGENTS安全包检查单独列证，不冒称全仓测试。

存储前置：root和HOME当前接近满，只允许对已经完整字面封存、实际写出/fsync/重读SHA核验的本任务历史派生副本作同字节缓存别名；亦可先把明确列出的本任务历史输出完整字面封存，再真实恢复、保持原路径同字节可读。原archive/FAIL/输入/冻结baseline/源码不删或改字段。新cache plan必须列原路径、archive/member、bytes/SHA和RAM缓存路径；不能假设RAM跨重启存在。最终索引记录依赖全部base/delta与实际恢复凭证。空间守卫未通过时不启动实际任务。

精确命令、最终配置、退出码、日志、SHA和recovery/独立读者结果写入build/contact_observed_coarse_recovery_20261016；原timing FAIL全部保持。完整目标未逐项验收前保持GOAL ACTIVE。

独立重放所需诊断补充（只增输出，不改控制）：coarse日志同时记录每次limiter的原double previous_target和float输出target；首个30s实际静态样本保留，新增字段后须用同冻结输入再次实际运行并逐字节核对steps/native/attempts，时钟字段单独保存。不能从float setpoint倒推并冒称原double身份。

独立比较预算在运行前固定：GNSS ECEF→NED重算1e-8m（坐标舍入比较，不放宽实际1s/5m接纳门）；native float沿原5e-5，投影/输入身份1e-12，float目标逐值1e-10。原Coverage及actual积分/39/42比较预算不变。初始静态样本未含double target诊断，原数据保持，后续同输入补日志样本须核实际steps/native/attempts byte一致。

float trace读者勘误：coarse sidecar的Eigen double值在Release内可保留写入native struct之前的扩展精度，不能直接当作实际float ABI位型。独立读者保留raw double，并按float ABI转换后逐位比较；实际native CSV float目标和原5e-5内核对照仍为执行依据，GNSS double/39/42比较预算不变。初次错误类型假设导致的reader FAIL保持，不修改实际任务数据。

GNSS sensor独立验证：复用原纯Python MT19937及canonical truth公式，按已记录GCC11/libstdc++11的Marsaglia normal stream/右到左构造实参顺序重算750行，ECEF反算位置预算1e-7m、速度1e-12m/s，时间按原sample+100ms。此为固定工具链的模拟测量一致性，不外推其它标准库位同或真实安全概率；不调用被测C++作为参考。

实际剩余五项采用完全等价的存储顺序：每项actual之后先封存、逐成员真实恢复，再在全量同时恢复的副本上独立重放，逐文件核同原actual后才回收两个自身副本；避免让缓存压力中断原controller。静态另有封存前独立重放。此顺序不改变输入/控制/门限，数学读者明确只读取恢复目录，不借原actual目录。正例验收另要求600周期/30s、粗恢复和至少一次新视觉实际采用；数据完整性PASS不能代替此正例门。

重启bootstrap：先从本模块module_metadata.tar.xz字面取出run/restore_cache_aliases.py、run/verify_all_current_cache_plans.py及索引cache_recovery_order列出的九份plan；全部核SHA后依次恢复。前两份恢复93+320份父元数据；parent_inline_cache_alias_plan代替父8份旧recipe，保留相同archive/member/SHA并复原1137个短RAM链接；其余六份恢复历史输出与本模块快照缓存。helper只接受记录的/run/user/1000或父contact_reference_transport_*的/dev/shm缓存路径，并重建记录的短RAM别名；原数据路径仍需为同一记录symlink。所有plan和helper均以普通字面成员保存，不能假定RAM跨重启存在，不执行控制器。

GNSS缺失负例在实际运行前固定：原750行测量均值/噪声/sample不变，仅对sample≥1005s的release附加100s传输延迟，视觉输入不变。case0预期在粗恢复需要GNSS时有限COARSE_GNSS_UNAVAILABLE，不能写成正例成功；原模型750行独立sensor审计仍只归原始gnss.csv。负例输入、transport overlay manifest与全部实际/重放输出独立封存。

ABORT接口负例（修复前固定）：进入粗恢复后使GNSS过期触发Abort，再串行送入足够长的新鲜GNSS使原ready重新成立；同一Recovery实例仍不得生成POSITION目标。新任务必须新建实例，不以恢复测量清除Abort。该检查独立于主任务在Abort后退出的行为，用专用纯C++测试复现；若失败先保存原源码/二进制和FAIL，再修共享target入口，保留同一输入和原门。

共享target入口已用同一精确采样时序复现并修复Abort后重新给目标的缺口；原FAIL和最初测试自身query-before-receipt的错误时钟样本均保留。最终guarded源码必须再次实际运行原五输入。仅当steps/native/完整attempts/metrics四文件字节同已全量独立重放的冻结原件，且600条事件除elapsed_s外逐值同一时，才复用原Coverage/native/plant数学结论；新coarse测量/阶段/目标仍独立重算。任一数字文件不同即完整恢复并重新执行全部独立数学，不按近似相同覆盖。新旧重复运行不混算为10个独立controller数据集，最终耗时单独报告。

## 完整复现入口与输入来源

当前实际完整argv/env/stdout/exit/SHA在RUN的configure_actual、build_actual、prepare_final_actual及guarded_scene*_actual记录。GCC11、CMake、Python、gz-math7/Eigen/GTest版本在parent_sources_and_toolchain_verified.json；OSQP1.0.0/OsqpEigen0.11.2、PX4/acados/generated FULL沿原配置与父索引逐SHA固定，无新安装依赖。历史PIRMPC profile manifest只读参数记录（非GT反馈），已同字节复制为RUN/input_contracts/frozen_baseline_profile_manifest.json。不能只拿Git假设这些外部依赖/数据仍在cache。

原视觉source持久档案为/var/tmp/contact_controller_development_source_evidence_20261013/raw_evidence.tar.xz（9444969b…），其中raw/source；export档案为/var/tmp/contact_controller_prediction_evidence_20261013/raw_evidence.tar.xz（3f56908b…），其中raw/export。完整SHA、每个文件的archive/member/SHA和旧实际恢复凭证分别在original_input_archives_verified.json、original_input_metadata_members_verified.json，proof原字节c70fab…已复制到input_contracts。足够空间下将这两子目录解至新的只读输入位置，再由run_episode逐文件SHA认证；原未修改cal/test不需重拟合。新gnss.csv/blackout CSV和前后binary在本模块metadata中恢复。

从repo根运行以下入口（先设置新的、不存在的CONTACT_RECOVERY_BUILD；固定依赖位置若换宿主需依索引恢复并显式替换相应-D值，不能默用其它库）：

```bash
export TMPDIR=/run/user/1000 PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export CONTACT_RECOVERY_BUILD=/run/user/1000/contact_coarse_reproduce
python3 -B - "$CONTACT_RECOVERY_BUILD" <<'PY'
from pathlib import Path
import json,subprocess,sys
root=Path.cwd();run=root/'build/contact_observed_coarse_recovery_20261016'
build=Path(sys.argv[1]);assert not build.exists()
old=json.loads((run/'input_contracts/contact_cold_common_execution_20261012_configure.process.json').read_text())['command']
options=[v for v in old if v.startswith('-D')]
subprocess.run(['cmake','-S',str(root/'src/aruco_precision_landing_cpp/test/contact_observed_coarse_recovery_offline'),'-B',str(build),*options,
 '-DPACKAGE_ROOT='+str(root/'src/aruco_precision_landing_cpp'),
 '-DPIRMPC_PROFILE_MANIFEST='+str(run/'input_contracts/frozen_baseline_profile_manifest.json'),
 '-DOBSERVED_RUNTIME_DIR='+str(build/'runtime'),'-DCONTACT_COMMON_CONTINUE_AFTER_RECOVERY=OFF'],check=True)
PY
cmake --build "$CONTACT_RECOVERY_BUILD" --target observed_gnss_export observed_coarse_recovery_test coarse_abort_latch_test -j2
```

Actual调用RUN/run_episode.py，显式给--source/--export/--proof/--binary/--gnss/--gnss-manifest/--scene/--output（各guarded_scene*_actual.command.json保存完整可复用argv）。五源分别scene0..4，新output必须不存在。先核新的生成gnss.csv仍同原240dcf6a…，否则不能套用原manifest或统计资格；按原独立sensor checker重核记录的工具链。Controller测试只加载合格原source和GNSS测量，不读取sensor exporter真值。

完整数据复原用RUN/restore_case.py MANIFEST FRESH_DIR，之后用仓库test_coarse_recovery_independent.py --export SOURCE_EXPORT --actual FRESH_DIR --gnss GNSS_CSV --scene N --native-config ORIGINAL_NATIVE_PARAMETERS --output NEW_JSON。当前0..4的完整数学为scene*_final；最终guarded复用它们的字面相同数字文件与原数学，同时重新独立核GNSS/模式和全部非时间事件。全部命令和新时间单独保留，不能将重复数据混为新的未见测试。
