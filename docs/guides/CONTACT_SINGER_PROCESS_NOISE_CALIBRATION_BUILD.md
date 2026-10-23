# 选定 Singer 模型的校准与独立测试构建

本构建合同对应[前瞻校准理论](../reference/CONTACT_SINGER_PROCESS_NOISE_CALIBRATION.md)。源码与协议冻结后，RUN 位于 `build/contact_singer_process_noise_calibration_20261017`。该模块只在隔离测试工具中实现所选 `g=0.005` 的 6DoF 观测到预测 Producer；不接入生产节点或控制路径。

## 数据流与依赖

依赖限于项目冻结的 C++17/GCC、Eigen、GTest、acados 运行库、Python 3、NumPy 和 SciPy；不新增第三方库。sensor generator 读取冻结 canonical profiles 与角色/scene/replica，只生成 observation CSV。冻结前仅允许development角色、每个既有scene的replica=1作为字节级传感器奇偶检查；校准/测试角色必须等统计与源码协议冻结后才能生成。Producer 输入只有 observation CSV，执行原 streamed observation estimator 和所选 Singer 平移 Filter，输出 21 个原锚与 201 个稠密均值；独立 evaluator 分开读取 profile/GT，复核 RNG、传感器观测、滤波状态、支持集合、均值、误差及校准统计。

构建不得改变旧 calibration/test RUN、旧模型或冻结 baseline。所有构建输出、`TMPDIR` 与恢复目录均放在新 RUN 或 `/home` 下，避免根分区临时目录；预先要求 `/home` 有足够空间，并保留原 evidence、dirty 文件和失败档案。任何已有输出路径均拒绝覆盖。GT、profile 和评估文件不得进入 Producer argv、环境、工作目录输入或运行期读取路径。

## 实施与验收顺序

1. 编码前记录本理论/构建 SHA、所选 Filter SHA、父 development 输入 manifest/proof SHA、Git/原始失败保护清单和 seed 不交叉证明；协议尚未冻结时不得生成 cal/test sensor CSV。
2. 在两个独立空 Release 目录构建 sensor generator、Producer、21/201 exporter 和单元测试；固定单线程数学库并记录工具链、完整 argv/env/cwd、退出码、日志、对象/依赖/ELF SHA。
3. 仅以development角色生成五个原seed观测副本，逐字节比较既有冻结 observation CSV；验证完成后实际归档并恢复核SHA。然后在五个原 development episode 上实际重放全部 3005 帧。核验原 estimator 接纳状态、supported/invalid 集合及姿态/角运动逐位不变；`g=0.020` 基线 Producer 须精确匹配原21点源；`g=0.005` 的21个锚须与已冻结筛选结果一致，201个均值须与独立Singer/SO(3)重建在`2e-9`内。两个构建的非计时输出须逐字节相同。
4. 独立 evaluator 从恢复后的 development 证据导出 `201×4` 五 scene scales，验证有限正值、所有时间格和支持规则；随后冻结新 calibration/test protocol SHA 和模型实现 SHA。此时仍不生成 cal/test。
5. 只在 protocol SHA 固定后生成 495 calibration episodes；每病例封存后真实写入/fsync/重读 SHA，再独立恢复和重放。全部495成功、rank99 artifact封存/恢复后，须按[原始误差独立核验构建](CONTACT_CALIBRATION_TRACE_AUDIT_BUILD.md)对495份literal原误差重算score/rank99/201×4界并封存/实际恢复结果，再允许生成500 test episodes。
6. test 由固定 artifact 一次性评估；逐病例保留所有 PASS/FAIL、误差、约束、失败分类、完整阶段时延及命令证据。第二构建仅重放冻结观测，独立 SciPy evaluator 不调用被测 Producer。校准/测试输入、预测输出、结果与全部失败均进入证据索引并给出实际恢复凭证。
7. 同步验证报告、`SYSTEM_OVERVIEW.md` 与 `NEXT_DEVELOPMENT_PLAN.md`。统计覆盖通过不代表 runtime registration、连续时域证明、窗口/NMPC、controller 未见测试、含上游时限或实际接触验收通过。

离线测试只运行 ROS-free 单元测试、固定 episode exporter 和独立重放；不运行 SITL、在线接管、真实动态接触、正式采集或实机。完整复现命令和每项退出码必须写入 RUN，不以构建通过代替校准/test 或完整离线 GOAL。

## 单病例流水线合同

`run_episode.py` 接收protocol及其显式SHA、canonical profiles、两套exporter、角色/scene/replica和全新输出目录。development角色只复用`check_development_sensor_parity.py`已核对的sensor目录，不再生成新随机样本；calibration/test角色调用generator前必须验证`frozen=true`、源码/二进制/profile/已加载运行依赖SHA和本角色seed。test还必须验证495校准完成、artifact已封存实际恢复并独立复算的收据，artifact SHA在病例前后不变。

每病例的两个exporter只获得同一observation CSV，分别在空工作目录运行；环境仅保留运行库路径与冻结线程/临时目录设置，不传入profile、GT或评价结果。逐命令保存argv、cwd、完整所选环境、退出码、进程wall/CPU及日志SHA。比较两套完整coarse/dense/meta/summary字节，再由独立SciPy evaluator重建全部观测/均值/支持集并保存201×4逐帧误差和统计。

病例使用原`contact_singer_calibration_offline/literal_codec.py`的无损整数codec封存，记录每成员路径/字节/权限/SHA；实际恢复至另一全新目录、fsync并重读核每成员SHA后，再执行独立评价比较。仅本轮统计成功且完整恢复重放通过的原始/恢复重复缓存可以回收；所有FAIL的输入、输出、日志及缓存保留。每病例目录保留完整literal档案、成员清单和恢复/独立重放收据，不假设全部病例同时展开。development必须先完成五场景全流程验证及codec回归，随后才能冻结cohort源码与协议。

统计聚合必须核对完整预登记seed集合。test验收分别要求所有500个episode支持门通过，以及每scene至少95/100个联合事件通过；支持失败不能计入允许的5个覆盖失败。

cohort的固定执行脚本保存在RUN的`cohort_runner.py`，只接受`--role calibration|test`；从同RUN冻结的`prospective_protocol.json`和`protocol_freeze_receipt.json`读取源码、二进制、profile与seed清单，逐scene/replica调用上述单病例程序。每病例记录外层命令、退出码、日志与完整receipt索引；恢复续跑只允许跳过档案SHA仍一致的已完整恢复病例。已有不完整/操作失败目录时停止，不重生该seed。输出目录持有内核文件锁防止并发重复生成，进度JSON不作为进程存活证明。

`freeze_calibration.py`只在495病例全部支持合格、完整恢复与索引SHA核对后运行；再次核档案SHA、从全部score计算rank99，并以独立标量乘法/逐坐标max核对201×4全局界。artifact与protocol一起无损封存、实际恢复、fsync、核SHA，保存`calibration_artifact_restore_receipt.json`。随后才能用`cohort_runner.py --role test`一次性运行原500个test seed；运行前后artifact字节必须保持相同。

从仓库根目录执行，所有病例逐一记录命令；第一次运行的下列label与输出必须不存在：

```bash
cal_run="$PWD/build/contact_singer_process_noise_calibration_20261017"
export TMPDIR="$cal_run/tmp" PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 "$cal_run/run.py" freeze_protocol python3 "$cal_run/freeze_protocol.py"
python3 "$cal_run/run.py" calibration_cohort python3 "$cal_run/cohort_runner.py" --role calibration
python3 "$cal_run/run.py" freeze_calibration python3 "$cal_run/freeze_calibration.py"
python3 "$cal_run/run.py" independent_test_cohort python3 "$cal_run/cohort_runner.py" --role test
```

上述步骤必须逐条检查退出码再继续，不能无条件串行执行至test。`freeze_protocol.py`封存两实际构建的ELF、原profiles、开发尺度、依赖清单与源码快照，真实恢复核验后才写`protocol_freeze_receipt.json`；source/依赖或协议SHA变化时cohort在下一条sensor生成前拒绝。病例存储低于1 GiB预留时停止生成下一seed。具体编译参数与工具链版本保存在RUN的`configure_primary.command.json`、`configure_secondary.command.json`及`frozen_toolchain.json`；两套构建的配置/编译/测试全部日志和退出码随证据封存。

当前续接已另有`contact_calibration_trace_audit_20261018/continue_frozen_cohorts.py`活进程，等待原calibration并执行增补raw audit门。上述四条仅保留原命令说明，第三与第四条之间必须完成新495原始误差核验和结果实际封存恢复；当前禁止另行重复执行freeze/test，先按handoff核两个活handle/PID并等待顺序进程当前phase。500完成后同样需要500原始联合事件与FAIL分类核验和结果恢复。

## 当前实测范围

截至 2026-10-18，两套Release的Producer/exporter已完成原3005帧重放，sensor generator在10个原development副本上逐字节复现冻结观测。独立episode evaluator、201×4统计与单病例封存流水线已实现；五场景共135成员、217,507,840个raw tar字节实际封存、全恢复核SHA并再次独立重放通过，档案共70,174,192字节。两套原始输出及恢复副本导出的development尺度字节相同。协议`a513534e…cd4d`已封存并实际恢复；固定495 calibration已启动但未完成，500 test尚未生成。所有结果仍为H0。冻结时的理论/构建合同副本位于RUN的`frozen_contracts`及protocol literal档案，不随后续当前状态说明改写。精确测试、输入/输出SHA、保留的失败尝试和真实恢复凭证见[验证报告](../results/CONTACT_SINGER_PROCESS_NOISE_CALIBRATION_VALIDATION.md)与[证据索引](../results/CONTACT_SINGER_PROCESS_NOISE_CALIBRATION_EVIDENCE_INDEX.json)。
