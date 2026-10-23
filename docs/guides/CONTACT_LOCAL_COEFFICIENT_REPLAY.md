# 局部系数联合包络的离线复现

当前完整原20/数学/冷重放仍在执行；实际终态以RUN内各`*.exit.json`及[索引](../results/CONTACT_LOCAL_COEFFICIENT_EVIDENCE_INDEX.json)为准。不得把运行中的目录当已交付，亦不得重启同名open-x作业。当前RUN为`build/contact_local_coefficient_20261019`。

运行环境：Python3.10.12、NumPy1.21.5、SciPy1.8.0/HiGHS、mpmath1.3.0，Linux x86-64，与`environment.json`一致。没有新增依赖。所有运行均关闭字节缓存，OMP/OPENBLAS各1线程，TMPDIR放在本次RUN。这里只运行test-only离线参考，不启动ROS/SITL/飞行接口。

## 当前作业与实际记录

- `original20_actual.command.json/.log/.exit.json`：完整原20单进程，未结束时没有exit文件。
- `primary_audits_actual.*`：原20终态后封存`original_output_freeze.json`，随后`independent_actual.*`全20数学，通过后才有`development_GT_actual.*`。GT仅评价原development。
- `archive_replay_actual.*`：上述全部通过后创建字面档案并实际恢复；再运行`restored_unit_actual.*`、`cold20_actual.*`、`restored_independent_actual.*`、`restored_GT_actual.*`。
- `original20_launch.json`、`primary_audits_launch.json`、`archive_pipeline_launch.json`保存实际PID/argv/启动时间。续接先核对/proc及exit，不按旧PID盲目重启。

全部成功的预期exit是0。源/父模型、原噪声与任务门/预算不得改；失败时保留原数据/源码/日志，先定位，不覆盖重跑。

## 单元与相关回归

在项目根目录执行：

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_local_coefficient_offline -p 'test_*.py'
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_retained_halfspace_offline -p 'test_*.py'
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_support_realizability_offline -p 'test_*.py'
```

当前已通过13/19/6项。独立读者不调用新生产者的构矩阵/收紧函数；检查所有系数和未来支持对偶、局部面舍入、cap不改scale、父叶对应、连续名义曲线、R/ω/α、四球与脚点预算，并拒绝损坏数据。父已独立验收的完整频率树由原冻结档案引用，不能据单叶单元夹具推断全域资格。

## 从完成档案生成全新结果

此入口必须等`original_actual_restore.json`及最终索引确认完整档案已验收后使用。先按`original_manifest.json`把`original_reference.tar.xz`的所有普通文件恢复到一个空目录，逐文件核SHA；保留`repo/`下原相对布局，包括父原20、原始观测和所有冻结元数据。自动程序`archive_and_replay.py`按这个方法实际写出/fsync/重读，不用旧输出冒充新运行。

进入恢复后的`repo/`，选择不存在的新RUN目录，执行：

```bash
set -e
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export CONTACT_REPLAY_RUN="$PWD/build/contact_local_coefficient_replay"
test ! -e "$CONTACT_REPLAY_RUN"
mkdir -p "$CONTACT_REPLAY_RUN/tmp"
export TMPDIR="$CONTACT_REPLAY_RUN/tmp"
cp build/contact_local_coefficient_20261019/protocol_before_code.json "$CONTACT_REPLAY_RUN/"
cp build/contact_local_coefficient_20261019/implementation_freeze.json "$CONTACT_REPLAY_RUN/"
cp build/contact_local_coefficient_20261019/independent_protocol_before_execution.json "$CONTACT_REPLAY_RUN/"
cp build/contact_local_coefficient_20261019/evaluation_protocol_before_execution.json "$CONTACT_REPLAY_RUN/"
python3 src/aruco_precision_landing_cpp/test/contact_local_coefficient_offline/run_development.py --run "$CONTACT_REPLAY_RUN"
python3 - "$CONTACT_REPLAY_RUN" <<'PY'
import hashlib,json,os,sys
from pathlib import Path
r=Path(sys.argv[1]);index=json.loads((r/'development_index.json').read_text())
assert index['complete'] and len(index['cases'])==20
paths=[r/'development_index.json']+[p for p in (r/'cases').rglob('*') if p.is_file()]
with (r/'original_output_freeze.json').open('x') as f:
    json.dump({'after_complete_source_run':True,'sha256':{str(p.relative_to(r)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}},f,indent=2)
    f.write('\n');f.flush();os.fsync(f.fileno())
PY
python3 src/aruco_precision_landing_cpp/test/contact_local_coefficient_offline/verify_development.py --run "$CONTACT_REPLAY_RUN" --output "$CONTACT_REPLAY_RUN/independent_report.json"
python3 src/aruco_precision_landing_cpp/test/contact_local_coefficient_offline/evaluate_development.py --run "$CONTACT_REPLAY_RUN"
```

独立报告须`pass_=true`，GT报告须四类违反计数均0。冷重放核原20个输入及120轴xz字节相同、所有case除耗时字段相同；独立报告/progress和GT报告/errors也须字节相同。参考重建仍可能每例数十至数百秒；不得把这些成本当原生增量实时性能。

## 验收边界

三提前量点态理想预算、连续名义曲线和原生导数不等于连续可达窗口。当前coasting图用原冻结输入的body参考，尚未资格化不完美body/执行状态。H=0、landing_success=null；不生成新cal/test，不执行controller/plant，完整Goal仍要求原任务初态到接触驻留、长失效恢复、未见闭环、公平对照及全链50ms计时。

`complete_timing_samples.csv`保存冷热case、axis数学/序列化/fsync、整个子进程原始成本；账本记录mean/P95/P99/max和50ms超期。case起算在input保存后、到forecast构造结束，排除summary和末尾hash；整个子进程另包含这些IO/导入。所有参考范围均排除像素/检测/时间对齐、窗口/NMPC/命令实际采用、plant及完整任务记录，不称全链通过。
