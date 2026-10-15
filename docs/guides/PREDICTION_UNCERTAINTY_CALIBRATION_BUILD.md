# 6DoF 预测不确定性校准构建与验证说明

## 1. 目标

依据 `docs/reference/PREDICTION_UNCERTAINTY_CALIBRATION.md` 实现 Phase B 的最小闭环：

```text
formal safe-altitude capture
→ strict production estimator replay
→ same-origin horizon residual extraction
→ design-only bound calibration
→ one-shot held-out coverage evaluation
→ quantity-specific trusted-horizon freeze
```

本说明不包含 Dynamic Landing Window 或 Terminal NMPC 实现。

## 2. 修改落点

### 2.1 Marine runner

修改：

```text
scripts/run_deck_motion_shadow_experiments.py
```

要求：

- historical 默认 seed仍为 `[1,2,3]`；
- `--seeds` 接受完整 uint32；
- formal Phase-B 直接把 `30000+` / `40000+` seed透传给 `start_sitl.sh`；
- 不改变 safe-altitude、descent/contact safety interlock 或 baseline controller参数。

### 2.2 Replay-only estimator covariance export

修改：

```text
src/aruco_precision_landing_cpp/src/deck_motion_estimator_replay.cpp
```

新增只读 replay command：

```text
STATE_COVARIANCE <trajectory_index>
```

输出 estimator `estimate()` 当前完整 9×9 translation covariance 与 9×9 rotation covariance。

约束：

- const read only；
- 不调用 estimator update/predict；
- 不推进 time mapper/history；
- 不改变现有 `COVARIANCE` acceleration-block query，避免破坏历史 confidence evaluator；
- 不增加 production node topic/subscription。

### 2.3 Offline evaluator

新增：

```text
scripts/evaluate_prediction_uncertainty_calibration.py
```

职责：

1. 读取 design/held-out episode registry；
2. 通过 replay provenance exact 重放 production estimator origin；
3. 读取 recorded production prediction mean；
4. 读取 simulator GT 仅生成 offline label；
5. 构造 center/contact/orientation/normal/twist/four-support residual；
6. 汇总 horizon-wise stats；
7. design-only 生成 empirical P95 与 conformal 95% bound；
8. 计算 existing-covariance nominal 95% candidate coverage；
9. 将 frozen design calibration artifact应用到 held-out；
10. 输出 representation comparison、tail violations、trusted horizons、invalid/stale semantics、hash/provenance。

Evaluator禁止写 controller config、禁止发布 ROS topic、禁止读取 final `50000+` seed。

### 2.4 Dataset registry

新增正式 registry：

```text
docs/results/PREDICTION_UNCERTAINTY_CALIBRATION_DATASET_REGISTRY.json
```

registry 至少记录：

```text
schema/version
historical development dataset
scenario index map
design seed list
held-out seed list
final namespace prohibition
simulator seed mapping=identity
capture commit
per-episode manifest/bag hash
split role
```

formal capture 前先提交 seed/runner/evaluator protocol；held-out 结果读取前冻结 design calibration artifact hash。

## 3. Residual evaluator 输入

每个 episode 必须存在：

```text
bag/metadata.yaml
manifest.json
controller_config.yaml
scenario_config.yaml
```

Bag 必须含：

```text
/landing/deck_motion_shadow/trajectory
/landing/deck_motion_shadow/replay_provenance/update_input
/landing/deck_motion_shadow/replay_provenance/trajectory_origin
/landing/deck_motion_shadow/replay_provenance/odometry_timing
/simulation/deck/ground_truth
/simulation/uav/ground_truth_pose
/fmu/out/vehicle_local_position_v1
```

缺任一 required topic 该 episode 标记 `INVALID_DATASET`，不得降级成 partial-safe。

## 4. 输出文件

Evaluator 输出目录至少包含：

```text
residual_samples.csv
horizon_summary.json
horizon_summary.csv
calibration_artifact.json
representation_comparison.json
trusted_horizons.json
leakage_audit.json
summary.json
```

`calibration_artifact.json` 只能由 design split生成；held-out 模式要求显式提供该 artifact，不能重新 fit。

## 5. Test-first 验证

先补 Python/unit contract tests，再实现：

1. runner接受 `30001/40001` 且拒绝 `<0` / `>uint32`；
2. historical default仍为 `1,2,3`；
3. replay full covariance parser round-trip；
4. SO(3) geodesic对 quaternion sign invariant；
5. normal-angle正确；
6. ideal rigid support geometry四点正确；
7. pure deck angular velocity得到 `omega×r` contact velocity；
8. empirical P95只使用 design；
9. conformal order statistic为 `ceil((n+1)(1-alpha))`；
10. held-out mode禁止重新 fit；
11. `50000+` registry/episode拒绝；
12. trusted horizon必须 contiguous，某中间 horizon fail 后不能恢复；
13. INVALID/STALE 不得计为 covered safe；
14. GT topic只在 evaluator，不进入 production source audit。

## 6. 构建

在代码修改完成后：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

至少运行 targeted：

```bash
python3 -m unittest \
  src/aruco_precision_landing_cpp/test/test_prediction_uncertainty_calibration.py

python3 -m unittest \
  src/aruco_precision_landing_cpp/test/test_deck_motion_shadow.py

colcon test --packages-select aruco_precision_landing_cpp
colcon test-result --verbose
```

最后：

```bash
git diff --check
```

## 7. Formal capture

由于主 checkout 保留用户既有 dirty files，formal capture 必须从 Phase-B protocol commit 的 clean worktree运行，并使用：

```bash
--require-clean-git
--environment marine
--record-duration 30
```

第一批预注册 seeds：

```text
design:
static:            30001,30002
rollpitch:         30501,30502
combined:          30601,30602
rigid_body_motion: 30701,30702

held-out:
static:            40001,40002
rollpitch:         40501,40502
combined:          40601,40602
rigid_body_motion: 40701,40702
```

禁止 `50000+`。

若某 episode 属 infrastructure failure，可重跑同一 exact seed，并保留失败 provenance；controller/estimator/prediction failure不得通过换 seed消除。

## 8. Calibration / held-out 执行顺序

严格顺序：

```text
A. capture design
B. evaluate design residual
C. freeze calibration artifact + hash
D. capture held-out（若尚未生成）
E. held-out evaluator读取 frozen artifact，一次性评分
F. freeze trusted horizon
```

任何 held-out 数值出现后不得回到 B 修改：

```text
alpha
score definition
quantile variant
horizon grid
scenario split
coverage gate
```

若 held-out under-coverage，则该 quantity/horizon fail，不能 tune-rescue。

## 9. Safety regression

formal capture必须继续满足：

```text
no DESCEND
no FINAL_DESCENT
no TOUCHDOWN
no NAV_LAND
no automatic Disarm
Safety Gate PASS
Planar Board Gate PASS
Ground Truth false-open audit保留
```

本阶段不修改 `SYSTEM_OVERVIEW.md`，直到上述 evaluator/数据实际实现和验证完成；实现事实改变后再同步。

## 校准评分前数据登记守门（2026-10-11编码前）

先读[数据分离合同](../reference/PREDICTION_DATASET_SEPARATION.md)。修改仅evaluate_prediction_uncertainty_calibration.py的前置验证/main/artifact traceability，复用原seed及标准库hash/json，无新增依赖。development旧命令不变；design/heldout必须显式加--dataset-registry /path/to/registry.json，registry须按理论所列identity/usage/schema和canonical SHA建立，不能将历史用过数据登记为UNUSED。数据原始文件只在离线evidence哈希/评分读取，GT不接入在线。旧artifact报告保留；缺新设计dataset evidence的v1不进入formal heldout。

独立新RUN=build/prediction_dataset_separation_reproduction；export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1，/usr/bin/python3版本及原NumPy/PyYAML/ROS依赖沿本指南原环境，不升级。

```bash
/usr/bin/python3 src/aruco_precision_landing_cpp/test/test_prediction_dataset_separation.py
/usr/bin/python3 src/aruco_precision_landing_cpp/test/test_prediction_uncertainty_calibration.py
```

新增prediction_dataset_separation_tests CTest入口；按AGENTS原source ROS和消息workspace、--symlink-install/-DCMAKE_EXPORT_COMPILE_COMMANDS=ON隔离build/install/log，33纯C++selector排除launch/节点/flight，并另-R '^(prediction_dataset_separation_tests|prediction_uncertainty_calibration_tests)$'运行两个metadata/math入口。包CMake仅增新测试，保留既有dirty内容。保存argv/env/exit/log及case输出；source guard失败不能创建output或生成新calibration。

设计输出追加schema v2、design_dataset、dataset_registry_sha256；结果/使用receipt记录当前选中identity和role，外部registry使用登记由独立审计维护，不自动改外部文件。本功能仅数据分离guard，不等于实际calibration/H/WCET/安全概率，真实registry数据和H0另验。

### 当前新入口复现与登记文件生成

15新+10旧Python实际通过，新包metadata CTest2/2、隔离纯C++571/33/raw604通过；新正式CLI前置拒绝实测退出2/1，无输出。各run/环境/日志见build/prediction_dataset_separation_20261011；原数学门不变。当前真实registry、真实新校准及H仍未完成。

registry中的episodes必须由已审计episode_evidence身份与split/usage组成，不包含残差评分。下列命令仅对已审计外部记录seal元数据，不代替独立来源/使用审计，也不读取Bag；输出必须新文件：

```bash
python3 - <<'PYCODE'
import json, sys
sys.path.insert(0, 'scripts')
from evaluate_prediction_uncertainty_calibration import canonical_evidence_hash
records = json.load(open('registered_episode_evidence.json', encoding='utf-8'))
registry = {'schema': 'prediction_calibration_dataset_registry_v1', 'episodes': records}
registry['registry_sha256'] = canonical_evidence_hash(registry)
with open('dataset_registry.json', 'x', encoding='utf-8') as stream:
    json.dump(registry, stream, indent=2, ensure_ascii=False)
    stream.write('\n')
PYCODE
```

运行formal命令时显式增加--dataset-registry dataset_registry.json；heldout再提供新v2 calibration_artifact。生成dataset_use_receipt后由外部审计更新usage，不自动覆写registry；冻结旧10个NOT_CALIBRATED报告/数据不能重新声明UNUSED。删改metadata或仅更换seed不能绕过同db3内容拒绝。
