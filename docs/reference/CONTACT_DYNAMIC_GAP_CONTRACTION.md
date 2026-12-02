# 双臂首触前固定足对的净空差收缩检查（候选）

## 定义与适用范围

输入限于冻结 analytic_heave_roll、seed 0、epoch 20260923 的历史配对。每臂在 1001.600、1001.700、1001.750 s 的采用前左态固定最大净空脚 i、最小净空脚 j。脚号沿原 FRD 支持点顺序，从 0 开始。全足 spread 每个采样独立取最大减最小。固定足对差始终为 g_i−g_j，身份交换会反号。原时间轴为绝对秒，目标为 1001.795 和 1001.800 s。

令 R 为 FRD 到 NED 的机体旋转，甲板向上单位法向为 n_D，机体系法向 n=Rᵀ n_D。对足杆臂差 d=a_i−a_j，净空差 G=n·d，共同平移消去。目标 spread≤4 mm 必须满足 |G(T)|≤4 mm，因此起点固定的正向差至少下降 max(0,G(t)−0.004 m)。用正时域 T−t 除得必要平均速率。该条件也适用于给定时限内较早达标，因为下面的路径预算随时域非减。

复用原数值域 query。原筛选先核对左态角速与 previous 的三轴速率完全一致，再在下一次采用前按该速率积分。六个检查点恰在采用网格上，此保持段长度为零。后续逐段按采用次数 k 从 previous 扩张原 box/slew，积分每段盒内最大三轴角速范数。甲板项积分冻结解析上界 |Aω|。相对转动路径上界 L 给出 ||n(T)−n(t)||≤2 sin(min(π,L)/2)，所以 G(t)−G(T)≤||d||·2 sin(min(π,L)/2)。这个上界对两个符号方向均有效，未收紧到带符号的最优命令。原区间计算对四则和平方根逐步向外舍入，三角函数使用区间 Taylor 多项式及外包余项。相对路径上端达到原 π 下界时使用法向弦长上限 2。固定足对仅在必要量下端减能力上端严格大于原 1e−9 m 余量时排除。新增必要量与时域使用 binary64 输入的精确有理算术及向外端点转换。固定足对结论若为排除，只适用于整个考察段自由飞行。历史首触或触后的值仅作观测对照。

## 构建与验收

在工作树根目录用 Python ≥3.10、GNU g++（C++17）及系统 nlohmann-json3-dev 头文件运行。Ubuntu 22.04 可用 `sudo apt install python3 g++ nlohmann-json3-dev` 安装。入口核验冻结输入，在临时目录编译原 query，校验六个采用左态和 previous，从原筛选复算十二个目标，另读历史端点和首触事件，与固定 SHA 的独立诊断对照。以输出逐行一致、十二个组合齐全和异常输入测试通过为软件验收条件。运行边界为离线 JSON 和数值 query。

实际复验环境为 Ubuntu 22.04 的 GNU g++ 11.4.0、Python 3.10.12、nlohmann-json3-dev 3.10.5-2。原 query 的浮点编译选项为 `-fno-fast-math -ffp-contract=off`。运行入口从脚本位置定位工作树根，只读取 `inputs.sha256` 中以工作树为基准的相对路径。四个冻结历史档位于 `build/`，包括原请求档、数值域候选档和两条逐臂轨迹。复验者需从已有封存证据按清单恢复这些原始字节，源码副本通常不含这些归档。校验失败或归档缺失时停止全量复算。

```bash
set -euo pipefail
d=src/aruco_precision_landing_cpp/test/contact_dynamic_gap_contraction_offline
sha256sum --check "$d/inputs.sha256"
python3 -B -m unittest discover -s "$d" -v
python3 -B "$d/check.py" | cmp "$d/results.jsonl" -
```

仅复验软件逻辑时，可将 unittest 命令换为下列命令。此模式使用合成样本。全量复验还会绑定归档左态、编译原数值域查询，并与十二条旧筛选和独立历史摘要核对。

```bash
PYTHONPATH="$d" python3 -B -m unittest -v \
  test_check.ContractionTest.test_identity_and_common_translation \
  test_check.ContractionTest.test_units_and_outward_rounding \
  test_check.ContractionTest.test_bad_time \
  test_check.ContractionTest.test_bad_foot_identity_and_nonfinite \
  test_check.ContractionTest.test_contact_cutoff_and_fixed_pair_sign
```

### 审计元数据

下列三个 SHA-256 均已按任务钉值核验。路径以保管这些材料的原审计工作树为基准。审计材料仅用于独立来源审查，离线入口和软件测试无需访问。

| 审计文件 | SHA-256 |
|---|---|
| `build/chatgpt_codex/reviews/dynamic-foot-gap-contraction-capacity-20261202-contract.md` | `d34c76d05a6c36447cb7872298b6937599159c6ea0d8623df73aa75ee565d4dc` |
| `build/chatgpt_codex/git_sync_receipts/dynamic-precontact-gap-onset-20261202.json` | `78c08e196b6caa6cccfa400f220099532b1b805144a5daddff1056b26bebfeb6` |
| `build/chatgpt_codex/reviews/dynamic-foot-gap-contraction-capacity-20261202-ref-reconciliation.json` | `bf44d65d577762cec20e9f8eb0900465af402a8b8be39730e23bc6d6325f3630` |

本次逐字节对照以交接时已有的 `results.jsonl` 为基准。该表和本次复算的 SHA-256 均为 `c8b83682cb98e70a0eb5465a65d50397be5f42bb82f9c401729a26dcfe3a3282`。对账记录的 `result_digest` 字段为 `a26883ae770abf71840515e9060db54cecf8d65ba8eb20f44f6d362aa8c865a6`。该字段的散列对象和序列化口径尚待独立审查确认。

## 十二个组合的候选结果

下表以 mm 显示，成对数值依次对应 1001.795 和 1001.800 s。必要量用计算区间下端，能力用上端。精确比较使用 `results.jsonl` 的 SI 单位数据。

| 臂 | 起点 s | 固定高脚、低脚 | 必要收缩 mm | 能力上界 mm | 固定足对筛选 |
|---|---:|---|---:|---:|---|
| CENTER_RELATIVE | 1001.600 | 3、0 | 3.2641 | 47.8710 / 49.8207 | 未排除 / 未排除 |
| CENTER_RELATIVE | 1001.700 | 3、0 | 4.4707 | 14.4206 / 15.4273 | 未排除 / 未排除 |
| CENTER_RELATIVE | 1001.750 | 3、0 | 5.0371 | 4.8059 / 5.3399 | 排除 / 未排除 |
| CONTACT_POINT | 1001.600 | 2、1 | 3.3849 | 47.9051 / 49.8556 | 未排除 / 未排除 |
| CONTACT_POINT | 1001.700 | 2、1 | 4.6107 | 14.4369 / 15.4444 | 未排除 / 未排除 |
| CONTACT_POINT | 1001.750 | 2、1 | 5.1861 | 4.8136 / 5.3484 | 排除 / 未排除 |

原全足筛选在两个较早起点均未排除，在 1001.750 s 对两个目标均排除。原筛选取各足对余量下界的最大值，这里的最强见证在两臂均为脚 0、2。至 1001.800 s，该对仍给出约 5.146 和 5.296 mm 的 spread 下界。固定起点极值足对在这两个组合中的较长杆臂带来更宽的收缩上界。固定足对未排除的组合没有可达性结论，方向性最优收缩以及首次接触后的能力仍未决。

按封存采样，所有组合的有符号收缩均为负值，表示同一足对的净空差扩大。独立诊断摘要来自回执钉住的提交 52f5a0e6，按摘要 SHA 校验后纳入本目录。三起点及末个首触前采样的 spread 最大差约为 1.47e−13 mm，首触脚与时刻均一致。摘要核对的是逐样本 spread，固定足对时序由本工具从历史逐足数据单独提取。1001.795 s 采样在两臂首触前。1001.800 s 两臂均已触地，表中自由飞行能力上界对实际端点不适用。表中的筛选描述条件性的未触轨迹。首触左态和触后样本在结果中保留各自独立的字段和记录行号。

入口分别标记首触前、恰逢首触和首触后。首触事件时刻须为有限数字，脚号须为 0 至 3 的整数。六项 unittest 均通过，其中五项可脱离历史归档运行。科研计数 2/8，正式实验新增 0，旧提前姿态试验预检保持封口。上述结果是候选证据，待独立本机复核与 ChatGPT 里程碑裁决。
