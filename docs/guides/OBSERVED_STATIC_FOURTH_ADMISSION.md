# 第4次 observed STATIC 准入与进程封口

本文只定义固定 runner 的准入、原始证据封口和独立后评价接口；不新增控制或数学模型。已有数学与真实 strict 调度契约分别见 `docs/reference/OBSERVED_STATIC_FUNCTIONAL_ACCEPTANCE_DESIGN.md`、`docs/reference/OBSERVED_STATIC_STRICT_SCHEDULING.md`。当前旧完整连续 fixture 的正证明未通过，不能据本说明登记第4次。

## 实现和验证范围

1. `acceptance_admission.py` 只读验证原账本、同版本源码/解释器/动态库及实际证据成员；以成员变动、缺件、阈值变动、失败 XML、伪造短 fixture 为反例。
2. `run_static.py` 在任何输出目录和登记前完成准入；第4次和 strict 入口以 mock 子进程验证，不运行着陆任务。
3. 功能进程与 proof worker 封口后，先写真实 `process_result.json`，再监督独立 reader；以小失败进程和预算超时 mock 验证原失败保留与90秒封口上限。

源码修改限于 runner、准入 helper、对应 Python 测试及本说明。沿用 Python 3.10+ 标准库；已有 reader 数学依赖为 NumPy、mpmath。所有写入与临时文件在 `/home` 内，禁止借根分区 `/tmp` 写入。

在仓库根目录执行单元验证（不启动 full 或 strict）：

```bash
export TMPDIR=/home/j/.codex/tmp
export PYTHONDONTWRITEBYTECODE=1
cd src/aruco_precision_landing_cpp/test/contact_observed_static_offline
python3 -B -m unittest test_runner test_acceptance_admission -q
```

runner本身不需额外构建；主接线CMake已登记这些Python回归。测试 helper 用 `version_paths('/usr/bin/true')` 只读枚举 runtime；完整任务的所有 `Popen` 均被 mock，旧 scope 的小失败进程保持原测试方式。

## 必须由最终实际验收生成的 manifest

`--prerequisites` 必须是 run root 内一个新建 JSON，schema 精确为 `observed_static_fourth_prerequisites_v1`。runner 不提供生成或补齐 PASS 的命令。任何一个实际前置未通过都不得创建可用凭据。

每个 `ref` 精确为 `{ "path": "绝对路径", "bytes": 非负整数, "sha256": "64位小写十六进制" }`。引用必须为正常文件，不能是符号链接。证据引用均在 run root 内；版本成员可指向只读源码、Python 与系统动态库。所有 JSON 拒绝 NaN、Infinity。

顶层字段：

| 字段 | 内容 |
| --- | --- |
| `schema` | `observed_static_fourth_prerequisites_v1` |
| `run_root` | 原固定 run root 的绝对路径 |
| `authorization_preflight_sha256` | 显式 renewal preflight 原文件的 SHA256 |
| `original_ledger_sha256` | `03e563817d841ae92c0a7c8cede9151d787db6a92205df72d999df5f613065a7` |
| `binary` | 最终同一 mission ELF 的 ref |
| `version_members` | `acceptance_admission.version_members(binary)` 生成的有序 ref 列表 |
| `evidence` | 下述精确10项 ref 字典 |

`version_digest` 是 `canonical_digest(version_members)`：`json.dumps(..., sort_keys=True, separators=(',', ':'), allow_nan=False)` 的 UTF-8 SHA256。源码/控制/验证 Python、C++、构建输入、Python 标准库、NumPy、mpmath、解释器与实际动态依赖均冻结；审核只要求 `review_paths()` 返回的本次 observed 目录变更和已提交的两个 reoptimized kernel 文件，不宣称人工审查系统库或原有其他研究原型。

canonical 数学还明确冻结 `config/terminal_nmpc_synthetic_development.json`、两个 `scripts/generate_terminal_landing_ocp.py` / `generate_terminal_nmpc_model.py` 及原 `test_landing_contract.py`。`canonical_runtime_paths()` 在独立 Python 子进程中先加载 reader 实际先用的 NumPy/mpmath，再按 `canonical_math` 的相同顺序插入 `build/terminal_nmpc_readiness_20260918` 的 venv、acados_template 和 scripts 路径；只 import 原生成器，核 CasADi 3.6.7，不构造 OCP 或 solver。只读审计阻止 Python 写操作；收集真实模块文件、相关包全部 Python 源、实际读取的 pyc 与配置、已加载 DSO。仅实际扩展入口执行 `ldd`，不将可选 CasADi solver 插件或丢失父 RPATH 上下文的被动 SciPy/Pillow 库误当成必用扩展。

证据字段：

新连续证明可按[无损保存合同](OBSERVED_STATIC_PROOF_STORAGE.md)保存为`.json.gz`。
准入先核实际压缩成员的大小/SHA，再完整解码并执行相同proof内部身份检查；
截断、坏编码或只改写自洽存储SHA不能替代完整证明。旧证据原样保留。

| 键 | 被读取的真实内容 |
| --- | --- |
| `source_checks` | 原 `green_final_checks.json`；132观测、21发布、5775 full problems、4200连续cells，reader exit0，原 tick114/131 gap 均 `>1e-9`、修复后 `0<=gap<=1e-9`；原观测和物理模型逐位保留 |
| `source_manifest` | 原完整 `evidence_manifest.json`；验证 `file_count/files` 所有成员的大小与 SHA |
| `source_receipt` | 原 frame131 `observed_static_source_receipt_v1`；验证全量 inputs、计数及 receipt artifact SHA |
| `gtest_xml` | 引用真实 runs 之一的原 XML；至少1个 testcase，所有层级无 failure/error/skipped/disabled；52项门按全部真实 runs 合计 |
| `gtest_process` | `observed_static_gtest_prerequisites_v1`；见下 |
| `python_tests` | `observed_static_python_prerequisites_v1`；见下 |
| `continuous` | `observed_static_continuous_prerequisites_v1`；固定旧完整 fixture 正证明与独立重验 |
| `controller` | `observed_static_controller_prerequisites_v1`；原 controller 独立结果与全部实际输入 |
| `strict_local` | `observed_static_strict_local_checks_v1`；实际 strict plant 小测试原 XML |
| `review` | `observed_static_prerequisite_review_v1`；本次源码审核完成，无未解 findings |

最后六项报告均包含 `schema`、最终 mission `binary_sha256` 和 `version_digest`，此外：

- `gtest_process.runs` 是非空列表，每项 `{argv:字符串列表,binary:ref,exit_code:0,xml:ref,log:ref}`。实际 binary 与 argv[0] 相同；每份原 XML 非空且无失败/跳过，全部真实 runs 合计至少52项，顶层 `gtest_xml` 必须来自其中某一真实 run。允许正常14、strict8、body2、receipt30等多个 ELF/XML 合计54项，也允许同一 ELF 的不同过滤子集各自产生真实 XML；不要求任何单份 XML 达到52项，不伪造“合并XML的单进程”。同一 XML 文件只能登记一个 run，且 `(binary_sha256, classname, name)` 必须在所有 runs 中唯一，拒绝重复 XML、重复 case 和单份 XML 内重复 case 灌数。未受影响的 C++ 验收可按原任务允许复用，须保存原 ELF/XML/log 并冻结其对应源码依赖，不能假称后来 Python 修改触发过 C++ 重跑。
- `python_tests.commands` 是非空列表，每项 `{argv:字符串列表,exit_code:0,tests:正整数,failures:0,errors:0,log:ref}`。这是实际测试运行结果，不能填入自行推断的计数。
- `continuous` 还含 `fixture_kind:"ORIGINAL_COMPLETE_FROZEN_TRAJECTORY"`、`case_identity`、`packet:ref`、`proof:ref`、`replay:{exit_code:0,log:ref,proof_sha256:proof原文件SHA}`。固定旧 packet 规范 JSON SHA 为 `57b84a49a1c07789048e77dca837eed8098fb3bda6d44229cdd521d3035ccc7e`，对应15550原宏步、311个实际 holds、1000→1015.55、capture1014.55。证明必须为 `observed_static_full_trajectory_proof_v1`，同 packet/case，内部 proof SHA 可重建，区间证明覆盖完整终点且 segments 非空。任何更短合成正例均被拒绝。
- `proof.proven_through` 保持 producer 的原四个十六进制整数字符串 `[lo分子,lo分母,hi分子,hi分母]`；准入复用 `dyadic_interval.make_interval(112).read()`，严格要求 `lo == hi == Fraction(packet.end)`。任何一侧未到终点、两字段假表示、非法十六进制或零分母均拒绝，不修改 producer 字段或终点覆盖门。
- `controller` 还含 `result:ref`、`inputs:[ref,...]`。加载实际 `independent_final.json`，每一 report 的原输入均有身份，static_ack/moving_ack 保留201 source nodes、至少17 matrices/1153 intervals，并保留17种腐坏拒绝与原 preload 反例。其他 receding 报告不强套17个 QP。
- `strict_local.gtest_xml:ref` 必须来自 `gtest_process.runs`，含8个 `ObservedStrictPlant` 原测试，特别包括真实60ms迟到拒绝、execution ball、原采样/hold/cache和异常封口，不能由调度回放代替。
- `review` 还含 `status:"PASS"`、`findings:[]`、`reviewed_members:[ref,...]`；成员必须覆盖 `review_paths()` 且与 freeze 完全相同。

只读接口：`verify_prerequisites(path, root, binary, preflight_sha256, ledger_prefix_sha256)`；最后一项是账本原前三行原始字节的 SHA256。通过时返回 `{path,sha256,version_digest,binary_sha256}`，失败抛 `Rejected`，不创建目录或登记。

## 唯一入口与封口次序

旧 scope 永远只允许三次。新 renewal scope 只允许原始前三行字节保持不变时登记第4次；第5次永久拒绝。strict 不计入功能次数，但只允许一个 `mode:"strict",attempt:1` 登记，并且必须引用同账本刚通过的第4次 case。

所有实际前置通过后，负责人使用固定 runner 的 `--mode diagnostic --binary ELF --run-root ROOT --preflight RENEWAL --prerequisites MANIFEST --output NEW_CASE`。同版本功能验收通过后唯一 strict 入口增加 `--mode strict --functional-case FOURTH_CASE`，并仍提供同一个 ELF、renewal 和 manifest。两者分别执行同一 ELF 的 `ObservedStaticMission.CausalDiagnostic` / `ObservedStaticMission.Strict`；strict 环境明确为 `CONTACT_OBSERVED_STATIC_MODE=strict`。

功能原进程和 proof worker 结束后依次写入：

1. `process_result.json`：真实 exit code、binary/log SHA、evidence status、两类 terminated、proof worker exit code、started/finished/deadline、版本是否保持；该文件先于独立 reader。
2. 子进程 `evaluate_full_static.py --case CASE --output CASE/functional_acceptance.json`，或 strict 对应 `evaluate_strict.py` 与 `strict_acceptance.json`。
3. `functional_evaluation_process.json` / `strict_evaluation_process.json`：真实 argv/exit/stop/terminated、reader/log/output SHA、reader版本保持及UTC起止预算。
4. 最终 `run_summary.json`，保留最早原 Source/控制错误，不能用后评价失败覆盖原失败。

进程与 reader 同受存储门和 UTC 总 deadline 监督。停止请求写独立 stop JSON，并以 `CONTACT_OBSERVED_STATIC_STOP_FILE` 传给 reader；先给最多90秒封口，之后明确 TERM/KILL 与截断。proof worker 共享已开始的封口宽限，不重新得到另一段90秒。

自然退出也执行最后一次真实 UTC 检查，不能因 `poll()` 直接返回0而绕过 deadline。proof worker 和 reader 的最终封口时间再次检查；达到总 deadline 则保留 `BLOCKED_BUDGET`。准入同时要求原进程与独立评价的 `started_utc <= finished_utc < command.deadline_utc`，记录的 deadline 与 command 相同且 `stop_reason` 明确为 null，不能用自然 exit0 覆盖超时。

strict 入口验证原独立功能报告 schema、原 exit0、原 process/proof worker 正常封口、raw 全部成员 SHA、同 case 的六项数学合取及实际 reader 子进程封口。`command.json` 写入 `functional_case_identity`、`functional_binary_sha256`、`functional_acceptance_path`、`functional_acceptance_sha256` 供 strict reader 再绑定。指针字段本身不授予完整性。

raw 验证须包括全部17类原始基本成员：原进程/command、Source文件，以及 contact input/steps/summary/events、任务 summary、完整 cycle/dwell/native/steps 文件；还调用 `evaluate_full_static.case_identity(case)` 只读重建并与报告清单逐字比较。删除必需成员后重新计算一份自洽 SHA 清单，或漏报实际新增 request/source 成员，都不能保持准入有效。

完整独立评价将大轨迹证明无损外置为 `functional_acceptance.trajectory.json.gz`。`stages.continuous.trajectory_proof_reference` 包含 `{path,bytes,sha256,case_identity,proof_sha256,complete_lossless_evidence:true}`；不能只保留引用而丢掉证明。`verify_continuous_reference(case,report)` 提取前三项交给 `check_member`，限定正常文件位于原 case 内，完整解码后核原 schema、同 case、`full_model_trajectory_enclosure_proven:true` 和非空 segments。引用的 `proof_sha256`、证明内部值及去除该字段后的规范 JSON SHA 必须相等；stage 的 `continuous_packet_sha256` 必须等于证明 `packet_sha256`，stage 的 `continuous_proof_sha256` 必须等于含内部 hash 的完整证明规范 JSON SHA。

`verify_functional_report` 必须调用上述函数，strict reader 也可复用它绑定功能输入。此步骤只读核对已经算完的证明身份，不再次运行 trajectory 数学。缺文件、截断、修改 payload 后只重封文件 SHA、错误 case/内部 hash、错误 stage hash、空证明、越 case 或符号链接都不能继续授予功能 pass 或 strict 准入。对应单元 fixture 明确为同形微型证据，不是完整任务的数学结果。

strict 自然 exit1 可以表示真实时序/物理失败。独立 reader 确认原 clock/cache/13D轨迹/封口完整时，`strict_timing_run_complete` 可为 true，而 `static_realtime_gate_pass` 为 false；两者不混用。`phase_goal_complete` 仅在同版本功能 pass 且实际 strict complete 时为 true；`full_offline_goal_pass` 始终为 false。
