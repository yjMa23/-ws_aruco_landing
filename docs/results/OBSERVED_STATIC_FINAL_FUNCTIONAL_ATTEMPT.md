# 观测驱动 STATIC 最后完整功能任务

本次使用已修复的持久查询接口，原精度门、HPIPM配置、初态、噪声种子、采样/丢失规则及30s模型时间均保持。用户确认追加6小时，资源预检通过后登记实际时间：UTC `2026-10-29T15:59:50.712287+00:00` 至 `2026-10-29T21:59:50.712287+00:00`，即北京时间2026-10-29 23:59:50至2026-10-30 05:59:50。

## 最后任务结果：FAIL，按原停止条件结束

最后第3次功能任务于UTC 2026-10-29T16:03:19.892194+00:00登记，自然退出码1，真实墙钟590.339495911秒；任务与独立证明worker均正常封口，无强制终止、存储或预算停止。同一原台账累计3/3，原两次FAIL完整保留，不启动第4次。六小时是最多可用时间，不覆盖最后一次失败即停的次数合同；strict仍0/1，性能候选1/2保持。

新实际轨迹通过原阻塞tick114及后续tick115–119的独立Source证明。20次完整发布（tick100–119）通过，原tick120–128缺图规则保留；tick131在模型时间1006.55（相对起点6.55s）首次失败GLOBAL_ENDPOINT_NOT_TIGHT。修复持久接口移除了原tick114阻塞，但未保证后续查询全部满足原1e−9紧度门。失败数学独立读取与轨迹评价见下方证据，不能将数值失败改记为基础设施故障。

132次本次观测请求、131条实际native接近命令、6550个1ms连续plant步；没有window planning/NMPC请求或terminal命令，捕获/首触/连续驻留均未到达。所有命令仍明确为diagnostic，qualified adoption为0。功能未通过，strict未运行；当前二进制也没有实际strict调度能力，不能把诊断日志改标签。

| 验收字段 | 结果 |
| --- | --- |
| offline_static_diagnostic_complete | true（自然结束并封口的失败轨迹） |
| offline_static_functional_pass | false |
| strict_timing_run_complete | false |
| static_realtime_gate_pass | null / NOT_RUN |
| capture_pass / first_contact_window_pass / continuous_dwell_pass | false / false / false，NOT_REACHED（独立评价） |
| diagnostic_command_applied_count | 131 |
| qualified_command_adopted_count | 0 |
| first_blocker | GLOBAL_ENDPOINT_NOT_TIGHT，tick131 |
| full_offline_goal_pass | false |

原wrapper的capture/first/dwell字段保留null/NOT_REACHED，独立评价将未达成功条件记false；不覆盖原始文件。现评价器只覆盖预接触命令与状态轨迹，不能赋予全程连续驻留资格。原完整物理读者、observed预测与法向续控适用域、实际异步strict接线仍有独立缺项；它们是未执行的后续工作，不是本次已验证的失败根因或通过结果。

## 失败数值与独立轨迹核验

最早失败为axis5/pitch、group3、tau=.16、sign+。同一当前模型的上界U=.003248931735995642，下界L=.0032489282267396174，精确gap=126434273/36028797018963968=3.509256024658569e−9，超过原1e−9。独立读者核验89/89原P上界见证及严格下界点合法；本帧275个当前P逐项匹配Source记录。模型192、global leaf6、key[0,5,0,19]、revision2、samples113；不能将合法但不够紧的bracket推断成问题不可行或所有修复不可能。未调用新LP或重验全部20个来源前缀。

原独立plant读者从本次实际命令重建132帧/6550步，最大独立状态误差7.997075224253081e−16，因果前缀核验通过。事件、请求/结果文件及最终计数交叉确认没有NMPC请求；只证明未到达，不赋予solver或实时资格。最终失败周期、所有慢样本与实际输出成本均保留，统计来自同一次运行：

| 真实费用（ms） | n | mean | P95 | P99 | max | >50ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 完整Source（包含独立证明读者） | 132 | 4401.140440 | 27512.783105 | 28244.622933 | 59431.389732 | 21 |
| 整链周期 | 132 | 4467.229796 | 27586.129656 | 28319.437593 | 59503.139519 | 132 |
| NMPC请求 | 0 / NOT_REACHED | 不适用 | 不适用 | 不适用 | 不适用 | 不适用 |

整链记录自身写出后的费用另列时钟JSON，P95/P99采用numpy默认线性分位。完整Source不是纯producer费用；后者的mean/P95/P99/max为87.916784/386.208918/461.392967/2043.415041ms，不能拿来替代包含独立核验的完整Source成本。上述费用不构成实际strict结果。

## 固定入口与证据

所有本轮输出均在同一`build/contact_observed_static_20261028`，聚合持久8GiB、scratch2GiB及可用2GiB停止门保持。原preflight不覆盖；新增显式`--preflight`选择本次已授权续期收据，9项runner边界测试通过，原已过期默认入口和第4次拒绝保持。

```bash
python3 -B src/aruco_precision_landing_cpp/test/contact_observed_static_offline/run_static.py \
  --mode diagnostic \
  --run-root "$RUN_ROOT" \
  --preflight "$RUN_ROOT/full_acceptance_20261029/preflight.json" \
  --binary "$RUN_ROOT/build/runtime/contact_observed_static_test" \
  --output "$RUN_ROOT/diagnostic_3"
```

`RUN_ROOT`由原`configure_argv.json`及`command.json`记录，当前为`/home/j/ws_aruco_landing/build/contact_observed_static_20261028`。上述为已执行命令的复现记录，不授权重启或覆盖此输出。

| 证据 | 同一run-root下位置 |
| --- | --- |
| 六小时授权与资源/写入预检 | `full_acceptance_20261029/preflight.json` |
| 原Goal与续期记录 | `full_acceptance_20261029/goal_before_six_hour_extension.md`及Goal原附件追加记录 |
| 冻结代码/配置/生成源码/ELF与12动态依赖身份 | `full_acceptance_20261029/diagnostic_3_artifact_identity.json` |
| 冻结必要文件及当时dirty差异 | `full_acceptance_20261029/frozen_diagnostic_3.zip` |
| runner红/绿测试及命令 | `full_acceptance_20261029/runner_preflight_tests/result.json` |
| 失败数学独立读取（原P/上下见证/gap） | `full_acceptance_20261029/source_failure_independent.json` |
| 独立实际plant前缀核验 | `diagnostic_3/independent_precontact_final.json` |
| 完整时钟、慢帧清单及NMPC未到达交叉证据 | `full_acceptance_20261029/diagnostic_3_timing_and_nmpc_evidence.json` |
| 冻结/封口/计数/资格独立交付审查 | `full_acceptance_20261029/delivery_independent_review.json` |
| 实际命令、真实观测/状态/命令历史、数学证明与墙钟 | `diagnostic_3/command.json`及该目录下完整流式轨迹 |

冻结任务ELF SHA256为`95d5a50b4062d0a3cdeb17ad49f2f9070b309a675f2fe0369672ea913736e847`；Source/verifier及数值/控制依赖在任务期间不修改。停止后须从同一轨迹独立评价；缺失的全程连续证明保持UNRESOLVED。功能未通过前不运行strict，full_offline_goal_pass保持false。

完整关键证据与同次轨迹文件SHA/大小、授权/次数/资格汇总保存在[最终证据索引](OBSERVED_STATIC_FINAL_FUNCTIONAL_EVIDENCE.json)。归档中保留执行时的精确源码及配置；交付文档后续更新不回写冻结归档。
