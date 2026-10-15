# 有效相邻历史的共同离线执行验证

2026-10-13。`SEEDED_COMMON_PRECONTACT_EXECUTION_REPLAYED`。只删除cold-gap分支中无条件reset；当前真正通过验证的相邻history仍经过原身份、previous control、当前x0重积分、cold dual和失败清理门。[模块合同](../reference/CONTACT_SEEDED_HISTORY_RETENTION.md)及[共同实验合同](../reference/CONTACT_COMMON_IMPACT_ABLATION.md)在实现/实际运行前明确I/O、假设及原门；未新增第二个开关、未改变成本或物理输入。原五N17 raw4和最初完整63.280529ms FAIL保持原分类。

同原48输入、FULL库、20端点、5m初态、33物理、50ms/ZOH和原39/42，空目录实际2/2 CTest退出0，直接独立Python完整重放退出0。共同source 3,600文件/723,600节点及三冻结baseline的51个native/actual/trial文件与前封存逐字节相同。实际176,712小步、450 terminal采用、125恢复采用/1,200恢复小步、4,275候选状态；525 planning、500诊断均raw0。全组25 `RECOVERED_NO_TOUCHDOWN`、15 `PRECONTACT_MODEL_LIMIT`、8 `BUDGET_EXPIRED`；未提交的15碰撞trial不属于执行。

Full、A-UNC、A-CP、A-PRED、A-ATT五运动各18 terminal采用后独立恢复。A-CP各场景完整max为31.342928、29.414005、28.089369、30.480097、29.168866ms；旧首采用后N17拒绝不再出现在此新组。恢复path按原1e−9门负样本0，最小−2.22045e−16为原数值预算内，连续几何数值下界最低5.512457mm。正常native/冻结baseline的49,890 path负样本仍保留，不能称全任务39通过。

| 计时边界 | count | mean ms | P95 ms | P99 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|---:|
| 已记录CONTROL/采用拒绝周期（缺25个最终ACK周期） | 17,034 | .337644 | .198080 | 10.557941 | 42.394648 | 0 |
| window API | 525 | 9.091779 | 26.178632 | 29.914146 | 41.948155 | 0 |
| solver API | 500 | 7.082519 | 21.596571 | 25.761376 | 34.880098 | 0 |
| backend | 500 | 6.587974 | 20.735669 | 24.900385 | 34.092586 | 0 |

新组已记录计时仍含小记录、实际native输出和diagnostic深复制，大JSON在任务后导出。因持久盘剩余小于完整raw，唯一新`cases`放tmpfs，原磁盘证据未移动/删改；记录I/O环境与旧磁盘组不同。不能把本次0miss替代旧六、三臂14或cold首组1个完整FAIL，不能称WCET/PX4实时资格。任务后导出不推进plant或改变owner/history。完整raw须从tmpfs实际payload封入持久archive，不能仅归档其symlink。

独立source、COM→B、native float、原RK4/实际控制参考、39/42、候选和恢复核对通过原门；metrics最大7.27596e−12、plant1.42109e−12、reference2.22045e−16。所有实际足gap仍正，`actual_touchdown=false`、`landing_success=null`；terminal捕获/恢复不证明着陆、冲击或settle。恢复后再次COMMIT、观测统计输入消费、连续校准/执行残差和物理首次接触窗口仍未验收。

RUN为`build/contact_seeded_history_common_20261012`，含实际/独立命令、env、退出码、log SHA、109源码scope及796编译依赖、48行完整指标、192行耗时、请求SHA、冻结字节证明和manifest。源码scope中的相对`../..`别名指向相同物理文件；初次snapshot重复保护断言退出1，原日志保留，随后验证已有字节与当前源码相同并完成捕获。单次文件路径查询错误也保留工具输出，不作为控制实验失败。Git HEAD/index、范围外dirty及原所有FAIL保持，无stage/commit/push，无SITL/在线/真实动态接触/正式采集/实机。封存结果以RUN内`archive_manifest.json`和`manifest_verification.json`为准。

2026-10-13追加计时更正：封存runner在最终恢复ACK后直接退出，25个结束当周期未写CONTROL_PERIOD。独立逐行审计退出0，原17,034周期/max42.394648ms/0miss仅为已记录部分；不能据此认定全部完整周期通过50ms。旧qualification_decision.json的measured_complete_50ms_pass=true由RUN内termination_timing_correction.json明确撤回（改为未知），原raw/manifest/archive和旧结论快照均保留。此更正SHA为0047aad8a6f7d4a0650d6a51f401423fd128414ac50b4a79363068138448540b；新实测不能补造旧25周期。

持久封存后的本轮临时副本回收：原archive SHA和5,707个raw文件/2,126,285,812B重新逐字节核对；实际完整恢复到原RAM目录后全文件SHA通过，再仅回收该重复副本。原持久档案和所有FAIL完整字节保留；复现前可执行RUN内restore_raw_cache.py，恢复过程拒绝覆盖已有目录。核对、回收、完整恢复及再次回收的命令/env/exit0/log SHA单独保存，不删除旧磁盘证据。

GOAL ACTIVE，完整离线阶段未ACHIEVED；此结果资格化该组明确的接触前执行/恢复，完整终止周期耗时仍待验收。
