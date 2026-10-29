# STATIC完整源持久查询接线修复

本轮已修复原tick114数值阻塞，局部重放及独立数学验证通过。此前“继续必须改变算法”的判断过早：源集成没有连接仓库已有、数学验证过的当前持久查询接口。完整功能和严格时序仍未通过或运行，本报告不授最终研究资格。

## 根因与最小修复

Source先用实际因果观测完成持久Axis预测，随后仅复制当前P给global publication的默认冷Backend，丢掉了本次持久query_slot的basis和数值提案。冷查询本身返回有效保守证书，但原严格点与证书的gap为1.2588249941134638e-9，超过原1e-9门。该失败保护是正确的，不能放宽门来处理。

本轮精确重建ticks0..114的实际观测、原初始化及append/predict顺序，确认目标轴89个当前P逐字节相同。原API support_current经原重优化及phase/MIX返回更好的严格见证，保持原U=0.0012697226616478412，新L=0.0012697226616123708，gap=81789/2^61=3.547032459416677e-14。原predict的+p槽已保留几乎相同的数值提案；该提案本身不是严格可行点，仍须通过原严格认证，不能直接当下界。

修复只让Source通过prepare的末尾可选ExistingQuery回调连接该已有入口。默认冷行为保留；每次调用继续核对原leaf、样本、RHS版本、observed/model时钟和完整P字节。HPIPM、query_slot、persistent Axis、row-cone数学内核及所有容差/迭代未修改。没有启用被数值拒绝的working-set路线，也没有缩减误差集合、改seed/初态/30s预算。

持久后端native dual使用物理行索引，当前模型含稳定box行；provider映射的是signed dual副本，原raw保持。upper日志保留initial_rows/physical_rows。独立读者从已验证bootstrap得到m0/init，再核稳定box、物理行数、原native bound，最后只对读者复制视图插零适配旧证明函数；不信任固定样本偏移或producer布尔值。完整合同见[来源凭证说明](../reference/OBSERVED_STATIC_SOURCE_RECEIPT.md)。

## 实际验证

| 检查 | 实际结果 |
| --- | --- |
| 同一89P、原冷默认、原axis4四组 | 第2组仍精确复现旧U/L/gap失败 |
| 同一89P、既有持久查询接口 | 4/4组tight，356个系数提案完成；独立证书/严格点复验通过 |
| 六轴Source旧代码红重放 | 115请求、14ready、tick114原失败 |
| 六轴Source修复绿重放 | 115请求、15ready、无失败；全部传感器观测与原实际记录精确一致 |
| 原CLI完整独立读者 | exit0；115 observations、4125 currentP、15 publications、360 groups、16320 coefficients、16500 endpoint certificates、3000 cells |
| 受影响C++测试 | 两套24例及Source一套8例通过 |
| Python边界/数学测试 | 48例通过，包含20例Source reader测试；旧cold及篡改拒绝保持 |
| 构建与审查 | 原隔离树增量构建和新版任务ELF链接通过；独立审查未发现高/中严重度问题 |

六轴重放生产部分旧7.454509969s、新7.651748032s；后置独立读者428.16s，分别记录而不拼成实际完整source周期或严格运行时延。这些局部墙钟不能授予原50ms或实时资格；原两次实际任务中的所有慢帧仍保留。

## 本轮授权、证据与未完成项

用户批准追加最多2小时用于局部复现及确证的实现缺陷修复。资源预检通过，预算为2026-10-29T14:32:59.350717Z至16:32:59.350717Z（北京时间10月29日22:32:59至10月30日00:32:59），所有新增产物位于原/home证据根目录，原聚合空间门不变。期间根分区/tmp空间不足和过长测试socket路径的失败均保留；改用已有home临时目录后通过，未删除旧证据。

[本轮证据索引](OBSERVED_STATIC_PERSISTENT_QUERY_FIX_EVIDENCE.json)记录实际命令、红绿源码/ELF、证明收据及测试日志身份。原两次完整任务、旧冻结档案及失败未覆盖；本轮所有重放均为LOCAL_REPLAY，未执行NMPC或plant、未新增命令或完整功能任务。

当前local_precision_blocker_fixed=true、local_source_replay_pass=true、independent_source_math_replay_pass=true；offline_static_functional_pass=false、strict_timing_run_complete=false，capture/first_contact/continuous_dwell未新执行。source_gate/qualified_adoption/runtime_qualified/full_offline_goal_pass仍false。完整功能任务累计2/3、strict0/1、旧性能候选1/2不变。完整Goal还需有效预算下的第3次真实观测闭环、独立捕获/首触/连续驻留验收，以及功能通过后的同版本actual-strict；局部成功不能替代这些要求。
