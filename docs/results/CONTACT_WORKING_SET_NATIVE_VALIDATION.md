# 有限工作集原生支持：已有失败结果复核与有界停止

2026-10-26（Asia/Shanghai），从用户已提交的 `bab6dbb` 继续。结论：**候选1停止，当前阶段 `BLOCKED_ALGORITHM_DECISION`**。这里接续的是既有未提交原型及其唯一一次193必要开发实验；本轮没有重新执行该数值实验，也没有运行完整来源或控制任务。[结构化证据索引](CONTACT_WORKING_SET_NATIVE_EVIDENCE_INDEX.json)。

## 复用内容与候选记账

原型 `contact_working_set_native_offline` 使用原完整P中的有限工作行，固定最多8次工作LP、每轮至多维数n条违反行，随后至多一次原完整P fallback；输出仍按完整原行和单位盒残差认证，原HPIPM数值配置保持。理论见[原合同](../reference/CONTACT_WORKING_SET_NATIVE.md)。

本轮将这一已有机制计入有界候选1，已用1/2、剩余1；不因它此前未提交而重新取得试验额度。未修改该原型、原数值/物理合同或旧失败结果。新完整源不继承旧静态native60等实验门；本次停止依据是原型自己的数值弱化门及完整来源50 ms必要预算。

## 已记录的两个停止依据

| 项目 | 原始记录/复核结果 | 解释 |
| --- | --- | --- |
| 查询完成记录 | 1516/计划2188：752系数、764位置 | 运行没有完成，实际总查询数保持null |
| native完成记录 | 4503 | 仍在执行的调用数量未知，不能把4503写成总调用数 |
| 已保存读者的合法证明 | 1516最终证书、4503子问题证书 | 合法上界不等于足够紧，也不等于来源及时 |
| 已完成支持计算前缀 | 12分区中9个超过50 ms | 只累计同分区顺序完成的whole-query墙钟，每项保守减1 ns |
| 最慢已记录前缀 | owner10：152查询、465 native，至少60.147797 ms | 尚未加入完整来源的其余业务；是本次实测前缀，不是未来实现的理论下界 |
| 收缩参数 | 188个已完成检查中1个失败，模型97 | product第一个分量弱化约1.2335519828e-9，超过原1e-9门；幅值差约6.0891830467e-10并未超门 |

直接核对原probe：每个owner只有一个异步任务，内部model/stage/query循环同步调用支持函数；whole_s取该次支持调用的total_s。前缀统计只加这些顺序调用，不再叠加其中的native或purification嵌套时间。这里source_invocations=0只指这一math-only原型实验，本轮新增完整source调用也为0，均不代表项目历史调用总数。

模型97的精确product差为 `22221697/18014398509481984`，第二分量为 `24033539/72057594037927936`。不能因为权重全非负或大多数检查通过而放过这一数值门；也不能更改8轮、加行数量或solver容差后当成同一候选的基础设施修复。

原执行退出码为-9，记录的timeout为false；信号原因没有独立证明，不归因为OOM或超时。原始输出缺少最终summary，因此完整窗口、完整来源时长、实际消费窗口、可达性、命令采用、接触及驻留结果均为 **null/NOT_RUN**，不是0，更不是通过。即使不解释退出原因，已经记录的超过50 ms前缀及product弱化仍足以停止该候选推广；不由此宣称物理任务不可能或所有未来算法都超时。

## 本轮实际执行的验证

本轮核对原输入、probe ELF与执行清单一致，7个动态库SHA一致，两个既有独立读者报告逐字节相同，SHA为 `630eb45236a456f43606abae13b500a82c421c390a55af5f7021c7d93eebcde2`。在相关原型/native/positive-dual/witness冻结文件中，51个与实际前清单一致；另2个是已记录的事后Python前缀统计与测试更新，当前读者SHA与 `reader_only_prefix_reporting_change.json` 一致。C++计算核、probe和最终CMake未变。早期primitive收据在增加probe前生成，不能用其旧CMake哈希替代最终执行清单。

在当前工作区实际运行：

```bash
PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
python3 -m unittest discover \
  -s src/aruco_precision_landing_cpp/test/contact_working_set_native_offline \
  -p 'test*.py' -v
```

结果 **10/10通过，0失败/错误/跳过，0.121 s**。覆盖实际product失败、已完成前缀超50、九次native的full fallback原行映射，以及负权重、遗漏约束、full RHS/残差、失败后借用旧界、非法时钟等拒绝规则。这是当前证明读者和真实失败夹具回归；没有重算全部1516份证书，没有重跑实际193，也不替代完整来源或控制资格。

原始输入、输出、报告、执行清单和夹具的完整SHA/路径见证据索引。此原型在本轮开始时仍为未提交内容，保持原状；其局部构建和实际输入档案位于原工作区及 `/var/tmp`，不声称克隆一个只有文档的新提交即可复现全部实验。未为纯复核再复制全仓或新建双构建树。

## 第二候选准入结论

已定点核对[方向匹配基支持](../reference/CONTACT_DIRECTION_MATCHED_BASIS_SUPPORT.md)、[同问题精确调用复用](../reference/CONTACT_ROW_CONE_EXACT_REUSE.md)、[当前收缩业务](CONTACT_CURRENT_CONTRACTION_SUPPORT_AUDIT_VALIDATION.md)及[共同参考变换](CONTACT_CAUSAL_QUERY_REFERENCE_PREFLIGHT_VALIDATION.md)。仓库已有基/方向/同问题纯计算复用；共同参考虽可改变名义参考，原contract、cap/product和完整P更新成本仍在。仅将这些重新命名、只复用prepare内存或假设工作量减少，尚不能说明完整50 ms收益，故第二候选 **NOT_ADMITTED**。

这不是对所有新算法的排除证明。恢复条件是先有一个区别于已失败机制、能具体减少完整必要业务且不放宽合同的可执行方案；随后才使用剩余一次额度进行同版本、同轨迹联合验收。按已提交NEXT的停止规则，本阶段停止自动运行和审计扩展，状态 **`[[GOAL:BLOCKED]]`**。

完整研究目标未实现，`source_gate_pass=false`、`adoptable=false`、`full_offline_goal_pass=false`。约5 m初态、30 s任务、5 mm捕获、100 ms窗口/驻留各自定义、path39/terminal42、HPIPM、GT边界与仅ROS-free离线范围全部保持。
