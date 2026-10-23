# 单case LLT诊断：矩阵形成丢失正定性已证

2026-10-24，9a03766之后。按[实施前合同](../guides/CONTACT_BATCH_INTERIOR_FAILURE_DIAGNOSTIC.md)，仅一次原case0/20q诊断，不修改原完整P/单位盒/参考时钟/数值profile/算术表达式，不重跑6/120。原筛选52合格/60未返回/8耗尽及56.405ms FAIL/STOP保持。本轮无source/窗口/控制器/plant调用，无GT。

## 实际观测及独立证明

生成器仅在build生成原源的副本，原源SHAa2ddafe6…9fe6e61固定；仅加入失败后的序列化helper/分支，逆变换逐字节等于原源。没有修改原模块/旧ELF。代码级算术表达式相同，不声称新ELF或旧未记录迭代前缀逐bit相同。

523文件及实际头/ELF/运行库先冻，独占attempt只允许一个实际调用。native exit1、同样LLT_FAILURE；本次观察为**lane10、iteration27**，350完整准备行，q=[−.01732050827568879,−77.19999999999982]。单case父outer10.479147ms含输入/输出open、spawn/wait、实际JSON/flush/close/fsync/exit；它是失败诊断时间，不是25ms筛选或source50ms。

独立Fraction读者逐bit核原A/b+盒、rho/g/h、q/c、当前x/s/w及实际比值，核正/有限与FE/MXCSR环境；以事前γ运算误差界重核H形成和r_p/r_d，不用事后容差。Eigen2×2实际下三角、sqrt/除法与第二pivot按已安装3.4.0 unblocked路径重放：

| 本次矩阵 | 结果 |
|---|---|
| 准备后G和浮点D当精确有理数的GᵀDG | det≈+1.7900956350e46，SPD |
| 记录H下三角所定义的有效对称矩阵 | det≈−7.0104194958e47，非SPD |
| 实际2×2分解第二pivot | 0，NumericalIssue |
| 精确浮点D Gram的κ₂上下界 | [4.8643020420e24,1.9457208168e25] |

因此本次机制为**GRAM_FORMATION_LOST_SPD**：形成加权正规矩阵时舍入丢失正定性。该κ不是原未缩放LP条件数，也不是旧未记录矩阵的测量；不能直接推广到另外两个LLT失败模型。

失败时原out中已有17个本P合格非零支持的严格系数点，独立读者逐原完整P重核可行，说明批级异常丢失的是已有部分进展，原物理集合并非因此不可行。没有把这些系数点替换为UAV状态。

## 支持与点的补充只读核对

实际前已冻结补充快照/指标范围`before_actual_state_addendum.md`。只读快照的canonical λ=w·rho（原binary64乘积，无clip）及完整原A/b，按原Interval计算残差U。全部λ为正，但U=[18.620580491409772,18.62058049140981]；17现成点的最佳目标下界为[1.9210150106807355,1.9210150106807364]，gap≈16.69956548，原1e−9运行时门FAIL。原固定评价L同q也给同量级大gap；它仅用于评价，未进入producer。

raw x通过原fullnumeric≤1e−9门，但精确最大出界≈3.4191e−17且Interval严格点不合格。原near谓词在该快照也不满足。故不能把该失败解释成“只改点认证便可成功”：下界已有现成严格点，当前上界/dual状态也已明显变坏。只有同时处理数值分解与支持/非空证据安排的新方法才有依据继续；原失败不回填。

下一候选[平方根联合支持理论](../reference/CONTACT_SQUARE_ROOT_JOINT_SUPPORT.md)/[BUILD](../guides/CONTACT_SQUARE_ROOT_JOINT_SUPPORT_BUILD.md)已经在实现前冻结，**尚未实现/验收**。推导用完整加权约束的薄Householder分解和投影rhs，避免形成H及Gᵀt，并用同版本可行点池/已证明凸组合下界，保留原fullnumeric、非负残差U、1e−9内部gap、独立固定L及所有物理/成本门；不是复活旧QR支持基/选行路线。

## 验证与证据索引

开发及复制源隔离均15项合成检查通过，新增6真实只读回归后开发/空隔离读者共21项通过。覆盖生成器逆变换、错源/重复anchor、精确SPD与舍入奇异、LLT抵消、H形成/状态误差界、非有限/错矩阵/错点/舍入环境/失败不可推广及单case驱动的scope/EOF/时钟/查询拒绝。原模块13 GTest/32 Python及驱动异常保持通过；无原真实LP重跑或全仓colcon新声明。

20792B夹具包含本次原input/stdout/stderr字节及SHA，6项回归重核Gram符号、实际pivot、17原P点和篡改拒绝；不调用kernel。复制读者对同原raw重读，报告逐字节相同。原模块未改变，523实际冻结文件前后SHA相同。

RUN为`build/contact_batch_interior_diagnostic_20261024`，原件不覆盖/删除，不提交build/大数据，不另称新归档或archive恢复。系统Eigen/nlohmann/Python/工具链/运行库按合同外置。

| 文件 | SHA256/范围 |
|---|---|
| `before_implementation.json` / 合同 | 初始合同SHA17f8b921fc45ea5391577b565859144bbf0f1f50bc70928abdff890fc3c08d63 |
| `before_actual_state_addendum.md` | 实际前声明已有严格点快照和支持补充诊断，未增加失败前数值操作 |
| `input_case0.jsonl` | 23033B，SHA9e0c03088a84e3b0da9d536a716f5e6d27514249581c913829e5c41970490857 |
| `actual_case0/before_execution.json` | 523文件冻结，SHA2bad7fff1f19fa78355b2b046c3a0c4ee989e48fb03cf29070151920034a407f |
| `actual_case0/attempt.json` | 唯一实际调用，SHA9548161186c7998077ceea58a91a71695d89db34a6e64eb2d175f3f8b24a83fc |
| `actual_case0/receipt.json` | SHA f317ff8f2351127ad7a6506ebe8e1b65ec439b0808e4e8e53ce996dc64065438 |
| `actual_case0/stdout.jsonl` | 23697B，SHA5fd7ff5db8648e8cc0fd7db7ccb836e95f9cce0afa2af4a126fc4bd8ad9b1c03 |
| `actual_case0/stderr.jsonl` | 72885B，SHA225445d5b389f90eaadc54826ddc1cd696b8f205ad86d756c193154bf68e1501 |
| `actual_case0/independent_report.json` / `isolated_report.json` | 同SHAa4eaad8763de72fe3b41db8db1fa1282f75d3e461e9fea1b798bf3cd8b2f3c3b |
| `analyze_support.executed_v1.py` / `analyze_support.py` | 前者为实际只读补充脚本，后者只移除一处恒false死表达式，原件保留，无新求解 |
| `support_at_failure_report.json` | SHAc71bf6942ab0b166d69767fa7a2e5e2351cd45743da4e1840159d73f0df254a9 |
| 模块`fixtures/case0_llt_failure.json.xz` | 20792B，SHA849847cacdbab718d94c1d67d6e810a871ee7348642f0dc6231a5e327f57a3c9 |
| `final_*` / `isolated_final_*` / `post_fixture_tests.log` / `isolated_fixture_tests.log` | 当前15/21项及等效隔离；早期14项/首build保留 |
| `original_ctest.log` / `original_python.log` | 旧13 GTest/32 Python及解析toy回归，无原实际数据进入kernel |
| `completion.json` | 最终新模块/文档/收据、523原件和旧模块身份闭合 |

下一设计另在`build/contact_square_root_joint_support_20261024/before_implementation*.json`冻结；初始BUILD快照和补齐完整命令/薄Q尺寸后的最终冻结均保留，尚无实现或新实际LP。

复现只读原件：`verify.py --input <原input_case0> --stdout <原stdout> --stderr <原stderr> --output <新文件>`应exit0且mechanism_proved=true；它不构成source/着陆成功。不要再次调用实际probe；可按合同编译合成测试。完整源50ms、长失效重捕获、实际可达采用及原plant命令接触/反弹/连续驻留恢复、未见controller/失配/五场景公平均未通过。原160ms理想窗、假定50ms后110ms、旧source193288.105586ms后0保持。H0/source/adoptable/fullgoal=false，唯一当前入口NEXT，全部旧STOP及离线禁令保持。
