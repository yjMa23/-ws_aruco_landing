# 冻结确认请求与诊断复制边界

2026-10-15，编码前合同。完整离线 GOAL ACTIVE；本工作不改变原接触、运行或数据资格。

## I/O、假设与验收

输入必须来自交接索引中 SHA 一致的原请求、同 source、actual previous control，以及同实例按原序列实际求解的 donor 历史。重点是 IMPACT A-PRED COMBINED tick271→272，不能只测首请求或用 fresh cold 代替确认历史。TRACKING 的原 5 raw4、21 raw0 原门拒绝也按原历史重放；失败末态仅作独立诊断，不能作为初值或候选。

输出仍为原评价、完整 attempts、sanitized diagnostics 与私有 witness。失败不暴露 candidate；成功仅在原 KKT、动力学、strict gap、39/42、连续 coverage 全部通过时产生 witness。保护所有旧输入、FAIL、物理参数、误差球、50ms、history 许可和冻结 baseline。

原 Candidate 在 nominal 及每次 refinement 后均深复制完整诊断，其中包括各 SQP 曲率矩阵。中间副本在下一次覆盖前没有消费者。拟仅将复制推迟到本次评价的最终退出位置；不改变真实求解次数、初值、下界、求解器或数学门。异常退出也须保留最近一次完整求解的诊断，不能因减少复制丢失失败证据。

验收顺序：

1. 从只读封存恢复原请求、事件、source 与失败结果，记录成员 SHA；按 method/scene/request_sequence 重放，逐字节比较导出请求。
2. before 保留未改源码，实际重放 tick271→272 和全部 TRACKING 失败历史；保存完整诊断与退出码。
3. 实现后同输入重放，独立检查 before/after 除耗时外所有诊断、primal、下界、初始化和 coverage 一致；不以 raw0 代替原门。
4. 回归诊断清除、失败清 history、异常、window/owner 和相关独立数学读者；共同 controller 周期另测，不以候选耗时代替完整周期。

本次优化若不足以通过完整 50ms，明确保留 deadline 未修复。N1 raw4、NoAtt 外门和其余原门拒绝不能因此改成 PASS；后续数学修改必须另立理论与验收。

## 切空间已知零列的等价计算（实现前补充）

仅诊断复制调整的实测 tick272 仍为 57.177955ms，原 before 为 58.942386ms，二者都是候选边界 FAIL，尚未测新共同周期。下一步只消除曲率矩阵乘法中的结构零，不改算法：初始切空间 Z0=0；递推 Z(k+1)=A(k)Z(k)+B(k)E(k)，其中 E(k) 仅选第 k 个四维控制块。因此 Z(k) 的第 4k 列之后恒为零。阶段切空间 T(k)=[E(k);Z(k)] 的非零列仅有前 4(k+1) 列；terminal 为全部 4N 列。

可只计算此前缀的 TᵀHT 并累加到完整 reduced matrix 的左上块。其余元素保持初始精确零，仍对完整 4N×4N 矩阵按原顺序对称化、求谱和计算原 rho=64·epsilon·4N·max(1,inf_norm)。不以局部维度降低 rho，不删任何曲率检查、PROJECT、callback 或证据。stage/terminal Hessian、A/B、reduced before/after 和原始求解轨迹继续全量保存。必须独立按完整 T 重算矩阵、特征值和分支，并检查实际原请求与 donor；允许的数值比较门沿原资格，不能临时放宽。未通过时保留 FAIL。

仅去未来零列的首次实际 tick272 仍为 52.155507ms，继续保留 FAIL。进一步直接按 H 的 [u,x] 分块计算同一贡献：已有控制块为 ZᵀHxxZ，当前与已有控制的交叉块为 HuxZ 和 ZᵀHxu，当前对角块为 Huu；terminal 仍为 ZᵀHxxZ。只递推 Z 的已有列，当前新列直接写 B，未来列继续精确零。这样同时消除 T 中控制单位阵和结构零的乘法；完整维度/rho/数学门/诊断仍不变。分块重排产生的浮点误差必须按既有独立矩阵/谱门验收，不能只比较最终 raw。

## 构建与证据

## 相邻实际witness的非认证预留初值（实现前补充）

分块矩阵版本 tick272 实际55.474892ms，仍FAIL且更复杂，最终采用更小的前缀版本。仅算术优化不足，下一修改直接减少重复收紧：显式held-prediction cold-gap域内，仅当上一次本实例真正Bound的witness与当前request满足同epoch/generation/purpose/physics/provenance/contract、相邻request sequence/source sequence、相邻50ms时间、同绝对T、N恰减1且offset0时，允许将该witness最后一次实际提交的非负lower移位并逐项max到当前重新计算的cold seed。terminal lower保持原索引。来源仅为已通过完整原门的本实例witness；不使用外部成功轨迹、失败iterate、GT或未验证result。

这只是更保守的非认证初始化，不继承可行证书，也不改变原warm_eligible。特别是原actual previous与donor控制不匹配时，primal仍必须RESET_COLD。当前请求的lower从首次提交起仍非减；失败依原合同清history/witness。无相邻已验证witness、reset、失败、T/variant/参数/序列不匹配时沿原cold seed。Center/NoAtt/默认flag关闭不改。验收必须冻结原tick271→272实际历史、原previous和request字节，独立重建移位/max公式，核对所有实际求解/coverage及完整共同周期；新拒绝保留FAIL，不能用再次搜索替代原请求。

沿用原 C++17/GCC11/Eigen/GTest、acados v0.4.0 与三组冻结生成库，无新依赖。新增 test-only 入口复用既有 variant fixture 和独立 coverage 数学读者。构建参数从交接 RUN 的已记录配置读取，使用新空 Release 目录，输出存在即拒绝覆盖。

新 RUN build/contact_frozen_confirmation_20261015 保存审核、命令、配置、环境、退出码、日志及源码 SHA；实际目录为 /var/tmp/contact_frozen_confirmation_run_20261015，临时构建/恢复目录为该 RUN 明确记录的内存盘路径。原档案只读，不在 Git 中。工作区所在 /home 分区已无可用空间，根分区为另一文件系统；本轮写失败、部分副本和迁移核验分别保留。磁盘不足时仅可对本轮副本核 SHA 后迁移或封存，不清理他人的构建/FAIL。必须封存并实际恢复核验后才能回收自己的重复输出。此处没有宣称独立 controller cohort、完整上游计时、真实概率或接触后闭环已验收。
