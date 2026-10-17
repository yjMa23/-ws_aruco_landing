# 按实际未满足通道构造非减预留

2026-10-15，编码前理论、I/O与构建合同。仅推进完整离线GOAL；所有既有FAIL、39/42、strict gap、KKT/动力学/50ms、物理参数、误差球及运行禁令保持。

## 原因与最小修改

四个TRACKING Center N1的nominal raw0候选已通过solver物理门，但连续coverage推力增量通道不足。旧advance同时更新所有通道，即使gap coverage仍为正，也用左节点nominal减整hold最小coverage形成扣量，再对已有lower外推一次。实际gap[5]原coverage约0.018而非负；这种不必要的外推把初始节点下界抬高到不可改变的当前gap以上，下一QP raw4。这里仅有内层构造矛盾，不能称原物理不可行。

以通道旧下界L≥0、原OCP名义margin g、原实际coverage c表示，原式为：

```
B = max(L, max(0, g - c + epsilon))
L_next = B + (extrapolate && L>0 ? max(B-L,0) : 0)
epsilon = 1e-7（既有kPositiveReserve）
```

最小修正仅针对第0个OCP节点不受当前控制改变的纯状态行：四脚几何j=0…19、姿态j=36、四元数范数j=37…38。仅这些行在c>epsilon时令L_next=L；控制行20…35、所有后续节点和terminal均沿原式。近零未分辨通道也沿原式。epsilon是原非认证预留余量，不是新增或放宽物理门。有限性、非负/越界检查覆盖此分支；NaN/Inf不得因跳过更新被接受。NoAtt37/38保持原忽略映射，全部其他映射不变。

因此每请求每通道L_next≥L，不降低任何已提交lower。固定入口已经有足够coverage的纯状态行不再提前制造新矛盾；控制耦合后若该通道变差，后续真实rollout仍按原完整门检查并可继续收紧。此策略不是全域收敛/可行证明，仍最多4次refinement，失败无witness/命令/直接plant推进，不允许事后放宽Tc或原安全约束。

## I/O、假设与验收

输入仍为原request/actual previous/physics/同source、实际已验证nominal候选、合法完整rollout和当前非负lower。输出仍可选新lower，不增加接口、参数或依赖。只修改共享advance根因及直接调用者的独立公式参考，不改变冷seed、相邻donor/warm许可或外部控制入口。

验收必须：

1. 先以旧core实际复现“已足够coverage仍更新lower”的小用例，记录FAIL，再修改共享函数。数学用例明确是映射隔离测试，不是可执行witness。
2. 原121 TRACKING有序request和2 IMPACT确认请求逐字节不变，前缀/actual previous/donor按原顺序真实求解；要求四个原N1在原门下真实Bound，不能只测fresh cold或另一个T。
3. 独立重建新分段预留公式、原39/42/动力学/严格正gap、密集coverage、actual history和全部耗时；保留A-ATT及所有旧新FAIL。
4. 校验第0节点纯状态正coverage保持L，控制/后续/terminal仍逐值原式、失败通道按原式增加、边界c=epsilon/近零、非法输入、非减性、NoAtt映射；回归相关窗口/owner/rollout及原恢复公式。再扩大共同三目标任务，不能将模块PASS外推整144矩阵或着陆成功。

## 构建与证据

复用原C++17/GCC11、Eigen/GTest、acados v0.4.0 commit43354449192aa51557abda37d1bc17d907077354、原FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY生成库与Python/NumPy。无新依赖/重新codegen。输入来自CONTACT_FROZEN_CONFIRMATION_EVIDENCE_INDEX和原交接索引，经SHA核验；未见controller/cal/test资格不变，不是新独立测试或真实概率。

RUN build/contact_causal_reservation_20261015，实际/var/tmp/contact_causal_reservation_run_20261015，构建及大输出在该RUN记录的内存盘新空Release目录。配置复用前RUN的donor_tracking_only_configure.command.json，仅替换-B及输出目录；保留全部flags/原生成库/冻结输入。冻结源码后才编译，不在编译期间编辑。

命令、完整argv/env、退出码、日志和SHA由RUN/run.py记录。源码、对象/依赖/库、输入/结果/所有FAIL与独立重放须封存并实际恢复核SHA。存储不足时仅回收已完整恢复验证的自身副本，原档案和失败输入不动。仅纯C++/离线程序，不执行ROS节点、SITL、在线接管、动态真实接触、正式采集或实机；不stage/commit/push。完整离线仍未ACHIEVED。
