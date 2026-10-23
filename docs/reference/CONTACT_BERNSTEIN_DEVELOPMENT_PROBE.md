# 原193前缀的联合Bernstein预测诊断

2026-10-19，编码前特化合同，尚未实施。沿用CONTACT_BERNSTEIN_JOINT_SUPPORT的物理推导、K=6、三段[0,.25]/[.25,1]/[1,2]和原200cell；纯核已完成251成员实际恢复。此诊断不接source入口，不以慢速离线构造成本或纯核耗时宣称50ms/可采用窗口。

## 输入、因果性和原证据

唯一模型输入是build/contact_current_state_capture_prefix_20261019的原194完整JSONL（压缩SHA 7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971）。其792880物理行/73988支持/7200整cell及后置GT已通过；这里只继承原物理行身份，不继承新多项式证书或GT结论。保留原输入/所有旧失败、旧current_state_taylor参考与5mm/Tc/.05/.25/1s/30s合同。

顺序读取全部记录，以episode/axis/generation/leaf为key累计row_pool。首次A/b建立；刷新只更新实际b及rhs_revision，A必须不变，缺少行/版本/重复身份/不完整frame均拒绝。只在current_query_proof的frame_id193保存每叶6个既有稀疏行证书。选中行的b必须已经由该事件或此前同版本事件发表；不把旧revision的b伪称当前值。保留全部活叶和原spec/current_time/interval/cap。frame193出现后才获得六轴同一二次mean_pva，原前缀无后续frame，不能读GT/未来或cal/test。

M用所选存储S的数值逆转置产生；m≠n、秩/有限性失败时显式用零矩阵/unitbox候选并记录原因，不能删叶。M不承担任何数学可行性/安全证明。原controller输入、实际body/命令/观测完全不修改。

## 构造顺序和数据落点

用已有mpmath80位区间在精确binary64 spec/time上构造m=0..8方向；h=t−current_time，首模型reference和最近观测reference分开。sin/cos导数用四周期符号，sF项用Leibniz；所有jet转为binary64时向外，不能只取mp中点。pad_m、Taylor余项用Fraction精确实数界再向外转float，必须不小于理论cap/radius/全局3与leaf ωmax公式。仿射高阶严格零。

先生成逐叶/阶/段的幂系数请求，交由已验收native bernstein_controls变换；所有实际输入和输出保留。再由这些实际控制点生成正负目标的support请求，行/版本/M/q/additive全部保留，native核返回真实乘子和支持。逐axis/阶/符号/段/控制点对全部叶取max，保留取得max的叶身份，不能在时间/轴之间挑选不同参考。

最后按原200 τ-cell及真实age映射h，与三分析段求交；对实际聚合标量控制点调用已验收native bernstein_range，跨段取并。所有cell必须覆盖，不把空交的其它段当删叶。对已知分析域的数学取交不是实际/估计状态投影。六轴p/v/a、原名义参考和rate一同交给原几何公式，保持2e-10数值pad、四球/脚点/5mm和inside_original_task判断。

每阶段JSONL/xz输入/输出、输入和实现SHA、实际ELF、命令/exit/stdout/stderr及构造总成本留在新RUN。使用已封存的核ELF，mpmath/numpy只构造区间/数值M，不改变后端策略。新临时文件放有空间的磁盘，所有原始数据保持可恢复。

## 独立核验、评价及停止

独立读者不调用构造器：从原raw另重建行/版本；高阶方向用形式幂级数乘法求导，而非重复Leibniz实现。用精确符号多项式的D_s/D_ω两次递推核频率二阶余项系数，再用Fraction核pad/Taylor绝对界。逐个核原生幂变换/实际λ/残差/所有聚合max与cell子区间，继承纯核Fraction oracle。全时域依靠Bernstein正基及Taylor定理，不凭采样。完成数学后才读原development GT，核全部节点/内部点的p/v/a、四球/脚点和false-safe。

在同一二次参考下比较新/旧全部200cell、最长原5mm理想段和最差误差通道，并单列原完整source实测frame193耗时后的剩余长度；另报离线构造成本，不将该条件诊断叫新source实际采用。未实质延长原110ms则保存反例/全部输出并停止该参数原型，不搜索阶数/段界/噪声/容差。若延长，另写完整source/证明记录/实际时限接线合同再实现，并验证真实可达/采用窗口；不得在此新冻cal/test或controller，也不称完整着陆。

实现前补充：固定同时保存原Taylor、原始联合支持以及两者逐通道误差区间的交集，不能只保留较好结果。两种包络对应同一真实函数减同一参考，若各自覆盖真实误差，则交集也覆盖；这是已证明集合的数学交，不是缩放旧球或投影实际状态。若交为空，报证书矛盾并停止，不以容差修补。只有完整交集证书及原始新支持都留存、且原5mm理想段严格延长时才称必要条件改善；源延迟后的Tc另独立核验。该规则在任何新开发输出生成前冻结，后续不按结果改选。
