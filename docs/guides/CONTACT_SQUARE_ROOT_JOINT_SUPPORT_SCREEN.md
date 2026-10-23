# 平方根联合支持固定原193筛选合同

2026-10-24，在新screen driver/读者实现及真实六模型调用之前冻结。合成/隔离已过：24 GTest、11 Python、8进程异常检查、8解析批22支持/6见证/4解析Newton；原case0/lane10/iteration27仅一次affine线性步，不执行LP迭代，原精确w/s消元/三KKT尺度误差为1.371605449584446e−20/1.794965795147522e−31/1.1931968005885326e−19/2.4354031532390476e−34，均≤原1e−12；同raw复制源读者一致。该线性步不证明完整LP可收敛或低耗时。

新增`square_root_screen_probe`，复用旧screen协议、模型顺序0/1/78/96/107/268和全部20q、每case原50ms fail-closed。仅增加原numeric_gate及LowerWitness(point或raw/center/tau)结果。原数值profile/完整P/box/q/噪声/频率/物理先验/时钟不改，不读评价点池或GT。全部pending/已完成/raw保留，失败不重启，不跨case共用模型或预解。

实际输入`build/contact_primal_stream_20261023/inputs/screen.jsonl` SHA52e3d8225fc5b93289d212ce1cb2d5828128d95dfc75eedc5e34a1f49231bcec；独立固定L `build/contact_primal_stream_20261023/independent_lower_once/lower_witnesses.json` SHA408e55fc1ce6a8f4cea102c026efd6d343dcc3fb935fd24c6a8b0faecaa74456。字面/矩阵/全部方向/reference/current/origin/revision/EOF同一，固定120精确L先逐完整P+box核可行。所有producer下界另核精确凸组合，原raw numeric≤1e−9、λ原始非负及完整原约束残差U、原运行时gap≤1e−9同尺度与独立固定L gap≤1e−7同尺度全部保持。零方向不证明非空。不补独立评价LP。

`run_screen.py`先冻全部源码/读者/fixture/三份理论构建与本合同、实际编译依赖头和ELF/ldd、原input/L及已通过原语证据。目录独占，仅一次真实六case输入。完整parent_outer从input/output open及spawn，到子进程parse/验证/模型准备/全部查询/原证书/下界/结果构造/必要编码、实际flush、close/fsync/childwait全部结束，≤25ms。冻结hash/资格读者/收据编码在外单报，不以math_s或求解核替代父outer；任何实际初始化/失败/超时均保留，不挑帧。

合成screen driver/异常与复制源隔离构建、现有全部单元/独立读者过后冻结并调用一次原120。只有120证书/fullnumeric/两种紧致性、6批、全部case时限和25ms父outer全部通过才允许下一完整battery合同。任一失败该候选STOP：不改分解/profile/60步/.995/σ/rho/τ/池/精度/门重试，不接source、不跑新完整电池/窗/caltest。算法失败不证明物理不可行；不是正式未见或源50ms/可达接触验收。
