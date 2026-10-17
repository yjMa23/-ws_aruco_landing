# 保持零附加预留分支的正 gap floor 作用域

2026-10-15，编码前理论/I/O/验收合同。完整目标与所有禁令不变。原39/42、严格raw gap、KKT/动力学、误差/物理参数、50ms、搜索顺序/预算、refinement advance及其外推公式均保持。

## 实际原输入与问题

最终源码0470862a7acb53a871fa5fc30738e7164a1301513c35f31a7bdbfb9b35e1bd8f的正常FULL矩阵产生HEAVE(scene2) tick272..275、N20..13共8个新raw4，最后两次合计完整周期80.250574ms。该真实矩阵及全部失败输入/actual previous/有序history/日志已封存，不能以fresh输入或再次机会搜索替代。

当前cold_gap_seed明确有“mean法向平移大于误差尺度且没有可分辨旋转时，保持原零附加预留”的分支。新全局floor却将这些请求的未来path/terminal gap低侧从0改为1e-7。advance的既有非认证外推为：

```
r = max(old, max(0, nominal - covered + 1e-7))
next = extrapolate && old > 0 ? r + max(r-old, 0) : r
```

因此额外floor把首次refinement变为外推，原本一次必要预留被近乎加倍。原8请求第二attempt中，前7请求要求held terminal gap至少10.57–15.50mm，但原上侧仍为10mm，出现内部搜索区间空集；第8请求仍数值失败，不据raw4宣称原物理问题不可行。所有不可行声明必须区别搜索lower与原39/42物理可行集。

## 最小共享修正

输入仍为当前经原域校验的cold seed和实际相邻donor。由于cold_gap_seed在启用某脚时必设其path[0][5*foot]为正数（包含既有1e-7），为0正好表示该脚原分支禁用附加cold预留。只对原cold seed该脚已启用者追加未来/末端正floor：

```
if cold_seed.path[0][5*foot] > 0:
    current_seed.path[k>=1][5*foot] = max(current_seed.path[k][5*foot], 1e-7)
    current_seed.terminal[5*foot] = max(current_seed.terminal[5*foot], 1e-7)
```

冷seed公式、相邻函数差/入口mask、prior lower、advance/外推、QP选项与全部外门不改。cold seed为0的特殊分支保持其原始搜索入口；这不是放宽物理gap门。每脚单独判断，不按场景名/已知GT phase硬编码，不新增生产参数或公开history入口。

## 原历史与验收

先保存正常三成本原版本数据与新FAIL；再用同一harness在原core上实际复现失败。每个目标使用其原request/x0/actual previous和实际有序请求前缀，核原诊断逐项同。专用测试宏可以在目标之前保留旧全局floor策略、目标调用启用新作用域；普通实际矩阵不得带该宏。原全部失败前缀中无成功witness时须从原事件及实际before输出证明私有donor确实为空，不凭聊天假定fresh cold等价。多组恢复各自原前缀，不能因早期修复产生新donor而假称原history。

after每个原失败目标必须raw0/Bound、严格gap、原KKT/动力学/完整coverage及完整API<=50ms，未增加后端重试/机会搜索。独立重算cold分支、floor作用域及第一attempt lower，证明没有从数字floor触发首次外推制造空terminal区间；完整新候选/原39/42及连续coverage独立重放。保留所有原失败iterates和读者FAIL，不改稠密4N比较预算以抹掉发散失败。

回归原四目标/IMPACT实际donor、121、普通完整三成本144、capture/period/search/恢复与包，最后同步事实源/计划。当前scene标签另作勘误：源码枚举scene2=HEAVE、scene3=ROLLPITCH；原scene3 N2请求在旧文档误称HEAVE，输入文件/SHA/实际场景不变，旧封存文本不重写。known-synthetic开发资格不等于未见controller、上游完整耗时或真实安全概率，接触前终端不称着陆成功，GOAL ACTIVE。
