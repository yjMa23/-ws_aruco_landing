# 完整约束上的分组锚点与共同双重校正

2026-10-24，4416d51之后，代码前合同；尚未实现或验收。目标是减少实际发现/分解次数，而非缩小误差集、只缩日志或重新调已STOP平方根候选。旧全部STOP/输入/失败保持，不调用或修改旧Batch。

## 模型、单位与分组

沿当前完整P={u:Au≤b, |u|∞≤1}，n=2/7、物理行≤2048，原binary64物理行/单位盒/噪声/频率/先验不变。u为归一化预测系数，不是UAV状态。G/h为原完整行追加单位盒后的数值行缩放，rho与原profile完全相同；最终canonical λ_r=rho_r w_r，每个方向都重新核原A/b及单位盒的残差U。

同一P/revision/坐标，只把公开context.kind=future、derivative=0且sign相同的方向组成一组；组内tau递增，选索引floor(J/2)的现有方向为唯一锚点。current和其他必要方向为单独一组，不跨单位/模型/版本混合。原screen每模型20q中future ±各7，current ±d0/d1/d2各1：固定8个锚点（n2的2个d2为零），总计42个非零锚点、72个转移、6零，不是114次独立非零求解。组选择只依公开输入，不读已见owner/固定L/GT，也不按结果搜索分组/锚点。

每非零锚点沿固定单目标Mehrotra起点、60步、0.995、sigma/rho、near阈值和完整平方根Newton数学发现原始x/s/w；仅复用已验证newton/witness原语源，不复用旧Batch/跨q旧基/逆或旧λ缓存。锚点所有耗时计入，没有免费初始化。原raw numeric≤1e−9、原始正w、同P严格点/精确凸组合可行下界、原运行时gap≤1e−9同尺度保持。所有锚点先完成并形成当前P可行点池。

## 一次当前因子给整组方向

对该锚点的正有限s/w，d=sqrt(w/s)，B=diag(d)G=Q R，使用完整加权G的Householder序列，不形成Gram，不选物理行，不生成逆/伪逆/跨版本缓存。对组内每个非锚q：

```
r = q - G^T w_anchor
R^T a = r
Delta_w = diag(d) Q_full [a;0]
w_q = w_anchor + Delta_w
```

精确算术中G^T Delta_w=R^T a=r，故G^T w_q=q。数值计算只产生候选：w_q及转换后的canonical λ必须有限且逐项非负；**任何负值直接失败，绝不截断/修正/另起求解**。浮点不满足精确等式的误差仍由原完整Interval B/C/U=B+||q−G_original^T λ||1补偿，不能从QR残差小就授资格。零权重是计算结果的精确零，不是截负。

返回同一个锚点raw x（原完整numeric门重新核），同P池/严格中心/必要精确混合点给该q的L。若该方向不共享足够近的可行面，U−L将失败：停止整个候选，不在失败q再求LP、扩大锚点数/换中点/调metric/profile/精度/分组或更换后端。raw共同点不替换真实UAV状态；GT/固定评价L均不进入算法。

## 版本、失败与证书

单调revision、完整坐标身份、steady绝对deadline沿用原合同。任一非法/陈旧/乱序/数值/期限失败令Batch失效，更高revision重新同步才恢复；缓存仅为重验的可行点猜测，不持久化乘子/因子。phase仍是原严格当前P点或无盒delta的向外S_I/D，UNKNOWN不当EMPTY。因果phase→旧P coeff4→cap/product/RHS→新P current6/future14依赖不变，不能将全部24q视为同P。

输出保留每个原q/版本/原raw/全部canonical λ/B/C/U/L/下界见证及失败原因、锚点ID、是否转移、锚点/转移次数；失败转移也保留原计算向量，不将未满足紧致性的上界当合格。每个实际方向仍须原fullnumeric及独立紧致性；并非通过改成仅检验owner来避开原120门。

## 固定量化门与停止条件

1. 先合成/异常/版本/期限/恢复、共同线性map原G^T方向残差、严格非负/负值拒绝、转移近最优/跨支持面拒绝、phase及原语旧安全回归；独立Fraction逐原P/box/λ/残差/可行点/运行时gap。复制源隔离构建全部通过后才新原数据调用。
2. 只允许一次原6模型/120。原screen SHA52e3d8225fc5b93289d212ce1cb2d5828128d95dfc75eedc5e34a1f49231bcec、固定L SHA408e55fc1ce6a8f4cea102c026efd6d343dcc3fb935fd24c6a8b0faecaa74456、参考/物理门不变。120全部非负残差/fullnumeric/原运行时gap、独立固定L gap≤1e−7同尺度，6批及每case50ms、实际42非零锚点/72转移无补求解，完整父outer≤25ms才通过。首个失败保存反例STOP，不重跑/搜索或接完整源。
3. 输出采用明确长度帧CBOR，完整字段和binary64值/类型保持，独立标准库解码与JSON语义/位型核验。父时钟从input/output open、spawn到实际parse/准备/全部锚点/转移/所有证书/构造/编码/flush/close/fsync/exit，全部失败/初始化保留。减少输出成本不替代数学成本；分别报告锚点/转移次数、math与父outer。CBOR不是完整源50ms资格。
4. 开发全过后另冻完整2182/1088/15340、cold/193≤450ms及公平比较；再同输入/参考/时间/物理门比较完整连续窗及真实延迟后Tc100ms。原110−50=60ms不足100ms，旧160ms理想窗与旧实际source288.105586ms后0不可回填。之后完整因果源init/update/长失效重捕获/全部必要支持/连续包络/编码与实际发布50ms，再独立新源资格。已见仅回归，不新增正式cal/test或调正式门限。
5. 最后仍须原约5m/30s/5mm/Tc100/39或42/NMPC门、真实发布交接/当前可达采用和命令plant接触/反弹/连续驻留恢复、未见controller/失配非对齐/五场景公平。超时/陈旧/无效不能有可采用命令，长期WAIT/拒绝COMMIT不是成功。只离线，不启动SITL/Gazebo/在线/实机/Land/Disarm，算法失败非物理不可行证明。
