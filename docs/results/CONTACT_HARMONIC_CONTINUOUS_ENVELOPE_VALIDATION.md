# 条件谐波集合连续包络验证

2026-10-18，RUN `build/contact_harmonic_continuous_envelope_20261018`。理论/构建在实现前冻结。父收缩reader的同一实际进程自然结束后，用完整20/60报告SHA凭证开门，冻结43份源码，再对原20前缀运行；无新LP、未改噪声/旧球/原输入，H0。

原20例全部完整，driver exit0，内部批次6.368954s/外层6.593254s；135成员、10,245,564B预测档案已逐成员写出/fsync/重读核SHA。恢复源码的独立读者以Hermite线性方程和Bernstein配点反算，完整核验4,000个cell有理区间、4,020个名义节点、8,020个节点/内部GT重放点，exit0、24.168156s。名义标量70位最大误差8.765316010981198e-16。连续结论来自解析导数上界与有理多项式，GT采样只作回归；不称运行库的全域浮点形式化证明。

7数学与5独立/异常检查通过，包括内部极值/短外插、三个函数层次的余项、无孔cell、完整字段、损坏证据及缺失/不完整父报告拒绝。相关系数数学4、原forecast字段4通过。早期构造名义字段的临时零宽数组曾被导出：先复现FAIL，再删除导出字段，回归7项通过；实际支持只在cell中，原FAIL保留。未新全仓构建，不借历史791项作本模块验收。

另从恢复源码、同原输入在新空目录实际重新生成全部20个预测payload，20份xz均与原输出逐字节同一，exit0、19.973399s，不读GT。环境为Python3.10.12、NumPy1.21.5、SciPy1.8.0、mpmath1.3.0，OMP/OPENBLAS各1；完整版本/源/输入及重放账本保存在RUN，不将空输出目录重放称新全仓构建。

仅包络构造mean/P95/P99/max=.532236/.900487/.916989/.921115s，20/20超过50ms。输入mean.442024s、序列化mean.111768s、到结果写前mean1.086438s均有20份原始样本。上述不含父识别/收缩、像素/估计上游、窗口/NMPC、命令采用及plant，不能称完整deadline通过。

原20前缀的理想零执行误差gap预算共有734个合格5ms cell；按原30s任务预算过滤，combined/constant/rollpitch分别209/163/58，static/heave均0。静态30s末前缀仅7cell（τ=.035.. .070s），升沉末前缀97cell，均超出原任务预算，不能用于任务成功；其余未检查前缀不被排除。该诊断不读取GT、不证明真实观测物理不可能，也不证明实际可达窗口、冲击或驻留。

完整输入/输出、原锚点球、源码与协议、命令/环境/log/退出码、原始计时、连续段诊断和恢复链见[索引](CONTACT_HARMONIC_CONTINUOUS_ENVELOPE_EVIDENCE_INDEX.json)。构建见[冻结说明](../guides/CONTACT_HARMONIC_CONTINUOUS_ENVELOPE_BUILD.md)，恢复读者入口见[重放说明](../guides/CONTACT_HARMONIC_CONTINUOUS_ENVELOPE_REPLAY.md)。完整离线Goal ACTIVE；尚无一般6DoF/源/执行/实际窗口资格，未生成新cal/test或启动controller/plant，无stage/commit/push。
