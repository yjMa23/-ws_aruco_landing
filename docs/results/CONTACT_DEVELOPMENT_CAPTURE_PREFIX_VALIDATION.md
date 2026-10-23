# 后验乘积源：静态开发候选前缀核验

2026-10-19。这是实际完成的几何模块证据，完整离线Goal仍ACTIVE。原3005中第193帧出现的理想区间已单独核验；它不代表可达窗口或已采用命令/plant接触。

冻结原始development观测的前194帧，时钟截止1009.65 s，未改变原先验、噪声、30s任务预算、5mm、Tc=.1s、50ms或39/42约束。独立诊断仅增加第193帧证明输出和相应EOF前缀断言，普通3005入口和原ELF保留。理论/变换合同见CONTACT_DEVELOPMENT_CAPTURE_PREFIX_PROBE。

实际执行、退出码均为0：

- `build/contact_product_capture_probe_20261019/probe194_actual.*`：194帧、94 ready、6轴初始化、两个证明快照100/193，无重捕获。raw 36,228,732 B，SHA256 `95e4c179d2ab35570f6a4094739c467d8b2cea2b4e0ca4f3bc00600f60d01bba`。
- `math194_actual.*` / `independent_report.json`：137.476s，803,018个实际消费行，80,588个支持证书，2,231个消费后端证书；17,672个RHS版本、17,153个cap更新、519个仅乘积更新、272个4面初始化；两个快照的7,200个连续导数区间。全部以独立Fraction/区间公式复验，GT未读。
- `original_identity_actual.*` / `original_prefix_and_capture_interval_identity.json`：第192帧结束前36,338条非计算时间字面记录一致，第193帧所有共同物理/预测/几何字段一致；H_s与物理时钟没有屏蔽。
- `GT194_after_math_actual.*` / `development_evaluation/report.json`：仅数学通过后，282个ready锚点、802个快照端点/内部点，位置/速度/姿态/角速度连续界、球、理想四足gap及false-safe违反均为0。不是新cal/test或未见controller。

第193帧的原时钟为1009.65，理想区间相对时刻为[.015,.12] s。精确端点差为7566047373982433/72057594037927936 s，保存的向外认证下界为.10499999999999998 s，超过原Tc=.1。该证明保持原5mm，采用的是理想对齐机体足点几何；没有计算从5m初态的可达性、控制计算/采用后的剩余窗口、实际跟踪误差或首次接触/反弹/连续驻留。

完整后验乘积源另在`build/contact_product_support_20261019`执行了3005帧、2199 ready，9组/83 C++及16独立读者单元通过。原RHS-only路径3005/302,318条非时间字面相同；新源隔离83用例与3005/386,263条冷重放相同，完整cold 619,975,920 B已真实写出/fsync/重读校SHA。原3005全数学现已0/2964.757s、后置GT0/50.249s，完整结论见CONTACT_POSTERIOR_PRODUCT_SUPPORT_VALIDATION。新源完整native ready非初始化均值142.717ms、P95 370.006ms、P99 577.375ms、max1159.222ms，1523/2184次超过50ms；初始化15次均值953.358ms、max2646.961ms。该范围不含像素/对齐/owner/NMPC/采用/plant；因此完整源门FAIL/H0，不能只用105ms前缀注册源。

完整3005数学/GT与交付已另行闭合；本前缀证据不替代实测延迟后的可用性。当前source第193帧470.231ms使该候选过期，后续按当前状态Taylor合同验证改进，保留旧source/全部FAIL。联合族资格、可达一般窗口、长失效恢复与交接、实际连续控制/接触驻留、新cal/test与未见controller、五场景公平实验和全上游时限均仍待完成。本轮未stage/commit/push。
