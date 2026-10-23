# 原生森林名义曲线及连续包络传递核验

2026-10-19，新增读取器/传递工具编码前。仅development/H0；不注册source，不改模型、噪声、旧球、5mm/Tc/50ms/39/42或任务预算。

前提：最终完整20森林数学pass_math=true、相同原20输入SHA、producer freeze匹配。读取原JSONL，按原ranking_valid和refined phase原单位slack选最小叶（首叶兜底）；名义频率/参考/offset须与该叶同一，2/4归一化LP系数乘原scale，再按原origin+.05的binary64时钟居中截距。独立80位公式检查非截距系数逐值同一、截距/首锚居中误差不超过原2e-10舍入预算；名义曲线不声称属于可行集合，误差始终以完整支持并集减曲线。

传递保持六轴lower/upper/curve、每个保留叶频率区间和已认证cap逐值同一；id只改字段名parent_leaf，记录来源SHA。job中的首帧机体/速度/时间保持原输入，只用于已规定coasting→world评价。连续构造直接调用已资格joint_continuous.predict；独立verify_continuous按Fraction Hermite/Bernstein、80位全cell几何及节点R/omega/alpha核验，不修改原算法或阈值。4000闭cell/4020节点全通过后才调用原development GT评价器，8020节点/内部点评价不是连续证明，也不是实际无人机可达窗口。

完整源实际耗时与新连续构造成本分列；Python参考构造的秒级耗时不算原生实时资格。即使理想对齐窗口存在，实际任务/owner/NMPC/plant/接触/新cal-test/未见controller仍未完成。先单测拒绝损坏的名义参数/双重身份，再原20传递/全独立核验；冷恢复再实际重放。
