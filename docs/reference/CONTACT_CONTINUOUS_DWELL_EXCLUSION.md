# 以实际违反点排除连续驻留

2026-10-16，实现前合同。此模块增加实际执行轨迹的连续驻留否定证据，不建立连续正证书，不修改任何物理/控制/门限或原Tc。原原始FAIL、采样驻留与窗口外分类均保留；landing_success仍null，所有运行禁令保持。

## I/O与证明范围

输入为同一离线实际evaluator在已经接受的积分半步端点输出的时刻t及quiet布尔。quiet完整复用原条件：已经首触、sumFn≥.02N，四足|gap|≤.002m、|vn|≤.01m/s、vt≤.02m/s且在footprint内，姿态误差范数≤.10rad、角速度误差范数≤.20rad/s。非法/非有限指标只产生unknown，不可视为违反点。共享函数仅集中原三处相同判定，不改变任何门。

rk4/post_step原本已计算accepted half/end的完整评价；只记录被接受的两个半步端点，不记录被拒绝trial，不改变RHS、step选择、累积积分、actual状态、控制或cache。首触前实际步末为nonquiet；首触步只记录实际事件右侧接受半步。原宏步quiet与采样dwell保持，并单列内部时间/quiet CSV供独立重算。GT仅经原独立evaluator，无返回controller的数据流。

给定评价域[a,b]和域内已知违反时刻v1<...<vn，任何全部满足quiet的连续区间都不能包含任一vi。因此其长度不超过

`U=max(v1-a, v2-v1, ..., vn-v(n-1), b-vn)`。

无违反点时U=b-a。a/b为评价域边界，不假装为违反点。原始时间视为记录的IEEE binary64实数；每次减法再向+infinity取nextafter得到保守上界，不加大100ms门，也不把相等判为排除。仅当U<.10s时输出continuous_dwell_excluded=true；其余为证据不足，绝不能输出连续驻留成功。此结论关于已经独立核验的surrogate实际记录时刻/指标；不外推真实接触、ODE全域形式误差或真实安全概率。

流式实现仅需最近违反时刻、此前最大空档和最后输入时刻。observe输入时间非有限、早于起点、倒序/重复时使证据永久无效；upper_bound查询的end非有限或早于最后输入时刻时，该次返回空值且不修改已有记录。unknown不分割空档。开始/结束及完整采样顺序必须保留。积分器内部不产生I/O；三个实际输出调用者各自保存sidecar，累计同一规则。

## 反例与验收

宏步端点quiet并不证明步内quiet：100个1ms宏步的端点都quiet，但50.5ms内部违反点将可能连续长度上限压到50.5ms，即使旧端点计时已累加100ms。这是纯接受逻辑反例，不替换原冻结轨迹。覆盖不均匀时序、全quiet/unknown、不足域长、恰好100ms、早晚边界和非法时序；正条件只能保留unresolved。

先冻结原源码/原726病例与原27 fixture的完整manifest，再实现共享判定、内部点记录及上界。原完整静态/FULL controller由原5m重新运行，保留原history/previous与窗口FAIL；全部旧物理JSON行和ADOPT必须相同，summary只新增否定证据。原27 fixture×h/h2/h4实际重跑、原物理数学/控制/时间/窗口接受测试、两套空目录构建；独立Python对完整恢复原实际数据逐内部half-step重新积分，重算全部内部quiet、时刻和上界，并核全部原误差/力/能量/动量门。所有命令/退出/log/SHA、输入与FAIL封存并实际完整成员恢复。

本模块不宣称修复首次接触晚于Tc、使82ms达到100ms或交付连续正资格。用户已在实现期间明确选择保留旧捕获门、旧Tc及全部FAIL，新增独立物理接触阶段与事前冻结窗口；本模块的驻留否定算法不依赖这一选择，尚未实现新物理接触策略。完整观测、未见controller、非对齐/完整上游与公平physical contact比较仍为总目标必做项，GOAL ACTIVE。
