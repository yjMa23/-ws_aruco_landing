# Center原目标下的显式冷启动gap预留

2026-10-12，编码前理论/I/O/构建验收。接续已封存 `CONTACT_VARIANT_RESERVATION_VALIDATION.md`；仅development known-synthetic ROS-free offset0 Center候选。默认关闭，不改冻结baseline、原center xyz成本/生成库/物理模型/门/全部20端点/最多4次refine及原FAIL。它是求解构造策略，不是安全界或概率资格。

## 问题与验收

原CP center xyz目标是COM追踪deck原点，原接触点目标则为脚相对甲板零位置；Center的z目标与几何脚接触高度不一致，真实optimizer容易挤到gap边缘。原五CP N20有4次完整coverage path负、1次strict raw gap负；逐次零lower→真实候选→完整rollout→4次预留累计已有完整候选50ms超时。原100CP请求44物理Bound但仅34同时≤50ms，14次>50ms原样保留。

最小尝试：仅在显式flag下用输入已声明的误差球/运动caps预先给gap名义约束正lower，减少边缘第一次失败和多次真实收紧；不修改安全门来接纳失败。验收仍为原五N20同字节输入实际raw0/KKT≤1e-7、strict raw gap≥0、原完整39/42 robust coverage、同输入独立重放及完整binder≤50ms。全原100CP/300variants记录和回归也要保留，正seed不保证任何输入可行或实时，不重分类旧FAIL。

## I/O和假设

新增 `ContactTerminalCandidateInput::use_cold_gap_reservation=false`。仅Center、offset0且原显式reservation启用时允许；依旧由原guard核对不可变source/时间/身份/required channels/known-synthetic资格。无GT、未来actual、外部primal或诊断末态输入。

纯helper输入同request、已声明的初始 `ContactUncertaintyInput`、原预测packet及控制误差球；输出optional原39/42非负lower，无solver/history/控制/plant副作用。无效或非有限输入返回nullopt。seed只改每脚的path/terminal gap索引0/5/10/15，和terminal gap上界20..23；其余lower保持零。所有原代价和36/37/38 variant映射保持。

首次求解先清solver history，直接以seed调用真实cold lower-bound OCP。原 `use_fixed_step_nominal` 仍决定是否显式SQP全步；`solve_with_lower_bounds`增加默认false的同名nominal参数用于这一明确入口，原3参数调用行为逐值保持。首次candidate也必须经过原raw/KKT/dynamics/strict gap及实际lower再验证；后续最多4次真实预留沿原公式，从seed继续，不将lower重置零，不复用任何失败primal。

## 非certifying输入构造

令τ为原N×50ms；h为原最大refined step，m=ceil(τ/h)，εnum为原rollout数值allowance。初始UAV球为(ep,ev,eθ)，held-control球为(εT,εω)，mass为M。采用原推力上界30N只构造保守的名义seed：

`θ*=min(π,eθ+εω τ+m εnum)`；
`a*=[εT+(30+εT)min(2,θ*)]/M`；
`ep*=ep+ev τ+.5 a*τ²+m εnum(1+τ)`。

对每脚arm，输入forecast每个原时间点的deck球(epD,eθD)和mean pD，以及UAV声明speed vU，取
`ρ*=max_points ||pG0−pD||+||arm||+vU τ`；
`D=max_points [ep*+epD+2sin(θ*/2)||arm||+2sin(min(π,eθD)/2)ρ*]`。

用原UAV/deck运动caps构造全路径曲率样式的seed项（它只影响搜索，不输出coverage证书）：
`s=vU+vD+ωU||arm||`；
`M2=(αD+ωD²)(ρ*+s h/2)+2ωD s+aU+aD+(αU+ωU²)||arm||`；
`Lpath_gap=(D+M2 h²/8)/.2+原eta`；
`Lterminal_gap=D/.2+原eta`；
`Lterminal_upper_gap=D/.01+原eta`。

只使用原declared输入，不从成功轨迹调参，不改变error balls或门。这里的ordinary double计算和运动半径选择仅是非certifying冷启动启发式，不宣称覆盖未来真实状态或改写安全边界；任何失配都必须由重新实际求解和原完整outer coverage拒绝。seed过严导致失败也原样保存，不缩球/减门来救援。原0..1e12 lower输入合同保持。

## 构建与独立验收

复用C++17/Eigen/GTest、原canonical acados/backend SHA与工具链；新raw/build/RUN，不覆写mapped证据。先对原5CP N20冻结请求实际复现默认false的失败，再实现flag并在新空Release实际测试。同100CP原输入逐字节保存，完整全部20候选不删。独立Python复算seed输入公式、生成39/42和每次实际lower、完整real forecast coverage/动态/strict gap/身份；不调用tested solver/binary。原Full、A-PRED/ATT默认false回归与失败清history保持。

新增专用测试复用variant fixture的500原SHA校验；候选评价、backend/API、whole command wall time完整记录。主common完整周期和独立执行需根任务另行接入/验收；仅binder≤50ms不能证明全链路实时。所有原非成功、旧14候选超时及5完整CP周期FAIL永久保留。real_H=0、joint EMPTY及SITL/online/contact/formal/hardware禁令保持，GOAL仍ACTIVE。
