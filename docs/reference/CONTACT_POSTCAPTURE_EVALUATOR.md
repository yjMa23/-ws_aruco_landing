# ROS-free 接触后合成代理评价器

2026-10-12，实现前冻结。仅独立离线 evaluator，不生成/采用新控制、不改变原NMPC、controller、terminal42、continuous plant、窗口、旧数据或失败。当前锁定T仍是原接触前任务边界；新模块输入不会使旧任务变成触地成功。原实际gap>0和normalized margin不是impact状态。

## 输入、输出与数据边界

状态为COM NED p/v、Hamilton wxyz FRD→NED单位q及实际FRD角速度omega，共13维。输入还包含原33维synthetic physical参数/四足几何、原解析synthetic deck motion、绝对时间/epoch/source identity、实际采用ZOH cache u=[T_N,omega_sp]、old、cache创建/采用时间和序列。GT只作为显式离线运动输入/独立评价；禁止nominal候选或GT endpoint注入。首触前omega=u_rate（原ideal-rate实际模型）；首触后omega是积分状态，不能被指令覆盖。原支持点相对COM力臂s_i=foot_i-r_BG，不省略offset。

输出保存每个实际步的起止状态、采用cache和身份、原precontact39/42诊断、四足rho/gap/relative velocity/force、实际omega、first-contact事件左右状态/时刻、积分冲量/功/耗散、reaction/滑移/反弹/稳定驻留和失败分类。postcontact的原margin只作为诊断：soft penetration不修改原precontact gap门，也不擦掉旧负样本。`landing_success=null`，只报告`SYNTHETIC_SURROGATE`的评价性质。纯数学fixture与共同任务actual输入分开，后者只延续真实TERMINAL末步及原cache，不把RECOVERY末态冒充capture。

附加共同actual输入明确取原general任务`NORMAL_ZOH/TERMINAL`最后一小步的next，原accepted_request固定T=1014.55s、adoption292、cache_time1014.50s，u/old与真实ADOPT事件逐值一致。额外1s零新采用cache延续是评价fixture，不证明owner/watchdog允许该续段、不延长原锁定T，不属于观测/新窗口或着陆链证据；实际续段控制与权限由后续主任务另验收。完整inputs manifest保存来源文件SHA、实际row、采用event和原物理参数，禁止取后续授权恢复空窗/恢复状态。

## 首触前及事件

每个未触步直接调用原TerminalContinuousPlant::step；与原函数逐值一致，并对exact_zoh检查原1e−10预算。区间几何低估用于排除内部过零，否则二分细分寻找最早四足min gap过零的closing事件（vn<0），事件时间二分至1e−12s。区间界仍是NUMERICAL_INTERVAL_ENVELOPE，不是形式化概率证书；若20层细分仍未能排除或找到过零，返回UNRESOLVED，不跳过事件。事件前段也用原step，后段进入新接触模型；不投影位置、不重置p/v/q/omega、不注入碰撞确认。首过零足在有限甲板外则OUTSIDE_DECK_FIRST_CROSSING，保留trial并停止；初始未触状态要求全部gap>0。

## 接触模型及合成参数

R=R_NB，D=R_ND；甲板法向n=D e_z，rho_i=Dᵀ(p+R s_i-p_D)，material velocity=v_D+D(omega_D×[rho_x,rho_y,0])。足速度v_i=v+R(omega×s_i)，relative velocity b_i=Dᵀ(v_i-v_material)，g_i=rho_z，vn=b_z，vt=[b_x,b_y,0]。

仅在g_i≤0且footprint内，非吸引Kelvin–Voigt力为 Fni=max(0,-k*g_i-c*vn_i)，Fti=−mu*Fni*vt_i/sqrt(||vt_i||²+epsilon_t²)，F_i=D([Ft_x,Ft_y,Fn])；其它情况F_i=0。法向不产生吸引力，切向力范数≤mu*Fn，切向功≤0。不使用complementarity。

原m/g/I/几何固定不变；新增参数全部预登记为未辨识的synthetic fixture：每足k=4000N/m，c=35Ns/m，mu=.5，epsilon_t=.005m/s，各轴rate时间常数tau=.04s。它们不等于原单点restitution=.15 proxy的碰撞辨识；原proxy与积分实际代理冲量分栏，不能互换。新参数没有训练或真实校准，开发/资格fixture不充当held-out效果数据。

触后p_dot=v，m*v_dot=m*g*e_z−T*R*e_z+ΣF_i，q_dot=.5*q⊗[0,omega]，I*omega_dot=I*(omega_sp−omega)/tau+Σs_i×RᵀF_i−omega×I*omega。实际angular state/惯量与接触力矩完整保留；servo是明确synthetic响应，既不宣称PX4辨识，也不继续ideal-rate擦掉冲量。classical RK4每步后仅归一化q，保持符号，不重置位置/速度。

RK4同节点积分每足法向冲量、接触合力冲量、servo/接触外力矩NED冲量、控制功、甲板功和接触耗散。Us=.5*k*Σmin(g_i,0)²，Ddot=−Σ(F_i·(v_i−v_material)+k*min(g_i,0)*vn_i)≥0；K+Ug+Us−W_control−W_deck+D应守恒至数值误差，其中Ug=−m*g*p_z。servo功为tau_servo·omega。原smooth J/E/separation只从每步实际状态计算，不能作为实际冲量。

整条1s轨迹的normal reaction impulse包含静态支反力，不与原单点首次冲击J cap直接比较；本模块保存全过程力/功/冲量，尚不替代后续mission对首次冲击phase的界定或力传感器辨识。代理settle predicate满足也只是一项明确合成评价性质，不能称原任务着陆成功。

## 评价与冻结验收

h=.001s，h/2=.0005，h/4=.00025；dt≤.005s。first-contact来自实际事件且需落入预登记窗口；no-touch/窗口外/甲板外/初始非法分别保存。反弹是首触后所有足Fn=0且存在positive gap及分离速度，报告最大分离gap。代理settle要求连续.10s有sumFn≥.02N、全部足|gap|≤.002m、|vn|≤.01m/s、vt≤.02m/s、实际attitude error≤.10rad、angular mismatch≤.20rad/s并在footprint内；有限1s未达仅报告SURROGATE_NOT_SETTLED。这是新合成评价定义，不放宽原终端门，不代表实机着陆成功。

冻结测试：golden四足同压缩/closing力与COM/角加速度/耗散；无吸引/无接触/滑移、单足先触力矩、反弹、settle、窗口外、甲板外、非法参数/q/cache；旧precontact逐值及exact参考；每步独立Python重算force/RK4/39/42/积分/事件。每步状态≤2e−9，force≤2e−6N，积分≤2e−8，事件≤1e−10s。h与h/4终态收敛p≤1e−5m、v≤1e−3m/s、qcoeff≤1e−4、omega≤.01rad/s、总法向冲量≤.002Ns；h/2误差不大于h误差+1e−7（缩放状态范数），积分能量平衡≤.001J，COM动量≤2e−9Ns、角动量≤2e−5Nms。所有超门FAIL保留，不事后改参数或替换输入。

输入/输出/源码/命令/env/退出/log/SHA全部封存；主任务随后负责真实采用命令续段与观测窗口资格。当前真实H0、joint EMPTY和所有SITL/online/真实动态接触/正式采集/硬件禁令保持，模块通过不等于离线阶段ACHIEVED。

## 首轮FAIL后的积分修复登记（编码前）

首次27条轨迹和错误REBOUND期望全部保留。固定h跨越第二/第三足入碰的非光滑force激活时能量最大.019853J，超过原.001J；不得调低k/c、换x/u、减小外部h或放宽门救援。新积分器仅增加内部classical RK4步倍增/跨零细分，外部h/h2/h4及物理公式不变。对每区间同时计算一整步和两个半步，以两个半步为真实采用积分；foot gap在起/中/末改变符号且dt>1e−8s则细分。局部full-vs-half门为p≤1e−11m、v≤1e−8m/s、qcoeff≤1e−10、omega≤1e−7rad/s、13个功/冲量差≤1e−8、两个半步能量平衡≤1e−9J。不通过则递归左右区间（最多26层）；失败只返回NUMERICAL_POSTCONTACT_FAILURE和trial，无advance。不声明全域内部事件或formal error证书。

每实际宏步输出所有真正采用的内部half-step长度、细分拒绝数及最大accepted局部误差；Python独立重算这些真实RK4段和full-vs-half/能量/过零门，而不调用C++或使用被测next-state作为初值。外部原收敛/能量门保持。本算法修复数值误差，不能改变旧FAIL分类。

REBOUND输入原预期全足脱离未出现，但LOW_SPEED_CAPTURE出现；先由独立force/integrator/event确认再纠正期望标签，原输入/参数/门/名字保持，原预期vs实际结果单列。这是物理预期错误纠正，不把无脱离改成反弹或把代理settle改称着陆成功。
