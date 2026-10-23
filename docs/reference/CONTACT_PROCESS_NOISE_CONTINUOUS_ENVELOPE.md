# 选定过程噪声模型的5ms锚连续条件包络

## 目的、I/O与前置条件

本模块是新g=.005模型通往一般窗口的连续数学层；不重新筛选模型、不使用heldout调参。输入为冻结Producer的原21锚、原状态/age/accepted/support，固定artifact da020f2b387ec39bfebaac7d4099ac5bc864f79dc43ca6589e073ecd375dc67a中的原201×4全局球。输出为全部201原均值/球、200个完整cell运动域判决及每cell中点的条件球。所有返回值H=0，尚未注册guard/窗口/owner/runtime/controller，不赋予统计或执行资格。完整500 test及raw500未完成时尤其不得使用旧proof或H1。

输入是NED平移(m,m/s,m/s²)、deck-up到NED的单位四元数、NED角运动(rad/s,rad/s²)、tau秒。保持原canonical exact image-time odometry、age0、UPDATED且accepted>=20；非支持帧记录拒绝原因与原状态，不补值、不缩球或删坏suffix。原GT只用于既有传感器仿真与独立评价，本模块的controller侧不接GT/profile或future观测。全运动假设仍为2m/s、5m/s²、3rad/s、1rad/s²。

## 连续定义与推导

令原50ms粗cell起点为c，d0为其内部当前5ms锚的偏移，h=.005，s∈[0,h]，e=h−s。区间内部均值始终使用原flow(c,d0+s)，不能从5ms姿态锚再次施加Exp：原phi(d)=w_c d+.5 alpha_c d²在SO(3)上通常不满足分段组合律。所有201锚仍逐字段保留原dense(coarse)结果；跨50ms端点以原锚为准，记录流至右锚的四通道数值偏差A。

L/R为两5ms锚原球，a_L为Singer在d0处加速度，B=5+|a_L|，C=1+|alpha_c|。Singer加速度衰减，预测平移加速度范数在该cell不超过|a_L|，真实加速度≤5，故位置差二阶范数≤B。弦余项给
rp(s)=(e Lp+s(Rp+Ap))/h+.5 B s e+2e−12。
速度差的Lipschitz界给rv(s)=min(Lv+B s,Rv+Av+B e)+2e−12。
SO(3)左Jacobian算子范数≤1，预测角路径长度≤积分|w_c+alpha_c d|；范数凸性用梯形上界path(a,b)=.5(b−a)(|w_c+alpha_c a|+|w_c+alpha_c b|)。真实角速度≤3，因此
rR(s)=min(LR+3s+path(d0,d0+s),RR+AR+3e+path(d0+s,d0+h))+2e−12。
角速度差导数界≤C，故rw(s)=min(Lw+C s,Rw+Aw+C e)+2e−12。
端点s=0/h精确保留L/R，不添加数值预算；所有球有限非负。这里2e−12只为既有计算约定，不是对libm/SO(3)的全域严格舍入证明，也不是观测误差集合缩小。

## 全cell运动检查与失败条件

对每个5ms cell，令V=max(|v_L|,|v_flow(d0+h)|)，W=max(|w_L|,|w_flow(d0+h)|)。Singer v沿固定a方向单调推进、w线性，范数最大值均在端点；a最大值在左端。
Rv=max(Lv,Rv+Av)+B h/2+2e−12，Rw=max(Lw,Rw+Aw)+C h/2+2e−12，RR=max(LR,RR+AR)+(3+W)h/2+2e−12。
全cell必须满足V+Rv≤2、|a_L|≤5、|alpha|≤1、RR≤pi、W+Rw+2sin(RR/2)W≤3。任一cell失败则整个后缀拒绝，不裁短可信时域。200格域检查全部保留。该充分条件只是在原联合格事件与真实全运动假设下的数学条件传播，不新增连续经验coverage或真实安全概率。

## 可量化验收

先普通C++测试端点原球/末cell/完整suffix、非法NaN或负球、支持/age/接纳门、全cell违反但锚通过、非交换SO3重基错误，以及H恒0。两个新空目录构建，原五development3005帧完整重放，两构建除计时外逐字节相同，201原锚和200中点均值独立SciPy重建，球及全cell判决最大差≤2e−9。不生成cal/test/controller输入；不依据当前test结果改变任何参数。全部原输入/输出与FAIL封存，实际恢复再独立重放，相关Singer/原source测试回归；同步SYSTEM/NEXT/handoff和证据。原39/42、5mm、50ms及Tc不变，新球最小位置41.574989mm仍大于原5mm必要半径，不能把条件数学通过当接触可行或着陆成功。
