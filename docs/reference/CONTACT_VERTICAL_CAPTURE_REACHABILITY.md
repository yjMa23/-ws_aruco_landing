# 四足终端速度约束下的必要竖直可达性

2026-10-15补充：当前共享函数同时采用[原actual previous推力slew自由位置界](CONTACT_THRUST_SLEW_CAPTURE.md)与本篇旧LP取min；原推导作为旧松弛保留，新大数据已从持久分卷实际恢复核SHA。

2026-10-14，实现前冻结。只增加原Candidate的必要条件拒绝；不改变任何物理/39/42/100iter/KKT/50ms门，不接受搜索初值，不由raw4推断不可行。原六TRACKING A-ATT ROLL tick271、N6..1请求及所有历史FAIL保持。

## I/O、适用域与物理含义

输入为原guard准备的initial/terminal ContactUncertaintyInput、原active_steps N∈[1,20]、dt=.05s；原COM/NED、body-FRD、deck-up、Hamilton四元数及33物理不变。输出独立valid/applicable/not_excluded、终点COM_z必要下界、终点COM_vz上界、可能达到的COM_z上界和分离下界。not_excluded不证明可行，更不授权命令/COMMIT。旧3D可达球及其数值字段不改。

仅时间球为0、原wire时域与Ndt相符时应用固定步证明；其他时间球仍走原保守检查。原推力[0,30]、率分量±1.5，Ωmax=1.5√3。初始body-down轴相对NED-down倾角θ0=2atan2(hypot(qx,qy),hypot(qw,qz))。若θ0+初始姿态球+Ωmax*Ndt≤1rad，则每个原RK4阶段的推力轴z分量非负；仅在此保守适用域取a_z∈[g−30/m,g]。超出该域返回未排除，不新加物理姿态门。

RK4恒率四元数各阶段是q乘多项式，x=|Ω|dt/2≤.065：q2=(1+xQ/2)q，q3=(1−x²/4+xQ/2)q，q4=(1−x²/2+(x−x³/4)Q)q；端点为(1−x²/2+x⁴/24+(x−x³/6)Q)q（左右乘顺序按原Hamilton方程qQ，旋转距离不变）。归一化不改变旋转角。q2/q3角≤2x；q4利用x²≤.5及tan x≥x+x³/3得到角≤2x。端点角导数≤2，因为cs'−sc'−(c²+s²)=−x⁴/24+x⁶/48−x⁸/576≤0。因此每步/中间阶段相对起点转角≤Ωdt，SO3三角不等式给上述整体界。1rad适用阈值与π/2保留大余量；不声称全域IEEE/Eigen/libm formal证书。

## 终端必要集合

令四足均值cB=(Σfoot_i)/4，a=cB−rBG、L=||a||，δ=||cB−rBC||，H=||rDC_xy||+.15+δ。原terminal四足gap∈[0,.01]、各足相对法向速度∈[−.05,.02]、切向速度norm≤.15、相对角速度norm≤.20。均值仍满足相同gap/速度集合；原contact-reference横向误差norm≤.15给均值横向norm≤H。

令RD为终点deck-up→NED，s为其z行横向norm上界（含原姿态球），W=||ωD||+原角速度球。允许初始p/v球和终点deck p/v球，只扩必要可达集合：

```
z_required_lower = pD_z − deck_position_ball − H*s − .01 − L
vz_terminal_upper = vD_z + deck_velocity_ball + .15*s + .05
                    + W*(H+L) + .20*L
```

material velocity在足的甲板投影位置计算；均值foot速度为vG+ωB×RB*a，甲板投影臂横向norm≤H。利用ωB=ωD+RD*eω、||eω||≤.20、旋转保持norm及|cross_z|≤norm乘积得到vz上界。该界丢弃终端姿态/footprint/冲击等额外限制，故是松弛superset；不能据未排除称可行。

## 原RK4的标量线性松弛

N步每步四个加速度采样的速度权重w=dt*(1,2,2,1)/6，采样时间t_j=(j+(0,.5,.5,1))*dt。离散RK4平移恰有

```
vN = v0 + Σ w_i*a_i
zN = z0 + h*v0 + Σ w_i*(h−t_i)*a_i
```

把同一控制/姿态对应的四个加速度采样进一步放松为独立a_i∈[Amin,Amax]，去掉推力slew等限制。令z0取初始position球上沿；v0取min(初始velocity球上沿,vz_terminal_upper−Amin*h)，不能因单独选择过大的v0制造空集。若该值小于初始velocity球下沿，则整个终点速度松弛为空，以独立velocity_separation_lower_mps正下界排除，位置上界字段没有数值。否则最大位置随可行v0单调增加（导数为预算切换时刻≥0），所选v0给最大位置。以全部Amin为基值，额外速度预算B=vz_terminal_upper−v0−Amin*h，单采样容量w_i*(Amax−Amin)。按t_i从早到晚分配非负B（相同t任意顺序），每单位额外速度的位移收益h−t递减，交换论证说明该贪心给松弛LP的最大z。

浮点运算沿现有FE_TONEAREST/IEC559数值域，以long-double计算标量表达式，几何norm外扩、最终double向不利方向nextafter。实际外扩为：

```
E = 1e−9 + 2e−12*(1+abs(z0)+abs(pD_z)+H+L)
A = max(abs(Amin),Amax)
Ev = N*1e−8 + A*N*1e−10 + E
Ez = N*(1+h)*1e−8 + (norm(v0_mean)+A*h)*N*1e−10
     + 16e−8*(H+L) + E
```

终端位置必要下界减Ez，终端速度上界加Ev，可达位置上界再加Ez。这是对原1e−8候选动力学残差、每步1e−10 wire容差和数值误差的保守外扩；原验收门不变。只有严格正的位置或速度分离下界才必要排除；速度集合先为空时位置可达上界/分离字段保持NaN，不能当作位置证据。任何非法/非有限/overflow不输出有效数值证据；适用域外不排除。此浮点外扩经过实际独立高精度和边界测试，未声称形式化全域误差证明。

## 验收

先只读恢复六原请求，旧screen必须实际未排除；独立Decimal/穷举小LP验证新标量松弛。原输入字段/SHA不变，实际新Candidate前置拒绝时0backend/0candidate/0command。必须保留确切边界、扩大p/v/姿态/速度球的单调性、倒置/非零时间球/不同geometry、不适用/NaN/overflow、静止hover可行和实证原候选不被误排除。

新增C++实际bound/原请求测试→独立高精度重放→相关原3D/guard/rollout/window/solver回归→当前同输入完整任务与独立执行→安全colcon→Source/argv/env/exit/log/SHA/完整数据封存恢复与SYSTEM/NEXT同步。若六请求未全部被证明，剩余仍是未解决raw4，不改其输入、门或标签。仅离线必要条件，不开放运行禁令，不是着陆成功；GOAL ACTIVE。
