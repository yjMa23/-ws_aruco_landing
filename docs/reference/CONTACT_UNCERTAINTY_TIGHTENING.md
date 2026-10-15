# 接触不确定集合收紧（编码前冻结）

日期：2026-10-11。依赖顺序：已验证contact/nominal model → 本检查器 → 连续鲁棒路径与窗口 → WAIT/COMMIT/RECOVER/ABORT。保留原NLP生成候选，外层逐项检查；本模块不是最终窗口交付，不改阈值/生成库/冻结baseline。

## 1. 输入输出、来源与边界

输入：同一local NED/epoch/评估时刻的COM状态、当前及前一实际控制、deck-up→NED节点、冻结physical33和有类型UAV/deck误差半径。位置/速度球在NED，姿态为SO(3)测地球；UAV角速度球在body FRD，deck角速度球按各自deck-up坐标中的数值定义。NED残差不能直接当deck残差。单位m、m/s、rad、rad/s、推力N。前一控制不能以hover猜测。physical33是参数，不是33项约束。

输出：valid/原因、原布局path39/terminal42逐项保守下界、四足与等效点位置/速度扰动界、姿态/角速度界、有效质量上界、等效点法向速度区间。失败payload为NaN、feasible=false；合法但负margin为有效违规，不裁剪为0、不返回命令。全部下界>=0仅是必要条件，还须通过后文数值分辨门；仅凭点集合不得COMMIT。

通用集合代数不接受provenance bool作为真实校准证明，不发布ROS/PX4、不计算安全概率。调用方另需证明source、时钟、age、trusted horizon、联合覆盖、执行残差和路径/时刻资格。已有10/10 NOT_CALIBRATED/H=0不得生成有效runtime集合；正式held-out不用于救援调参。本轮仅显式synthetic集合和只读synthetic历史证据。

## 2. 假设和时间误差

m/I、杆臂/四足/r_DC、甲板尺寸、重力、恢复系数和平滑epsilon固定；真实辨识不在证明中。控制为物理总推力+理想body rate，姿态误差在SO(3)，不对quaternion系数独立加噪。原参数合同SYNTHETIC_DEVELOPMENT保留。

时间半径d_t>=0；UAV/deck分别提供覆盖整个时间区间的速度V、加速度A、角速度W、角加速度B确定性上界，非负有限。必要一致性门V>=|v_mean|+r_v、W>=|omega_mean|+r_omega（未扩时半径）；该门不证明全区间界，仍需外部区间证据。积分不等式给出：

```
r_p'=r_p+V*d_t; r_v'=r_v+A*d_t
r_R'=min(pi,r_R+W*d_t); r_omega'=r_omega+B*d_t
```

原姿态半径范围[0,pi]，其余半径非负有限。扩展/平方/惯量求解/所有下界必须有限，溢出拒绝。时间界传播不证明实际触地时间、时钟或可信时域，也不证明执行tube可达。mass/geometry/thrust-map不确定性尚不支持，不能默认为真实模型精确。

## 3. 位置、杆臂和材料速度推导

记c(theta)=2 sin(min(pi,theta)/2)，则|(R'-R)a|<=c(theta)|a|。a_i=r_Bi-r_BG为COM→足/等效点，P=diag(1,1,0)。nominal rho_i=R_D^T(p_G+R_B a_i-p_D)，b_i=R_D^T(v_G+R_B(omega_B×a_i)-v_D)。旋转等距、三角不等式与叉乘次乘性给出：

```
dp_i=r_pU'+r_pD'+c(r_RU')|a_i|+c(r_RD')|rho_i|
db_i=r_vU'+r_vD'+c(r_RU')|omega_B×a_i|
     +r_omegaU'|a_i|+c(r_RD')|b_i|
dv_i=db_i+|omega_D|dp_i+r_omegaD'(|P rho_i|+dp_i)
```

relative support velocity=b_i-omega_D×P rho_i。保留位置误差改变材料速度的乘积项，不能只加平移速度误差。contact位置参考减固定r_DC，不改变dp_c。

姿态角上界=min(pi,|e_R|+r_RU'+r_RD')；角速度扰动界=c(min(pi,r_RU'+r_RD'))|omega_B|+r_omegaU'+r_omegaD'，其norm上界=|e_omega|+扰动界。quaternion范数门不变，因为集合只含合法SO(3)。限幅按当前推力/rate误差收紧；slew按当前与前一控制误差半径之和收紧。UAV角速度半径也是当前rate误差；当前推力误差和前一推力/rate误差另行输入。

## 4. 全部39/42门与有效质量

沿用原path四足gap>=0/XY矩形、attitude<=2pi/3、T∈[0,30]、rate逐轴±1.5、slew T±3/rate±.15、q squared norm [.25,2.25]。terminal四足另有gap<=.01、vn∈[-.05,.02]、vt<=.15；contact XY<=.15、attitude<=.10、angular<=.20、smooth J<=.1、E<=.005、separation<=.02。

逐足gap下界g-dp；矩形L∓rho_xy-dp；terminal upper gap=.01-g-dp；速度下/上vn-dv+.05 / .02-vn-dv；切向norm上界|vt|+dv，contact水平norm上界|ep_xy|+dp_c。每项沿原模型归一化及原顺序。

冲击质量不能沿用名义值。n_B=R_B^T R_D e_z，h=a_c×n_B，k=1/m+h^T I^-1 h。dh=|a_c|c(min(pi,r_RU'+r_RD'))，

```
k_lower=max(1/m,k_nom-||I^-1||2*(2|h|dh+dh^2))
m_upper=max(m_nom,1/k_lower)
```

SPD保证物理m_eff<=m；保留零扰动精确名义值，max防止浮点舍入反向放宽。s(v)=.5*(hypot(v,epsilon)-v)单调减、p(v)=.5*(hypot(v,epsilon)+v)单调增。vn区间[l,u]=[vn_nom-dv_c,vn_nom+dv_c]，J上界=(1+e)m_upper*s(l)，E上界=.5*m_upper*s(l)^2，分离上界=p(u)+e*s(l)。分离代理允许两个极值同时发生，因此保守；不是实际反弹/settle。

每个解析lower最后取min(名义margin,解析lower)。固定mean/physics和motion envelope时半径/时间增大，下界逐项不增、可行集合不能扩大；envelope增大也只能收紧。零集合必须回到名义门，不迁移原NLP阈值。

## 5. 验收、失效和下一依赖

RUN qualification_contract.json编码前冻结：零集合逐项误差<=1e-12；独立NumPy公式1e-9+2e-12*abs(ref)；抽样支配复核lower<=实际margin+1e-10。这是浮点实现门，不是形式化roundoff证明。C++测试覆盖零集合、非零旋转/杆臂/材料速度、非对角SPD惯量、有效质量、临界边界、集合/时间单调、控制/历史slew、非法/溢出、空输出。

独立Python不导入repo model/solver，单独用矩阵/叉乘/惯量逆重建39/42和公式。固定seed development随机、轴向极值、符号q及时间扩展扰动均检查支配；有限抽样不证明完备性，不冒充calibration/held-out。

只读集成旧fixed-T完整六场景/四消融每个candidate和actual sample，报告零/小/大集合决定、各horizon、原失败/candidate=null与耗时。负lower拒绝，不删失败、调阈值或新增solve/plant推进。节点PASS不能代替整段approach；下一依赖仍为trusted-source/age/epoch/H gate、连续approach tube、必要可达性筛选、同T完整validated solver witness、首命令连续性与有限WAIT/RECOVER/ABORT。

## 6. 数据流、模块、依赖和构建

新header/src加入已有aruco_landing_math；普通test登记package GTest。独立test/contact_uncertainty_offline CMake只编译既有deck_plane/contact/terminal_nominal和新checker，ROS/acados/CasADi不参与；probe用固定数值stdin/stdout仅供参考检查，不输出控制。

依赖沿现有Eigen3/GTest/CMake/GCC/Python/NumPy，无新第三方依赖；实际版本保存RUN。构建指南§13给完整配置、产物与命令：模块→独立参考/历史集成→安全package→文档/保护。等效隔离新build/install/log；旧证据只读，每命令记录argv/PID/exit/log/hash。失败保留，不自动优化或搜索阈值。


### 编码审查补充：SO(3)均值入口

旋转弦长推导要求均值在SO(3)。原nominal model允许单位范数误差1e-8，这个宽松门不能自动作为集合证明的入口。本检查器额外要求两种mean quaternion的|norm-1|<=64*double epsilon（约1.42e-14），否则invalid，不归一化救援，也不改原solver门。本阈值仅为表示单位旋转的数值入口预算，不是形式化总误差证明。旧全部candidate squared norm最大1.9984e-15，低于此预算；严格门增加回归非单位但符合旧1e-8输入的拒绝例。

历史不可行证书实际是deck平移25m/s（UAV静止），超出本轮两方预登记5m/s envelope。只读collector必须保留该点所有三集合为invalid+拒绝，并核验对应速度/envelope不一致；不提高envelope来制造PASS，nominal vt25m/s证书保持。


### 精确浮点边界与保守数值分辨门（再次编码前冻结）

完整历史节点8634的实际/参考margin差最大2.7756e-15，minimum为-8.6736e-16 / 0，造成feasible判定相反。精确90D输入及两方97D输出保存在exact_numeric_boundary.json；原独立门失败保留。

解析39/42下界公式、原物理门和独立比对容差不变。新增逐项数值分辨预算b_j=1e-9+2e-12*abs(lower_j)，沿用原独立实现核验误差带。只有全部lower_j>b_j才设feasible=true；任一lower_j<-b_j则numerically_resolved=true且拒绝；其余numerically_resolved=false并拒绝，不能成为窗口证据。valid仍只表示运算有效。该门**加强拒绝**，不把负margin放宽为0，不声称这个经验数值预算是形式化舍入界。零集合下界仍逐项还原名义值，但精确约束边界不获COMMIT资格；后续witness检查需要正余量与连续tube。独立参考按同一新合同复核分类且继续逐项验证全部下界，随机/历史样本都不删除。
