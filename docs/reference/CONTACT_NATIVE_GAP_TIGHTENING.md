# 原生联合图误差的状态相关接触间隙收紧

2026-10-19，编码前。固定现有完整path39/terminal42、四足几何、0..10mm间隙（中心必要余量5mm）、Tc/50ms及全部噪声/先验/任务预算。只新增test-only数学收紧器，不注册源/改guard或生产运行接口，不直接缩旧球。H0，单点/构造姿态不能替代真实可达窗口或完整闭环。

## I/O、集合与范围

输入原ContactUncertaintyInput（同一名义时刻的COM状态/实际控制与previous、deck mean/参数、两刚体球/控制误差/whole-time运动界），另有deck ZXY mean θ=(ψ,r,p)和原生6维值误差区间δ=(δp_NED,δψ,δr,δp)。R_D=L Rzψ Rxr Ryp，L=diag(1,−1,−1)。位置误差相对于同一deck位置mean，角误差相对于θ；源loader必须另外保证真实函数被这些区间覆盖。允许非零mean yaw、任意实际机体姿态/杆臂/高度，不假定UAV对齐或重置状态。原生区间可不对称，不要求0属于区间。

原生位置范数外界须≤原deck位置球，角L1界+名义chart/四元数旋转差外界须≤原deck姿态球，否则拒绝，不默默改原球/域。旧core先evaluate，入口异常/参数/时间/运动域拒绝继续保留。新结果精化的是原球与原生图区间的交集，因此原core所有其余约束下界仍有效。有限共同odometry模式、一般带噪body坐标/统计覆盖仍须源的独立合同，本模块不将其抵消或假称已校准。

输出原39/42完整结果、四个真实gap外区间、是否使用新信息/原因与实际耗时。仅精化gap的path/terminal索引5k及terminal上gap20+k；其余分量逐值保持。点结果不授权COMMIT，不读取未来/GT，不推进或投影plant，不创建接触轨迹。

## 推导

对足k，a_k=r_BSk−r_BG，w=p_G+R_B a_k−p_D（全NED），n(θ)=R_D e_z。true gap=n_true^T(w+δp_U+δR_U a_k−δp_D)。对名义θ在三角区间上算n0、三个解析偏导n_j及q_j=n_j^T w。链式旋转各一阶及混合二阶算子范数≤1，A=Σ|δθ_j|、P=||δp_D||上界，故

 gap∈n0^T w − n0^Tδp_D + Σ q_j δθ_j ± (||w|| A²/2 + A P + B_U + B_Dtime)。

这里的w来自调用方实际mean状态，不用理想foot w=R_D[x,y,.005]替换。n0/偏导在一般yaw由Rz/Rx/Ry及生成元对e_z解析求得；不使用小角度三角近似。n0/偏导、原生区间乘积、范数及余项用已验nextafter Interval向外运算。body/deck名义四元数先用Interval范数归一化再构造完整矩阵，包围舍入；不依赖浮点normal点积等式或数值差分承担证明。

名义chart与原deck normalized quaternion差用矩阵区间得到Frobenius上界F，SO3角差≤2F（由θ≤π/(2sqrt2)||R1−R2||F<2||R1−R2||F），用于上述原球包含检查，不缩球。w和三角nominal均用区间，因此nominal rounding与完整杆臂已计入。

时间和UAV误差采用原模型：dt=time_error_s，U_p=uav.position+uav_motion.speed*dt，U_R=min(π,uav.orientation+uav_motion.angular_speed*dt)。B_U=U_p+chord(U_R)||a_k||，chord(α)=2sin(min(π,α)/2)，用区间向上计算。甲板时间位移D_p=deck_motion.speed*dt、D_R=min(π,deck_motion.angular_speed*dt)，B_Dtime=D_p+chord(D_R)(||w||+P+B_U+D_p)。由normal单位长度、旋转弦长及三角不等式覆盖两者时间偏差；不假定同一误差能抵消。所用whole motion envelope的资格仍由调用者独立提供，旧core一致性校验不删除。

四足gap区间g给出path/terminal下gap下界g.lo/.2及terminal上gap下界(.01−g.hi)/.01。与旧core相应下界取max，且不超过原nominal margin（保留旧数值约定）；二者均对交集有效，取max仍有效。完整feasible/numerically_resolved用原1e−9+2e−12|margin|判据重算，不改任何物理门。Inf/NaN/倒置native区间、不能认证包含、算术溢出均拒绝/无可消费精化。

## 验收与来源

先普通C++/GTest：一般yaw/非对齐姿态和高度、水平宽球而窄法向的精化、旋转/杆臂/时间项、负或不对称区间、非法/非finite/过小旧球、原39/42未改分量、保守取旧界、远离甲板状态仍terminal拒绝。普通旧uncertainty全部单元/独立读者回归。

冻结后消费原已验20连续native快照的201节点+200cell中点共8020个固定时刻；原误差cell须加上已验Interval的精确curve(t)−实际binary64 mean偏移，不能把不同clock mean直接改名。先独立核输入与父actual源、source math/GT资格收据。只构造用于数学验证的对齐名义状态，另用同名义姿态把COM沿deck normal增高5m验证不能冒充实际窗口；不读取GT或称这些姿态为实际任务。既有source/旧球与所有FAIL不改，不生成新cal/test。

独立80位mpmath区间重建所有normal/偏导/body quaternion归一化/w、余项、gap与完整选界；核全部8020×4足及39/42未改项。另仅以固定cube角点/内部扰动直接刚体矩阵计算作回归，不用采样承担连续集合证明。此处true误差来自有界合成扰动，不用原GT选数据/调参数。记录完整原样本、mean/P95/P99/max/50ms，包含实际调用/序列化/子进程，scope不含source完整构造/窗口/NMPC/采用/plant。冷恢复源码/输入空构建、全量输出/独立重放、相关回归、literal actual restore与文档同步后交付模块；原source批7/40时限FAIL与完整Goal继续。
