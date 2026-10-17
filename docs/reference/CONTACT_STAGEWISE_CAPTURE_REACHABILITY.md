# 原推力和率slew下的逐步必要捕获松弛

2026-10-15，编码前理论/I/O/构建与验收。该模块处理原共同约束NoAtt ROLL N7的真实raw4，不以raw4证明不可行；N10的原929.915134ms/raw2及N9/N8未解决，原所有FAIL保持。已有制动初值提前策略完整121实验仍116 Bound/4失败/1排除，未被采用，core已恢复到原SHA。这里只增加有效必要条件，不修改物理/39/42/KKT/动力学/严格正gap/50ms或执行策略，不新增GT输入。

## 输入输出与域

共享ContactTerminalCandidate::screen_vertical(initial,terminal,N)接口不变。输入是原guard准备的ContactUncertaintyInput，N∈[1,20]、dt=.05s、NED/FRD/deck-up及33物理不变。输出valid/applicable/not_excluded、必要COM-z下界、末COM-vz上界、可达COM-z上界、两种分离下界；未排除不等于可行，不授权命令。保持zero time ball，非零时间球域外返回未排除；NaN/Inf、非法previous或负推力/率误差仍invalid。

原control幅值0≤T≤30、|ω分量|≤1.5，原每步slew(3N,.15rad/s)，原初始/控制memory动态残差1e-8、路径scaled容差1e-8。对第k个控制（k从0起）有

```
Tlo_k=max(0,previous_T−Terror−(k+1)*(3+4e-8))
Thi_k=min(30,previous_T+Terror+(k+1)*(3+4e-8))
M_k,j=min(1.5,abs(previous_rate_j)+rate_error+(k+1)*(.15+1.15e-8))
Omega_k=norm(M_k)
phi_k=theta_initial+initial_orientation_ball+dt*sum_{l≤k}Omega_l
theta_k=phi_k+(k+1)*16e-8
```

Terror/rate_error只外扩集合，零误差也必须容纳原augmented初始和每步memory残差。rate slew外扩=.15*1e-8+1e-8；thrust为3*1e-8+1e-8。若逐分量误差球是Euclidean球，此处用同半径外包每个分量，只会扩大集合。

原CONTACT_VERTICAL_CAPTURE_REACHABILITY已推导每步所有RK4四元数中间阶段/端点相对步起点旋转距离≤Omega_k*dt，适用于原Omega_k≤1.5sqrt3。SO3三角不等式累积，16e-8每步容纳原四元数残差；仅phi_last≤1rad应用（含外扩theta≤1+3.2e-6，仍远离π/2）。该域取代原全程max-rate判据，既保留原域，也允许实际previous近零且slew尚未达到max-rate的更长N。其他情况仍不排除，不能当新姿态物理门。

## 逐步加速度集合与LP上界

原NED a_z=g−T*Rzz/m。由Tlo/Thi及cos(theta_k)>0，任何原可接受nominal候选满足该步四个RK4采样

```
a_i ∈ [lo_k=g−Thi_k/m, hi_k=g−Tlo_k*cos(theta_k)/m]
```

分别放松每个采样，并丢弃跨步推力/姿态耦合，仍是必要superset。不能把允许同时取每个边界称为实际可实现控制。

复用原四足均值终点必要z下界Z、末速度上界V，以及原几何、位置Ez、速度Ev数值外扩。w_i=dt*(1,2,2,1)/6，t_i=(k+(0,.5,.5,1))*dt，r_i=h−t_i≥0。原RK4平移恰满足vN=v0+sum(w_i*a_i)、zN=z0+h*v0+sum(w_i*r_i*a_i)。

记L=sum(w_i*lo_i)、P=sum(w_i*r_i*lo_i)、容量c_i=w_i*(hi_i−lo_i)。initial_v_lower+L>V时整个末速度集合为空。否则取v*=min(initial_v_upper,V−L)，B=V−v*−L≥0；以z0_upper+h*v*+P为基值，按r_i非增序将B依次分配给容量c_i，收益为所分配量乘r_i。交换论证：更晚采样拿走早采样的正容量不可能提高收益，因此该贪心给固定v*下的LP最大值。将v0也写成box增量，其收益h≥每个r_i，故优先填v0容量，等价于上述v*，证明整体最优。

新上界加原Ez后，与原终端速度LP和原自由末速度推力slew位置上界取min。取多个上界的min仍是上界。velocity_separation取旧界与initial_v_lower+L−V的max；只严格正分离才排除。低层候选/coverage/solver门完全不改。

long-double计算；原norm/几何外扩、double端点nextafter、Ez/Ev保持。cos向不利方向外扩。扩初始p/v/orientation、previous T/rate误差球不能收紧必要集合；不声称全域libm/IEEE/Eigen形式证书或真实安全概率。独立70位Decimal使用sin/cos级数及四元数分量合成角度，避免复用被测atan2与C++循环；原候选正例逐项不得误排除。

## 构建与量化验收

1. 先保留原N7 request SHA/actual previous/真实ordered无donor/raw4及其before门失败；不得fresh cold替换原121前缀。初步浮点诊断只作定位，不作controller certificate。
2. 最小共享实现只修改screen_vertical：校验previous rate error、累积率slew角度域、原自由位置界中的角度及新增逐步LP，与旧界取min；公开Doxygen与独立公式同步。没有证明正分离时不得贴不可行标签。
3. 独立有理数顶点枚举检查N1/N2、非恒定容量和initial-v变量（包含零/部分/超额预算）；独立70位Decimal重建全部121实际适用界，要求C++required≤reference、terminal-V≥reference、reachable≥reference、separation≤reference。原N6及新N7必要排除均0backend/witness/命令；前116 Bound全保留，N10/N9/N8实际失败如实报告及原N10超时保留。
4. 非零时间球/倒置域外、非法previous误差、hover可行、每个球单调性、原竖直六例及当前共同有序121实际/独立重放；原gap/lower、solver/guard/coverage/window/owner相关回归。完整任务/三臂共同矩阵/未见controller及上游计时另验。
5. 源码冻结后新空Release构建，实际计时期间不编译/压缩；完整命令/env/config/退出码/log/SHA保存。全部FAIL不覆盖，证据持久封存后实际恢复核SHA，文档同步；不以编译/单测通过或必要排除称着陆成功/完整离线ACHIEVED。

构建依赖与上一共同约束模块相同（GCC11/CMake3.22/C++17/Eigen/GTest/NumPy、固定acados commit43354449192aa51557abda37d1bc17d907077354及原新TRACKING库），不升级依赖或重新codegen。新-S可复用contact_common_objective_offline，-B及cases必须新目录；原preflight/library SHA不变。完整argv从上轮corrected_replay_configure_actual.command.json继承，只改新构建/输出路径。RUN build/contact_causal_capture_initialization_20261015同时保留未采用初值实验及本必要界；各自结果分列。理论和标准构建入口见CONTACT_COMMON_CONSTRAINT_OBJECTIVES_BUILD；stage/commit/push及SITL/online/动态真实接触/正式采集/实机禁令保持。
