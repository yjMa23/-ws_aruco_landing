# 原actual previous推力下的必要竖直捕获界

2026-10-15，实现前合同。目的：对TRACKING A-ATT ROLL tick278、N6原请求给出独立必要条件；不从raw4推断不可行，不换request、actual previous、Tc、donor或任何39/42/strict-gap/KKT/动力学/50ms门。已有四Center N1修复和全部历史FAIL保持。完整离线GOAL仍未ACHIEVED。

## I/O、范围与调用者

复用`ContactTerminalCandidate::screen_vertical(initial, terminal, N)`，不加API/参数/依赖。输入为原guard准备的初始COM/NED状态和p/v/姿态球、原actual previous推力及其非负误差球、原terminal deck集合和N×0.05s时域。输出沿用valid/applicable/not_excluded和位置/速度分离；不输出candidate、命令或推进plant。原时间球0/upright域和旧终端速度LP不改，只增加一个更松弛但利用推力slew的自由末速度位置上界，与旧位置上界取min。域外仍未排除，非法previous/误差球不输出证据。

调用者为Candidate的solver前置判断；直接C++竖直/冻结历史测试及其独立读者须同步。共同任务/owner继续处理原kUnreachable，不改变执行策略。该必要条件只证明原nominal候选约束集合为空；不是不确定真实飞行的全域安全证明。GT不新增到任何输入。

## 推导

按原NED-down正方向，a_z=g−T*R_zz/m。原控制幅值严格0≤T≤30、|rate分量|≤1.5；原39行允许的scaled margin误差为1e−8、原augmented memory/初值残差为1e−8。每步下降slew可增加3×1e−8 N，memory再1e−8 N，故对第k步（k从0起）任何可接受候选有

```
T_min[k] = max(0, previous_T − previous_thrust_error − (k+1)*(3 + 4e−8))
```

首步4e−8包含初始augmented previous残差，其后包含memory残差。previous误差球只外扩必要集合，不收紧原验收门。

复用[原RK4四元数多项式旋转距离界](CONTACT_VERTICAL_CAPTURE_REACHABILITY.md)：每步四阶段相对步起点旋转≤Omega*dt，Omega=1.5√3。原四维四元数逐分量残差≤1e−8意味着欧氏误差≤2e−8。单位范数距1不超过1e−8，在该域归一化及SO3双覆盖把单次旋转误差放大至不足1e−7 rad；保守取16×1e−8 rad，包括初始误差，所有阶段使用整步上界：

```
theta[k] = initial_tilt + initial_orientation_ball
           + Omega*(k+1)*dt + 16e−8*(k+1)
A_max[k] = g − T_min[k]*cos(theta[k])/m
```

原upright适用域使theta不超过1+3.2e−6，远小于π/2，所以T_min≥0、cos为正，以上为加速度上界。中间姿态按原实际RK4的归一化旋转计算。该角度外扩只用于必要集合，不增加接受容差。std::cos长双精度并向下nextafter，几何/位置数值外扩沿用原Ez；须用独立70位Decimal检查，不声称全域libm形式证书。

固定步RK4平移展开的正权重给出自由末速度位置上界：

```
z_free = initial_z + position_ball + h*(initial_vz + velocity_ball)
         + sum_k dt*(h−(k+0.5)*dt)*A_max[k]
z_reachable = min(old_terminal_velocity_LP_upper, z_free + old_Ez)
```

推导来自每步四个加速度样本的权重dt*(1,2,2,1)/6及位置收益h−t，均非负；同一步四个上界相同，系数总和恰为dt*(h−(k+0.5)dt)。不把实际控制强制为T_min，不假设可同时实现全部姿态上界，不额外约束末速度，故是superset。与旧LP取min仍为上界。原终端四足几何位置必要下界、原Ev/Ez、空速度集合判据和原not_excluded含义保持。仅严格正分离才必要排除；不能把未排除称可行。

## 实现、构建与验收顺序

1. 新测试先用旧core对原N6请求实际复现：SHA `95bd640f23a7409d92badfde84022c49a620bc8b59db1f8af9e83e61fde9c211`。原两次cold raw4/无donor的事实另核；先留原失败，再改共享helper。
2. 最小实现只增加previous及其误差有限性校验、上述自由位置上界，与旧reachable取min；同步中文Doxygen和独立Decimal公式。原终端速度LP、solver、生成模型、物理和门均不改。
3. 原A-ATT ROLL请求按原有序历史实际执行；不得fresh cold替换有donor的请求，原实际history若一直拒绝则保持无donor。必须记录原输入/previous SHA、每次状态、全部耗时；新必要排除必须0backend/0witness/0命令。
4. 对全部121原TRACKING输入实际计算bound，独立重建全部适用记录，并要求前轮100个实际Bound正例均不被误排除。扩大初始p/v/姿态/previous推力误差球不能使排除变强；previous推力降低不能使位置上界降低。检查非法previous/误差、零T、原hover、time球/倒置域外及原六竖直负例。
5. 独立RK4角度/残差外扩和正系数自由位移界抽样；原小LP顶点检查保持。相关原竖直/guard/coverage/window/owner/solver测试须归精确源码，完整三目标矩阵与未见controller测试另验，不外推。
6. 保存源码、binary/依赖/库、精确命令/环境、退出码/日志/SHA；实际/独立/回归数据封存后实际恢复核SHA，再同步SYSTEM/NEXT及README/操作指南。若持久空间不足，保留RAM原输出并明确尚未封存，不得删FAIL或称完整模块交付。

构建复用`contact_frozen_history_offline`及`contact_vertical_reachability_offline`原C++17/GCC11、Eigen/GTest、acados v0.4.0和TRACKING_ONLY生成库，无重新codegen/依赖变更。配置从前RUN记录继承，仅换新空-B与输出目录。RUN `build/contact_thrust_slew_capture_20261015`，实际/var/tmp同名run目录；构建/大输出在新/dev/shm目录，完整argv和相关环境由原run.py记录。所有实际测试后串行独立重放；计时期间不编译或压缩。SITL、在线接管、真实动态接触、正式采集、实机及stage/commit/push禁令不变。
