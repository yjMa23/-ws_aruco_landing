# 因果Singer平移过程模型开发对照

## 问题、I/O与边界
原config2把KF位置与历史二次拟合速度/加速度组合，两个一致截距候选已按事前门拒绝。本模块仅检验完整因果平移过程模型，不修改生产估计器、原观测门、原预测资格、球、owner/NMPC、plant或任何旧失败。
输入只有原五组DEVELOPMENT连续3005帧的原相对位置、图像时刻原body位置，以及原stream实际重算的接纳状态/时钟。绝对位置 z=relative+original_body，NED/m；虚拟惯性原点UAV速度为零。原始Source身份、顺序、epoch/seed、1000+.05*tick严格门先执行。GT速度/相位/未来样本不进入模型。
输出为21点(.00:.05:1s)的p/v/a均值；q/w/alpha原样复制原stream。新均值H=0/NOT_CALIBRATED，旧legacy字段仅用来比对原支持集合，绝不赋予新概率/可信时域，不能复用旧CA连续插值或52mm球proof。滤波协方差只用于KF计算与数值检查，不是校准安全概率。

## 动力学与精确离散化
每轴x=(p,v,a)，dx=A x dt+L j dW，A=[[0,1,0],[0,0,1],[0,0,-lambda]]，L=(0,0,1)^T。固定j=.02，与原白jerk扩散幅度相同；本文件的j是连续白jerk幅度，单位m/s^(5/2)，不是稳态加速度标准差。原参数名mps3保留在原代码中。lambda=0为纯CA KF；lambda=1/T为Singer相关加速度，E[a(t+s)|x(t)]=exp(-s/T)a(t)，稳态Var(a)=j²T/2。
F=exp(A dt)，Q=integral_0^dt exp(A u)L j²L^T exp(A^T u)du。实现用Van Loan 6x6块指数E=exp([[A,j²LL^T],[0,-A^T]]dt)，F=E11,Q=E12 F^T，最后对称化。因为块微分E12'=A E12+j²LL^T exp(-A^Tt)，乘F^T即可得到上述积分。独立Python用SciPy指数重算，另外测试解析F、CA多项式Q、半群、dt=0和PSD。
T>0解析F第一行[1,dt,T*dt-T²(1-exp(-dt/T))]，第二行[0,1,T(1-exp(-dt/T))]，第三行[0,0,exp(-dt/T)]。CA对应F第一行[1,dt,dt²/2]、Q=j²[[dt^5/20,dt^4/8,dt³/6],[dt^4/8,dt³/3,dt²/2],[dt³/6,dt²/2,dt]]。
初始化/原reinit时p=z,v=a=0，P=diag(.2²,1²,1²)，每轴独立。原UPDATED时从上次接纳时刻完整预测至当前，再以H=[1,0,0]、Rxy=.01²/Rz=.015²、K=P H^T/(H P H^T+R)更新；P用Joseph形式。原missing/rejected不更新，不读取其位置；预测从最后接纳时刻到age+tau，不累积丢测伪观测。不支持/无原预测的帧仍完整保留，不补valid。原reinit清空所有旧状态。
数值域dt∈[0,2]s，足够原age<=1与1s预测；有限正T、有限测量/正时钟，非正UPDATED间隔/超域/非有限/协方差负特征值超过1e-10为硬拒绝。预测无状态副作用。模型不含周期/正弦先验，不从已知运动类型切换参数。

## 事前冻结开发验收
只运行一次有限集合：CA(T=0)、Singer T={.25,.5,1,2,4}s，全部j=.02、相同R/P与原接纳。不能扩展候选、改变失败输入、按场景选择参数、改旧门或改噪声。本模块比较原baseline及全部六候选，保留全部支持/不支持/无效帧。
独立重放在原所有五episode/21tau输出位置、速度、姿态测地距离、角速度四通道完整误差（含不支持点），每场景/每tau统计count/mean/RMSE/P95/P99/max。原supported=valid且UPDATED且age<=1e-9且自init/reject后至少20次接纳，集合必须逐帧相同。
选择门：在同一supported集合，跨五场景汇总四通道最大值，tau=.05与1s两处每通道均<=原baseline，且位置两处至少一处严格更小。所有候选先完整重放后比较；合格者按八个比值的最大值最小排序，再按位置1s、位置.05、候选固定顺序CA/.25/.5/1/2/4破同值。不合格记REJECTED，全部不合格时模块开发门exit1，不启动校准/测试/控制，不扩大搜索。角度/角速度应逐位相同；所有输出及KF状态/P由独立SciPy在原观测上重算，误差<=2e-9。两空目录产物均值需逐字节同一。
若有候选合格，只锁定均值模型；另冻结全新前瞻cal/test与未见controller才允许后续资格，不回看旧held-out调参。当前不作真实安全或着陆成功结论。

## 参考与推导来源
Singer R.A. (1970), Estimating Optimal Tracking Filter Performance for Manned Maneuvering Targets, DOI https://doi.org/10.1109/TAES.1970.310128 （出版原文入口在本机浏览工具不可达，未据二手摘要引用公式）。本模块矩阵/协方差公式以上述自包含SDE推导及独立矩阵指数验证为准；项目已有scripts/diagnose_deck_motion_singer_acceleration_model.py数学作为背景，旧实验数据不用于本轮选择。
