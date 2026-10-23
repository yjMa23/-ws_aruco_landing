# 六通道联合模型的连续误差与理想脚点区间

2026-10-19，编码前。复用已验Hermite/Bernstein连续证明，把已通过全20数学/GT的局部系数六通道结果扩到原0..1s；不再解LP、不改原模型/数据/噪声/先验/5mm/Tc/50ms/30s/39/42，不读cal/test，不发命令。本模块是精确有理数参考转换，成本必须实际测，不假称原生增量50ms。

## I/O、来源和条件

输入每原20身份：时钟origin/first_time、coasting参考first_body/first_velocity；六轴[px,py,pz,ψ,r,p]值/一/二阶的原三锚.05/.25/1s外界；同一原始nominal curve（offset+a+b s+c sin(w s)+d(cos(w s)−1)）；每新保留叶的父身份、闭频率域和认证幅值cap。源完整频率覆盖/排除/范围、原噪声与图域来自CONTACT_LOCAL_COEFFICIENT的120轴/820694证书；H0、exact image-odometry/coasting条件不被扩域。

先从冻结完整源抽取紧凑消费快照，保留全部新保留叶cap/interval及原SHA。独立逐字段/逐保留叶对回完整源并封存，才能消费；不删还可能的叶、不改nominal或支持。完整大源和原始观测由父89MB字面档案及SHA索引恢复，不在每个衍生模块复制；本模块字面归档紧凑实际输入和资格收据，冷生成不依赖隐藏RAM/cache。源/连续算法不读取GT/profile；GT仅在全数学PASS后单独评价。

输出200个闭5ms cell（端点精确为binary64 float(i/200)的有理值），逐轴0/1/2误差有理区间、统一四球和整个cell理想脚点预算，另201个同曲线值/导数、R/ω/α节点。原预算按origin+cell.end≤1030精确判定，tick600不计成功；整个连续机会不等于可达窗口、完整39/42、真实UAV或接触。

## 连续误差

每轴e=f−μ。仿射轴x/y/yaw的M4/M5/M6=0。谐波轴M_k=max_retained(cap·max|ω_leaf|^k)+sqrt_up(c_mu²+d_mu²)|w_mu|^k，k=4/5/6；原cap/坐标尺度不变。锚点μ使用已验向外Interval在精确origin+tau包围，不假定浮点origin+tau相同；e锚=[L−μ_hi−PAD,U−μ_lo+PAD]，PAD沿用2e−10仅数值裕量，不缩原噪声或误差集。

复用CONTACT_HARMONIC_CONTINUOUS_ENVELOPE已验的e五次、e'三次、e''线性Hermite及M6/M5/M4积分余项。前.25s用(.05,.25)锚，含[0,.05]有证明短外插，其余用(.25,1)。每个权重用精确Fraction Bernstein范围，四角乘积/求和及全cell余项，禁止以采样或微分未知ξ余项当连续证明。所有0..1闭cell首尾连接。

四球：η_i,j=maxabs(error interval)+PAD；位置/速度为三轴η的平方和向上根，姿态Ση_ψ/r/p,0；角速度Ση_angle,1+(Rdot_mu_max+Pdot_mu_max)η_ψ,0+Pdot_mu_max η_r,0+PAD，各nominal rate_max=|b|+A_mu|w|。保留六通道/时间导数信息，不把四球乘积说成原联合集。

## 一般yaw的整个cell理想脚点

R=L Rz(ψ)Rx(r)Ry(p)，L=diag(1,−1,−1)，n=R ez=[cosψ sinp+sinψ sinr cosp,−sinψ sinp+cosψ sinr cosp,−cosr cosp]。对foot a=(x,y,.005)，x=±.125、y=±.132，q_j=(∂n/∂θ_j)^T R a可化简为q_ψ=x sinr+y sinp cosr，q_r=−y cosp，q_p=x。由R^T各旋转轴与ez叉积可得；脚高项因∂n⊥n而消去，不得误加yaw0假设。

若UAV精确跟踪同一μ，则相对真实deck的foot gap误差的一阶为−n^Tδp+q^Tδθ；高阶≤|a|(Σ|δθ|)²/2+(Σ|δθ|)||δp||。对整个cell用解析μ参数的向外三角区间得到n/q范围，与误差有理区间相乘并加上述余项/PAD，四足取最大。该预算覆盖整个cell，不能用节点球代替。这个理想跟踪条件不证明实际UAV可跟踪，亦非全部接触约束或触地合同。

## 验收与下一门

先测旧Hermite/独立线性系统权重、一般yaw几何与独立矩阵差分、闭区间/短外插/时间相加、非有限/空输入拒绝、无LP调用、node导数与四球。冻结后只同原20全部4,000cell/4,020node；独立Fraction重建所有导数cap、锚、Hermite/Bernstein及球，独立interval/70位核μ/几何/全部node（含精确origin+tau），不调用新生产者。之后仅development GT节点+内部共8,020点：18原生字段、4球、理想gap均须无违反，回归采样不承担连续证明。五scene原预算内是否有完整cell<5mm如实报告，不改cell/阈值搜索。相关旧/父测试、冷源/数据字节重放及全部日志/退出/成本/实际恢复完成后交付本模块；H0，完整相对/执行/时限、可达控制窗口与整个Goal仍独立验收。
