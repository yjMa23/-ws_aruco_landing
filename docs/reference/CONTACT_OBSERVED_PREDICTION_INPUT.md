# 封存观测预测的连续集合离线桥

日期：2026-10-12。编码前合同。此模块仅消费已封存的995个prospective episode，不修改估计器、噪声、参数选择、资格球或原FAIL。新DTO尚未接入共享guard、window、candidate和common；本模块不产生命令、不推进plant。

## 输入、假设和输出

输入为原observations.csv、predictions.csv、origin_gate.csv、episodes.csv、config.json、calibration_artifact.json和qualification.json。必须匹配封存manifest SHA、通过qualification且scope恰为SIMULATION_STATISTICAL_EPISODE_GRID / EPISODE_SUPPORTED_ORIGIN_GRID_ALL_FOUR_CHANNELS。不能重标KnownSyntheticDeterministic，也不能凭artifact字符串宣称资格。格点四渠道联合事件来自独立99cal/100test与冻结rank99；本模块不重新拟合或使用新test选择模型。

帧为LocalNED，p/v/a单位m、m/s、m/s²；q是deck-up→NED，omega/alpha是NED rad/s、rad/s²。exact image-time simulated UAV odometry、原五canonical固定profile、原噪声/丢帧分布、20Hz、每episode30s是适用条件。当前状态域必须显式标记canonical simulation distribution，未知/OOD、错帧、非有限、非单位q、过期或unsupported都保留拒绝和H=0，不提供可消费dense payload。

全995原预测逐origin流式检查完整21点/invalid单行及冻结gate，原CSV只读。完整导出预先固定为每canonical scene最小test seed；选择只依赖身份，不读取误差、coverage或控制结果。selected observations/coarse predictions按原行逐字节导出，全部601个origin均保留。packet epoch按五个固定scene身份1..5，sequence=tick+1；observation/origin/publish/receive同synthetic时钟，supported observation_age=0，time=1000+.05tick。source SHA及qualification SHA保存在packet metadata，协议SHA另存封存manifest。

输出packets.csv记录上述身份、scope、H、supported/rejection、source SHA、whole-motion envelope和无状态副作用。dense.csv每个合格origin201点(tau=0:.005:1)，端点endpoints.csv保留每个origin全部20个一般候选(tau=.05:.05:1)，按相同四球输入给出必要robust gap空集原因；所有拒绝origin也保留20行H0。DTO仅称OFFLINE_SIMULATION_JOINT_CONTINUOUS_DERIVATION_UNCONSUMED；grid证书仍标continuous_time_qualified=false，本桥独立报告条件连续传播证明，real_H=0、runtime=false、execution=false。

## 同一观测估计mean的重建

原DeckMotionEstimator::predict实际每.05s逐步左乘Exp((omega_j+.5alpha*h)h)*q_j并normalize；非共轴omega/alpha时不能替换成单一Exp(omega_0*t+.5alpha*t²)*q_0。桥在每个原格点左端j锚定，delta=tau-jh：

```
p(t)=p_j+v_j delta+.5 a_j delta²
v(t)=v_j+a_j delta
q(t)=Exp(omega_j delta+.5 alpha_j delta²) q_j
omega(t)=omega_j+alpha_j delta
```

这与实际原21格点一致，SO3按原.05s分段连续。a/alpha在完整origin应恒定。输入逐值与下一原格点匹配预算1e-12(四元数按同号元素)，超预算拒绝；原coarse时刻直接保留原mean和原四球，不缩球。不调用GT填dense，也不重新估计。小角Exp沿原估计器分支。每cell实际重建终点与原right节点的p/v/omega欧氏偏差及SO3测地偏差分别计入该right端点的内部传播球；不能用每coeff预算冒充SO3预算。另2e-12是本实现数值表示检验预算，非真实物理误差或形式化libm舍入证明。格点原球仍不变。

## 从格点联合事件到整个区间

已声明全时域真实运动上界V=2m/s、A=5m/s²、W=3rad/s、B=1rad/s²，已独立解析核验canonical全时域origin上界(V,A,W,B)：static=(0,0,0,0)，constant=(.158113883008419,0,0,0)，heave=(.009,.0054,0,0)，rollpitch=(0,0,.020353861818091,.009681617807188)，combined=(.104522724801834,.0025,.013270529221331,.005716780991017)。true omega_N=[r',−cos(r)p',−sin(r)p']，|alpha_N|²=r''²+p''²+(r'p')²；不遗漏角加速度交叉项。这些是origin运动界，不是material/contact point界。mean及传播球也须通过保守whole-set包含检查：|v_mean|+r_v≤V、|a_mean|≤A、|omega_mean|+r_w+2sin(r_R/2)|omega_mean|≤W、|alpha_mean|≤B；任一点不满足便标OOD/H0，不缩球救援；这是集合表示的保守域门，不是真实profile可行性的必要条件。whole-motion界是模拟profile条件，不是从GT插值获得或真实资格。

令h=.05，左/右距离dL,dR≥0且dL+dR=h；coarse半径为rLc、rRc；以下内部传播右端rRc先分别加实际右锚p/v/SO3/omega中心偏差，原格点仍直接保留原半径。对位置误差e=p_true-p_mean，|e''|≤A+|a_mean|，端点二阶插值余项给出：

```
r_p(t)=(dR*r_Lp+dL*r_Rp)/h + .5*(A+|a_mean|)*dL*dR
r_v(t)=min(r_Lv+(A+|a_mean|)*dL, r_Rv+(A+|a_mean|)*dR)
r_w(t)=min(r_Lw+(B+|alpha_mean|)*dL, r_Rw+(B+|alpha_mean|)*dR)
```

SO3使用测地三角不等式。phi(delta)=omega_j delta+.5alpha_j delta²，spatial derivative是J_left(phi)phi'，J_left在SO3的operator norm≤1：沿phi轴奇异值1，垂直轴为|2sin(|phi|/2)/|phi||≤1。因此mean角路程≤∫|omega_j+alpha_j s|ds，不把reported omega当q的准确导数。用凸范数梯形上界L(a,b)=(b-a)(|omega_j+alpha_j*a|+|omega_j+alpha_j*b|)/2：

```
r_R(t)=min(r_LR+W*dL+L(0,dL), r_RR+W*dR+L(dL,h))
```

数值误差预算只增大offgrid球；orientation超pi拒绝。端点球保留原值，内部min可能比某侧原球小，但它由两个端点事件和whole-motion界证明，不能据test残差调小。上述公式对整个实数区间成立，201点仅是可消费离散表示，不能把201数值检验当连续证明。概率仍是原格点事件经确定性蕴含传播的模拟episode边际覆盖，不是给定状态的安全概率、真实概率或闭环执行资格。

## 一般endpoint与必要空集

每合格packet保留全部20个真实future endpoint；不预选固定终端T或用GT筛选。原四足physical terminal gap为[0,.010]m。位置球沿任意单位deck normal含±rho，因此同时鲁棒满足足间隙至少要求g_mean≥rho且g_mean≤.010-rho，必要条件2rho≤.010。原21格点位置球最小.05199825531284588m>5mm，故本表示的鲁棒捕获集为空；endpoint标ROBUST_GAP_NECESSARY_SET_EMPTY，不能宣称真实物理机会不存在。未连接窗口/控制器前全部consumer状态为UNCONSUMED，不生成witness或COMMIT。

## 验收

隔离Release构建C++17/Eigen/GTest；普通C++测试覆盖分段Exp、p/v球传播、同packet确定性与stateadvance=0、NaN/Inf、stale、unknown artifact、OOD、full suffix/coarse mismatch和H边界。独立Python不导入桥数学helper，重算selected全mean/球/端点并用独立canonical解析truth仅作offgrid评价，记录所有错误与拒绝而不回调界。源未来修改因果检查须保持更早packet数据完全相同；未来数据自身异常必须被拒绝。全995origin检查、原文件SHA、原282/420 FAIL证据不变和新source/raw/archive成员SHA均保留命令、退出码、日志。
