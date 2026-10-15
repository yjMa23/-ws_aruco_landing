# 连续接触前路径覆盖与终端时间区间

日期2026-10-11；编码前冻结。数据流：独立prediction packet → 已验ContactPredictionGuard → 两端接触集合 → 连续路径cell曲率界/控制左右极限 → terminal time set → 后续reachability/witness/四态任务。只实现显式known-synthetic offline数学，不发布控制/推进plant；runtime/joint/execution资格仍EMPTY，不能称真实安全概率、实际触地或完整窗口方案。

## 输入、输出、时间与假设

新ContactApproachCoverage消费一个已ingest的guard及plan。plan包含完整[begin,end]、同一now、entry实际控制均值及推力/rate误差球、每cell的left/right ContactPredictionUse、positive hold_sequence及一个terminal Use。最多256 cells，每cell正时长≤原名义dt=.05s。cell两端interval为零宽point，源index必须存在；整段end必须等于terminal.interval_end，terminal anchor必须是最后一次held-control中的一个已见端点，其完整时间支持不可跨控制切换。所有source epoch/clock/generation/sequence与now相同，时钟/contact phase误差半径整段一致；调用已验guard拒绝H0/stale/OOD/全部suffix异常，不增加H tolerance。

该phase误差表示整段保持的共同时间映射/接触相位偏差及同偏移的ZOH schedule，不允许任意变化的clock offset或各cell独立抖动；后者未资格化并需要新执行模型。cell解析保守时长取outward(b-a+tau_left+tau_right)，tau为guard.prepare实际返回的time_error_s，完整包含共同clock/contact phase及已匹配anchor差额；anchor完全一致时退化为outward(b-a+2*(dclock+dcontact))。跨控制边界必须分别给前一控制left-limit与下一控制right-limit，actual state连续、source node相同，hold_sequence不跳号。单cell内current/previous均值和控制球不变；同hold所有控制/previous/radius完全一致。新hold的previous等于上一held current，previous球不小于上一current球；首previous与entry同样绑定。全plan物理参数/evidence固定，同一source；任何hole/overlap/reorder、缺边界或伪造history拒绝，不由迟滞救援。

均值端点还必须满足已验TerminalNominalModel::rk4_step(left,u,h)到right的p/v/rotation差≤1e-10（沿现独立ZOH对照预算，记录实际差），仅验证名义mean一致性，不是已校准真实执行或正式浮点积分证书；输入joint deterministic球与whole运动界由显式offline协议提供。位置COM NED、姿态FRD/deck-up→NED、body rate FRD，geometry与物理参数冻结synthetic。当前ideal-rate/constant held推力和body-rate球；实际PX4/lag不在资格范围。

结果保存每cell39维下界、逐项全路径min、完整terminal42下界、valid/path_feasible/terminal_feasible及拒绝原因/索引。valid仅计算/覆盖合法，负或数值未分辨margin不能当feasible；失败全部NaN/无partial payload，never command/COMMIT。runtime_qualified与formal_roundoff_qualified永远false。guard prepare可能latch clock故障，其他预检无控制副作用。代码不用lifecycle阶段代号。

## 连续路径二阶界推导

每足a=r_Bi-r_BG。r=p_G+R_B a-p_D，rho=R_D^T r。运动界[V,A,W,B]均非负有限并覆盖整cell/time支持（同旧point输入）；两端prepare返回完整误差与point下界。current控制实际是同一ZOH ball draw。mean acceleration a0=g e3-R_B e3 T/m；UAV acceleration界必须覆盖下列更小的物理充分上界：

```
A_required=min(g+(T+rT)/m,
 ||a0||+rT/m+(T+rT)/m*min(2,theta_left+W_U*h))
```

theta_left包含guard传播的orientation球。UAV V必须≥max(||v_L||+r_vL,||v_R||+r_vR)+A_U*h/2，W必须≥||omega_mean||+最大的扩展rate球；不提高冻结envelope救援异常。deck bounds复用packet，known-synthetic协议需独立验证whole解析界，point必要一致性不冒充真实资格。

```
S=V_U+V_D+W_U*||a||
R=max(||rho_L||+delta_rho_L,||rho_R||+delta_rho_R)+S*h/2
M=(B_D+W_D^2)*R+2*W_D*S+A_U+A_D+(B_U+W_U^2)*||a||
```

由rho''=RD^T r''-2 omega_D×RD^T r'-alpha_D×rho+omega_D×(omega_D×rho)，每坐标|rho''|≤M。对两端真实rho的线性插值误差≤M h²/8，所以四足gap/±footprint的normalized margin下界为min(两端robust下界)-M h²/(8 scale)，scale依原[.2,L,L,W,W]，不改阈值。

控制box/slew在同一held-control及previous ball下恒定，取两端point下界min；switch双侧各自检查。path attitude用SO3 triangle和最近端点：theta_upper=min(pi,max(theta_L,theta_R)+(W_U+W_D)*h/2)，再按原2pi/3门；真实单位rotation的quaternion norm两门为.75/1.25，并取min端点旧下界，不放宽。terminal完整contact时域直接调用guard→旧point时间传播，不借path端点PASS推断terminal。

## 数值边界和验收

新正项加/乘/平方根、h构造、M与budget采用nextafter outward，最终下界向负方向取nextafter；要求IEEE binary64、FE_TONEAREST且无FAST_MATH，否则拒绝。固定数值余量沿现有1e-9+2e-12*abs(lower)，再保守扣减，新feasible仍须超过原同分辨门；不改变旧point/solver代码。独立Decimal/高精度参考验证新正项/时间算术包络。旧SO3/Eigen/point libm、积分均值对照预算没有形式化总误差证明，formal_roundoff_qualified必须false；这项不能由新outward helpers或抽样通过自动消失。完成的是连续NUMERICAL_ENVELOPE与覆盖实现，下一步formal primitive域证明/资格及完整witness仍待验。

GTest必须覆盖：正常完整路径/接触区间、两端PASS中间穿透、hole/overlap/nextafter缺口、错误左右极限/hold跳号/previous首控制、端点名义dynamics伪造、state/physics/source混用、H0/stale/clock/reset、terminal跨控制/缺anchor/nonzero时间误差、负值保留/NaN无partial、所有误差/运动界增大不能放宽、bounded容量/非法round mode/overflow。原point12和prediction25回归；新安全package审计后全C++测试。

独立NumPy接触参考不调用C++模型，复核全部cell下界/aggregate/terminal；随机joint error球与连续ZOH/analytic deck稠密内部样本仅是开发支配检查，不称概率。只读旧六场景/四消融actual完整控制时段（含原A-CP失败前缀/INFEASIBLE零command），及原candidate后缀：所有新拒绝保留，包括原strict H66。actual源fixture用原episode时间/左右极限；wire absolute-double映射产生的误差显式加入状态/deck球，原time与hash保存，不能把原输入文件改成新PASS。新source whole forecast origin固定于本次显式synthetic witness origin，不冒称原live predictor。不得把新actual envelope叫新闭环，new solve/command/plant=0。

验收门保持abs1e-9+rel2e-12逐项、dominance1e-10、mean RK4 closure1e-10；新失败输出全部归档，无阈值/步骤搜索救援。先新standalone独立构建/全部门，再关联包级、保护检查与文档同步。仅在全部真实证据具备后记新模块完成；GOAL仍需reachability、window/four-state/full新offline链、冻结baseline公平评价和获授权真实接口/contact。

### Terminal与已验证anchor集合绑定补充（实现前）

terminal的p/v/SO3执行球必须不小于其匹配witness端点的球；terminal UAV motion界必须逐项覆盖与contact时间集相交的最后hold cells界，不能从同mean偷偷换成更小半径/运动界获得PASS。新outward add/mul对已知零操作数使用精确恒等式；nonzero下溢仍向上nextafter，不把真小正值当零。

### 新scalar envelope的可独立审计半径（精度实现前）

为使M/h的新正项能用Decimal直接审计，不依赖浮点旋转矩阵乘法来计算R，实现采用更直接的充分界：

```
R_L=||p_GL-p_DL||+||a||+r_pUL_expanded+r_pDL_expanded
R_R=||p_GR-p_DR||+||a||+r_pUR_expanded+r_pDR_expanded
R=max(R_L,R_R)+S*h/2
```

真实body rotation保持arm范数，位置误差用已有guard time-expanded球，故该三角界无需orientation乘法（姿态不确定性仍完整进入两端point margins）。norm difference逐坐标减法的绝对值向上nextafter，非零项平方/累加/sqrt均outward；相等向量差严格0。arm同样从原foot/BG输入作outward norm difference。该更直接界可比原rho+delta表达更保守；不改任何源数据或物理门。Decimal以输入binary64的精确十进制值算h与M并严格检查C++上界不小于参考，point/libm整体仍无形式化资格。原单测源与首次结果保留，后续重新跑全module/independent/history/package，无删除失败。
