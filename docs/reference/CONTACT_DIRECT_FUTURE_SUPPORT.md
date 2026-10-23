# 原193的150/160ms直接未来支持诊断

2026-10-23，编码前合同。父检查点0aad33c；这是新的点时必要诊断，不恢复已停止的K=6/三段、逐叶合并或solver搜索，不生成连续窗/源/controller资格。

## 问题、输入与时间

只使用原development第193帧、275活叶的完整当前矩阵及单位盒、原RHS revision、噪声/频率/物理先验、共同二次参考。完整行物理来源继承CONTACT_DIRECTION_MATCHED_SUPPORT的逐bit重建与独立105486行证明，不能只校SHA就声称重新证明物理。输入冻结models/matrices/snapshot/leaf_contexts及父数学/link/windows报告。原输入与失败不改。

固定两个点τ=0.150、0.160秒，t=origin+τ，origin=1009.65秒，各轴current_time及参考须与原snapshot严格相同；计算以binary64输入代表的精确实数和向外区间为准，不能先把绝对时间加法舍入为单一double再查询。elapsed=t−curve.reference，s=t−spec.reference。只接受age=0、原30秒任务内、有限有序有效输入。位置单位m，角度rad，导数对秒。

## 直接方向与支持证书

本诊断仅需脚点预算消费的d0；不增加v/a支持查询或四球资格。对原每叶l、d=0，复用fixed_leaf::basis_direction(spec,s,d)的原物理基系数。令g_d(s)为其解析基，q_j=mid(g_j scale_j)，舍入外界ε_q=Σsup|g_j scale_j−q_j|。保留原频率展开余项R_d=amplitude·radius²·F_d(|s|)/2，其中F_0=x²、F_1=2x+3x²、F_2=2+12x+9x²，及原query数值余量2e−10。第七维在此方向为0也必须保留，所有物理行/box仍参与LP。

对σ=±1求h_l(σq)=max{σqᵀz:Az≤b,|z|∞≤1}。固定复用已经安装且前轮冻结的HiGHS双单纯形发现配置：presolve=false、maxiter=100、两feasibility tolerance=1e−9、无fallback/seed/profile/精度搜索。每个实际raw完整保留；任意负dual（包括微负）即拒绝，不截负、不转移别的方向证书、不重跑该查询。

非负λ给U=bᵀλ+||σq−Aᵀλ||₁。独立Fraction读者重新检查全部原行与box上的精确可行点，取得L≤h；必须U−L≤1e−7 max(1,|L|)，不放宽原门。独立读者另以80位区间三角公式检查q的系数误差、原频率余项与query pad；只复用support证书检查器，不调用LP或生产者方向函数。

名义参考m_0=p+v·elapsed+a·elapsed²/2，m_1=v+a·elapsed，m_2=a。同原有offset只进入d0。每叶signed误差上界为E_l,d,σ=U_l,d,σ+ε_q+R_d+2e−10+sup σ(offset_d−m_d)，逐项向外。轴并集为[−max_l E_l,d,−,max_l E_l,d,+]，所有275叶必须齐全，禁止筛叶、改中心或收缩旧球。为判断LP误差影响另报告把U换成其已证L所得的诊断数值；该内侧数值不是物理安全外界或物理不可行证明。

点几何复用原脚点5mm预算公式、原脚臂/名义角/2e−10余量和原rate界，t点取退化区间。独立80位区间读者核验原脚点预算；不把相邻cell范围冒充点值。分别报告同τ所在原已证cell、直接点budget、全部6个d0误差通道及padding。原cell与点覆盖范围不同，只用于定位保守性，不能报连续窗改善。

## 预冻结验收、成本与停止

固定1100=2×275×2查询、2点几何；无GT。矩阵/版本/时间/方向/pad/全部支持紧致性/几何必须全过，任何缺失、非有限、乱序、旧版本、solver失败或负dual均FAIL且停止此诊断，不参数搜索补救。必要改善门为两点完整原脚点预算均严格<0.005m，且τ=.160点相对原覆盖cell31的预算改善至少1e−6m。未过即停止推广此直接方向候选，不接整源/新cal/test；结论限于当前原集合与该外包，不能推物理不可能。通过才另冻全连续构造、覆盖[0,.160]且50ms后至少Tc100ms的协议，不能以两个点代替该证明。

保存进程启动/依赖导入、初始化读入/校验、方向、所有LP、证书、并集、必要编码/实际输出、独立检查wall与失败样本。此离线oracle成本不称完整因果源；50ms周期、真实发布/交接/命令采用与NMPC/plant链路未评估，H_s=0，source/完整goal=false。原初态/30s/5mm/Tc/39/42/solver验收及离线边界全部保持。
