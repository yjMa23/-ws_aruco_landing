# 联合间隙数学夹具的坐标与时间细化

2026-10-19，完整收紧执行前。原始8020固定时刻和20抬高5m夹具首次抽取已保留，尚未作为完整算法验证输入。复核时补齐coasting→NED的最后加法/参考漂移舍入项；这不是修改预测/噪声/旧球，而是把误差中心绑定到实际存储的world mean。

若f_C(t)−μ_C(t)∈E_C，g(t)=p_first+v_first(t−t_first)，存储world mean为p_hat，则world误差为E_C+[μ_C(t)+g(t)−p_hat]。用已验Interval、精确F(origin)+F(tau)外包右项，不能只平移mean忽略参考时钟。角误差同样加μ_angle_exact−stored_angle。新clock/addition两个普通独立用例验证不可表示的加法；初始生成器及全部初始输入不覆盖。

新aligned_inputs仍含原8020构造对齐状态、20抬高5m的拒绝检查，额外对20例固定tau=.05加time_error=.001s的边界检查，共8060。选择在执行前固定，不按结果删/调；8020是主要source时刻数，其它40是明确额外数学案例，均不是执行轨迹或新的传感器噪声。合成几何固定引用原synthetic参数mass1.5kg/gravity9.81/rBG=(.02,−.01,.03)m/rBC=(0,0,.227)m，构造COM按同一原rBC−rBG，不更改C++参数。推力固定mg、法向速度−.01m/s、实际previous同当前仅用于数学I/O，不把它称为命令交接或真实控制可行。

source快照subset逐字段对回父20的curves、200cell的原六通道值误差及四球、201原节点mean/job/时钟，再冻结。报告/资格SHA只作来源核对，不消费GT/profile字段。完整source/dynamics/实际controller/heldout和50ms依然独立验收。
