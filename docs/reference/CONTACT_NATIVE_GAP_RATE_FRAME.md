# 固定source NED角速度球到deck坐标的输入修复

2026-10-19，完整算法执行前。旧core的deck_error.angular_velocity_radps定义为deck坐标误差球，而parent连续源第四球是NED空间角速度误差。第一次/坐标修订的夹具直接复制了第四球，遗漏原ContactPredictionGuard::convert已有的旋转误差项。原aligned_inputs/源码和实际断言exit1完整保留；这只是构造夹具错误，未进入完整收紧/NMPC/控制执行。

按原守卫同一推导，若||δΩ_NED||≤ρΩ、SO3误差≤ρR，则||ω_true_deck−ω_mean_deck||≤ρΩ+2sin(min(π,ρR)/2)||Ω_mean_NED||。最后另加原数值PAD=2e−10，用于存储投影/单位四元数归一化舍入；独立输入读者必须验证实际投影残差小于此PAD，否则拒绝。计算用已验Interval向外。source四球原数据不改；夹具第三/第四坐标类型转换只会扩大消费球，不改变噪声或任何物理门/运动包络。若因此不满足原whole motion envelope则由原core拒绝，不扩大包络制造通过。

最终输入为frame_inputs，仍固定原8020时刻+20增高5m+20 clock1ms=8060。此前data与aligned_inputs保留作生成历史，不能当最终验证数据。新增普通frame转换用例后冻结最终输入；只核资格报告SHA，不消费GT/profile字段。H0，未改变保护中的任何生产guard源码。
