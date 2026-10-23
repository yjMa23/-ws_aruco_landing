# Bernstein联合支持核构建顺序

编码前先读CONTACT_BERNSTEIN_JOINT_SUPPORT、当前无损日志VALIDATION/EVIDENCE_INDEX及原194数学/GT资格。不得编辑正在完整数学重放的frozen_source/原始decoded。使用原C++17、GTest、nlohmann_json、Interval及native_support::certify，沿用已经封存HPIPM/BLASFEO，不增加依赖或后端调用。

1. 新test-only contact_bernstein_support_offline目录，只实现控制点支持证书、幂基到控制点和完整子区间范围三项数学函数。输入行n≤7/m≤7、控制点数1..8；任意M只产生候选，真正支持由原证书函数承担。旧库/默认出口不改。新增中文Doxygen公开I/O、异常、副作用与坐标/时间边界。
2. 先写GTest，再实现；包括2维p/v关联约束、全部顶点、n=7角点、区间/负上界/零行/degree0与7/点和端点/病态变换、舍入模式/溢出/非法shape。与所链接旧native_support测试共同运行，保留全部失败。运行临时目录放有空间的磁盘，日志/命令/exit保存在新RUN。
3. 冻结源码/ELF/输入，导出每个区间控制点、真实λ/q0/pad/base bound/最终系数及子区间范围。独立Python Fraction自行解小维顶点、幂基系统和de Casteljau，逐个重核所有新证书与全子区间。为hash正确但数学错误的结果留下拒绝测试。
4. 上述核通过后再写因果194构造器：读取原完整raw建立各轴/leaf/generation的稳定行池和RHS版本，逐当前proof提取选中行/已授权cap/原spec，不读GT。所有活叶/证书数量均从真实输入统计，不预设数量。按理论固定K=6与三分析段，保留所有叶和不可用原因。实际证明绑定raw/当前记录/行索引与b，独立核验高阶方向/频率余项/控制点和完整200cell，之后才做GT。
5. 保存同一二次参考下旧Taylor/新支持的四球、各脚点/原5mm理想区间、实际旧source延迟条件诊断、生成全过程成本。无收益即停止该原型并保存，不调整参数到通过。有收益才另写source出口/版本/完整时限接线及测试合同，后续仍必须真正闭环到接触，并完成新cal/test、未见controller和公平矩阵。
6. 仅封存的源码/vendor在新目录重复构建/重放；真实恢复数据核SHA后才回收自身成功重复副本。同步SYSTEM/NEXT/HANDOFF和复现/证据索引。完整数学、scope及实际恢复未完成前不称模块交付；完整离线未完成不称GOAL ACHIEVED。本轮无stage/commit/push，无SITL/在线/实机。
