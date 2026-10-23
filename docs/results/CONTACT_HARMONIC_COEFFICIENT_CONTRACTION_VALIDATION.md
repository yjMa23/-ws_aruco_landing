# 一遍系数乘积认证收缩：数学验证

2026-10-18，RUN `build/contact_harmonic_coefficient_contraction_20261018`。理论/构建、原20输入/父证明/源合同先冻结，数学检查先于实现复现缺失入口，再实现固定每叶phase1+四个系数支持的一遍收缩；不搜索参数/新seed或读GT选模。原输入、连续频率覆盖、噪声、PAD、5mm/Tc/50ms与所有旧球/失败保持。

原20例已全部完整、操作通过，driver exit0，批次342.854561s（外层343.068210s）。所有phase/系数对偶、提升乘积box/幅值和新支持落盘、冻结/封存后逐成员实际恢复，freeze exit0。数学4、独立损坏证据3、故障2项通过；故障检查覆盖原阈值以下的矛盾保守回退和后续LP错误保留已处理叶/通道。相关状态旋转5与完整forecast字段4项通过；Git HEAD、已有dirty源/stream输入和空staged状态保持，diff check通过。未新全仓构建。

候选静态600/50ms位置球4.087542mm、姿态球.003679242rad，理想零执行误差充分gap预算4.756658mm；250ms/1s仍5.940805/7.899892mm，不能称完整接触提前量通过。该600前缀在原30s任务末尾，预测只为模块证据，未延长原任务预算。部分combined/constant的1s理想预算也降至5mm内，均未证明实际可达窗口或冲击/驻留。

每case更新mean51.727395s、max158.430345s，20/20超50ms。完整原始输入/更新/序列化/到结果写前样本及mean/P95/P99/max/miss见`raw_timing_ledger.json`；明确不含父识别、像素、窗口/NMPC、命令采用及plant，不能称完整deadline验收。

原同一实际reader已自然结束，exit0、972.536010s。20例/60项名义字段/GT四球通过，新增认证排除522叶、保留26808个收缩叶、保守回退0；最大future算术6.89339544544055e-14。父状态旋转另排除488叶，合计覆盖原27818保留叶，未删除未认证区间。新导出球乘积43个认证空/17个未决，旧50个反例原样保留，未决不称实际窗口。最终报告SHA7fdbf258e38dd020a780b7dc152efe0655015d79c2ac2c8cb309236d455e30ad；源码/20输出/证明/最终生命周期均封存实际恢复。原reader session2259已终止，不再poll或重启；旧process checkpoint及PENDING索引是历史快照。本门仅为数学/开发覆盖通过，H0、完整提前量/源/执行/50ms资格仍未通过。

复现见[构建](../guides/CONTACT_HARMONIC_COEFFICIENT_CONTRACTION_BUILD.md)，完整原始数据、源码、命令/log/退出码、恢复链及当前状态见[证据索引](CONTACT_HARMONIC_COEFFICIENT_CONTRACTION_EVIDENCE_INDEX.json)。H0、landing_success=null、完整Goal ACTIVE；新cal/test/controller/plant未启动，无stage/commit/push。
