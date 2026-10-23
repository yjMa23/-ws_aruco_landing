# 因果源成本诊断结果

2026-10-19，纯开发诊断。未改变预测数值算法、物理集合、噪声或任何原门，未注册源、未生成cal/test/controller。原完整3005数学和GT已另行通过，但完整源时限仍FAIL/H0。

使用已资格的原194帧额外前缀、冻结库源码和原HPIPM/BLASFEO；GCC11.4/CMake3.22.1 Release仅增加-pg构建链接，GNU gprof2.38。源未改写，原普通ELF保留。profile194_actual退出0/15.922s；37112条非计算时间字面逐条相同，H_s与物理时钟不屏蔽。gmon.out非空，完整flat与callgraph分别成功解析/退出0。

以下为插桩ELF中采样的self时间/占比，不是完整进程wall占比或WCET，不把不同层级的total/self相加：

| 地址归因区域 | self采样s | self采样占比 |
|---|---:|---:|
| Session::support_impl | .83 | 15.51% |
| QuerySlot::Support::support | .74 | 13.83% |
| Eigen FullPivLU compute | .50 | 9.35% |
| Eigen inverse solve | .30 | 5.61% |
| native原行certify | .25 | 4.67% |
| basis row构造 | .23 | 4.30% |
| 数字序列化digit_gen | .20 | 3.74% |
| factorial | .19 | 3.55% |
| Axis观测RHS构造 | .19 | 3.55% |

外部动态库、内联/符号归因和同步I/O未由这些采样完全区分。support调用图的cycle/合并次数与producer实际计数不同，不能把图中的2889482当真实查询次数或据此断言实际递归；独立解析同一普通前缀的producer计数为预测550164+构造额外1106=551270次QuerySlot支持调用。完整原始报告及该对照收据保留。

另用原普通ELF逐字复制重放相同194帧，仍37112条非时间记录相同。标准resource差分记录子进程user12.273982s+system.095015s，父读者/压缩CPU12.355248498s，wrapper wall15.139571217s，子进程峰值RSS69892kB。子进程CPU包含其外部库；wall-CPU不是纯压缩等待，也可能含调度/输入/输出等待。该结果同时显示实际数值计算和记录路径均有成本，不能只关统计或换CPU时间就宣称50ms通过。

两份新clock流均已从原prefix base+各自字面overlay实际写出/fsync/重读校SHA；成功恢复临时副本核验后回收，原base/overlay/gmon/全部报告保留。初版理论随后补充CPU观察；其原字节已按运行前协议SHA精确封存在frozen_pre_cpu_contract，当前补充文档与历史版本分开，不伪改运行前身份。

本诊断与原完整数学/后置GT或冷重放有部分背景并行，不能做性能优劣统计；没有实际控制/plant或上游计时。证据位于contact_source_cost_profile_20261019、contact_source_io_profile_20261019，并在CONTACT_POSTERIOR_PRODUCT_SUPPORT_EVIDENCE_INDEX与闭合bundle中索引。下一实现优先减少同一后验的重复未来支持查询，同时保持原物理覆盖和余项；初始化、真实可达窗口与全流程时限仍需实际验收。
