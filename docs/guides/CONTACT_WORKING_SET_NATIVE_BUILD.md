# 完整P认证的有限原生约束生成构建

先读CONTACT_WORKING_SET_NATIVE，理论与本说明在实现前冻结。新增test/contact_working_set_native_offline，复用原native_support::solve、positive_dual::purify、WitnessBank验证和Interval；不改共享solver/旧QuerySlot/旧安全源，不新增依赖或QP内存管理层。

先冻结HEAD、合同、原诊断成本表/完整193pre/post P及原输入/失败/基线/CSV保护清单。C++不可变P Session只保留本P的原行索引，固定8次、每次至多n违反行、一回完整fallback。全部子问题原始native结果和原行映射必须保留，成功不授strict/source资格；原始失败/负权/nonfinite/超时锁存，后续调用拒绝。若需扩大或改变预算，当前候选先STOP，不能参数搜索。

先写2/7维盒/斜面约束、工作LP上界即使primal违反全P仍合法、同P连续不同q、全P扫描、原row-index/box残差、原full fallback、status失败与锁存、nonfinite/异常/陈旧/回退时钟/错版本/舍入环境/CPU期限测试。有限可行例与原native全P求解对照仅作小单元，不重复实际193；不可通过mock跳过原失败。独立Fraction/80位按实际输出原行/全残差核，真实失败夹具进git。

两个空build/完整源码复制完成普通C++/Python异常与相关旧证书/源安全/原791回归，随后事前冻结ELF/全部库/输入/命令/读者。固定原12分区一次必要193：1088pre-cap系数+1100固定post-cap位置、完整200cell/同参考窗口、必要紧致/完整核50ms及所有原native/回退次数，未执行量null。必要门失败STOP，不盲接源/cal/test；通过仅允许随后实际posterior-only及完整因果源集成。所有初始化更新重捕获/全部业务及输出完整50ms另测，不把静态快/子核快称源实时。

依赖均为原C++17/GCC11.4、CMake3.22、GTest1.11、Eigen3、nlohmann_json3.10.5、已固定acados中的HPIPM/BLASFEO，Python3.10/NumPy1.21.5/mpmath1.3.0；原前缀/库SHA随证据固定，无新安装/升级。实现后补精确构建与证明读取命令。每模块同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS与VALIDATION/EVIDENCE_INDEX，按已验收里程碑精确本地提交，不push或删除证据；完整离线未完成。
