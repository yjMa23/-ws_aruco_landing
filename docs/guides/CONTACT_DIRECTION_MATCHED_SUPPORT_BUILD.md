# 原193方向匹配支持构建与验证

先读CONTACT_DIRECTION_MATCHED_SUPPORT。2026-10-23检查点2608a82已按授权精确本地提交562文件；不push，不清理证据。

1. 新RUN使用build/contact_direction_matched_support_20261023，全部创建式输出，保留原输入和失败。先保存输入SHA、协议、工具/库版本、分支HEAD、源码SHA和全部命令/退出/日志。Python3、现有numpy/mpmath只用于数据与读者；C++17/Eigen3/nlohmann_json/GTest及原pinned HPIPM/BLASFEO，不新增依赖。
2. 在test/contact_direction_support_offline新建离线导出器，复用原FixedLeaf/basis_direction/Interval构建实际完整A/b，逐事件重放bootstrap/append/RHS版本。读取frames194和原journal，逐bit校已发表子集。输出每叶完整矩阵、原元数据及哈希；不改共享数学、生产控制器或旧源码。
3. 用原power_native输出得到固定新方向（不重构power，不运行旧实验）。首屏包括原x仿射非端点和其它五轴代表。直接调用原native_support::solve，原始负dual拒绝；保存q区间、中点、不确定性补偿、additive与完整原始结果。独立Fraction读者核非负/残差外界/完整行/可行顶点及gap，首屏不过则停止。
4. 首屏通过后一次完整固定查询，随后复用原聚合/range/geometry及窗口重建函数，读取新证书而非旧变换。独立读者核全部控制点/全部200cell与原几何，数学通过后才能用原development GT回归；所有旧结果并列，非新cal/test。
5. 单元覆盖缺行/错版本/乱序/未来时钟/nonfinite/负乘子/下界不可行/错误upper/求解失败及超时拒绝；对应原native/fixed-leaf与旧源安全门回归。隔离构建按实际CMake与pinned路径记录命令。任何超时仅失败样本，不能产生命令。
6. 每阶段冻结量化报告与源/完整离线门false；保存原始日志/失败反例及可复现证据索引。同步SYSTEM/NEXT/HANDOFF唯一当前入口，再复核精确diff/check后本地里程碑提交。

此处仅数学与窗口诊断，不启动ROS/SITL/Gazebo、在线接管或实机命令，不Land/Disarm。完整观测驱动闭环、长失效恢复、五场景和未见controller仍须按原门逐项验收。

### 独立完整行LP发现器

新offline oracle_highs.py仅使用已安装Python3.10.12、SciPy1.8.0与NumPy1.21.5。复用run_direction.prepare/requests取得冻结q及matrix身份，以完整matrices.json.xz给linprog，不读取GT或新cal/test。完整raw新建highs_screen_raw.jsonl.xz，重用独立读者；status/全部marginals/非负/完整成本及失败原样保留。首先同六首屏，门不变，失败不自动换方法；成功后再写全查询门前报告。代码、库版本与合同SHA在任何真实查询前记录。

### 当前端点原证书转移

只读取终态highs_complete_raw与原193前缀current_query_proof，不重新求解。新transfer_current_witness.py输出单独certified_complete_raw.jsonl.xz和receipt，记录17条原失败与每条选中原证书。完整原raw保留，独立读者新输出certified_complete_independent_report.json；窗口生产必须消费该新报告及新raw，不能把旧HiGHS FAIL改成PASS。字段模式、source SHA、源raw SHA和组合合同在执行前冻结；完整行/单位盒/原二次参考不变。
