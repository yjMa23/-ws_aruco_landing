# 保留半空间结果的独立development真值后评估

2026-10-19，后评估编码前。原20全部求解、17项测试、相关8+15及75530节点/219345证书/60点独立数学已exit0。估计器与全部输出保持原冻结SHA；本文件只授权新的评价器读取已用development五profile，不读取旧/新calibration或test，不改变任何模型、观测、查询起点、阈值或预算。数学模块的GT_read=false继续只指求解/数学读者，评价器明确GT_evaluation_only=true。

输入为原development_index/20个已冻结input及60点，数学PASS报告和父development canonical_profiles.csv。先核episode严格属于development，复制并冻结profile SHA后才执行。真实时间u=t_abs−1000；真实deck位置为指定场景常速v·u及对应heave叠加，真实yaw0、roll/pitch来自冻结谐波，R=Rx(π)Rx(r)Ry(p)。换至与输出一致的coasting图：Y_true=P_deck−p_body_first−v_body_first(t_abs−t_first)，必须使用各episode实际首available时间（有1000.05），不能误用1000。这只评价canonical exact-image-odometry域，不外推非仿射/旋转odom或执行失配。

逐点保存6通道真值、原lo/hi/中点、残差、原始有符号包含余量、位置范数/姿态SO3误差。严格按存储边界判断包含，不以QA容差抹平负余量。另构造每个点的假想零执行误差四足位置W_i=P_mean+R_mean(±.125,±.132,.005)，实际gap=n_trueᵀ(W_i−P_true)，逐足核|gap−.005|≤已证明预算。此处的UAV对齐姿态/位置仅为评价中的理想点，不写入plant，不是实际轨迹、接触或false-safe COMMIT证据。预算外点照常评价且不得计成功。若原预算内理想通过点实际超5mm，保存为理想点反例并失败。

单元先覆盖首available不在1000的常速/机体coasting转换，以及全姿态刚体四足几何退化至纯平移的解析关系。随后冻结评价源码/测试/profile/原输出和数学报告SHA，运行全部60点。输出完整CSV和汇总；任何真实边界或理想几何预算违反均非零退出并保留原数值。GT仅评价，不校准、不做参数选择/重跑预测；该结果不能替代连续窗口、p/v/R/ω联合支持、执行域、未见controller或公平闭环。
