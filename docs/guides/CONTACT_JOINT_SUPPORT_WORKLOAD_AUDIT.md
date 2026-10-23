# 联合支持工作量及并集极值审计

2026-10-24，9031135之后、脚本之前。本轮仅只读现有完整battery/raw、已独立验证的39600连续控制支持和3850端点；不调用source/LP/QR/新证书构造，不重跑已停止候选，不读GT，不调阈值。脚本/冻结/收据写入`build/contact_joint_workload_audit_20261024`，原输入不覆盖。

第一部分逐2182输入/result配对、原literal/matrix/key/revision和15340支持/1088phase计数核验，按原binary64位统计：同一完整P内的真实基及数值点重复；同坐标/相同A行的基重复（只描述，不授权跨RHS复用点/旧λ/逆）；完整n面与含slack的基分开；全部raw失败/零方向保留。统计canonical/library权重、映射、basis及primal实际数组的标量/零/非零和原JSON值字节跨度，不能用重新序列化近似冒称精确原字节。

第二部分沿源码`Axis::predict`的逐轴min/max和`CurrentStateTaylor`的并集中心、全leaf jerk最大值，以及旧连续消费者聚合的定义，审计已有支持极值的owner集中度。每个原连续控制上下文(axis,derivative,branch,sign,control)或端点(axis,sign,tau)必须覆盖本axis全部原模型，不许只统计已通过新LP的子集。

对已验证的每leaf支持h_k(q_k)，统计对象是原包络表达式E_k=h_k(q_k)+a_k，其中a_k为原objective_pad+additive.hi（端点additive已经含padding）。从旧独立严格L_k和原向外U_k得到E_k∈[L_k+a_k,U_k]；令L*=max_k(L_k+a_k)。若U_k<L*，该leaf在本组不能成为最大值；相等保守保留。比较用Fraction，不引入看过数据后选择的容差。只给候选owner/必非owner和其源身份，不生成新预测，不改变参考/物理集合或窗口。

所有E/L*/owner是已见数据的只读统计，不是实际误差可达到的下界；a_k的保守padding不保证物理实现。更不能据“owner少”省去其他leaf：未来新算法仍须为每个未求解leaf给出原完整P上的有效上界和支配证书，并计入全部发现/检查/编码/输出成本。旧已付出全量LP成本不免费，不把统计比例换成时间。

数量/字段/上下文/EOF不全即审计失败。先用合成同P、slack、负/非有限、相等owner/无覆盖及JSON字符串嵌套样本自检，再冻结脚本/输入/既有独立报告及源消费函数SHA执行一次。独立复核以另一个实现逐原LP raw重建稀疏计数与组max/Fraction支配分类，不调用求解器。只能据实测全成本界和本审计选择新联合理论/BUILD；所有旧STOP、原约束/噪声/频率/先验、原初态/30s/5mm/Tc/39或42及源50ms和实际命令/接触门保持，完整goal=false。

## 构建与检查

依赖仅本机Python3.10.12标准库（json/lzma/fractions/hashlib/struct等），不安装依赖、不加载LP/QR/NumPy/GT。实现为`test/contact_persistent_dual_lp_offline/audit_joint_workload.py`及其`test_audit_joint_workload.py`，只读2182原输入/完整候选raw、275原模型、39600旧连续raw/独立报告及3850旧端点/配套报告；端点模型只携带原元数据子集，须逐字段与275模型一致，并核配套独立报告的全部SHA依赖/方向context和原clock，不能要求两种记录格式有完全相同字段，也不能只凭leaf序号配对。

在仓库根执行（`run`须为全新目录，先按本次证据索引生成其`before_execution.json`，含脚本/协议/输入/全部旧报告SHA）：

```bash
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_persistent_dual_lp_offline -p test_audit_joint_workload.py -v
python3 src/aruco_precision_landing_cpp/test/contact_persistent_dual_lp_offline/audit_joint_workload.py --root . --run build/contact_joint_workload_audit_20261024
```

预期仅写run下独占创建的`audit_report.json`，不覆盖原输入。复制两个Python文件至空隔离目录再执行同一12项测试；第二只读实现从原流重新计算全部权重计数、原数组字节及两类owner分组，与报告逐组比对，并核前后冻结SHA。审计wall仅评价耗时；不计入或替代任何源性能。没有新候选，不能从本报告宣布支持/连续窗/50ms源/接触资格。
