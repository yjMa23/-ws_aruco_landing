# 原193方向基支持构建

先读CONTACT_DIRECTION_MATCHED_BASIS_SUPPORT；本合同在新basis exporter实现与数值输出前冻结。

1. 独立新basis_solve.cpp/target，链接已存在fixed_leaf/reoptimized_support，无共享源码变更。输入沿原--solve请求{problem,q,initial_rows,box_rows,context}；problem是移除审计显式box后的完整原问题。保留全部请求，输出原稀疏证书和warm基/primal/fallback/完整后端/成本。原始负乘子或clipped非0不得给valid。
2. Session在原问题末尾附加等价box。导出器将原row i>=initial_rows映至i+2n，末尾box映至initial_rows+(i-m)。所有dual与matrix SHA由独立读者在原稳定box模型复核，不替换物理矩阵。
3. 仅运行同一六轴首屏。使用同一真实Q/additive/reference及严格gap门，失败即保存stop与反例。非负/下界/时钟/nonfinite/失败求解/错mapping单元回归后隔离新构建；不得利用异常输出制造有效结果。
4. 首屏通过才完整39600查询并核全部支持/连续200cell/几何/延迟窗；成本需含初始化/所有支持/必要编码输出，不以kernel或CPU冒充完整source50ms。已停止native候选不重跑或调参。
5. 保存全部输入/二进制/源码/命令/退出/失败/独立证据，再同步SYSTEM/NEXT/HANDOFF当前入口并精确本地提交，不push/不清理原证据。五场景/未见controller/观测到实际plant接触驻留仍为后续原目标，不能被局部数学门替代。
