# Bernstein联合支持数学核验证

2026-10-19。只实现并验证纯支持核：同一unitbox半空间参数集合上，Bernstein方向的逐控制点证书、幂基变换和整个闭子区间范围。未改旧LP/森林/source/NMPC/plant；尚未据此生成真实开发窗口或赋源资格。

两次独立目录构建，均8新+7旧native支持GTest通过；两套各3 Python读者测试通过。原native支持cpp/header及Interval不变，链接已封存HPIPM/BLASFEO，只复用certify，kernel导出不调用LP求解。n≤7、选中真实行m≤7、次数0..7、任意有限候选矩阵M、原单位box/负乘子置零及残差证书保持；输入/舍入/溢出异常明确拒绝。

固定数学输入133条，全部有实际native输出；独立Fraction核验107个控制点支持证书、4084个可行顶点评价、180个幂基控制系数、64完整闭子区间/288限制控制点。子区间用独立精确collocation线性系统核验，没有重复native的de Casteljau算法或用采样替代连续证明。隔离源码/private vendor再133条输出，除kernel_only_s外全部字面同原，独立数学同样通过。scope字段明确不是source/controller计时。

构造了hash正确、JSON有效且输入未变的原始反例，只将首upper减1；独立读者实际退出1，原因final control underbound，坏数据/输入/hash/命令/失败log均保留；原native输出不改。

解析关联例约束u0+u1=0，目标.004(u0+h·u1)，h∈[0,1]。核给出整段≤.004的支持，而独立p/v盒给.004(1+h)。这是解析测试，不能用作原5mm甲板窗口或实际NMPC接触证据。原静态193实际构造和高阶物理余项核验尚未执行，不凭此宣称已改善开发窗口。

第一次直接请求新增export目标时尚未重新configure，exit2/No rule；保存失败日志后重configure及build通过，数学实现未改。首次核manifest后仅加utility include，之后扩展CMake/export/读者；初始源字节重建核原SHA保留，真正导出前另冻16依赖及ELF/133输入，没有以新结果改核公式。

归档/实际恢复、源码保护、完整复现入口与原始SHA见EVIDENCE_INDEX及REPLAY。完整目标仍ACTIVE；既有无损源的完整数学/后置GT已终态通过，其source门仍FAIL/H0；未见controller、完整观测接触和公平矩阵尚未验收。原5mm/Tc/50ms/30s/39/42、旧球/全部FAIL/baseline保持，无新cal/test或源登记，无stage/commit/push、SITL/在线/实机。
