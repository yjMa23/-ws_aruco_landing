# 后端基反馈构建与验收

沿CONTACT_QUERY_SLOT_SUPPORT_BUILD.md固定工具链/依赖/环境，模块仍test/contact_query_slot_offline，不新增第三方库。新增只读原matrix0的fixtures/backend_matrix0.txt与来源SHA、测试工作目录；先原实现实际复现新回归FAIL并保存编译/退出/日志，再只修改query_slot.hpp/.cpp和诊断导出字段。复用Cache的既有独立行选择，不修改Cache/Session原支持算法。

新RUN中cmake配置/构建/ctest，重放原40/16080，独立Fraction读者/1680原参考，完整时钟/批成本均保留；数值失败的raw primal/dual不得省略。冻结所有实际消费源/输入/ELF之后才运行。输出原已约38MB，需要容量检查和至少该输出及证明CSV/冷恢复的空间；不能删除FAIL。冷源码/同输入重放、独立证明、相关回归与文档同步后交付。后续持续森林会另有理论/构建与完整源测试，不在此有限核验中偷换阶段门。
