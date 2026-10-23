# 查询槽暖基候选构建

沿持续森林/查询模块既有C++17与固定依赖，不新增库。新RUN保存原query_slot/reoptimized_support源码、原matrix0输入SHA及有理见证/切面推导。先新增绑定追加测试，按查询模块cmake配置新native目录、build、ctest，记录原失败与数值诊断；再只改Session接口/实现及query_slot fallback调用点。

修复后运行所有查询/父测试、非法/重复/越界索引原子性测试和原16080/1680全证书读者。未调用新接口的旧Session16080非时间回归不得变化。完整源使用独立新RUN，不能覆盖已冻结完整流、FAIL或冷数据。新source gate仍要求实际初始化/追加/包络全成本、5mm连续可用窗口与真实控制接线；此修复不能授权控制或改变H。
