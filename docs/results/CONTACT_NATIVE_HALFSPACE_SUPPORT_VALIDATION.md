# 原生半空间支持：280原矩阵调用与失败边界通过

2026-10-19，RUN=build/contact_native_support_20261019。编码前理论/构建与既有HPIPM/BLASFEO/Interval SHA冻结；不更改原模型/数据/噪声/全频率/5mm/Tc/50ms/30s/39/42，不读GT或cal/test。固定ROBUST、零Hessian、100迭代和四tol1e−9，无备选配置。用任意非负行乘子和unitbox残差的向外区间给支持上界；phase归一化给下界，raw primal不承担证书。

7项普通C++数学/异常和3项独立损坏/精确读者通过，相关原联合条带12项通过。固定已交付40个z极值矩阵×6未来支持/1phase共280调用，全部status0/valid；Fraction逐条重算280证书、40严格可行有理见证通过，0错误phase排除。向外Interval比精确Fraction最大额外8.780455e−11，支持比父HiGHS界宽最多0.754249μm。native primal仅作诊断，本批最大记录违规0，不能据此把任意未来primal当精确可行。

| 局部范围 | mean ms | P95 ms | P99 ms | max ms | 超50ms |
|---|---:|---:|---:|---:|---:|
| support准备/求解/证书 | .724450 | 1.345193 | 1.455293 | 1.948463 | 0/240 |
| phase准备/求解/证书 | .906514 | 1.584296 | 1.838151 | 1.882857 | 0/40 |

原/冷280完整子进程分别.954342/.987982s，含Python装载/输入解压与解析、所有调用/返回释放和原始stdout输出；局部计时从输入验证前到证书结果，排除返回时工作区析构、输入解析和输出打印。原始prepare/solve/cert/total及冷热样本都保存。与既有数学/冷重放存在已记录并发，无隔离WCET或全源/全链50ms声明；数千叶的重复调用成本不能因单LP快就忽略。

首构建2为同一行多EXPECT_THROW宏产生重复label，原测试源/日志保存，分行修正；首执行127为传递依赖libblasfeo未找到，显式既有LD_LIBRARY_PATH后通过，未改core或后端profile。另固定严格空support探针实际status2/8iter，valid=false、bound=NaN；phase的正分离已由原单元检验。原/恢复探针raw primal/dual及所有非时间字段相同，支持失败不会被偷换成空集证书或控制许可。

260成员源码/原始输入/固定headers/libs/原始280已字面封存并实际写出/fsync/重读。恢复源码另空目录编译，7 C++/3独立通过；两份fixture从恢复源与原输入重新生成，字节相同；冷280所有非时间record完全相同，280精确证书再次通过，报告非时间字段相同。恢复故障探针另重新编译/执行通过。后续metadata/最终收据按[索引](CONTACT_NATIVE_HALFSPACE_SUPPORT_EVIDENCE_INDEX.json)核实。

这是数据无关支持算子，尚非完整相对源、连续可达窗口或实际控制。H0、landing_success=null、Goal ACTIVE。无新cal/test/controller/plant或全仓新构建/测试结论，无stage/commit/push。原始退出/log、构建和明确LD_LIBRARY_PATH见[运行说明](../guides/CONTACT_NATIVE_HALFSPACE_RUNTIME_ENV.md)，理论见[支持证书](../reference/CONTACT_NATIVE_HALFSPACE_SUPPORT.md)。

交付收尾：127成员metadata/冷热全部raw样本/故障与最终文档已另字面封存（4676804B）并全实际恢复9967239B；所有native作业终态、全部原/冷证书及故障重放已核，原2项操作失败和源码完整保留。最终收据亦单独实际恢复，状态/哈希见索引。全仓新构建及完整Goal仍未验收。
