# 原生资源审计：准备只占3.28%，停止allocation-only推广

2026-10-24，基于90a6fe4。先冻结理论/BUILD、六模型/132请求及prepare≥1ms且占native total≥20%的工程优先门。实际只有一次原语测量，运行未改动的export_native/native solve；没有实现资源缓存、重跑旧source/670、改变profile/精度/槽/物理约束或扩cal/test。

## 原输入与实际结果

从原193数据02df…49921f的全部state_screen成员程序导出六模型：0/x、1/y、78/z、96/yaw、107/roll、268/pitch。保留各模型在原132组中的全部132项请求，即120 state_screen与12个代表current_control，六模型各22项。不是完整670/cohort，也不是原因果源现场生成P。运行端只获原当前P/q/版本/参考/常数，不获旧点/λ/GT；原固定见证点仅在后置读者中使用。

原完整稳定box增广P通过初始93/当前171样本及实际box行核查后，去掉等价的2n个显式box行；原native变量界[-1,1]保留，其余每一A/b binary64值、顺序和物理先验不变。因此native原物理行342或370与完整P的可行域完全等价，signed dual仍原物理索引。六轴坐标/物理秒和原5m/30s/5mm/Tc100/39或42/NMPC/接触合同不变。

| 原native全部132调用 | 总和 |
|---|---:|
| prepare（含验证/构造/分配/打包） | 1.549169ms |
| solve | 38.618197ms |
| certify | 7.069004ms |
| total | 47.236370ms |
| prepare/total | 3.2796106% |
| 保持solve/certify成本、假设prepare全消除的记账 | 45.687201ms |

prepare绝对量超过1ms，但占比远低于预冻20%，优先门FAIL。停止allocation-only推广，不实现无依据的缓存，不调门/样本/profile重测或接完整源。此条件记账不约束未来CPU cache、并发或算法改变后的真实耗时，不是物理不可行或所有复用方案都无效的证明，也不能将132项的1.55ms外推到完整source。

实际runner的input复制、native启动/解析、全部132 prepare/solve/certify、完整stdout/flush/fsync/退出为218.151863ms；静态输入读取/选择/编码/写出fsync另271.923489ms。Python导入/外层launcher未另计，不填0；没有用47.24ms内核冒充50ms源或控制链。原始native输出1118568B，SHA256 `f660e7a119da491c55aff9dc1079138136fa72baf57ecb0114642f8cf7c71dde`，完整输入/原始输出/全部计时保留。

## 独立数值核验

Fraction核132个完整原物理行+unitbox残差证书全部通过；独立整数有理运算核同132证书及132原固定见证点的全增广P严格可行性通过，没有Fraction或把点转double。原state_screen固定点有409个非dyadic分量，首次dyadic-only读者草稿已在实际前留证并修正；原点/约束/严格性不变。

raw负乘子总数0；没有以截断负乘子制造紧界。最大完整unitbox补偿1.140841523140769e−9。对同一原严格固定下界，94/132满足1e−9门、38未达；最大gap9.26015663308825e−8。这里是对固定严格下界的充分紧致性检查，不是以固定点充当已知精确最优，也不是新支持/窗口改善。所有raw primal/signed dual/status/iterations及失败字段保持原程序语义，未将数值primal当严格点。

两个复制源Fraction报告同SHA `bec27134c89d7ba514443ed2e9dfd96a38ed780afd25f66193bd8af7fb95b17b`；两个复制源整数报告同SHA `0f2ff0b714eddecf0b59218f28622b6644429aed457c37f1c076ddf831851f19`。实际后410个保护文件不变；之后只有只读状态/异常校验、真实小夹具、runner STOP和文档，没有再执行LP或改C++。

## 测试与边界

开发/隔离原native 7 GTest/1 CTest均通过；新Python初10、一般有理点修正后12、最终16两树通过，含完整box等价移除、形状/版本/有限值、类型/负零绑定、完整残差/负raw保留、严格点、非dyadic点、失败bound不可消费、错序/Boolean id/错误status/超预算及成本账。全仓三包791/0错误/0失败/0跳过，无节点。没有修改任何共享C++、模型或安全门。

22456B真实小夹具保留全局优先门失败和两个原P/q/raw/严格一般有理点（最差固定gap及首个非dyadic点），SHA256 `e1343f267c5ac842d4ecb6a1e41983481c1c9112faaa7df0c0cd2dd4aa5f63e0`。原实际/stdout/失败/输入/冻结baseline全部保留，原语runner锁定，所有实际和读者终态。

没有新source/连续窗/命令采用/plant接触、反弹、连续驻留或恢复结果。原固定CPJ source193仍95.515614ms/6份及时，原110−假定50=60<Tc100、另160数学窗和不同旧源后0保持。完整离线目标、五场景/独立未见controller/失配非对齐/公平baseline仍待验收，source/adoptable/fullgoal=false。仅离线，无push/reset/clean/删证据或SITL/Gazebo/实机/Land/Disarm。
