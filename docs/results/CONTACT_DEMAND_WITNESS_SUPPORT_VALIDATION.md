# 按需严格下界：完整必要数学通过，固定冷配置成本失败

2026-10-24，56cf2ef之后。理论/BUILD先冻；原行/单位盒、噪声/频率/先验、原查询/参考/时间定义与物理门不变。只离线，未输入GT或控制真实状态。

Frame.solve仅新增默认空lower回调和lower_requests。空回调保留旧耦合路径及全部数学输出/计数；显式模式中，上界发现不强制同时带严格点，只有最高上界叶在实际发现后仍需要关闭全局gap才请求严格下界。没有严格点绝不tight，点不跨P/观测/RHS/坐标/代际；失败/超期锁存。每叶全量非负原行残差证明和全局1e−9门保持。

新Backend每叶当前P冷构造原query_slot，原100 pivot/一次固定HPIPM及原失败门，不改profile、不重试。上界事务不求phase，原数值点仅在lower请求时按完整P严格认证；不足才一次原HPIPM phase和原WitnessBank/MIX。原backend dual及已有clip计数留原值，最终λ非负且残差完全补偿，不能将原raw负值称合格非负raw。新接口不构造固定缓存均值，未救回上一STOP。

| 预先冻结必要门 | 唯一实际结果 |
|---|---:|
| 原275模型/132组/670义务完整数学/旧固定评价 | 全部通过；最大runtime gap1.41714764923e−13 |
| upper≤134 | 128 |
| lower≤67 | 30 |
| phase≤34 | 11 |
| 冷构造/真实发现/全行点核/QR/回调编码inclusive数学≤25ms | 74.616491ms，FAIL |
| parent含原输入解析/输出flush/fsync/退出≤450ms | 266.008645ms，通过 |

真实33次原支持backend+11次phase=44次native；不是0新LP，不使用旧oracle点/λ/owner。输入14.7MB SHA b19565b78de94e5d467e732bc09469a4593b8ab36a5dfc188fdc411f40e9404f，原670评价02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f只进读者。native exit0/完整summary，raw1163209B SHA8098353791dd139fce47be54ed87c421ec474f0508416f1a4e5a62fc5666816f。所有初始化/失败/慢事务均保留。

独立Fraction重核全部原行/非负λ/残差/当前版本/完整成员/严格L、原固定1e−7评价；独立dyadic整数重核30严格下界及11 phase点，均通过。新策略确实允许128次上界仅30次下界；没有同backend耦合实测对照，不把与旧LPsolve不同/不完整运行的phase计数差称公平加速。旧源原来不每帧每叶phase的事实保持。

嵌套计时：upper inclusive37.998955ms，内含query_slot34.719837ms及native支持18.219933ms；lower inclusive10.318508ms，内含phase6.446215ms。Frame准备4.685901ms；math减upper/lower剩26.299028ms包含该准备、QR/刷新及回调编码等，不能另加4.685901。parent在math之外191.392154ms含输入/解析/编码/进程等待等，未分离为独立构造成本或实际源成本。不能减掉native/初始化/诊断样本来改标本次25ms门。

成本FAIL后固定冷配置STOP并锁runner，不换profile/精度/次数/组顺序，不扩大5500/完整窗口/新源/caltest。数学分离原语可复用，冷调用失败不是物理不可行证明。这是当前P快照筛选，不是原因果完整源，未测观测到发布/交接/命令采用完整时钟，不声称源50ms、窗口改善或实际可达。旧193理想[0,110ms]、假定50后60<Tc100和另冻160ms数学窗/旧源后0不改。

开发/全空复制源Release各8 CTest/85 GTest（新14、原行族21/旧现场7/query_slot15/重优化14/缓存7/native7）；新初16 Python、最终23（完整真实小夹具5、literal/类型2），旧20+18 Python两树均通过，三包全仓791/0错误/0失败/0跳过。缺API复现、GTest imported target作用域链接失败和随后的缺ELF测试失败均保留。独立读者signed-zero与bool phase status两处漏拒先合成复现后只加强literal/类型/原输入SHA门；原C++、数据和数学公式不改，不重跑native。初版、v2和复制源v2完整报告逐字节同SHA ed393091dc41a58053600b60a4c956aa5353d549572adfbfc2a1fac6715cb1ae；两整数报告SHA82d1136734ce47496cc0a0efe87adf2413198fe9d010ab7e9efd248bb7b0348a。

小夹具10344B/SHA7c714c3419d296b83fe82cdd41920ec04d7ac1ec01f5536371b479b1b9413c73，保存完整首组原P/q/真实upper/lower/证明及全132组成本/summary/gate；只供数学与FAIL分类回归，不是单例重现全局计时。原输入、运行时源码/头依赖/ELF/库和全部旧新FAIL均可取，见EVIDENCE_INDEX/完成凭证。

下一唯一NEXT：原生因果事务复用、增量P和必要证明输出的整体开发合同，避免再从快照冷建而不解决源开销；全部init/update/reacq/支持/包络/必要输出及真实时钟必须计费。原约5m/30s/5mm/Tc100/39或42/NMPC门下完整观测→四态/owner/NMPC→实际命令plant接触反弹/连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍未验收。H0/source/adoptable/fullgoal=false。原所有STOP和离线禁令保持，不push/reset/clean/删除证据。
