# 可续初始化：原快照完整等价、实测周期通过，当前源资格仍未完成

2026-10-24，5b1d61b之后，先冻理论/BUILD和四共享文件。修改仅将原native森林DFS及持久轴初始化的循环状态拥有化，默认同步入口沿同一步骤完成；显式defer时每step最多一个原节点、一次最终名义/summary或一个初始化contract叶。原算法/分裂顺序/完整P/单位盒/噪声/频率/先验/18支持/原始失败门与求解配置不变，没有新数值模型、GT或控制命令。

Builder拥有构造时快照，done前result拒绝；异常锁存、失败节点不重试。Axis初始化未完时append拒绝、不改历史，predict H0/NOT_INITIALIZED；完成后仍须核当前P/时钟/原失败门。持久回调捕获this，故显式禁止Axis复制/移动，现有调用均stack或unique_ptr；类型trait先复现不安全的隐式move，再修根因。默认旧路径与新显式路径分别完成回归。

| 预冻初始化开发门 | 实际结果 |
|---|---:|
| 默认194完整非计时字面回归 | 37,112记录/194帧，同原捕获流 |
| 默认源完整独立原数学 | 792,880物理行/73,988支持证书/1,950 dense消费/7,200连续导数区间/2快照，0 raw invalid |
| paced原快照完整有序事件字面 | 1,372事件；只沿原冻结计算耗时mask，不屏蔽物理时间/H/版本/行 |
| 原节点/保留叶/phase/初始化step | 544 / 275 / 1088 / 831，全部完整 |
| 最晚193完成六轴snapshot初始化 | 第156帧完成 |
| 全194周期观测→完整父接收≤50ms | 最大39.718560ms，0miss |
| 全194周期发送开始→完整父接收≤50ms | 最大39.661981ms，0miss |

实际按CLOCK_MONOTONIC 20Hz交付原194观测，send_start与scheduled观测时钟分列，输入编码/传输/解析、全部快照构造/节点/prime/contract、原事件编码输出/flush及父端frame写入/JSON解码均计入。原输入/实际尝试发送的完整IPC逐条保留，逐字面绑定所有原观测值和时钟；慢帧/初始化不筛除。软35ms预算只限制开启新step，不抢占当前LP；实测最大step5.780658ms。active初始化步骤合计2046.962587ms，完整paced parent9701.862889ms含约9.65s观测等待、全部原始输出/input fsync及退出，不能与active或子LP相加，也不是CPU加速配对/硬WCET。

**第156帧完成的是100帧快照，年龄已2802.595108ms，接收历史138点而快照93点。到193帧接收171点、快照仍93点，每轴78条待追平。** 全帧H0/adoptable=false/source_gate=false，明确SNAPSHOT_INITIALIZED_NOT_CAUGHT_UP；没有把旧点/旧P视为当前严格资格。该结果只通过初始化原语门，未实现积压观测追平、当前RHS/cap再认证、完整当前/未来支持与包络及必要输出的联合50ms源，没有新可采用窗口/可达或实际命令接触资格。原193[0,110ms]、假定50后60ms<Tc100、另冻160ms数学窗及不同旧源时钟后0保持。

唯一默认回归exit0、6bootstrap/94ready/fullparent9977.108622ms；唯一paced run exit0，完整194/6snapshot。默认raw33968172B/SHA f0215129e142ac4f58f6210fede0ecd6f98f47797cdb6ab7869236c9e188b79a；paced raw22920387B/SHA ff6b118772e21dabee442328163e853f34ee30dbf34e6c90346a06d08f588ad9，实际IPC77082B/SHA4a9f07316917e728d48247c4dead48b594831e54376701f75885842c0cce37a8。两复制源完整只读报告逐字节同SHA29e2a0fa763aee0ab645df5f5068cb39fff80e8073c67295884f0290cf627476。

开发/完整空复制源Release各13 CTest/125 GTest（新增9，原链116）；新初12/时钟literal/采集器22/最终26 Python两树通过，原source25/journal6/提案17 Python均两树通过；全仓三包规定环境build/test/test-result全0，791测试/0错误/0失败/0跳过，无节点。新924B真实完成时刻陈旧快照夹具SHA d0503f7d787de364753927e447d0cdb3edc4a54582a58d3f188008eded8d4dbc，防止“初始化周期及时→当前源可采用”的误推。

原失败与修正留证：缺API先复现；同一行多EXPECT_THROW的GTest标签冲突；NaN零方向诊断需按原发布null比较的测试期望；隐式move生命周期失败；嵌套CMakeCache定位预检失败（0源进程）；Python helper路径污染的17项测试导入失败及22门预检拒绝（0源进程）。修正后才首次实际默认194，不重跑失败数据。默认旧数学协议另遇新forest源码历史哈希，十个原路径均映射到完全同旧预期SHA的冻结原字节，再另绑当前编译源/依赖；未改旧数学门或预期SHA，完整读者仅一次真正数学执行。过程与失败日志在索引；没有删除旧输入/失败/基准或大型证据。readiness初版用于125项/ELF身份，后增的22采集器检查由实际启动前直接日志门读取，最终全部日志由completion另绑。

当前producer/collector入口已锁，原两次实际结果保留，后续只重核读者/合成单元；不要为更新文档重复真实运行。原生源实现/初始化/RHS全行当前版本/全部支持与连续包络/必要输出联合时钟、观测→四态/owner/NMPC→实际命令plant接触反弹/连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍待验收。原约5m/30s/5mm/Tc100/39或42/NMPC/接触合同及全部旧STOP保持。唯一下一入口NEXT，仅离线，不push/reset/clean/删除证据或SITL/在线/实机/Land/Disarm。
