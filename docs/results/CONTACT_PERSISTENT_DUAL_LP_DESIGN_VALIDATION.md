# 持久对偶LP：理论与接口资格记录

2026-10-23，承接c4193f1。已完成新完整物理LP事务理论、依赖/公开ABI及唯一纯合成API运行；原v1读者资格FAIL保留，同raw的原模型证书读者修正通过。尚无正式core、真实120/2182、新source或性能资格；全部旧候选STOP、既有失败/冻结baseline/原输入不变。原HPIPM H=0，本来就是数学LP；不能宣传为正则QP到LP的化简。原Session也因子化n阶，新的小等式表示不单独证明加速。

## 设计与完整工作量

新待验证表示为min b̃^T w，Ã^T w=q，w>=0，Ã/b̃含完整原物理行和单位盒；phase另用physical列[A_i;1]/box列[±e;0]及rhs[0;1]。它使原b更新对应目标变化、原行追加对应新非负变量，同P改q对应等式RHS变化；仅复用库状态，每q真实优化并fresh核原非负权重及完整残差。phase严格见证或严格正下界，无证UNKNOWN；S_I只对physical标识逐项向外累加再除整个区间。所有原时钟/坐标/约束/版本保留。

独立数学review SHA2b7885f09e9feed1cc0f31a8a39e14fc43a17e73f9f39bf82d970368bb1e7037；最终scope SHAffe247f11779e33a798c22492c3146b33b0a17864000365cf6d541ffe7a1c82d，绑定理论9d529cafcc256b15374d2ac48d477d6ae14e58ffdf0e2f4c6ad8133ec1d811f8和BUILD4569d72f8eba8dd36a4fddb257f022a1ad919b49ddacd22c07402d45fd3041b4。最后两处仅明确零方向仍计义务但不虚称LP调用，逆替换逐字节回到首审SHA；首审原件保持。只授纯合成公开API资格，不授实际方向/性能或源资格。

原2182完整case逐bit只读A生命周期审计：544key、563sameA、550prefix追加、525changedA；base→refined仅19sameA/525changedA。不能假设所有同key都可复用或把重建成本删掉。v1因record误写成case而得到0组，是无效草稿；v2明确joint_case、逐id及2182/单EOF断言，原草稿保留。不执行新LP、QR、证书或GT。

独立重放报告SHA75414eeec1a895b9934c515610c720959fe1683a655f02cf4886ccd84fe550d4全六项统计/transition/example与v2一致，原input/v1/v2前后SHA不变：保留prefix290646行、新增47808行、原prefix变b177740行；同A43次b不变/520变，append278次prefix b不变/272变。同A保留时spec字典仍有746次变化（reference变化0次），故当前spec/q/元数据必须逐版本刷新，不能从sameA推context未变。独立script SHA1f0a9d0bb335aeaa5cb40607df9a322022357a06fba4361abdea7770a2d2b27b，实际exit0/outer1.528359s仅为只读审计成本。

原8752+1088=9840/cold、6588/193义务及原非support业务131.019690/79.131896ms保持：即其他成本全免费，50ms仅每义务5.0813/7.5896µs；若保留原非support成本，450ms仅剩32.4167/56.2945µs/义务。这是已有成本的条件界，不是新速度测量。原backend免费仍169ms级链路成本，故仅换LP不能获得完整50ms资格。原LS263/980是旧捷径失败，不给新primaryLP记LS成功；新phase要求完整1088严格分类。

## 匹配依赖及元数据ABI

本机lp-solve5.5.2.5-2build2动态库606808B/SHAf7c840303366f87ea113c44a8aa1d3eaeca9eafbec72d716d9c84e25636c1576已安装；原无lp_lib.h。下载Ubuntu universe完全匹配开发包467022B/SHA6dbbd05106558cab049632f92de961c57076cb484eac5f201b9d9dd2d8f2de18，仅提取25官方头至build，不做全局安装；下载最初落仓库根，核SHA后移动至dependency目录，证据保持，不纳入git。前后runtime SHA不变。公开ABI只从匹配头编译，不猜lprec布局。

实际编译0/元数据执行0：版本5.5.2.5，REAL8/MYBOOL1/COUNTER8 static_assert通过；仅make_lp(0,0)、公开getters、set_presolve(NONE,0)及delete_lp，无solve导入或实际行。ELF SHA c9e49f1054b5ba799e203ef1eaace3d25d542716099e8e681f4aee2a0da8a374，completion SHA2f86d7381be1d7a41beceb23157f7a18a1ba0e10430d2996f3045094c7d8b42f；8实际ldd文件逐SHA/mode/size收据2957c00a2735a39608eb8e1812853b27f67a12dfe0f15d2a2735c8cf87120c03。系统库外置，不称干净机。编译.308552s/metadata.001287s是依赖执行收据，绝非求解耗时。

真实默认profile SHAe0227eed0953ed35efd2f22adef34dcfd1b922f6aa5a3bf055d017571628c1e7：simplex6/scaling196、epsb1e−10/epsd1e−9/epsel1e−12/epspivot2e−7、pivot34/anti5/improve6、maxpivot250、timeout0。presolve mode0，loops仍INT_MAX，不能把set_presolve(NONE,0)的参数0解释为0循环；mode关闭才是身份合同。maxpivot是重分解间隔，不能称100总迭代门。

## 唯一纯合成API运行及原失败

实施前协议a0c31cb3…4edf57绑定36文件及既存profile；实际合成协议a241d4b8…62191、原生源码f5f46a95…0e269及ELF2a9fb8c3…f0260均先冻。唯一实际运行14solve/7对象：8个n2支持、4个phase分类、2个n128仅API中止压力例。覆盖正负/scaled方向、同q、改q、真实b目标更新、box后physical追加、A改变重建、严格非空/空/UNKNOWN、真实计数与100预算/期限拒绝；n128不是物理源模型。native退出0、57条457072B原始输出SHA542137a312ee08204eaed99e989571764cbcacd629c9a800e48636102e7b2ba0，58冻结文件不变，原profile始终不变。

原独立读者退出1，原因NATIVE_COLUMN_MAPPING:cost；原报告d35f635e…bcd9和completion6d2405c4…4863保留，原资格仍FAIL。只读诊断核实12项get_mat(row0)反缩放回读与setter相差1 ULP，原A/b/q/rhs、非cost列系数及kind/ID/bounds逐bit一致；全部8支持和4phase原模型证书可重建，max支持gap8.88178e−16。实际计数冷1/重复0，预算例status6/100、过期例status6/0均拒绝。父wrapper15,607,397ns只含冻结核后Popen至wait，排除父输出close/fsync，既非完整资格耗时也非源50ms。

## 原模型证书读者最小修正

先用相同raw复现原FAIL，再冻结CANONICAL_CERTIFICATE理论ffe9ade0…80133/配套REPLAY及新读者。仅把cost回读改为有限数值诊断，逐项报告精确有理差；没有引入ULP容差或修改profile。完整原A/b/q/box仍是证书权威，非cost映射、严格非负、完整数值可行、Interval残差U、phase向外S_I及原紧致性门保持。AST源段核验只有check_begin/verify变更，数学函数原字节一致；原生代码/ELF、旧读者/FAIL及原输入不变，修正与恢复新增native调用0。

新test-only Python模块含11,140B真实压缩失败夹具SHA2001ca2e…0eaed7，覆盖原始57条完整schema、cost诊断、原b一位变更、原约束/符号/证书/列映射篡改、非有限输入、预算/post-deadline、截断/额外记录和CLI。21单元及等效隔离21单元通过，同原raw重读报告07bd1d9f…8978核14项合成数学/映射/计数/中止；显式original_frozen_API_gate_pass=false。修正收据b884c23f…62bb0不把新合同回填旧资格。新报告仅证这组纯合成合同，不授一般n7、真实数据紧致性、实际核心或源资格。

## 封存与实际恢复

单一设计/API检查点包792840B，SHA b2bab0b536bdb4d79d08c96dee7597645385ea1fb2a99a2cf155096ca1014311；165payload/3,083,435B加manifest实际恢复166文件，逐SHA/size/mode/fsync重开与原件不变通过。delivery_receipt SHA8722c8cd…c1fb7。恢复新Python21项及同raw读者再通过，最终收据ff0250dd8bb9946d8c66d5a61a6ce57e21d74b7f4e0e4dfa36060cf794ca67aa；原生14项没有重跑。原83MB电池/capture/baseline和8系统运行库按精确SHA外置，不能称干净机；只排除未用static.a和可重建重复副本，原件保留。根结果/索引/状态是postseal文字，不回写主包。

下一资格边界只在NEXT开头：先实现完整P持久事务、正式driver/独立读者、异常和因果时钟、隔离构建，再另冻一次原120与完整2182。当前没有运行真实候选、成本配对、窗口或新源，不调profile/顺序/精度重试旧FAIL。

H_s=0，adoptable/source_gate_pass/full_offline_goal_pass=false。全部新核/源50ms、真实发布/交接/采用/当前可达、原初态/30s/5mm/Tc100ms/39或42及原NMPC求解门下实际命令驱动plant接触/反弹/连续驻留恢复、未见controller/失配非对齐/五场景公平仍未验收。唯一下一任务以NEXT开头为准，仅离线。
