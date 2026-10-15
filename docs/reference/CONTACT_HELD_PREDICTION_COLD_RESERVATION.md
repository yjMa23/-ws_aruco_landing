# 保持预测消融的显式冷gap预留

2026-10-15，实现前I/O、假设与验收。继续完整离线GOAL；原2个A-PRED N20超时、5个raw4及21个raw0原门拒绝全部保持。本模块只研究前两个超时的重复求解构造，不以新策略重分类旧FAIL或宣称整个离线已验收。

## 原因与最小尝试

IMPACT A-PRED ROLL/COMBINED tick271原输入均实际nominal+两次same-request refinement，共3真实求解，完整窗口50.101745/51.757179ms、完整周期最大52.489204ms。每例仅一个T，减少本tick机会数不能解决单个候选开销。

原cold_gap_seed只依赖已声明UAV/forecast球、运动caps、几何和控制球构造非certifying gap下界；公式不依赖Center代价。现只将显式use_cold_gap_reservation许可域从Center扩展到ZeroOrderHoldPrediction offset0，复用同一公式和实际求解/收紧流程。Full、NoTerminalAttitude、offset1和未预留输入仍拒绝；默认false、原Center结果不变，不新加参数或改变生成模型。

A-PRED的有效OCP nodes按原实现保持起点，外层仍用原完整未来预测和39/42。seed根据原packet（包括当前点）的球/caps构造；它不代表保持预测已真实、安全或可行，误差和mean差异仍必须由实际完整outer coverage拒绝或原最多4次refine处理。若seed不能减少求解或不能通过，不缩球/降低下界或放宽门来救援，保留FAIL继续分析。

## I/O与资格

输入为原同request/state/actual previous/33物理/T/N/variant/全部源节点及已声明误差；唯一开发选择是显式cold-gap flag。首次实际lower来自原纯公式，不读旧成功轨迹、失败末态或外部初值。合法相邻history仍由原warm_eligible决定，失败清除不改。输出仍原实际诊断、私有witness和Candidate状态；无新命令入口/直接plant副作用。

五场景、三个已冻结目标库使用同原15个首variant request，其中A-PRED五输入逐字节相同。用前轮IMPACT标准档案恢复原请求/result及对应共同source，记录archive/member SHA；before用原core构建，after用扩展后的当前core，不覆盖before。独立重建seed公式、原请求/effective OCP/actual iterates、完整39/42/连续cells。保留原不支持Full/NoAtt/offset/未预留/非法参数拒绝及失败清history测试。

## 验收

依次：before固定输入实际复现并独立重放→共享helper与Candidate两处许可扩展、注释同步→新空Release三个目标库实际/独立同输入→相关回归与新安全包→显式共同runner将既有cold-gap选择用于method5/6，并按共同输入/执行实际重测、独立重放和完整计时→文档与全量封存恢复。

候选必须真正raw0/KKT/动力学/strict gap/原full39/42及continuous coverage合格，两个原首N20的完整候选目标≤50ms；共同周期也必须实际≤50ms，不能用单测代替。所有失败诊断、累计backend/API与完整周期均保存。其它5个raw4需沿原request/actual donor history另验，不能因此宣称修复。GT仅显式offline输入/传感器仿真/独立评价；仿真校准和既有数据分离不改、不称真实概率，realH0/runtime=false，全部运行禁令和no stage/commit/push保持，GOAL ACTIVE。

## 全量seed试验后的构造修正（编码前）

原公式直接扩A-PRED的首轮实际15例中，HEAVE/COMBINED在首次refine出现raw4。独立按原gap缩放验证：gap≥.2*lower[5i]、gap≤.01−.01*lower[20+i]；前者加上upper预留超过.01，内部区间为空。before同原请求有真实合格witness，因此不能用这个内层空集称原物理不可行。完整失败、源码/对象/库/输入/诊断和独立重放保持。

A-PRED的inner保持当前deck，而outer是真实未来deck；把未来球对应的terminal上下gap预留直接施加到held-frame终端，可能与mean差异产生冲突。新的初始化选择为：Center全部沿原公式；A-PRED只取同公式的path gap下界，terminal初始lower全部为0（原OCP hard terminal不变），真实nominal后仍用原advance与完整outer coverage收紧terminal。单条求解路径内lower仍只增不减，不在失败后调低任何已提交lower，不减少误差球或原安全门。不对path seed给出证书，仍须实际测试与独立重放；若仍失败保留并继续分析，不改变原验收。

## 按已声明mean法向平移选择terminal初始化（编码前）

仅path seed实际使15输入全部物理Bound，但ROLL仍3次求解、56.7107ms，50ms FAIL保留。全量seed对ROLL为1次且31.966ms，对有heave mean的输入却出现双边terminal冲突。因此增加坐标一致的非certifying选择，不按场景/成功轨迹/GT标签选择：以原held节点的deck-up法向n0、位置p0，计算原使用时段forecast mean的M=max|n0·(pD(t)−p0)|；原每脚displacement D_i仍由同declared球/caps公式计算。A-PRED仅当M≤D_i才初始化该脚terminal上下gap lower，否则该脚terminal初始lower为0；path seed和Center全部公式不变。

M≤D_i不是物理门、安全界或可行证书，只避免在保持模型中把超过原不确定性尺度的mean法向平移误当对称terminal误差预留。阈值来自原输入D_i，无新增调参常量；旋转/横向几何仍需原实际outer coverage检验。单请求lower继续非减，旧两种试验与所有FAIL保留。若新规则仍无法过原门，则失败，不称构造已资格化。

## 平移而无可分辨旋转的初始化回退（编码前）

法向平移选择在IMPACT/FULL首输入通过，但TRACKING HEAVE出现新的terminal硬约束拒绝，原首请求档案的result为VALIDATED_CANDIDATE，必须保留并查原Candidate状态，不放松该门。新的非certifying选择仅用原预测量：当M>D_i且该时段所有mean角速度范数均不大于其声明角速度误差球时，该脚不加path或terminal seed；可分辨旋转仍按上述path-only规则，其它按原规则。没有新增阈值/场景标签，Centre不变。

若所有seed元素为0，Candidate直接使用原solve(req,fixed_step_nominal)入口，使无附加预留的初始化/原受限制动重试语义逐值保持；不是提交更小的已失败lower，也不改原物理约束。所有实际coverage/refinement与50ms门仍按原式执行。本规则仍需同原15输入跨三库重新实际和独立验证，失败就保留，不凭启发式声明安全或可行。
