# 当前完整物理集合上的固定工作行支持小屏

2026-10-23，HEAD174a906之后、候选编码/LP前冻结。承接SYSTEM §14.129：原193七端点3850个直接非负支持与连续160ms必要窗已证，但原完整源193耗时288.105586ms；全部QuerySlot免费仍79.269569ms。本屏只检验不同的支持发现方法，不能认证50ms源或可采用命令。旧Bernstein K/分段、旧dual缓存、同基逆及微copy停止不变。

## 原问题与六方向

原6DoF通道顺序x/y/z/yaw/roll/pitch，位置m、角rad、时间s，参数u为归一化无量纲。固定原development frame193、origin/current_time=1009.65、model reference=1000、age=0。保留全部当前物理A/b、单位盒、噪声、频率[.1,3]、幅值/cap/product先验、171观测、原二次参考和padding。GT、旧oracle解和评测结果不进入新求解器。

唯一六方向选择来自已见direct_future的tau=.16、d0、sign=+1：每axis取已证gap_exact(Fraction)最大者，平局key升序；不按本候选表现重选。固定axis0..5的model index为0/1/78/96/107/268，原query id为550/552/706/742/764/1086，RHS revision为0/0/59/0/72/21，key分别[0,0,0,0]/[0,1,0,0]/[0,2,0,157]/[0,3,0,0]/[0,4,0,27]/[0,5,0,166]。原native_roll失败model97不在此屏，不称覆盖该反例；原夹具保持。小屏通过才另冻完整3850及窗口/成本比较。

方向q直接逐字引用已独立认证point方向输出，保留原basis坐标、精确F(origin)+F(.16)-F(reference)及原signed additive/pad，不重算圆整绝对时间。独立读者重核对应原request/output及完整模型SHA/key/generation/revision。已知选择规则使用已见development参考gap，不生成或宣称新未见数据。

## 固定工作行与新证书

完整模型P={u:Au≤b, |u|≤1}始终保留。S仅是发现用子集，P⊆P_S，不能以受限数值失败推原物理不可行。

工作行规则在本屏固定，不设top-k/大小/迭代参数：

- affine n2/m346：原稳定box186..189、最新观测344/345，加同最终revision current_query_proof全部6项supports[].rows。
- harmonic n7/m384：prior0..11、local198..209、product210..213、稳定box214..227、最新观测382/383，加同最终revision current_query_proof全部6项supports[].rows。
- 取unique并按完整行ID升序。禁止把初始186观测行误作prior。每个选中A/b必须从最终完整矩阵取，不能读旧事件的b。

已保存272个harmonic coefficient事件均比最终RHS早一版；因此严格同版本系数seed为空，本候选不lift旧系数行、不读backend.dual非零项。只用current显式row IDs；不读取它们的λ、bound、primal或inverse。相同generation/坐标/完整当前矩阵身份缺失即输入拒绝，不猜行号。

对实际新q在S上用既有固定HPIPM ROBUST、maxiter100、tol1e-9解一次；不重复受限求解、不调profile/precision/正则项。隐式box沿原native solver保留，显式稳定box也在S中，full对照相同。获得raw λ_S后，先检查status0、有限性、每项λ≥0；现有native::certify内部截负不能作为本入口的接纳依据。

将λ_S按S映射到完整行，其余严格补0。用原Interval在选中行计算U=b_Sᵀλ_S+Σ|q_j−ΣA_Sijλ_Si|（零项不影响完整问题的同一公式）；完整单位盒补偿残差。原implicit box dual没有输出，不能伪造其权重。raw负值一律拒绝，不将截负巨大保守界称成功。

## 数值筛选、独立紧致性和回退

运行时对raw primal逐一检查全部完整A/b和unitbox，使用原1e-9数值门。该筛选不证明精确可行，qᵀx只可标numeric，不作为已证下界。运行时拒绝只由本次可见的status/shape/finite/raw负λ/完整行数值违反触发；任何旧oracle L/gap/点都不进入运行时。

拒绝时保留原失败和全部成本，再在原完整问题用同backend/配置现场回退一次；不能免费借已算full对照。full回退也检查raw非负和完整行。无第二次fallback。若两次都不合格，输出明确失败/H0。处理全部6条以保留固定反例集，不删失败或慢项。

独立读者不导入producer，读取原point report对应lower_point_exact作为评测witness；重新绑定同q、完整矩阵SHA/key/revision，逐Fraction核全部A/b+box，重算L=qᵀu*且校原lower_exact。该点/L/活动行不放入producer输入。独立Fraction从raw λ及真实完整行重算bλ、残差L1和U，核reported bound向外；gap≤1e-7·max(1,|L|)须6/6通过。若runtime接纳但精确紧致性失败，直接停候选，不能事后以读者L触发在线fallback或改变规则。

## 冻结验收与停止

1. 原完整模型/方向/时钟/先验/行版本、seed来源、映射100%独立通过；任一缺失立即停。小屏不替代275完整源或3850全查询。
2. 六条最终结果（包括真实fallback）全部raw非负、数值全行及精确U/L/残差/原gap过门。subset_only成功数、fallback数、各原失败分开报告；fallback成功不能称subset成功。任一失败保留反例并停，不能扩成3850、调seed/solver或接源。
3. 仅数学全过后做一次预定3对完整成本配对，顺序full/work、work/full、full/work；每个进程只处理这6条、冷启动，所有输入读取/校验/子集构造/solver/全行筛选/证书映射/必要JSON输出flush、父收集/close/fsync与进程退出均入各自outer wall。每对T_work≤0.80 T_full才算本屏成本改善，三对都须过；禁止事后择快/减计时开销。actual fallback成本全部入work。原static输入提取和旧oracle独立核另报，不能冒称已含因果初始化/更新。
4. 原50ms门仍适用于完整因果源每一周期，须含冷初始化/更新/长失效重捕获、当前2738+新增3850、连续包络/输出及真实发布/交接/采用。六条80%过门也不证明3850或源50ms；全QuerySlot免费仍超50，不能凭均值或推算抹掉其他工作。
5. 若小屏全过，才另冻完整3850一次同输入/二次参考/时间/5mm/Tc/物理门的连续200cell及延迟后可用长度比较。未运行此阶段前不报告新完整窗。失败时旧已证理想160ms及原288ms后0的事实保持，但不是新源或物理不可行证明。

新模块须覆盖raw负/非有限、错版本/错seed/重复或越界ID、乱序/缺帧、stale、solver失败、数值全行失败与一次fallback、超时不可采用及受损证书。只离线、H_s=0、source/实际采用/接触/完整goal=false；不生成新cal/test、不注册源、不触及SITL/Gazebo/真实命令。
