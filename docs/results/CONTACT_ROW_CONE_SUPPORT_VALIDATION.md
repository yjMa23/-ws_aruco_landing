# 原行族方向适配与精确调用复用验证

2026-10-24，父提交3c4f881。代码前冻结CONTACT_ROW_CONE_SUPPORT/BUILD，再实现独立test-only模块。共享现场发现的原行ID，在每个当前原A上薄Householder QR重算λ；所有负值直接拒绝，不截负。rank6/n7保留正交残差，最终证书只依赖原P/单位盒的非负λ、精确常数和及向外完整残差，不依赖QR数值秩。未预装114已见行集合/owner，未更改噪声/频率/先验/原约5m/30s/5mm/Tc100/39或42/NMPC门。

## 冻结原输入与有限必要门

原275模型/12当前d0组550项，加原6模型20查询120项（含七个真实future端点），共132组670义务；相近q/c不去重。全部完整当前P/版本、原观测1009.65/reference1000保持，裸state_screen常数0与完整current常数分开。旧合格DS原λ/严格点只有访问后才能入池；0新LP/source/GT，真实新QR/试算/编码全部计时。旧发现与phase/cap/参考构造成本已付，不称完整runtime。

输入SHA `02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f`。必要门为全数学/覆盖/版本/非负/公开残差/严格点/运行时gap≤1e−9同尺度、原120独立固定L≤1e−7、访问≤134、数学≤25ms、完整parent外耗时≤450ms。固定L仅给独立读者。

## 原参考实现与一次无损复用

第一次输入准备遇原screen第七行footer，保存KeyError/原源/日志，尚未调用native；合成复现并严格识别六case+原计数footer后再准备。唯一参考native全数学通过、97次访问/103族/7150分解，通过减少门；数学37.869832ms>25ms，完整outer265.636592ms≤450ms，因此参考实现成本FAIL停止。原raw402928B/SHA `d11b2ba4d89aabaf79cf1799950bcb38edbd9dcb8f599be71738188858a5df8c`、源/ELF及失败保持只读，旧真实670没有重跑。

随后先冻结CONTACT_ROW_CONE_EXACT_REUSE/BUILD，零新native只读原轨迹：119784试算只有13632个不同(group,leaf,family)，1556点内积只有479个不同输入。先以旧实现复现重复计算回归失败；新实现仅对不可变(P,q,c)复用已处理族/点前缀，保留数值赢家、原严格平手顺序及原浮点运算顺序。没有参数/种子/排序/精度/QR配置搜索。

唯一新实现同输入回放全部必要门通过：97次访问、7150分解不变，13632实际试算+106152复用，479实际点内积+1077复用；数学15.546025ms≤25ms，完整outer215.777056ms≤450ms。raw411862B/SHA `4b111ed41c6cd8f3a31be608b572e7d02ace26eb02313030f8436c82ce46c52d`。独立identity只排除预先声明计时/工作计数，133记录全部数学类型/浮点位/族/发现次序/非负权重/残差/U/L/点来源与原参考完全相同。不是近似相等，也不把两个一次测量当公平性能统计或WCET。

两份隔离源Fraction读者逐完整原P/box核全部原严格点、公开残差外包补偿、完整成员、运行时全局gap及原120固定L，报告SHA相同：`1d1acd8a18d1cf916555d8a4b850414e02dade5a8734e5316ae943160ff69ed7`。最终所选证书含206个n7/rank6，不默认满秩。完整parent时钟含输入open/spawn/实际parse、Frame复制验证、所有QR/试算/发现/下界/构造/必要编码、实际输出flush/close/fsync/exit；其余耗时不全称IO，冻结/哈希与独立读者另报，准备原输入20.398095140s不隐去。

## 回归与结论边界

最终开发/空复制源隔离21 GTest/20 Python通过：rank6残差、参数与方向适配、负/失败oracle、stale/nonfinite、乱序/版本/期限、舍入变化、失败后高generation恢复、点不跨版本、逐次调用复用与平手来源、损坏/缺失证书、进程超时保留部分输出及原参考合成逐位同一。小型reference_synthetic.cbor.xz及合同保存旧实现合成结果；原670失败和冻结baseline/输入/外置证据全部保留。一次测试启动遗漏ROW_CONE_PROBE环境的两个setUpClass错误留存，按已声明环境重验20项通过，没有借此新跑真实输入。

AGENTS规定另建全仓三包colcon build/test/test-result均exit0，791测试/0错误/0失败/0跳过；14原VRX blob逐固定Git树核验离线复制。没有改共享源/旧安全门/NMPC/plant，也未启动节点。

本结果只通过必要670筛选，允许另冻原5500、真实现场发现及完整连续包络/窗口开发协议。未支付新源phase/cap/product/RHS、真实LP与严格点生成、初始化/更新/长失效重捕获和全部必要输出成本。未获得新完整200cell窗口或实际可采用长度，更未证明真实当前可达。原110−假定50=60ms<Tc100、旧另160ms理想窗及旧实际source193 288.105586ms后0保持；不以215.777056ms静态筛选扣旧窗当source。完整因果源50ms、真实发布/交接/命令采用、原plant接触反弹/连续Tc驻留恢复、未见controller/失配非对齐/五场景公平和完整目标仍未完成。所有旧STOP保持，算法失败不是物理不可行证明。H0/source/adoptable/fullgoal=false，唯一当前入口NEXT；只离线，不push/reset/clean/删除证据，不SITL/在线/实机/Land/Disarm。
