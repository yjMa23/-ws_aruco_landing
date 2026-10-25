# 当前收缩完整约束与返回证书审计结果

2026-10-25，基于b8fc2eb。此模块只读原证据，不运行新的LP、producer或controller。理论和构建说明先于实现冻结；预算分母在执行前明确为trial+certification，保留澄清前原稿及时间收据。[证据索引](CONTACT_CURRENT_CONTRACTION_SUPPORT_AUDIT_EVIDENCE_INDEX.json)。

原完整proposals.jsonl为79,628,730B，SHA cf68aa7ae07cb2c367f17a8bb1e25849a1f044d9256709b6ab0fb946ff95e459。全量544个系数批次/550个目标上下文身份闭合，仅固定193用于当前核验：275目标/105486保留行、272个四系数事务/1088返回。原12owner流完整251帧/47657记录核同；992公共返回除事前封闭计算时长字段外逐数值、原行、q、signed dual、停止及枢轴一致，另外96次是真实另一运行返回，不伪造原owner事件或拼接其时钟。

每个完整pre/post P的A与中间稳定box位型相同，所有b单调不增。171观测的全部RHS按原外向差分重建，父product min、原尺度、频域、幅值、噪声、物理先验及版本均闭合。1088原稀疏证书及125完整非负native dual分别由Fraction和80位核对full rhs+L1单位盒残差，在前后P都有效；原signed dual没有截负。返回稀疏行集仍不是末基或严格可行点，此处只证明本次完整收缩，不把全历史单调的UNKNOWN改写成已知。

全部系数业务：574 cached、125 native、1012 pivots。由原support_impl循环语义，必要认证尝试下界B=cached+pivots+valid native=1711；没有计入初始候选、末态认证、factor/scan、编码和其它业务，不能当完整费用或实测速度。重轴如下：

|轴|cached|native|pivots|B|原post-P trial|原post-P certification|15%×(T+C)|
|---|---:|---:|---:|---:|---:|---:|---:|
|2|174|33|330|537|14255|10910|3774.75|
|4|127|70|535|732|13803|10607|3661.5|
|5|273|22|147|442|19267|13407|4901.1|

B均未超宽松必要预算，故结论为UNKNOWN，不能据下界给联合≥85%减少或新源50ms通过。不同warm交错的未来费用仍未知。旧静态post-P native≤60及core25/owner10.290698/parent450/CPU1s父3s的失败判定保持。完整源native统计域与该静态门关系已向用户提出澄清，尚未答复；本模块不变更门或执行依赖该选择的完整候选。

两份1355文件完整源码复制，冻结审计数学不变；两报告各6177012B，SHA f425cca8689198ae125782f277f4ad696b5eae380ca1317dd2d48307e9ead566，逐字节一致。各包装器含import、全部原输入/1088证书、pre/post P和报告fsync为37.291019093/37.390532244s；这是独立证明读取费用，不是源或完整含进程退出父钟。Popen禁止、native0、producer0。实际后仅追加真实夹具/测试，两复制各12新Python、722旧Python，原三包重新build/test/test-result791零错误失败跳过，无运行节点。

105275B gzip真实夹具SHA f75f7be58a2365f49d29cd6435fbf940c428d2f3fb8bd4e005955140a47ef0ae，解压后366090B/SHA d817330b39edabbda7033e3b75a6c29b65008987fb37fe100f53f7104a28163e；包含原模型86未变更/缓存、158完整四native及16pivot/344行收紧。完整source/target/model/P及signed dual保留。首次复制清单路径错误、缺复制的导入失败、夹具尚未写完的测试错误、跨文件系统rename失败和回归包装器语法错误均留日志/收据；修复的是读取/准备流程，原输入与数学门没有更换。原未压缩夹具另存保留，未删除证据。

原160ms理想连续窗、假定50ms后110ms及core85.295005/owner62.462777ms STOP保持。本次无新端点/窗口、真实发布/交接/采用钟、可达性或plant接触驻留事实；source/adoptable/fullgoal=false。当前唯一后续入口见NEXT，完整源50ms/初始化重捕获/必要实际输出、真实命令驱动接触反弹连续驻留恢复及五场景/未见controller/失配非对齐/公平baseline均未完成，原5m/30s/5mm/Tc100/39或42/solver/接触/GT边界保持，仅离线，不push/reset/clean/删除证据。
