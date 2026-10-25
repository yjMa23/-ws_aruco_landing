# 当前四系数收缩完整P、返回证书与数值循环：有限只读审计

2026-10-25，b8fc2eb后、实现前冻结。既有单位置族、过去证书、换参考的完整性能路线均STOP。本审计补齐真正联合算法必须支付的实际contract业务，不实现/运行新源、LP、行族扫描或旧均值见证规则，不改任何原P、profile或失败门。

## 新找到的完整输入及范围

原joint_proposal_capture_20261024/proposals.jsonl包含两个已见frame100/193的全部544次四系数事务与550个source/target上下文；原SHA cf68aa7ae07cb2c367f17a8bb1e25849a1f044d9256709b6ab0fb946ff95e459。旧Fraction报告94ef12f1…8c8f687、dyadic报告cba676af…3c4884、非计时身份79e7cddd…133360已核。旧均值188/275及15ms失败保持，不重跑或构造另一均值。

仅取frame193全部272个coefficient_proposals及275个witness_candidate目标，逐key=(episode,axis,generation,leaf)/frame/171样本/观测钟/spec/版本绑定原当前input407112a9…ff0ca的275P/105486保留行。原owner完整12流/251frame/47657记录按原索引核身份；其中193的248个cap/product事件共992返回，必须与完整另流对应结果逐数值/标志/原行/方向/停止/枢轴/原signed dual一致，只按原封闭计算时长字段mask排除计时；不能泛化删除*_s（H_s/物理秒保留）。另外96返回不是“补造原owner事件”，须标另流已实际返回、原owner未记录，另一运行费用不拼入owner钟。原完整成本诊断c0ee58da…de83f的1088/125计数只做交叉核，时钟分开。

## 完整收缩前后P及证明

同key的source是本次四系数调用前P、target是本次cap/RHS后的当前P。两个矩阵都是真实已归档的完整P，不把row_pool当全P。target须逐binary64与原input对应P/spec/版本同，source与target的A、列数、原稳定box顺序逐字面同，全部target.b≤source.b；幅值外spec不变。稳定box/初始观测数从原真实product_bounds_initialized锚定，不能从双变量长度或稀疏证书推末基。原未增广native dual在initial_rows以后加2n，原稀疏行不重排；独立末尾数学unitbox不移动真实box。

按原固定±e2/±e3顺序核全部1088返回的q/有限性/原backend失败门；原稀疏权重和已采用完整dual分别以原A/b、非负λ、全精确L1残差认证。保留原完整signed dual；负输入不截断造成功，异常/缺失即拒绝审计，不补LP。对selected源证书的当前P重新计算上界，收紧rhs保证不增；这不是新未来cap质量/最优/严格点资格。Fraction和80位核同rhs/残差，新读者LP/native0。

由原source upper计算ranges=max(−1,−U−)/min(1,U+)，按原binary64外向contract/product_support_bounds操作次序算A_new与β。β须与原source产品界取min，不能只比较下一潜在提案或猜parent。target幅值/四产品面/版本须与实际更新同位型。再按原观测171时间、旧A与新A、原radius/reference构造每条观测行RHS差：difference=(oldA−newA)·radius²·(t−reference)²/2的区间下界被减去，std::min保留原b；原初始观测/中间box/追加行映射不变。重核全部RHS，非观测/非产品面原样保持。整个pre/post P单调是本次完整矩阵事实，不将先前“只有消费行”的UNKNOWN倒填为全历史单调。

## 逐枢轴认证必要义务

原Session::support_impl在每个不同基的while迭代先执行完整非负原行/box残差certify，再选择一次离开/进入行并令pivots增加；循环/最后factor失败可以少一次末态certify，因此认证尝试次数保守下界为pivots，不是pivots+1。cached直接返回至少一次认证；有效native至少一次完整dual认证。故保守下界B=number(cached)+sum(non-cached pivots)+number(valid native)。未计初始unitbox、Cache候选、末态认证、backend basis提炼、所有factor/行扫描、编码输出与初始化费用，不能把B当完整工作或CPU；原100pivot/ROBUST100iter/四1e−9保持。

按原真实停止元数据计算每轴及全量B/缓存/native/stop分布，全部零/失败/超时保留。原全局位置事务的端点+系数trial分别14255/13803/19267，certification另单列；trial与certification不是同一计数，不能把B直接除以trial伪造节省。对较宽松的联合T+C义务门作必要检验：只保留旧contract轨迹时，若认证下界B已经超过原trial+certification合计的15%，即使全部其它义务免费也没有≥85%联合计数减少的同次机会，停止推广该保留轨迹策略；若未超过也只能UNKNOWN，不能据下界称完整工作通过。不据另一运行时间或这个下界推任何新算法的未来下界/WCET；若移除旧current交错会改变warm轨迹，新的完整cap费用仍UNKNOWN，不能假定自动变少或免费。

原静态post-P事务的native≤60/core25/owner10.290698/parent450/CPU1s父3s仍原样保留，不重新判原失败为通过。完整原因果源的native统计域与该静态门的关系须明确，不能隐藏已知125个系数native或将其填0；此范围正在向用户澄清，本审计不调整任何门或推进依赖该选择的新完整算法。源50ms和原求解器数值验收/全部实际周期一直保持。

## 验收、终止与总目标

固定一次只读全量核验：272/1088、全部275目标/105486行、992精确公共返回/96另流返回、完整pre/post RHS、原native计数与逐pivot下界闭合，两复制报告同数学身份，禁止Popen/LP/source。任一缺失/错版本/错A/错父产品界/非有限/负权/数值界不成立立即停止并保存最小反例，不换输入、补solver或把错误当物理不可行。预算不足即停该旧收缩轨迹推广；不继续扫四族/旧排序或跑昂贵完整事务救门。

本次没有新连续窗口，原同输入参考160ms物理窗、假定50ms后110ms及成本STOP保持。完整及时可达可采用窗、真实观测/发布/交接/采用钟、四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍未验收。原5m/30s/5mm/Tc100/39或42/solver/接触/GT边界不变，GT只传感器仿真/独立评价，不用名义中心/人工近甲板状态替实际状态；已见仅回归，source/adoptable/fullgoal=false。仅离线，不SITL/Gazebo/实机/Land/Disarm，不push/reset/clean/删除证据。
