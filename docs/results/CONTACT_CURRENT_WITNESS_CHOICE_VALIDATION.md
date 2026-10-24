# 当前严格见证修正与边际Taylor窗口上限

2026-10-24，96fd383后按编码前理论/BUILD完成。只修改共享demand Backend提案保存与lower选择、其注释/回归；原P、unitbox、noise、频域、物理先验、100iter/1e−9、WitnessBank21容量、phase失败/超时/错q锁存和持久current_ready/support_current门不改。旧六进程32/36 FAIL、全部原输入/失败/冻结baseline不变。

## 修正与有限现场检验

原“首个可行提案0.1遮蔽本次native严格点0.9”及“名义最大点MIX后反而较差”两个合成用例先在旧代码失败，旧源/ELF/日志保留。新upper保存本次原numeric、fallback primal及仅实际成功backend的primal，额外数值/严格核验推迟到需要lower时；lower去重、最多offer一个最强严格点，再逐候选按原POINT/MIX认证下端取优，稳定处理相等值。Upper.numeric保留原诊断，不误当最终见证。当前后端14项（旧6+新8）及原186/rev34完整P回归通过：Mock只加14重复box适配原已有回调行布局，全部384原行保留，点还在原384行重新严格核验；不把归档Mock接入现场。

唯一新单叶冷pair使用原186/rev34完整384行、171样本/spec/单位盒和原实际p−/p+方向及常数。运行输入白名单无point/λ/phase/GT；先负向upper不请求lower，再正向upper/lower，实际1 native支持、0 phase，最终POINT确为本次返回的native primal，全部原行/box严格可行。Fraction独立全残差证书与另一种整数算法通过，完整新证书gap=1.4399719047361592e−11≤1e−9，未以截负大界授资格。该新单叶证明与上一全cohort失败属于不同范围，不能补旧缺失四组或改标旧PASS。

完整native内部解析/构造/两upper/选择核验/lower/残差/编码/必要输出flush为2.178124ms≤5ms；runner含native创建/输出fsync为5.371189ms；外层含Python创建/导入/输入、全部输出fsync/退出33.203471ms≤50ms。静态原档案读取/抽取/输入编码准备另270.055724ms全部保留。这是根因子事务门，**不是原因果源50ms**，更不能替代旧94叶/六轴全部工作。观测→发布/交接/命令采用未执行，保持null；没有新完整窗口/控制/plant接触或驻留结果。

两复制源Fraction报告同SHA24f51fe9b412206c33ececb53a2f708610492ec5757d93d98beb536bb7869d63；整数报告同SHA530cffcc2c28519bd56a1b814902a4e61f4d73d1e0278f83582778ceb38ddd87。原始CPJ15648B/SHAdc40df97f62cd2f1f2b1993137c13c449dfbcbbb90ea76d51963bfcc9fb469bc。2204执行前保护文件在执行后未变，预执行源码/ELF/输入/库身份保持；当前run_pair CLI已锁，不重跑该固定pair。

## 对后续窗口表示的只读结论

另于审计代码前冻结CONTACT_MARGINAL_TAYLOR_CEILING_AUDIT。没有新native/source/GT调用，重新独立核原z轴94当前P、六组564完整证书及严格下界；在同一旧参考下，任何原LP边际盒至少包含对称半宽ρ=[0.002944090517431164m,0.01225752995713876m/s,0.031691532884932413m/s²]。原Cartesian边际Taylor表示即使乐观地令jerk及其他五轴误差为零，其垂向误差半宽仍至少ρp+hρv+h²ρa/2。用同旧参考/角PAD的80位区间法证明每个闭cell的|n_z|下界，再得到完整200cell的理想预算floor。

0.14–0.145s cell预算floor为5.054588123742112mm，0.155–0.160s为5.310945413700332mm，已超过原5mm；所有更晚cell也被该floor排除。全部200 floor均不超过原保存预算，仍可能的最长段仅[0,140ms]，所以固定当前边际Taylor表示在同原P/旧参考下无法达到原160ms门，即使把当前边际支持算到最优、单独减少jerk余项也不能解决。这是对表示的乐观**上限审计**，不是实际预测误差球、新窗口、物理不可着陆证明或对联合未来表示的限制；没有删原误差或拿乐观值发命令。旧实际理想窗仍[0,110ms]，110−假定50=60<Tc100不变。

两复制源上限审计报告同SHA65208b16e448757ab398c52095011c79d8d890e13e1a6be9c37ff87f23699f8f。该证据排除了继续只优化当前边际Taylor作为窗口改善方案，下一从NEXT唯一入口转向保留同叶联合未来相关性的连续支持证书；不重启K6/三段或已STOP六进程配置。

## 验证与限制

开发/空复制隔离22 CTest/213 GTest、新最终21 Python通过；旧cohort20、owner16、CPJ13（显式新worker/codec，无跳过）、direction20/batch20/demand23/resumable26/proposal17/persistent25/journal6通过；全仓三包791，0错误/失败/跳过，无节点。覆盖较好native/较好MIX、无实际backend不借primal、非有限/越界、同q/版本/非对齐旧安全门、容量/去重/相等、原phase失败与超时锁存、严格点/全行残差、来源伪造、时钟倒退/缺失/慢样本/失败退出、坏IPC前缀与上限算术。控制/接触门未改，已有对应全仓回归保持，未拿它们代替新闭环验收。

首次新CMake父作用域缺GTest/JSON imported targets造成链接失败，首次通用Python模块名被旧读者的搜索路径遮蔽造成两个测试错误，均保留并修正。首次实际后读者报告因源码盘短暂满而退出120，原空报告/日志保留；本轮RUN索引95文件逐SHA迁到外置retained_evidence/run_index并保持原路径，随后只读同raw完成delivery报告，未再次执行pair。所有原输入/失败/冻结证据均保留，不push/不reset/不clean/不删除证据。

完整因果源的初始化/更新/重捕获/全部支持/连续包络/必要编码和实际输出50ms、及时可达可采用窗、原初态观测→状态机→交接→Terminal NMPC→真实命令plant接触反弹/连续驻留与恢复、五场景/未见controller/失配非对齐/公平baseline仍未验收。H0/source/adoptable/fullgoal=false。仅离线，无SITL/Gazebo、在线接管、实机控制、Land或Disarm。
