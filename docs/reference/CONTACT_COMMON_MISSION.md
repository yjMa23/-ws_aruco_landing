# 共同输入与执行模型下的视觉后完整离线任务对照

2026-10-12，实现前登记；仅 explicit known-synthetic development、ROS-free。上一轮baseline vertical证据已封存，全部FAIL保留。冻结原类/YAML/节点、原库、solver门和失败输入不改。此处“完整”指从已完成视觉接管的共同5m初态，到任务结束/有限预算/模型域失败的完整时间轴，不宣称上游GNSS/相机或接触后模型已完成，最终GOAL范围不缩减。

## 共同输入、状态和输出

五原reference_scenario运动加原25m/s不可行场景；同COM(.04,−.025,−5)、Rx(.005)Ry(−.007)、v=0、初始hover14.715N。同33物理/几何参数、native默认参数、physical thrust mapping29.43N/normalized、ideal-rate COM RK4，控制20Hz/.05s ZOH、评价.005s。默认synthetic body-origin feedback由同一COM→B公式形成。

每scene/clock只生成一份原21coarse/201dense解析绝对mean+四通道.0001误差、控制误差.001N/.0001radps、同source age/trust/source identity，原known-synthetic声明不当作真实校准。基线消费同当前position/velocity/tilt及CV/PIRMPC参考，未来twist仍不进入冻结QP。proposed消费同packet/trajectory；每方法自己的当前body和实际上一次控制是独立反馈，不伪造相同plant轨迹。源逐文件SHA和逐值重构证明共同输入。GT仅显式SYN生成/plant/独立评价，不接在线路径。

输出全部原请求、backend diagnostics、owner事件、actual adopted command、执行段和指标、未提交碰撞trial及任务结束原因。成功率/实际触地/false-safe/rebound/settle仍为null或未测，不能把预接触捕获替代真实接触。

## 方法与任务时间轴

Rule/Relative/PIRMPC保持上一轮原visual后vertical接线及完整下降授权的显式offline flags，从共同初态运行；不注入“NMPC式”终端目标。30s mission budget；原reactive window1s和全部原height/速度/参数不调。原reset/fresh、恢复reentry lock和native double FAIL作为冻结行为保存，不修改。

Proposed在同原Rule视觉后任务进行下降，final授权关闭，到原TEST_HEIGHT才启动ContactWindowTask。当前视距/估计器在本实验声明可用，并不证明真实传感器覆盖。所有方法共同给定机会带[1014.60,1014.65]，proposed枚举唯一coarse端点T=1014.65；该时间在新实验运行前由原5m→2m→.8m→.5m分段速率（6+4+2.5s）、原1s窗口和约1s终端时域预登记，不依据本轮actual选择或顺延；不是已验收的一般在线机会生成。此前和WAIT阶段原TEST_HEIGHT位置任务仍实际执行，COMMIT请求后只使用已有独立采用缓存，独立接受请求和BODY_RATE反馈分开，当前命令需原owner门；每周期只有一个实际消费方。原two-confirm/.5s WAIT/.8s RECOVER保持。任务mission deadline设全实验绝对1030，与旧1002/固定失败实验分离，不更新原输入或预算。

共同zero-compute/adoption-delay执行模型只在20Hz控制事件采用已计算有效命令；这是显式nominal比较，原50ms pending/receipt模块不改，也不能证明真实compute delay。完整controller→native/owner接口50ms预算由共同runner拒绝迟到采用，保存raw0等原诊断，不调solver门。NMPC物理输出按29.43形成normalized wire；超1仍由原owner拒绝，不把29.43与OCP30混同。正常POSITION缓存的独立held-reference当前查询保留原采用时刻，不能把姿态测量冒充命令参考；terminal阶段按原已采用rate传播独立参考。

T仍未真实触地或solver/owner/时限失败时，terminal API无新命令/无直接plant推进。独立执行者只按既有授权在20ms恢复空窗重放旧实际采用缓存，单列风险和原origin/age；request .002、独立POSITION反馈 .010、首次native .020分开。独立恢复复用冻结Rule水平tracking及原RelativeDescent severe=true参考，默认2m/.30mps，不用GT或自制PD；body/rate/thrust和目标的跳变/39余量全部记录，不剪裁制造连续。上升≥.05m且vz<0是已用接触前恢复criterion；超.8s未达到按原预算中止。新任务不虚构恢复后实际触地；结束原因包括RECOVERED_NO_TOUCHDOWN、ABORT、未提交模型接触边界和预算到期。

## 消融和验收

同组输入/初态/执行者实际运行PROPOSED、A-UNC（保留源bounds但消费时显式忽略）、原A-CP/A-PRED/A-ATT OCP variants；外层原point/path/42门保持，因此可能拒绝消融控制，照实统计。它们不等于impact-only/tracking-only OCP消融；后者仍须独立artifact/derivative/codegen资格，不能用改阈值伪造。旧A-CP失败仍保存。

实际执行失败不替换输入重跑寻优。全部39/42、foot gap/normal/tangent、p/v/R/omega、J/E/separation、等待/恢复/选择/错失（仅对显式给定机会）、完整求解及全API mean/P95/max/deadline miss分别保存。trial gap≤0则不提交，该执行模型域失败不是成功，也不是实测碰撞；原path负样本不隐藏。独立Python按同源/采用事件重放所有实际RK4≤1e−10、point≤1e−12/native float≤5e−5、39/42/指标≤1e−10及输入identity；不调用被测二进制/native。

原相关回归及安全33纯CPP symlink/compile_commands、源/依赖/argv/env/exit/SHA保护继续；全模块和真实接口最终准入仍欠。真实H0/联合EMPTY；无SITL/接管/真实动态下降/接触/采集/实机、无stage/commit/push。

## 本轮实测与解释

原登记48组已实际执行和独立重放，结果25完整周期超时拒绝、15未提交下一步碰撞trial的模型域终止、8预算到期；terminal采用0，本轮没有恢复执行。完整周期包含同步诊断快照写盘，API/backend另列；不得去掉该计时边界重分类原25FAIL。停止处指标条件于最后adopted command，1条零物理消费时间采用另存；跟踪e_v采用desired r_DC，impact速度采用actual投影点，不能混同。详见[结果与封存](../results/CONTACT_COMMON_MISSION_VALIDATION.md)。
