# 因果Singer预测生产者与连续条件界

## I/O、时钟、假设和边界
冻结均值合同见父frozen_mean_model.json（e228f69f7a98d091a3bba58dddb981577a4a82e71c3445e686357ce7257081ae）。本模块去除旧development Source装载封装的限制，提供仅接纳当前对齐观测的离线生产者；生产者不读取scene/profile/GT/未来样本/校准结果。输入为构造时冻结的episode/seed身份与连续tick0..600、origin=1000+.05*tick、available、relative Pose3d和图像时刻原body NED位置。pose为deck-up→NED/m/rad，绝对测量z=rel+body，零惯性原点UAV速度，exact-image-time-odometry假设不扩域。身份/时钟先拒绝、不改变历史；测量异常仍由原DeckMotionEstimator/config2门决定，不重新筛选、修正或填补。
同一原estimator给出status、valid/age和原21节点q/w/alpha；新平移Filter(.25)仅按原status0/1/2接纳z。初始化/reinit清历史，missing/reject不更新，valid集合保持。原计数规则不变。新输出coarse21、dense201均值及status/age/supported，始终H=0/NOT_CALIBRATED；supported只指校准候选集合，不是概率或可采用资格。新结果不携带旧joint artifact、source proof或旧CA球。缺测保留age并预测，不延长1s原有效域；失效无均值，不用GT补空白。不修改生产/窗口/owner/控制/plant。

## 连续均值
每轴(p,v,a)用同一冻结Singer矩阵F(delta,.25)推进，a衰减exp(-delta/.25)，p/v是其积分，详见CONTACT_SINGER_TRANSLATION_MODEL的SDE/Van Loan精确离散化。coarse均值仍由父Filter.predict(origin+tau)计算，必须与父六模型中选定模型的全部57545行逐浮点字段同一。
cell左锚tau_j到tau_j+d (d∈[0,.05])，平移取F(d,.25)*[p_j,v_j,a_j]；姿态q(d)=Exp(w_j*d+.5*alpha_j*d²)*q_j，w(d)=w_j+alpha_j*d、alpha固定。coarse节点使用原数值锚，非锚点使用该cell流。全21后缀均检查finite/unit/grid及相邻Singer/SO3一致性（1e-12纯数值重放预算，不放宽任何安全门）；非法后缀不允许只用prefix。球与资格仍为空/H0。

## 四通道连续条件界（数学函数，无校准资格）
给定同一联合事件下cell两锚误差球L/R和真实全时域界|v|≤2m/s、|a|≤5m/s²、|w|≤3rad/s、|alpha|≤1rad/s²。These are unchanged declared canonical-domain hypotheses, not new empirical certificates.令h=.05、d∈[0,h]、e=h-d，B=5+|a_j|（Singer衰减使本cell预测加速度范数不大于左值），C=1+|alpha_j|，A表示用左cell流到右端与实际右数值锚的p/v/angle/w偏差；path(u,v)=.5*(v-u)*(|w_j+alpha_j*u|+|w_j+alpha_j*v|)，由范数凸性为旋转路径积分上界。
位置误差二阶导范数≤B，对其线性弦余项积分得r_p(d)=(e*L_p+d*(R_p+A_p))/h + .5*B*d*e + 2e-12。速度误差Lipschitz≤B，r_v=min(L_v+B*d,R_v+A_v+B*e)+2e-12。SO3测地距离满足三角不等式，以真实旋转路径≤3d/3e与预测path相加，r_R=min(L_R+3*d+path(0,d),R_R+A_R+3*e+path(d,h))+2e-12。角速度误差Lipschitz≤C，r_w=min(L_w+C*d,R_w+A_w+C*e)+2e-12。
端点直接保留输入球，不据新均值缩旧球；以上输入球必须来自未来新联合校准并另验全运动合同，当前仅做条件数学验证（含构造满足界的真值、任意cell偏差和严格数值预算），函数返回Bounds不返回H/资格。新的连续证明用Singer流重新推导，不能调用旧CA build或拿旧CA artifact配新均值。外域/不支持/错时钟/新cal-test失败均不得获得资格，固定H≤1和原39/42保持。

## 前瞻校准、独立测试和controller冻结
本RUN/prospective_protocol.json在生成任何新cal/test/controller数据前冻结。保持原canonical五运动、原噪声/可见性/15s loss、exact odometry与20Hz/30s/601tick。全新cal seed_base=1210000000、每scene99，test=1310000000每scene100，controller reserve=1410000000每scene20，scene_stride100000、replica1起；所有uint32、集合两两不交且不与旧开发或held-out namespace相交。controller源须另在共同实际执行模型与权重/基线中共享生成，当前不生成。
从父选定均值的原development每scene/21tau/4channel supported maxima冻结正scale，禁止cal/test调整。每episode score=max_{supported origins,tau,channel}(error/scale_scene)，cal99个score取rank99，b_scene=q_scene*scale_scene，全局b=max_scene。alpha=.01，在假定episode交换性与同源条件下是有限网格joint预测集合；仿真经验覆盖与真实安全概率明确区分。test100/scene仅检验每episode joint全部支持点是否在b内，每scene覆盖至少.95、每episode supported fraction≥.50；不以test改变artifact、scale、model或门。任一失败完整保留，禁止再搜索、调noise/gap、换seed或只留首请求。
本模块先完成生产者/连续合同的两隔离构建、原五development全量比对/独立数学重放及相关回归；未完成前不生成这些前瞻数据。本模块本身不声称已校准或已完成未见controller。后续校准/独立测试必须先封存cal artifact再揭示test，不重复使用旧held-out调参。

## 验收
两独立C++17构建；生产者对全部原3005帧的status/valid/age/count/support及21均值逐字段同父选定模型（角字段同原）。完整201格点共相应全部dense输出，独立Python用SciPy指数和四元数数学重建，最大差≤2e-9；对上述条件球做独立解析路径/数值采样反例检查，但不把采样当连续证明。缺测/拒绝/原reinit、非法身份/clock、非法末端、非有限/非单位q、域边界和端点球保留必须有GTest。保留全部FAIL。
完整均值/元数据用固定二进制记录同步写入文件，压缩仅在该完整生成进程结束后离线执行，避免前轮stdout→xz管道反压；每帧记录输入行读取/解析、估计、21预测、201连续均值与实际同步write到完整period边界，另外记录自身成本记录后的第二wall及进程总成本。所有样本统计mean/P95/P99/max/50ms，不挑快重跑。数据预存在sensor-only CSV，未含像素生成/检测或控制/plant，不能称完整上游或WCET；前轮291>50ms样本保留。literal封存/实际恢复后重放，两build均值二进制完整同一（耗时单独文件），核Git/staged和父全部档案SHA。全部离线总目标仍ACTIVE，无stage/commit/push。

SO3路径推导补充：Exp(phi(t))的左平凡化导数为J_l(phi)phi'，J_l在轴向奇异值1、垂轴奇异值|2sin(theta/2)/theta|≤1，所以实际预测旋转路径不超过integral|phi'|；这说明reported w虽不是q的准确导数，上述范数凸性path仍给有效上界。此处不改变冻结公式/参数。同步ofstream.write不是逐帧fsync；文件close/最终flush和进程成本另记，耐久fsync在封存/恢复流程核验。
