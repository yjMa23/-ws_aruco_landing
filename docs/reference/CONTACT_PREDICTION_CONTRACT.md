# 接触规划预测输入与时间区间契约（编码前冻结）

日期：2026-10-11。上游DeckMotionEstimator/预测与校准证据 → 本guard → ContactUncertaintyTightening → 连续robust窗口/可达性witness → 四态任务。已验证模块和冻结基线只读，不重新写预测器/求解器。现真实joint contact/execution资格为空，本轮仅离线known-synthetic输入；接口的mean/误差/时钟数据结构不依赖SyntheticDeckTrajectory，禁止将真实预测转标synthetic。

## 1. 坐标、输入输出和来源边界

mean复用DeckMotionPredictionPoint：orientation为deck-up→NED，linear velocity/acceleration及omega/alpha均是甲板自身NED惯性运动。position可明确声明local NED，或冻结于预测origin t0的UAV **body origin B**、轴平行NED。后者必须同时提供p_B(t0)的NED snapshot、epoch/clock、sample time=t0、有效标志及确定性位置误差半径；不能用未来UAV位置或COM位置冒充B。

转换：p_D^N=p_D^frozen+p_B^N(t0)，位置误差球半径相加，不假设相关误差抵消；velocity不加UAV velocity；omega_D=R_D^T omega_N。若omega_N误差球r_w、姿态误差测地球theta，转为各自deck坐标数值的角速度球r_wD=r_w+2sin(theta/2)|omega_Nmean|。这是三角不等式，忽略姿态项会错误放宽。角速度/加速度norm envelope不受正交坐标变换影响，外部给出的运动界还须满足转换后core必要一致性门。

packet包含：clock domain/epoch/sequence、observation/origin/publish/receive时间、frame/冻结原点、prediction有效与tail/OOD状态、artifact id/hash、四个required-channel qualification（位置球、速度球、full SO3姿态球、角速度球）的scope/H、points及同点NED误差球和whole-interval motion envelope。pose正常但缺full rotation/yaw资格不够；旧normal-only trusted horizon不能填入full SO3资格。四渠道不可缺，有限非负半径且theta∈[0,pi]，四元数遵循已验64epsilon单位入口。artifact hash只提供traceability，不能凭字符串制造真实资格。

scope明确：NOT_CALIBRATED、EMPIRICAL_MARGINAL_ORIGIN、KNOWN_SYNTHETIC_DETERMINISTIC。只有显式offline-synthetic purpose加全部四渠道known-synthetic才能存入可消费packet；runtime purpose对以上全部拒绝。真实joint/execution资格未实现，runtime_qualified永远false。启发式point.trusted/estimator trusted_horizon不读取、不当证书；empirical marginal不能冒称trajectory/joint/contact-risk概率。当前正式10/10 NOT_CALIBRATED/H=0不改、不用于调参。

输出是同一source epoch/sequence、anchor index、请求区间以及转换后的ContactUncertaintyInput和实际调用core得到的39/42下界。Accepted只说明offline packet/运算合法，仍须看point/interval margin，不意味着窗口、reachability、COMMIT或实际接触。失败无contact_input，core payload默认NaN，不返回命令，不推进plant。

## 2. 缓存、因果性、时钟与故障

单线程ROS-free guard由调用方明确epoch/clock/purpose创建或reset；非法epoch=0/unknown clock抛invalid_argument且不改变已有状态。ingest深复制完整packet，防止调用方后续修改。成功源必须sequence>0且严格递增（新epoch仅显式reset），不是每次candidate query递增；prepare可用同一immutable packet多次查询。

obs<=origin<=publish<=receive<=now，所有绝对时间有限正值。epoch/domain必须匹配。now回退、未来stamp/时序颠倒或epoch/domain异常为clock fault，清可消费packet并latch，只有显式reset解除。sequence重复/回退、非法/异常/OOD/未校准输入也清packet，不能返回上一帧有效payload；序号最高已见值在epoch内保留，新有效序号才能恢复。没有默认hover或默认有效origin。prepare时间不得回退或早于ingest now；context绑定active source sequence防止新packet与旧witness混用。

保存的packet必须有1～256点（bounded work），tau首点严格0且其后严格递增，全部points均检查，不按candidate只看合法prefix而忽略坏suffix。不做插值、hold-last或外推救援，prepare必须选择真实point index。

## 3. age、H与时间集合

每packet明确maximum_observation_age_s、maximum_transport_age_s；均有限非负，对应外部证据的合格envelope，不提供放宽stale的自动缩短H救援。ingest和prepare均以now-obs及now-origin检查，publish/receive因果序列另查；prepare计入额外relative-clock mapping error d_clock。

四个H相对预测origin t0（不是最后obs或当前使用时刻）；H>0才trusted。请求区间[a,b]须a>=now、b>=a；anchor execution time与t0+tau[index]一致。数值匹配预算=max(1e-10,8*epsilon*max(1,abs(time1),abs(time2)))，允许的实际差额完整加入传播半径，不能假装时间完全相同。该预算只是double representation匹配门，不是实际clock offset资格。

请求d_clock>=0是预测域→使用域**相对映射误差**，不是两个独立绝对clock误差；d_contact>=0是执行时间残差半径。整个可用请求区间必须满足：

```
[a-t0-d_clock-d_contact, b-t0+d_clock+d_contact]
  ⊆ [0,min(H_position,H_velocity,H_SO3,H_omega,last_tau)]
now-obs+d_clock <= maximum_observation_age
now-origin+d_clock <= maximum_transport_age
```

范围比较不加正tolerance扩大H；nextafter超界仍拒绝。H=0不因候选靠近现在而放行。信息已过期不可由时间球扩大代替资格。anchor time匹配后的共同保守时间半径：

```
d_time = max(abs(a-anchor),abs(b-anchor))
       + d_clock + d_contact + abs(execution_anchor-anchor)
```

与输入执行时间半径不合并不明来源：执行部分的原time_error必须为0，guard覆盖并赋新值，否则拒绝。deck部分由packet构造，不读取调用方execution中的deck placeholder。uav_motion与deck motion均必须确实覆盖整个区间；guard只验证有限性和mean/radius必要一致性，不能从均值导数声称真实界已校准。

用新d_time直接调用上一轮core，按V/A/W/B积分传播两个刚体误差球、控制误差与完整39/42。tube代表single-held-control、fixed geometry/physics的anchor envelope；区间内控制切换点必须另作left/right limit，不跨跳变。单个envelope通过不证明整段approach；下一模块须覆盖所有区间并检查无空洞、控制可达性、同T validated witness。接触前终端gap门不是碰撞/反弹证据。

## 4. 实现落点、依赖和验收

新contact_prediction_guard.hpp/.cpp进入既有aruco_landing_math，普通GTest登记。独立test/contact_prediction_offline CMake链接旧contact/nominal/tightening与新guard；不需要ROS/acados/CasADi，无新依赖。复现toolchain沿指南§13（GCC11.4/Eigen3.4/GTest1.11/CMake3.22/Python3.10/NumPy1.26.4）。新构建/测试/输出在新RUN，七个历史证据目录及范围外源文件全量SHA、全索引/dirty保护。不得stage/commit/push或启动任何flight。

测试门：正常local/frozen-frame、nonzero rotations/omega和COM/B区别、时间区间和误差传播、四channel各H=0/nextafter越界、缺coverage/缺原点/错误时间、age与transport边界/delay、stale、tail/OOD、NaN/Inf/overflow、全suffix验证、epoch/reset、clock fault latch、sequence/深复制/新source binding、所有source purpose组合、转换后的各半径增大不得放宽core门。独立NumPy不调用C++ helper或solver，复核frame/omega ball/d_time/H集合与actual core39/42；沿原1e-9+2e-12元素门、1e-10抽样支配及1e-12零集合门，不删失败样本。

旧完整六场景/四消融的只读已知输入链按元数据/mean重建后通过guard再到core；记录合法/拒绝、所有异常和旧失败，无new solve/command/plant advance。该结果不能声称新的完整闭环或真实estimator校准通过。原tightening12例及安全package全C++回归必须运行，文档只记实际结果。完成后下一任务仍是连续robust approach覆盖、必要reachability+sameT validated witness和bounded四态完整任务；真实C/B/contact资格各自仍阻塞。


### Reset身份绑定补充（仍在编码前）

reset在清缓存/时钟fault/history外递增guard generation；prepare context必须绑定该generation以及active source sequence。防止同epoch、同sequence在显式reset后复用旧witness。epoch/domain/purpose非法或generation溢出先抛异常且保持已有状态。generation仅为本实例的软件身份，不是实机控制权或消息真实性证明。

### 独立验证入口补充（probe编码前）

独立stream probe每行创建新guard并消费完整packet，再prepare一条请求；输出实际转换后的90维接触输入以及98维point结果。lifecycle/cache/reset由GTest另验。NumPy独立实现NED位置与角速度球转换及时间/H门，并复用已归档独立point公式，不调用C++模型。集成仅重新消费原完整时段candidate/actual证据，构造显式synthetic来源，四渠道资格不得冒充production calibration。原请求与episode文件保持只读，新solve/command/plant为0。原不可行25m/s违反5m/s envelope须保留拒绝。此probe新增到allowlist，原保护快照和allowlist原hash保留，不扩大其他修改范围。
