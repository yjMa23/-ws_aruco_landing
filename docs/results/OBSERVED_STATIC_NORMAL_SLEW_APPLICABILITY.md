# observed 法向续控适用域与局部独立验证

2026-10-30。理论和实现顺序见 [设计](../reference/OBSERVED_STATIC_FUNCTIONAL_ACCEPTANCE_DESIGN.md)
及 [实施计划任务二](../plans/OBSERVED_STATIC_FUNCTIONAL_ACCEPTANCE_IMPLEMENTATION.md)。本项实现
新的 observed 入口，原静态 `normal_slew_mpc` 入口与 guard 保持；没有运行新增完整任务。

## 实现与结论范围

`contact_observed_static_offline/observed_normal_slew.hpp/.cpp` 直接求值原 Source
`world_mean_pva` 六轴二次模型及 `B Rz(yaw) Rx(roll) Ry(pitch)`，完整保留原非零
位置/速度/加速度/姿态/角速度/角加速度。原 packet 和七字段连续模型分别由可信
loader 闭包精确绑定；201点转录预算不代替身份检查，系数一ulp改动也拒绝。
runtime delivery保持真实值，原 observation/transport age0拒绝正延迟。

沿原零 rate 触前物理流构造推力仿射 gap 与
`gap_dot=n^T(v-v_d)+n_dot^T(p+R arm-p_d)`；不冻结观测法向。四足对同一节点
推力系数严格相同，故四条 gap 下界等价于最小常数的一条下界，保留原四常数/
最小足作为独立消元依据。C++和独立参考两侧核这一恒等式及锁足终端最小条件。
原增量代价、box/slew、OSQP配置/20000次上限、16格点、1s与0.1N预载保持。

ACK选择原最早有充分计划的格点并锁足；后续fresh forecast重算，1/2项尾部消费
原有序计划，PRELOAD使用当前完整mean原公式。控制只消费测量/IMU、原预测、
actual previous、时钟和POSITION确认，不读取Fn/contacted/GT或评价器结果。

每项名义充分计划由独立有向区间核全足footprint、严格无触前缀、closing父区间、
最早根隔离、原首触窗及速度门。附加预载也按原当前时刻公式逐项重建。
该结论是 `NOMINAL_CONTINUOUS_SOURCE_MEAN_ONLY`，不证明整个观测误差集合、
实际全程ODE、100ms驻留或实时资格。实际接触轨迹/驻留仍由完整独立读者和全程
连续验证器合取，不能凭本项局部结果提升完整gate。

## 可重放局部证据

本次统一根目录：
`build/contact_observed_static_20261028/source_numerical_recovery_20261030/renewal_20261030_134951/observed_normal/`。
全部使用既有等效隔离build的冻结编译/链接配置、新独占object/output和`/home` TMP；
没有改物理、Source数学、原数值kernel或旧证书。

| 证据 | 实际检查 |
| --- | --- |
| `final_cross_bound/commands.json`、`source_manifest.json`、`tests.gtest.xml` | 当前源码编译/链接成功，14/14 C++测试通过，源码快照与SHA保存 |
| `final_cross_bound/python_units.log`、`python_commands.json` | 6/6独立Python测试：完整导数、四足消元、原旋转顺序、端点正但内部首触、时长绑定、移动法向预载 |
| `final_cross_bound/independent_final.json` | 独立80位重建13份证据、2613 Source节点、58 QP和3918有向连续区间；17种破坏及1种同步篡改预载拒绝 |
| `actual_prefix_probe_relative_case/{actual_frame_119,independent}.json` | 真实旧diagnostic_3 frame119：state/previous/physical、原201点/四球/七字段逐值绑定及3变量11行矩阵独立重建；最大转录误差1.706e-18 |
| `review_binding_reproduction/{before,after}.json` | 修前锁足/顶层holds/同步预载3反例均误收，修后全部拒绝；完整损坏fixture保留 |
| `controller_boundary_bridge/static_ack.json` | 行消元前原OSQP status7与20000上限失败保留，未靠增加迭代或改容差绕过 |

14项C++测试还覆盖静态退化、非零平移/角运动项、精确连续身份/一ulp破坏、全部16
候选、10个fresh请求的锁定target与ordered尾部、actual cache/模型失配、真实delivery、
零rate不可达、无触和过快首触拒绝。独立参考同时检查可行性、KKT、互补、实际
governor、顶层/候选/矩阵/连续计划的锁足与hold交叉身份、ACK当前四足最小索引，
以及每个追加预载。旧完整FAIL和旧局部失败未删除或移动。

真实frame119探针只读旧未捕获前缀，`control_solver_requests=plant_steps=0`，不能
代替本次完整轨迹或首触/驻留。局部测试耗时没有被用于宣称strict可调度；原零年龄
条件下，真实计算延迟仍可能使新预测不可采用并诚实失败。
