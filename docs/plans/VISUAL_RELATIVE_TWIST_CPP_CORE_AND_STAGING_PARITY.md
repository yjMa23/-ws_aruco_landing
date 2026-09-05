# 视觉相对twist C++核心与分工等价性

## 目标与当前边界

瞬时R0已通过combined design与prospective rigid-body held-out，但当前实现仍是离线Python。下一步为在线shadow准备最小ROS-free C++核心，并证明把视觉计算留在detector、把角速度/坐标补偿留在landing节点不会改变冻结相对速度。

先提交本理论/构建计划，再编码或做新评分。本轮不新增ROS订阅、publisher、运行参数、启动开关或SITL采集，不接管控制；只验证移植和代数分工。后续真实callback/control-time契约与default-off production shadow必须另行完整设计。

## 为何要拆分

当前detector已有ArUco角点、共面PnP、灰度图和相机内参；landing节点已有PX4时间映射、姿态、角速度和统一外参。把PX4订阅/时间映射复制进detector，或在landing重复完整图像检测，会制造重复链路。

现有方程对camera angular velocity是线性的。可在detector先求camera旋转坐标系中的相对twist，再由landing用同一时刻的角速度恢复冻结R0。这只是代数分工，不是新的滤波器、状态估计模型或调参族。

## 符号与约定

C=camera_optical，B=base_link_frd，N=local_ned，D=deck center。`p_i^C`为当前KLT角点在camera中的米制位置，`t^C`为camera→deck-center位置。`q_i`为去畸变normalized像点，`dt`为当前减前一图像sample time。角速度单位rad/s，线速度m/s，位置m，时间s。

定义投影Jacobian与单角点矩阵：

```text
J(p) = [[1/z, 0, -x/z²], [0, 1/z, -y/z²]]
A_i  = J(p_i) [ I, -skew(p_i-t) ]
b_i  = (q_i,current-q_i,previous)/dt
```

冻结离线R0先求：

```text
A [u; omega_D] = b + stack_i J(p_i)(omega_C × p_i)
v_DB^N = R_NC u + R_NB(omega_B × r_BC)
r_BC = [0,0,+0.14] m
```

视觉端改为求无gyro右端：

```text
A [w; gamma] = b
```

因为：

```text
A_i [omega_C × t; omega_C]
= J(p_i)[omega_C × t - (p_i-t) × omega_C]
= J(p_i)(omega_C × p_i)
```

在同一full-rank A、相同least-squares规则下：

```text
u       = w + omega_C × t
omega_D = gamma + omega_C
v_DB^N  = R_NC(w + omega_C × t) + R_NB(omega_B × r_BC)
```

w是camera旋转坐标系中deck-center相对位置的时间导数，不是惯性相对速度；gamma是camera中表示的deck-minus-camera角速度。不能漏加 `omega_C×t`，也不能重复加deck-center杆臂。真正的NED刚体转换在未来landing端仍集中于coordinate_transform。

## 输入输出、适用范围与失效行为

新增detector ROS-free core只接受当前米制点、当前deck-center t、同一identity的previous/current normalized endpoints及dt；输出`w,gamma,rank,scaled_condition`，不接受绝对线速度、PX4状态、GNSS、GT或预测。没有数据源切换、bias/gain/window优化。

严格复用冻结契约：dt在[0.020,0.050] s，至少8条track且生产调用端至少2个marker，z>1e-6 m，所有输入有限，A rank=6，scaled condition<=1e3。scaled condition按前驱列范数缩放定义实现，不用另一个cond定义替代。失败返回std::nullopt，不能输出零速度冒充成功。

核心只处理已建好的对应点，不移植KLT/PNP前端。本轮不更改detector主回调、单Marker fallback、previous pose或视觉阈值；因此也不能宣称完整C++视觉pipeline已验证。

## 模块与依赖

在aruco_detector已有core库增加用途明确的`visual_relative_twist.hpp/.cpp`，用C++17和已有OpenCV core矩阵/SVD能力；不引入Eigen/新solver/JSON库。公开接口写中文Doxygen，说明camera旋转frame、单位、输入检查、返回值与失败行为。

使用当前OpenCV 4.5.4（Ubuntu/ROS Humble环境）；core/imgproc/calib3d/aruco已在CMake依赖中。本轮不需要video模块；未来KLT在线移植才添加已有OpenCV video组件并同步依赖说明。标准构建环境与命令沿用OPERATIONS。

添加一个test-only普通stdin/stdout replay probe：Python导出冻结origin的数值输入，C++用标准流读取并输出有限w/gamma/status/condition，不添加通用序列化层。Python负责原始Bag/PnP/KLT loader与结果JSON，C++不读取ROS Bag或GT。输入规模/解析失败必须显式拒绝。

## 验证顺序与冻结门

1. Test-first C++ GTest：纯平移、纯旋转、混合刚体运动，非零t和camera/body杆臂；dt边界、非有限值、深度、rank/condition退化。先保留失败检查，再实现。
2. 合成数值证明zero-gyro解加 `[omega_C×t;omega_C]` 与原compensated解一致，R0/S0平移消去性质继续成立。不存在可调候选选择。
3. 只读已冻结combined design，按原982 accepted origins导出同一A输入。使用原Python solver构造zero-gyro/compensated两条对照，再比较C++零gyro输出与重构后的原R0。
4. design parity通过后，才允许读取本次prospective rigid held-out（generation commit `23325f5`、994 accepted origins），做完全相同实现等价性检查；不读取旧reserved held-out，不在这份数据上调参。

每份数据要求：原origin/provenance及原relative评分回放PASS、candidate availability>=99%、construction/solve/nonfinite failure=0；C++重构R0对原Python R0的horizontal difference P95<=1e-6 m/s、max<=1e-5 m/s。原relative RMSE/P95/worst门与best-lag结论必须保持；不按新结果放宽tolerance。

所有门通过才为 `VISUAL_RELATIVE_TWIST_CPP_STAGING_PARITY_PASS`。否则明确provenance、数学、数值或接口差异，不接入ROS，也不把差异解释为物理性能收益。若失败来自定义不同，应修正实现以满足本文同一方程，不通过改变算法/gate取巧。

## 构建与可复现交付

在干净/隔离build目录执行OPERATIONS完整colcon build/test/test-result。CMake注册GTest和replay probe；记录准确probe路径、Python导出/评分命令、原始输入manifest及哈希、代码提交、全量JSON和所有失败。

同步根/包README、OPERATIONS、SYSTEM_OVERVIEW、NEXT_DEVELOPMENT_PLAN、DATA_PROVENANCE。必须区分“C++数学核心等价”与“完整KLT前端实时运行”，不扩大能力结论。

## 后续production shadow需解决的问题

核心通过后，下一独立计划必须明确：如何复用detector已有角点/PnP并保留原KLT阈值；如何用标准ROS消息携带同一image stamp的t/w/gamma及回调时序；如何复用landing现有Px4RosTimeMapper并保留latest-prior姿态/角速度的sample与release证据；如何处理不同节点回调次序、reset、缺失匹配和stale。

还必须记录真实ROS image callback/publish/consumer/control times与steady处理耗时；rosbag storage time只作存储排序，不能与simulation time相减。现有VehiclePoseHistory只保存位姿/线速度，且lookup会插值，不能冒充已具备最新prior角速度/release查询。新增最小只读shadow历史时不得改变生产位姿历史行为。

实际shadow将默认关闭、仅Marine安全高度、输出不进入estimator/MPC/setpoint/Landing Window/state machine。只有明确同输入隔离、时序、source coverage/accuracy、真实运行时资源与static/rollpitch回归验收后，才可另行计划safe-altitude控制A/B。当前动态下降/contact、NAV_LAND、自动Disarm继续禁止。
