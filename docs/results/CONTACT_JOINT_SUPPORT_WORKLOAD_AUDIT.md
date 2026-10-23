# 原完整支持工作量与并集极值只读审计

2026-10-24，9031135之后。仅只读已见原始数据，未执行新LP/QR/source/GT；所有停止路线和原物理、时钟、接触门保持。该结果不是新候选、源50ms或完整离线成功。事前范围、表达式和构建方法见[审计合同](../guides/CONTACT_JOINT_SUPPORT_WORKLOAD_AUDIT.md)。唯一当前任务入口仍为NEXT开头。

## 已核事实

逐原literal SHA配对2182输入/结果/时钟及EOF，包含1088 phase、15340支持义务、初始化和全部失败。以完整P、坐标和原binary64值区分版本，不从sameA推旧点或旧乘子可复用。14744实际native支持中14443次有完整n原面、301次含slack；596次无native含12零方向及584失效拒绝。36真实负权重仍原样保留。数值点和basis只作重复计数，不宣称它们是严格可行证明。

| 原始统计 | 数量 |
|---|---:|
| 完整P/坐标组 | 2139 |
| 逐P不同数值点 | 6553 |
| 逐P不同完整原面basis | 6401 |
| 逐相同A/坐标不同完整原面basis | 6273 |
| canonical权重项（phase及支持） | 4735724 |
| 其中非零（含真实负值） | 101587 |
| library权重项（phase及支持） | 4744604 |
| 其中非零（含真实负值） | 101703 |

canonical/library数量不同包含失败事务保留的原始字段，不能相互替代；不把负项当零。basis/map/primal/q/两份权重的原JSON数组值跨度合计85270037B，占原98427417B raw的86.6324%。这是本次完整LP测试协议的实际输出，**不是原完整源日志的85MB成本**：原源并不逐查询发布全部内部证书。不能从字节比例外推源节省或50ms。

旧独立数学全部合格的39600连续控制支持按(axis,derivative,branch,sign,control)分864组；3850端点按(axis,sign,tau)分84组。每组必须覆盖该axis全部原模型，合275模型，未使用新LP的14720通过子集。对原包络表达式`E=h(q)+objective_pad+additive.hi`（端点additive已含pad），以Fraction比较旧严格L与原向外U：

| 原表达式 | 组数/成员数 | 必低于其他表达式下界 | 剩余候选owner成员 | owner涉及的不同leaf |
|---|---:|---:|---:|---:|
| 连续控制支持 | 864/39600 | 38736 | 864 | 23 |
| 七端点正负支持 | 84/3850 | 3766 | 84 | 9 |

每组恰剩一个候选，相等不删除。这里的L加padding是**包络表达式的下界**，并非物理误差可达到的下界。统计使用了旧全量发现成本；未来若跳过某leaf，仍须在其原完整当前P上现场给出有效上界及支配证书。不能按已见owner固定删leaf、免费查询旧oracle或把该比例当速度预测。

## 因果依赖与成本限制

源码消费核对：`persistent_axis.cpp`先在旧P求coeff4，再产生cap/product/观测RHS；current6位于新版本，未来14也须对应正确版本。不能把24方向视为同P一起处理。bootstrap还含phase及旧anchor/暖槽依赖。`Axis::predict`逐leaf合并min/max，CurrentStateTaylor中心由全局当前界产生，jerk仍取全leaf最大；连续消费者不能只保留某个future owner而省去这些依赖。

逐同一原raw的inclusive时间按原查询context重分解；只减完整函数时间、不重复加更新：

| 帧 | phase数 | coeff/current/future数 | 原math | 假定仅future免费 | 假定current+future免费 | 假定全部phase/support免费 |
|---|---:|---:|---:|---:|---:|---:|
| 冷100 | 1088 | 3252/1650/3850 | 1.646952616s | 1.535684482s | 1.451140631s | .302627422s |
| 193 | 0 | 1088/1650/3850 | .726559549s | .578866663s | .471059671s | .310295669s |

这些是**保留其余本协议不变的条件成本界**，不是普适物理下界；不等于完整因果源的测量。它们足以排除“只合并current/future极值、其余流程不改”的局部实现：即理想免费仍超过原450ms开发门，更不能推50ms。下一联合方法必须同时说明初始化phase、coeff→cap/RHS、版本化必要证明及构造/实际输出的工作量下降。尚未选择或实现新的联合候选，不重启旧LP/profile/精度/顺序/逆/QR/选行/K或分段搜索。

## 验证、失败记录与复现边界

主审计18.320076111s，第二独立Python实现15.190155819s，均为评价耗时。第二实现不导入主审计，用递归JSON成员扫描重新核原数组字节/权重计数，从原raw及旧证明逐组重算Fraction支配；全部948组一致，45份冻结输入前后SHA不变。复制源至空隔离目录的12项边界测试及同一完整第二读者也通过；系统Python与旧大数据外置，非干净机新源构建。

开发12项新测试及原47项只读回归共59项通过，覆盖signed zero/负值保留、非有限/布尔拒绝、basis/slack映射、严格相等、缺失/重复/错axis、极小有理差和JSON字符串/嵌套。未改C++、共享源、安全门、控制器或plant，未调用新native。首次全目录discovery因`test_verify_core`需要未设置的`TRANSACTION_PROBE`而setUpClass报错，原失败日志保留；未为消除该错误重跑已停止native。后续显式列出六个纯只读测试模块，59项通过。合同内单独12项和隔离12项从开始即通过。

原160ms理想连续必要窗、假定50ms后110ms及旧实际source193延迟288.105586ms后剩0保持。本轮没有重算新窗口，更未认证实际可达/交接/采用。H0/source/adoptable/fullgoal=false；原初态约5m、30s、5mm、Tc100ms、39/42和原NMPC门不变。完整因果源50ms、真实命令plant接触/反弹/连续驻留恢复、独立未见controller、失配非对齐和五场景公平均未通过。

## 证据索引

全部原件位于`build/contact_joint_workload_audit_20261024`，不提交build/大数据、不删除旧输入/FAIL/冻结baseline。不另称本轮新归档或archive恢复。

| 原件 | SHA256 |
|---|---|
| `before_execution.json`，45文件/源码/旧报告冻结 | `080ac943c15db3397942ca9a8104aea395aa50ffc3e65b8f5f657cac73f67f8e` |
| `audit_report.json`，533599B | `705d5e817f9aad46f08eab90cf5135c989190ce4f9b71e73ca54b8c5626178ef` |
| `independent_review.json` | `d90fde95981c14b6682e37e80c3fad874520624991adb350f2c43bff625a8071` |
| `readonly_regression_tests.log`，59项 | `6999466bd47ea9c9d8391710c3ff466e3272be8b6be31862639ed3901734edc0` |
| `isolated_tests.log`，12项 | `1e8bd350888abbf367da040097cbf2563f78c50bea81450292c478443b86a0fd` |
| 首次discovery失败`development_tests.log` | `551031254c4636b9c33bca3d0fbb49839de333d63b5cb31ae3a06164c704a95e` |

`dependency_census.py`/`dependency_before_execution.json`/`dependency_report.json`记录第二步按原context计数及条件成本。`isolated_reader/replay/independent_review.json`为复制后完整复核；最终`completion.json`绑定这些文件及新模块/文档SHA。三份被跟踪Python文件与事前冻结相同；仅标准库、原输入和本索引，无solver依赖。复现命令见合同；第二读者另执行`python3 …/verify_joint_workload.py --root . --run <含冻结和audit_report的全新目录>`，独占输出`independent_review.json`。原完整LP STOP证据仍见[上一记录及索引](CONTACT_PERSISTENT_DUAL_LP_FULL_EVIDENCE_INDEX.md)。

只读重放须用全新目录，不覆盖上表原件。在仓库根设置一个尚不存在的`audit_replay`路径，然后执行（旧45文件均须仍在且SHA相同）：

```bash
audit_replay=build/contact_joint_support_readonly_replay
mkdir "$audit_replay"
cp build/contact_joint_workload_audit_20261024/before_execution.json "$audit_replay/before_execution.json"
python3 src/aruco_precision_landing_cpp/test/contact_persistent_dual_lp_offline/audit_joint_workload.py --root . --run "$audit_replay"
python3 src/aruco_precision_landing_cpp/test/contact_persistent_dual_lp_offline/verify_joint_workload.py --root . --run "$audit_replay"
```

只比较计数/完整分组与冻结身份；wall自然不要求字面相同。上述命令不执行旧native测试或任何候选/source。
