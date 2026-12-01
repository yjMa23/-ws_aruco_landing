# 窗口调用接口与动态接触配对：本轮实施合同

日期：2026-12-01。用户本轮已明确要求立即实施；ChatGPT规划/独立阶段验收，本机Codex为唯一实现者。本合同授权新的普通有界离线已知合成机制检验，不改变正式PX4/VRX、observed STATIC/strict、旧rolling或#088停线。

## 目标、现有证据与最小选择

优先复用 ContactWindowTask、ContactTerminalCandidate、TerminalNmpcSolver、TerminalContinuousPlant、ContactPostcaptureEvaluator 及同版 CONTACT_POINT/CENTER_RELATIVE 生成库。先采用本机JSON/JSONL命令行，避免新服务/ROS接口/第二套窗口逻辑。普通程序的init/query/execute共持episode状态、上次实际控制、原始绝对deadline和当前query身份。另一机器必须能按文档从同一源码/配置构建，不得在源码硬编码本机/tmp路径。

现有离散Tc是终端/捕获入口时刻，terminal42允许正gap；它不等于物理触地时刻。原39/42门含逐足vn/vt，末3项冲击代理仍基于等效接触点。旧简化postcapture damping只支持静止/匀速，observed normal slew绑定特定receipt/零rate。新接口不得改名掩盖这些缺口或借重跑旧observed框架代替最小离线实现。

## 接口及可验证不变量

输入：schema_version、episode_id、action、decision_time_abs_s、aircraft状态(p/v/q/omega，现有NED/FRD约定)、显式previous_control(collective thrust N/body-rate setpoint FRD rad/s)、其adoption_time/epoch/identity和独立synthetic owner/reference来源、target_offset_deck_m、在决策时已发布的forecast包及其issued_at/available_at/valid range/uncertainty标记、mission_deadline_abs_s、配置与场景身份。只接受有限数、有效四元数、时间有序和声明坐标。KNOWN_MOTION_SYNTHETIC必须显式启用；无可信来源或未支持的真实预报返回NOT_QUALIFIED/UNSUPPORTED，不伪造heldout或source receipt。

query输出固定确定性排序的候选ID、候选时间域、precontact_terminal_time_abs_s、名义物理触地时间及真实触地窗（仅有相应模型证据时有效）、逐足及关键接触余量、candidate_feasible/commit_ready/commit_feasible/wait_feasible、支持的控制阶段和拒绝原因。如果只有离散Tc，输出terminal_time_domain=[Tc,Tc]并明确非物理窗；nominal_touchdown_time_abs_s、touchdown_window_abs_s可以为null，同时返回PHYSICAL_TOUCHDOWN_WINDOW_NOT_YET_AVAILABLE，不得以[Tc,Tc]冒充物理触地窗。这属于接口部分完成而非完整RL机会接口通过。

重复query不推进plant、时间或原多tick确认状态，也不得提前锁定COMMIT或改变真实owner。原模型每个真实tick最多确认一次；若evaluate会改变状态，适配层须以副本/事务式预评估或等效可核方式保证只在明确execute决策时采用对应状态转换，不能为了外部WAIT破坏原确认或锁窗。execute绑定当前query_id、episode/time/forecast序号及配置指纹，过期/重复/错场景决策拒绝。COMMIT仍受同T不同tick确认/owner/候选门控制，不能凭一次query跳过原确认。终端执行调用同一版本生产solve与独立plant，捕获后使用明确支持的因果续控；未支持要返回具体阶段状态。previous不能从当前IMU角速或假定hover猜出。Tc处原ContactWindowTask在now>=Tc会因无触地资格RECOVER，新wrapper不得覆盖这一返回以伪造capture。须先在构建指南冻结原终端owner正常退出/独立synthetic capture采用的合法交接、实际previous持令与更新时间，capture应能从Tc正gap因果推进到首触；若做不到就返回明确HANDOFF_UNSUPPORTED。

WAIT真实推进一个规划周期(复用冻结50ms周期)，采用模型安全等待控制、保留previous和实际状态演化、更新时间并从当时可得观测构建下一预报，再重新调用同一规划器。不得只加时间/返回相同状态或重置mission_deadline。原任务绝对deadline不随query/WAIT/COMMIT改变；steady wall-clock solver预算与仿真任务时间分列，真实超时不删除。

先按当前固定模型规则指定当前候选，RL无权选择额外候选、放宽门或决定恢复/中止。记录每次决策双可行/仅COMMIT/仅WAIT/均不可行及原因，比例只按真实decision记录计算。

## 材料点运动及数据隔离

沿用源码坐标，不散落符号翻转。aircraft p/v明确为COM的NED状态，omega_body_FRD为FRD角速度；R_B从body FRD到NED，R_D从deck-up到NED，r_dc.z必须为0。
对甲板材料点：p_target=p_D+R_D*r_dc；若omega_D为deck坐标，则v_target=v_D+R_D*(omega_D^D×r_dc)，若输入为NED角速度须显式转换，禁止混帧。
n=R_D*e_up，其中e_up采用现有Deck-up定义。
四支脚先取COM杆臂a_i=r_bi-r_bg，再p_i=p_COM+R_B*a_i，v_i=v_COM+R_B*(omega_body_FRD×a_i)；
g_i=n·(p_i-p_target)，gdot_i=n·(v_i-v_target)+ndot·(p_i-p_target)。
逐足材料表面速度须在同一投影点计算，不能把刚体转动速度遗漏。提供不经过同一转换函数的解析对照及同timestamp法向/偏置位置/速度输出。

完整历史波列仅plant与离线评价；控制收到的只为issued_at<=decision_time的冻结预测切片。已知合成oracle forecast也标注已知运动/理想观测/零模型计算延迟，不能借它宣称真实预测误差校准。没有完整Otter90°记录、版本/时间/配置/落点约定时只运行明确命名的解析工况，不从残缺片段拼造记录。

## 首个动态配对与控制适用范围

首选已完整到件可重建Otter90°开发输入；否则冻结解析 heave+roll+非零落点偏置、零pitch/translation干扰的最小动态例。优先复用已有合成幅值/频率和原入段状态，只删去不需要的运动分量而不以结果调参。具体数值、seed、初态、Tc、名义/物理窗口区别、绝对deadline、plant步长/接触参数在第一次实验之前写入版本化JSON并记录SHA；不能结果之后选择。若现有模型只支持COMBINED而无分量配置，应明确如实使用其完整运动或最小参数化，不谎称纯横浪。

A为现有CENTER_RELATIVE中心跟踪终端臂，B为同版CONTACT_POINT接触点终端臂。两生成库导出相同terminal_landing符号，必须分别构建/启动独立进程、每个进程只链接对应一份库，并按原ablation的dladdr+SHA验证实际加载；不得只切enum或在同进程同时链接两库冒充两臂，也不得顺手再开kCenterRelative变体造成双重消融；原请求语义保持同版一致。各自从同样独立初态/forecast/previous命令开始，各自闭环重求解到终端，再因果推进触后，固定Tc/窗口与deadline。共用同一plant、扰动和评价器；同一捕获策略可用于两臂以隔离终端表达差异，并明确记录。原等效点冲击与首触脚冲击的差别须作为已知限制；不得把新增只读首触评价说成已在NMPC内加入首触脚约束。

动态捕获若现有实现未支持，允许在新离线wrapper内用当前测量/IMU、当时forecast和previous控制实现最小有界法向/姿态反馈扩展，先在构建指南写清精确方程、采用的现有增益/box/slew、坐标和失效条件，再编码及独立验证。新动态续控继承已接受STATIC的0.1N预载，不得把rolling的1.5N载荷替换进来；静止退化需核对符号/限幅/来源，不能声称完全等同于旧receipt专用QP。不得更改冻结基线、原接触参数或门限，不引入新优化器/新NMPC/rolling strict/完整形式证明前置。若缺乏可复用依据或不能正确接线，输出具体UNSUPPORTED_DYNAMIC_CAPTURE与缺项；仍完成query/WAIT和运动对齐、可用COMMIT部分，保留实际失败，不能把静止固定命令尾段冒充动态反馈。

停止终态为驻留、恢复、中止或原任务超时；预接触只记事件。保留首触后反弹及是否重新支撑。评价分控制器预测与独立plant观测：实际首触时刻/脚，事件左极限vn/vt，离面/滑移、支撑建立时刻、最长连续驻留和覆盖结束。输出既有100ms标准及同样数据可评1s标准（覆盖不足为NOT_OBSERVED，不算成功/失败），禁止缺力观测时用速度代理称实测冲击力。有限步采样只报采样证据，不冒称连续严格证书。若未触地，所有碰撞量null且保留失败原因/停止状态。

交付配对CSV/JSON及一张时序SVG/PNG，包含窗/终端时刻、最小gap、vn/vt、接触支撑状态与连续驻留。绘图来自原记录，附命令/返回码/库及源码配置SHA，不把构建或测试数算科研结果。

## 本轮验收与工作上限

1. 隔离构建新CLI/直接依赖，最小定向测试验证query幂等、deadline保持、WAIT真实推进、非法/过期拒绝、跨机可重建命令与解析材料点对齐。
2. 尽早交付一份输入与确定性非计时预期输出。无法支持的字段明确列出，不能以空接口宣称RL已可用。
3. 首动态一对必须两臂都尝试且保留失败，不能A失败就跳过B。受限初批只一固定开发场景、一个冻结seed；实现修复可在原预算内同案重跑并保留原件。新wrapper总新证据<=64MiB、每日志<=16MiB、空闲>=512MiB；原2700s/900s/日24次/阶段4任务2修正不增。
4. 独立本机review可在同一合同/范围内continue后续实现或revise根因，只有整包实际完成才milestone。若软件完成但科学缺能力，明确partial/blocked，不对未知结果打PASS。
5. ChatGPT阶段验收后按现行流程commit/push/回读远端SHA；当前Git连接阻塞与软件/科研结果分开保留。本轮用户已直接授权新独立离线工作，不解除Git权限/任何sandbox/认证；writer不执行Git写入。不操作RL队列。

## 下一观察决策

同窗A/B首触/驻留不同→扩独立波列；双迟到→核绝对时基、交接与制动；按时触地同失稳→动态捕获/支撑；物理窗口缺失→以触地预测/可行性接口为精确缺项；多数单可行动作→统计比例和原因交RL。正式不确定性、实时与PX4/VRX证据各自保留，不据一对开发结果升格。
