# 冻结基线视觉引导至接触前的离线任务接线

2026-10-12，实现前登记。仅 ROS-free、显式 known-synthetic 开发。复用冻结的水平 bridge、MotionPredictor、LandingWindow、RelativeDescentController、FinalDescentController、TouchdownDetector 和 native 内核；不修改原类、YAML、QP、reset、容差或 production node。

## 输入、输出和边界

输入是同采样时刻的 body-origin NED p/v、已对齐的当前 TargetStateEstimate、甲板 roll/pitch 和年龄、可选 DeckMotionPrediction、独立垂直估计速度、视觉 loss 状态及独立 PX4 land-status DTO。Hamilton wxyz/FRD→NED、m/mps/rad，now 为同域单调秒，dt∈(0,.05]。这是视觉接管后的接口，不冒充 GNSS 会合、相机、估计器或 PX4 反馈已经接通。源显式合成；在线 GT 禁令保持。

输出为可选 POSITION TrajectorySetpoint、原 tracker/QP/window/descent/detector 诊断、转换前后状态、hold-last 标记或接触后接管请求。无效 body/clock/dt 和人工中止无指令；真实确认后仅报告 handoff，不实施缺失的接触后控制。原无效 tracker 分支仍有独立 POSITION hold-last：重发上次安全绝对位置，清除速度/加速度前馈、清 tracker/QP history；这是原 node 的有效任务输出，不能与 failed NMPC 返回零新命令混淆。

## 原接线与公式

从 TRACK_TARGET 开始，第一个有效 tracker 周期进入 WAIT_LANDING_WINDOW，进入 WAIT 时 reset 原 window/descent。每周期先更新原 window，再检查 tracker；当前 window 使用估计的当前误差、相对速度、h=deck_z−body_z 和新鲜姿态，不用未来参考替换当前门。

WAIT 在原 window 开启且显式合成下降授权时初始化原相对高度参考；DESCEND/TEST_HEIGHT_HOLD/RECOVER_CLIMB 和初始化后的 WAIT 复用原相对下降。原 hard mask 为 estimate/prediction/relative-height/time；ShortLoss 和 RECOVER 状态为 severe failure。vertical_target=CV_predicted_deck_z−h_ref。原短失效 tracker hold-last 会提前返回，不能偷偷推进下降参考。

到原 minimum_test_height 后进入 TEST_HEIGHT_HOLD；只有原 window 开启及显式 final 授权进入 FINAL_DESCENT。原 final 输入包含当前 h、上次 h_ref、原 detector 结果和除 relative-height 外的 window mask；terminal_allowed 仅在 h_ref≤原 .20 且 h≤原 .25 时允许。FINAL/CANDIDATE 复用原 final 的暂停、候选冻结、清除恢复和 rejected recovery；原 MPC 在这些 terminal 状态停用并选择原并行 rule。恢复到原 2m 后 WAIT 锁住下降 reentry，必须重新视觉接管方可解除，本接口不虚构该事件。

vertical FF 仅在输入的独立垂直速度有效且实际生成下降参考速度时，按 YAML gain*v_deck+v_ref 限幅至原 ±.60m/s。原 YAML descent.enabled/final_descent.enabled=false 保留；新 offline fixture 的显式 true 是新开发条件，不伪称历史真实运行参数。detector 的状态允许、h/v、terminal/reference字段按原 node 形成，原 land-status flags/age 由独立输入提供，不根据实际 gap 伪造接触。默认 legacy 接触几何分支 disabled。

## 编码前验收

1. 自动从只读 YAML 提取 window/relative/final/detector 及节点垂直参数；与原类参数逐项核对。PIRMPC .25 仍只来自原历史 manifest。
2. 对默认下降禁用、原分段下降/终端停用、无 tracker hold-last 清 FF、ShortLoss/严重失效、恢复后的 reentry lock、candidate/confirmed、人工中止/异常时间/无效 body 实际运行测试。原相同输入 double 接线预算 1e−9，不放宽原 reset→fresh 门。
3. 三 profile×五原 bridge motion，从新预登记 COM=(.04,−.025,−5)、q=Rx(.005)Ry(−.007)、hover=14.715N 开始，各有限 30s。每 .05s 实际 native 控制，10×.005s 独立 RK4。phase 由原 window/height/evidence 驱动，无固定 tracking/terminal schedule。所有原 path39/terminal42、p/v/R/omega/J/E/separation 和求解/完整 API 耗时保留，负值不改门。
4. 当前 plant 无碰撞响应；外部 evaluator 检查尚未提交的下一 .005s trial。若任一 foot gap≤0，停止并保留 trial，不提交该状态、不生成接触/反弹、不中途更换控制。该边界是执行模型适用域失败/截断，不能算着陆成功或完整30s通过；landing_success=null。期满仍等待或未触地也照实报告。默认 PX4 status 是独立合成 airborne，禁止 gap→landed flags。
5. 独立 Python 按记录的原 source/clock/phase/参考公式复算 task，以及所有实际 body杆臂、native float 内核、RK4 和接触评价；≤原 1e−12/5e−5/1e−10。首命令/全部 DTO/phase 与手工原类接线检查；失败和边界 trial 单独记录。
6. 隔离空目录 Release/compile_commands 构建；保留原 baseline reset/fresh 1e−9 FAIL 和 native double 5e−5 FAIL，运行相关 original math 和安全纯 C++ colcon 回归。记录 argv/env/exit/log/source/dependency/SHA；历史、dirty/index/HEAD/PX4/frozen 输入保护，不 stage/commit/push。

本模块完成后仍欠 GNSS/视觉/估计/hold 接触后任务、公平共同信息与初态下 proposed 对照和必要消融、真实执行接口及校准。接触前 primitive 接线不等于完整原 node 或公平任务比较。

实现核对补充（改排队逻辑前）：原control_timer顺序为run_state_machine→update_touchdown_detection；当前控制使用上一周期检测结果，当前land-status在控制之后更新供下一周期使用。新接线必须显式保存used touchdown与after-control detector两个结果，不能提前一个周期冻结或确认。原节点不改。
