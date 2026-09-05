# 瞬时视觉相对速度的平移消去与设计资格化

## 问题与证据

最终控制与 Landing Window 使用 `v_deck - v_uav`。当前 instantaneous measured-KLT 绝对甲板速度估计受 camera linear velocity 误差限制；VO/VLP切换、线性外推、M3/M5/M9均值及等权融合均已资格化失败。VO/VLP误差高度相关，不能继续把同源输出当作新信息源。

先检验更直接的架构：现有瞬时光流方程已经求得甲板中心相对相机的平移速度；计算甲板相对机体速度时，相机的绝对平移速度在同一时刻可代数消去。若这一量满足独立 source gate，才可能进入后续闭环研究。

本路线与 `DIRECT_VISUAL_RELATIVE_VELOCITY_NOT_SUPPORTED` 不同：旧路线是在视觉位姿历史上做 quadratic fit，最优0.20 s窗口P95仅改善约1.3%；本路线完全保留已构造的单帧对KLT normalized flow及瞬时刚体solver，不做位姿差分、历史拟合或KLT调参。证据见 `PREDICTION_INFORMED_MPC_DYNAMIC_READINESS_20260831.md` 与 `evaluate_instantaneous_camera_twist_visual_deck_velocity.py` 的 `recover_deck_velocity_ned`。

这是待验证的源结构假设，不是已经改善readiness的结论。它不会使绝对甲板速度/加速度通过原门，也不能直接替代预测所需的绝对运动量。

## 范围与因果契约

先提交本计划，再实现和评分。只读既有 `simulator_gt_velocity_capture_requalification_20260903/combined_s1` 的982个固定origins，不读取rigid held-out，不生成SITL/Bag，不改变production或参数。

输入仅为既有measured-KLT帧对、camera_info、固定Board/PnP几何、图像采样时刻、image receipt、latest-prior合法VO的姿态和角速度、固定相机外参。采用已有mapper/release契约；所有输入必须在image receipt之前释放、sample_time不晚于当前图像，motion age<=0.020 s。保留原有限性/frame/rank/condition/角点与solver安全检查。

VO线速度仅用于回放对照与消去恒等式检查，不作为新相对速度候选的输入。候选构造函数签名不得接受GT、VO/VLP线速度或deck绝对速度。非法或过期输入无输出，不能用fallback填充有效率。

## 符号、坐标、单位与推导

N为local NED，B为base_link FRD，C为camera optical，D为deck center。R_NC将C向量转入N；R_NB将B向量转入N。线速度为m/s、角速度为rad/s、位置为m、时间为统一ROS秒。

现有瞬时方程已处理相机角速度并求出deck-center相对camera-center的线速度 `u_DC^C`。现有绝对速度恢复为：

```text
v_D^N = v_C^N + R_NC u_DC^C
v_C^N = v_B^N + R_NB (omega_B^B × r_BC^B)
r_BC^B = [0,0,+0.14] m
```

因此同一时刻的真实物理量满足：

```text
v_DB^N = v_D^N - v_B^N
       = R_NC u_DC^C + R_NB (omega_B^B × r_BC^B)
```

输出为NED轴表示的 **deck相对body原点的瞬时线速度**，不是旋转body坐标系中相对位置分量的导数，不再额外加 `omega×relative_position`。Board角速度与deck-center杆臂仍由原瞬时solver处理，不能重复补偿。

候选时间戳保持current image sample time；图像到控制周期的age必须报告，不能把样本重标为控制当前时刻。该推导依赖刚体相机外参、正确参考点和同时刻量；有限帧间光流、姿态误差、角速度误差、近共面退化及观测延迟仍可使候选失败。

## 冻结分支与数值恒等式

- B0：原measured-KLT绝对deck velocity，用于前驱exact replay。
- R0：上述直接relative velocity；唯一可资格化runtime候选。
- S0：B0 absolute velocity减去B0恢复时所用的同一VO body velocity，仅作代数对照。
- L0：前驱corrected physical camera linear正对照，仅作离线provenance。

R0/S0在每个origin应相同至 `1e-12 m/s`；合成检查向同一v_C和v_B加入任意相同NED平移速度，结果不变。相机杆臂非零、非单位旋转时也必须通过。不得用current control-time另一条VO速度构造S0。

R0既不加滤波，也不选gain/window。若R0失败，本轮只保留失败，不新增变体。

## 离线真值与评分

复用corrected native-GT O→B参考点修正：

```text
v_B,GT^N = v_O,GT^N + R_NB,GT (omega_GT^B × r_OB^B)
r_OB^B = [0,0,-0.24] m
v_DB,GT^N(t) = v_D,GT^N(t) - v_B,GT^N(t)
```

r_OB与参考点校验必须复用已资格化helper/constant；deck GT仍使用统一deck-center接口。两者严格插值到同一查询时间。禁止混用旧unaligned真值、模型origin速度或对GT使用不同时间。GT仅在R0冻结后用于评分。

报告R0 horizontal norm error RMSE/P95、5个按时间等分block的RMSE、coverage、motion age、frame-pair dt、construction/solve/nonfinite/future-use failure。使用前驱固定lag集合 `{-0.10,-0.05,0,+0.05,+0.10} s`；lag诊断必须同时平移deck与body的GT查询时间，不能只移动其中一个。主精度始终在0 lag评分，不能按最优lag重算主结果。

relative量必须使用明确relative字段名与relative GT；不得把relative速度伪装成absolute deck velocity输入原scorer。可复用原数值统计、插值与分块函数。

## 验收、分类与停止规则

先要求982个origin、corrected native-GT frame/reference-point PASS、B0/L0前驱deck RMSE/P95/worst/lag在 `1e-9` 内回放、R0/S0 max mismatch<=1e-12。否则冻结 `INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_PROVENANCE_MISMATCH`。

R0 design通过须同时满足：coverage>=99%，horizontal RMSE<=0.10 m/s，P95<=0.20 m/s，worst-5-block RMSE<=0.12 m/s，abs(best lag)<=0.05 s，construction/solve/nonfinite/future-use failure=0。沿用既有速度source的精度门，不放宽Landing Window的0.15 m / 0.15 m/s / 1.00 s。

全部通过冻结 `INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_DESIGN_SUPPORTED`，否则 `INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_NOT_SUPPORTED`。两者都不构成production或下降授权。

## 构建与测试

新增 `scripts/qualify_instantaneous_visual_relative_velocity.py`，复用 `residual.generate_runtime_origins`、instantaneous twist构建/求解与native-GT严格插值、corrected reference-point helper。只新增相对速度恢复和明确relative统计，不复制整套视觉/时间映射链。

先写普通Python unittest并保留初始失败：纯平移消去、旋转/杆臂、无GT/绝对线速度输入、非法值/过期输入、R0=S0、共同时间的relative GT、固定lag/主评分隔离、source gate与classification precedence。CMake注册测试后，再运行唯一固定design评分，保存JSON、原始manifest哈希和源码提交。

环境/依赖/完整隔离colcon build/test/test-result命令沿用OPERATIONS，无新增依赖。CLI为 `python3 scripts/qualify_instantaneous_visual_relative_velocity.py "$EPISODE_DIR"`，provenance失败exit2，其余完整结果exit0。同步result/JSON、SYSTEM_OVERVIEW、NEXT_DEVELOPMENT_PLAN、DATA_PROVENANCE、根/包README、操作指南并提交结果。

## 与最终目标的衔接

Design通过后另行冻结held-out资格化，不直接读取。独立数据通过后仍需说明如何从image time转到control time，以及如何与position/velocity feedforward保持同源一致；再执行production shadow、exact replay、safe-altitude闭环readiness验证。未来absolute deck预测、预测下降参考和combined触地的剩余任务继续保留，不以本relative source通过替代它们。

若失败，应回到新信息源/状态误差结构的证据审计；不重开已失败quadratic-fit、KLT、angular/attitude调参族。GT runtime输入、dynamic descent/contact、NAV_LAND、自动Disarm继续禁止。
