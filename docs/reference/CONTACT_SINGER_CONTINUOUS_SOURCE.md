# 冻结Singer联合源的连续域与共享窗口合同

## I/O、假设和适用域
本模块只接入14.70已冻结的四通道21格联合球，不重新拟合或生成新cal/test/controller。输入为原Producer完整coarse21、valid/supported/age及synthetic age0的epoch/sequence；均值NED、q deck-up→NED、秒/米/弧度。artifact SHA6d150f79decf5bc7aa5b6e5d08134e9429e8640e74617a0f649aea1c552b1ccc；数值表逐binary64复制global_bounds，不能按scene、测试结果或执行状态缩球。输出为不可变201点均值/球、四channel H≤1、20个原endpoint或明确H0拒绝。原Producer仍输出H0；新adapter的H1只在新离线证据合同内成立。无runtime/execution/像素/非对齐资格，无真实概率。已揭示的995病例只能作回归。

调用方必须预先认证输入文件/完整episode/源码/均值/表/证明SHA；guard是已认证进程边界，不用标签代替字节认证，不接收profile/GT未来轨迹。module replay只读取封存coarse与meta；GT仅独立核数学。保持原exact image-time odometry、canonical五运动/噪声/支持规则，不扩到其他平台或传感器。runtime仍拒绝。

## 连续界和全运动合同
复用已验证singer_source::flow/validate/conditional_bounds原字节，不能调用旧CA build。四球推导沿CONTACT_SINGER_PREDICTION_SOURCE：h=.05,d∈[0,h],e=h−d，B=5+|a_L|，C=1+|alpha_L|，A为左流到右数值锚偏差。p球=(e Lp+d(Rp+Ap))/h+.5Bde+2e−12；v球=min(Lv+Bd,Rv+Av+Be)+2e−12；姿态球=min(LR+3d+path(0,d),RR+AR+3e+path(d,h))+2e−12；w球=min(Lw+Cd,Rw+Aw+Ce)+2e−12。path为|w_L+alpha_L t|凸范数积分的梯形上界；SO3左Jacobian范数≤1。端点原球逐字段保留，非锚点tau使用k*.005。

真实全运动界仍(2m/s,5m/s²,3rad/s,1rad/s²)。canonical解析全时域上界：平移speed≤|v0|+|Az fz|，acc≤|Az fz²|；roll/pitch给R=|Ar fr|,P=|Ap fp|，|w|≤R+P，|alpha|≤|Ar fr²|+|Ap fp²|+RP；有限三角函数≤1使这些不依赖采样/相位。按原profile逐场景验证严格在原界内，不能从GT往控制器注入速度。姿态composition/导数必须与源码一致。

adapter对所有21锚检查speed+rv≤2、|a|≤5、|w|+rw+2sin(rR/2)|w|≤3、|alpha|≤1。完整cell中Singer a衰减，v=vL+非负单调标量*aL，其范数最大值在端点；w线性同理。令V=max(|vL|,|v_flow(h)|),W=max(|wL|,|w_flow(h)|)，Rv=max(Lv,Rv+Av)+Bh/2+2e−12，Rw=max(Lw,Rw+Aw)+Ch/2+2e−12，RR=max(LR,RR+AR)+(3+W)h/2+2e−12。检验V+Rv≤2、RR≤pi、W+Rw+2sin(RR/2)W≤3；这是整个cell的充分条件，非只检201点。不通过H0保留全部endpoint/原因；不缩球、不扩界、不裁掉坏suffix。

## 身份登记与捕获边界
新qualification清单绑定原cal/test gate、域/时钟/支持/全运动推导；新derived proof绑定qualification、固定球表、原kernel、新adapter和理论SHA。共享guard将新artifact/qualification/proof作为精确tuple单独登记；旧tuple和52mm floor原样保留。新tuple四球必须至少各自global最小值，不能与旧proof交叉混用；loader/adapter仍负责完整表及201域，不把global floor当充分校准检查。非仿真用途也拒绝新统计artifact冒充deterministic。trajectory只增加同一新proof的estimated contract。原candidate.cpp不变，继续kOfflineSimulationJoint实际必要半径5mm门；不能创建新purpose绕过此门。

## 可量化验收与失败处理
先普通C++17测试新builder/全suffix/old-CA误用/overflow/unsupported/stale/H0和coarse/cell域门，独立解析核五profile与连续公式，再冻结新proof并修改共享登记。两空目录构建；GTest实际经general_opportunity_input、ContactPredictionGuard、ContactTerminalCandidate和ContactWindowTask/owner验证合法source与全部20原必要排除，交叉tuple/缩球/域/非对齐/runtime必须拒绝。WAIT无command仅为负例的正确处理，不是总目标成功。
完整回放原五development及事前固定cal/test各首/末病例（4个完整episode，不选快/换失败），记录每valid起点全部201点、H0分类、全部20机会及实际binder结果/完整计时。独立Python从原21锚按解析Singer/SO3/四球重建每输出点，预算2e−9只数值重放；两实际构建数字文件字节同一，计时另存。新封存实际完整恢复后再重放，相关guard/trajectory/terminal/window/source/估计器与原包回归。保存全部命令/配置/日志/退出码/SHA、原FAIL、Git/staged；自身成功缓存仅有完整可恢复证据才回收。全离线goal ACTIVE。
