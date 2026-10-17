# 因果Singer平移模型开发验证

RUN build/contact_singer_translation_model_20261016。先冻结理论/构建/六候选与八通道开发门，再实现独立C++17 KF。原五组DEVELOPMENT全部3005帧、观测、原实际接纳/invalid/support均保持；原stream实际重算base所有均值float完全同原封存预测，未改生产估计/原stream/控制/NMPC/plant。GT只进入独立误差评价，不进入新KF。

新模型为每轴(p,v,a)线性SDE，j=.02固定，CA与Singer T=.25/.5/1/2/4s使用相同初值/R/原接纳；精确Van Loan矩阵指数及Joseph更新。两空目录独立构建，各7 GTest通过；两套6×3005帧、6×57545行均值完整无损压缩，所有候选两build压缩CSV和解压SHA完全同一。原6证明输入、两套各31输出文件literal封存，全部成员实际写出/fsync/重读，三份全数据同时恢复后独立SciPy重建状态/P及所有平移均值，每套345270行，最大差4.72538674856e-14；q/w/alpha逐字段不变。所有四通道/21tau、每场景supported与all-valid的count/mean/RMSE/P95/P99/max和所有逐点误差完整保留。

| 模型 | 50ms位置max/mm | 1s位置max/mm | 50ms速度max/(mm/s) | 1s速度max/(mm/s) | 开发门 |
|---|---:|---:|---:|---:|---|
| 原KF+拟合导数 | 28.055634771 | 239.575767794 | 124.667106849 | 340.512698970 | 冻结原baseline |
| 纯CA KF | 27.336137513 | 242.096677080 | 122.288993402 | 345.762516935 | REJECTED |
| Singer T=0.25s | 21.719771240 | 65.713554509 | 47.002300004 | 49.393655854 | ACCEPTED，仅均值开发 |
| Singer T=0.5s | 24.343823729 | 111.820345596 | 78.975808936 | 107.437634264 | ACCEPTED，仅均值开发 |
| Singer T=1s | 25.658653781 | 158.690191630 | 98.871421973 | 180.222451130 | ACCEPTED，仅均值开发 |
| Singer T=2s | 26.328716249 | 193.903872454 | 110.092344892 | 245.597801343 | ACCEPTED，仅均值开发 |
| Singer T=4s | 26.828293350 | 216.041715341 | 116.063296368 | 290.198783743 | ACCEPTED，仅均值开发 |

选择依据是全五运动同supported集合在tau=.05与1s四通道max均<=原baseline，位置至少一处严格改善，再按事前minimax/1s位置/.05位置/固定序号破同值。纯CA因1s位置/速度两项超原门被拒绝，五Singer均通过，选T=.25s。对应位置两项21.719771240/65.713554509mm，原28.055634771/239.575767794mm；速度47.002300004/49.393655854mm/s，原124.667106849/340.512698970mm/s。两个角通道全原值。仅frozen_mean_model.json锁定均值，不携带校准/旧proof/连续球，H0/NOT_CALIBRATED。原52mm floor/5mm空捕获结果不能据开发改善改写。

首次独立reader完整重算后在写JSON摘要时遇到NumPy int64序列化错误，independent_primary/execute_development exit1与部分JSON/完整误差、原reader全部保留。仅把计数转换为Python int，以primary_fixed新名完成重放；未重跑任何模型或改输入/门。reproduced独立重放相同。构建文档对先恢复再独立重放的顺序补充澄清，原事前文本/SHA仍在before中。

两套原stream4+estimator11和独立后7新测试通过，父隔离三包791 tests通过（复用原prefix，不是新空目录package或未见controller）。全部逐帧base/model/through-output墙钟样本和进程完整装载/计算/同步输出/压缩成本、命令/配置/日志/退出/ELF/SHA留存。下表仅均值开发工具时钟；stdout压缩反压也可能计入through-output，最后自身计时字段/换行在采样后，source loader只在进程总成本内。不含新观测像素生成或控制/plant，不构成完整周期或WCET资格。

| 套/模型序号 | 原stream max/ms | 新模型max/ms | 至均值输出max/ms | >50ms样本 |
|---|---:|---:|---:|---:|
| primary/0 | 0.106257 | 0.062381 | 417.520239 | 23 |
| primary/1 | 0.100598 | 0.043440 | 574.662071 | 24 |
| primary/2 | 0.086821 | 0.039800 | 559.781381 | 25 |
| primary/3 | 0.099543 | 0.040888 | 615.648114 | 25 |
| primary/4 | 0.104150 | 0.035697 | 420.636507 | 25 |
| primary/5 | 0.114263 | 0.058324 | 413.321682 | 24 |
| reproduced/0 | 0.066693 | 0.031484 | 402.944464 | 23 |
| reproduced/1 | 0.106682 | 0.041371 | 634.299069 | 24 |
| reproduced/2 | 0.083371 | 0.072512 | 567.446574 | 24 |
| reproduced/3 | 0.084680 | 0.049975 | 540.316931 | 24 |
| reproduced/4 | 0.086354 | 0.035564 | 413.955239 | 25 |
| reproduced/5 | 0.120471 | 0.070472 | 413.341064 | 25 |

下一步先冻结新的独立cal/test/未见controller协议和新模型生产者/连续预测合同，再产生新数据并校准/检验。当前没有启动新cal/test，无真实概率、窗口/owner/NMPC全链路或完整接触资格；全部旧FAIL、dirty/暂存/baseline及运行禁令保持，landing_success=null，GOAL ACTIVE。

本轮开发导出时限负结果：六模型×两套共291个through-output样本超过50ms，最高634.299069ms；选定模型两套各24次，max574.662071/634.299069ms。同步stdout→xz工具存在输出反压，这些样本全保留；不是原controller/plant周期结果，也不能据模型计算小于50ms称新链路实时合格。见export_output_timing_limits.json。
