# 冻结联合误差流的独立统计核验

## 目标、输入与边界

本模块只用于独立离线评价，不估计运动、不产生预测/控制，也不选择模型或重新拟合任何界。它补充选定Singer模型协议`a513534ec76f673410b599828853cc51c3f14bc510e091bb075f178ad505cd4d`的原始误差流核验；协议、所有cal/test seed、原门和原artifact保持不变。

输入为同一冻结protocol、已完整结束的cohort收据及case index、每病例receipt/literal档案、已封存并实际恢复的calibration artifact和对应收据。病例原始误差为`PROCESS_NOISE_ERRORS_V1`：601个按tick递增的记录，每记录为little-endian uint32 tick/count及count×4个binary64；valid时count=201，否则0。四通道及201格顺序沿原protocol，误差本身已由与C++独立的原episode evaluator生成；本模块独立核统计，不重复声称重新构造GT误差或滤波状态。

不能把receipt的score/maxima作为统计输入。读者从literal档案中读取`errors.bin`、原`primary/frame_meta.csv`和`evaluation.json`，核档案/原tar/选定成员SHA、完整长度、finite与非负、valid/count及epoch/tick/time/role/seed身份。原病例已经实际全恢复/fsync/重读并独立重放，当前核验再次检查持久档案SHA；内存解码不称为新增磁盘恢复，也不假定旧缓存仍存在。

## 独立计算

从原status逐tick重建accepted count：INITIALIZED/REINITIALIZED为1，UPDATED加1，拒绝状态清零，missing保持。支持集合为valid、UPDATED、age≤1e−9、count≥20；任何原meta支持标志或计数不一致都拒绝。所有valid误差（包括unsupported）必须保留且合法，统计只取支持起点，所有601起点中支持比例必须≥0.50。

令`e[o,k,c]`为误差流值，`s[scene,k,c]`为原development冻结正尺度，`k=0..200,c=0..3`。用Python标量binary64与逐坐标max独立计算

`M[k,c] = max_{supported o} e[o,k,c]`

`S = max_{k,c} M[k,c]/s[scene,k,c]`。

结果必须与原evaluation及receipt中每个maxima/score/support/error SHA逐值一致。calibration必须恰为原五scene各99个、完整预登记seed集合；分别排序取第99个分数，与artifact乘数比较，再用独立标量乘法及五scene逐坐标max复核全部201×4全局界。

test必须恰为原五scene各100个、完整预登记seed集合。每个episode联合事件为所有支持起点/201格/四通道同时`e≤artifact.global_bounds`，等号接受，任一坐标越界即该episode失败。全部500个episode均须支持门通过，且每scene至少95/100联合事件通过；支持失败不能吸收到5个覆盖失败中。artifact SHA在核验前后相同。

输出为逐病例独立score/maxima/support/joint结果、全部身份与SHA核对、独立rank99/201×4核界或test分类、当前artifact SHA及非真实概率/H0声明。任意损坏、缺失、未知退出、身份/分数/界不一致都保留原输入并非零退出；不换seed、不裁后缀、不改界或门限。

## 验收顺序

先用无注册seed的纯单元误差夹具覆盖201×4最后坐标、supported/unsupported、缺帧/截断/trailing、负数/NaN、支持计数/标志错误、95/100边界和完整seed集合。读者不导入`episode_evaluation.py`或`joint_calibration_math.py`，只复用经原4项测试验证的无损整数codec。

实际calibration核验必须等待原495结束且artifact封存/实际恢复后执行，并在开始第一条test观测前通过；只增加这道核验门，不改变原冻结收据。500 test完整结束后再次对全部原误差流核验，保留所有联合覆盖FAIL。命令、配置、退出码、日志、源码/输入/输出SHA、证据封存/实际恢复与文档同步后才完成本模块。其通过仍不提供连续时间、runtime、窗口、controller或接触资格，完整GOAL保持ACTIVE。
