# 拥有不可变模型与独立参考重叠的有限完整执行合同

2026-10-25，ca28d94及原族几何只读审计后、实施前冻结。原owner内7530个被选行子矩阵全部逐位不同，精确几何复用方向停止，不实现缓存/调QR。本合同只减少同一当前模型的深复制，并重叠与owner无数据依赖的原参考计算，保留所有原数学/证明和完整工作量。旧固定执行不重跑，不将新合同叫已通过。

## 拥有合同与最小接口

原Axis包含当前完整P/spec/曲率/正负端点q。新离线probe在原core内prepare后move进std::shared_ptr<const Axis>，构造真正const拥有对象；不是借用调用者可修改的vector。两个符号owner分别使用aliasing shared_ptr<const vector<Model>>指向该Axis.models，强引用同时拥有整个Axis生命周期。输入JSON/原Axis/spec/全部P/原rhs/单位盒/171观测/版本/噪声频域物理先验/真实q和参考完全相同，无档案point/λ/L或GT注入。

仅在test内为Backend构造、Frame.synchronize及physical.solve增加末尾默认空的owned_models参数。空参数仍复制原models并保持旧行为；非空必须get()==&models（在physical层等于&axis.models），否则拒绝并使Frame失效，不允许值近似相同的另一个对象冒充当前P。非空强引用持有const快照，Backend与Frame不再深复制模型。Backend仍有每线程独占State/native workspace/严格见证池，Frame仍有独占族/分解/点缓存，全部原全量输入/有限性/版本/时钟/RNE/FTZ检查仍执行。只换拥有承载，既有数值调用/次序/精度和QR一行不调。

Frame新generation仍严格向前，清所有旧族、分解、原点及旧快照引用，只有成功绑定新P才valid。非法/陈旧/乱序/超时/源或solver失败锁存原行为，不因共享同地址复用旧版本/点。强引用确保调用者释放外层shared_ptr后事务仍安全；旧const vector参数仍保留快照副本，不因调用者后续修改而改变。调用者不得通过mutable别名修改新owned对象；本probe通过make_shared<const Axis>保证，单纯const引用不满足合同。

## 独立参考工作重叠

原六轴准备完成后按原顺序启动同12个owner，主线程在等待它们期间计算同一原200cell continuous_snapshot(reference_axes,origin,Envelope{},true)。该计算只读原参考，不消费owner结果/未来记录；无新增worker，不改owner内a后b/查询/族/native/strict次序。所有原参考单元/几何和完整输出仍生成；这不是把baseline拿出计时或删工作。记录输出仍原owner顺序，然后同cell comparison、summary和实际flush/fsync。

参考计算异常须捕获exception_ptr，仍收齐并输出全部十二owner成功/失败前缀；只在原本所有owner完整且进入comparison的分支重新抛出。owner已失败时不能因未采用的预计算丢掉其他owner证据。坏参考/超时/交接和采用资格不提升。完整时钟从原DOM后core起，覆盖六轴准备/拥有构造/全部线程工作/主线程参考/收齐/编码实际输出flush；父继续包含创建/导入/DOM/fsync/退出，静态绑定成本全留。重叠墙钟不可把并行耗时相加或遗漏主线程工作。

## 冻结验收与停止

原输入SHA407112a9…ff0ca，origin1009.65/[155,160]ms、原275/24/1100/550和12owner保持。完整726记录所有非计时字段/类型/binary64位型须与c5e6a33原记录一致，包括617负项证明、upper77/native26/lower12/phase10、7530分解/11329试算、原native/raw/POINT/MIX及全部物理包络/200cell比较。全局1e−9、连续50e−6、5mm/.5mm、upper129/native30、完整core25ms/父450ms、CPU1s/父3s不变；两个隔离复制Fraction+80位读者和逐位比较均通过才过必要开发。

ca28d94原36.843101ms尚差11.843101ms；仅postjoin免费仍27.590197ms，单独重叠参考不充分。原owner外围包含四份模型承载总26,838,336 bytes复制，以及其他验证/日志/析构；只读账本将全部owner外Frame及postjoin都免费而保留完整Frame时21.903750ms，只有机会空间，非复制/参考可消除耗时、运行下界或性能承诺。必须一次真实完整执行判定这组组合是否足够，不能靠字节数或重叠算术制造通过。

先完成新拥有/生命周期/错对象/默认副本隔离/新代与错版/陈旧乱序/非有限/原solver失败/超时、参考异常收齐前缀、完整275及因果时钟/独立证书回归；共享旧源/旧安全门、两树隔离构建及全仓791必须通过。冻结源/ELF/库/input/flags和保护身份后唯一原必要事务。任一逐位/数学/物理/调用减少/完整成本失败即STOP/CLI锁定，不调共享/安排/线程/排序/精度/门限重测，不接完整源/cal/test/controller，保留失败/最小完整P夹具。算法候选失败非物理不可行证明。

通过也只允许另冻完整六轴200cell新连续窗口开发。原因果源初始化/更新/长失效重捕获/所有支持/包络/编码实际输出观测→发布50ms及全部慢样本、真实交接/命令采用/可达性、原约5m/30s/5mm/Tc100/39或42/solver/接触/GT合同和真实命令plant接触反弹连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍独立验收。新完整窗/发布交接采用未执行null，旧110−假定50=60<Tc100，source/adoptable/fullgoal=false，仅离线，不SITL/Gazebo/在线/实机/Land/Disarm，不push/reset/clean/删证据。
