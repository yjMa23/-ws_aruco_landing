# 当前状态Taylor预测构建顺序

先读CONTACT_CURRENT_STATE_TAYLOR_FORECAST及CONTACT_POSTERIOR_PRODUCT_SUPPORT_VALIDATION。原3005全数学/GT已终态0，旧PID885020不再等待或重启。复用后验乘积原源/20父数学/全部FAIL，当前新Taylor接口尚未实现。

1. 先实现独立C++17/Interval标量参考和连续余项核，输入为已认证P/V/A、J、最近样本时钟和当前origin；输出p/v/a整cell误差及严格序列化kind。中文Doxygen注明proxy坐标、m/rad、秒、因果年龄/时域和失败副作用。只用原依赖，不增加抽象层/新求解器。
2. GTest覆盖多项式、谐波解析、盒角点/零J/非对齐/边界和所有拒绝；用独立Fraction/高精度区间读者核整cell，不用native自算值充当独立期望。同步原标量参考/连续几何/GT读者的新kind，不改变旧kind结果。
3. 原Axis显式新选项只查询t_o的6个p/v/a支持，4个系数支持及RHS不变；p不能用单帧观测近似替代。发布current_query_proof、J和各叶并集；独立读者按当前物理行/证书逐条验证。保留默认旧行为、初始化/prime、所有50ms计时与失败。
4. 新源/ELF/输入/协议冻结后，原20/3005全数学后GT、必要额外静态前缀、原默认回归和完整native计时；比较原5mm/Tc几何及source实际耗时后的剩余区间。当前prototype H0，不接管控制，不注册源，不生成cal/test/controller。
5. 完成独立副本构建、非时间重放和每份交付真实写出/fsync/重读恢复，更新README/包README/操作/SYSTEM/NEXT。若初始化或全流程50ms未过，不称源门通过；分步初始化、实际5m到接触和完整闭环仍按原Goal另验。

沿原CMake/Eigen/GTest/nlohmann_json及固定HPIPM/BLASFEO。复现命令/实际argv/env/退出码/日志随新RUN封存，不覆盖旧输出，不stage/commit/push。

标量核已按CONTACT_CURRENT_STATE_TAYLOR_KERNEL_VALIDATION完成独立验证。接线采用`Axis::predict(origin,proof,current_state=false)`显式参数，默认保留旧输出；新CLI仅`--current-state-taylor`，同样使用原RHS/后验乘积。初始化仍prime原18槽。新查询证明kind为`current_query_proof`，time保留发布origin、query_time单独记录最后观测时刻，支持各有derivative/sign/pad且tau=0；lower/upper为三个当前导数区间。发布轴保存current_lower/current_upper、current_time、physical_jerk_cap和新curve；原lower/upper三锚只由新二次参考加积分余项外推，供既有GT逐点检查，不再声称来自未来LP。

新连续路径直接生成200 cell误差，复用原四球和脚点几何。将原四球公式提取为共享无状态函数，保持旧浮点运算顺序并以旧默认字面回归核验。新输出kind/current_time/jerk与rate严格检查，混合新旧六轴拒绝；新路径不输出未使用的Hermite锚点/四至六阶余项。独立读者用有理区间分别核当前查询方向、物理行/证书、叶并集/J、派生三锚和全cell，旧kind保留旧读法。几何/GT读者支持严格新kind的绝对时间差，不把last_observation误当当前origin。
