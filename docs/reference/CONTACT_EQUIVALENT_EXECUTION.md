# 保持原证明逐位结果的完整执行成本改进

2026-10-25，c5e6a33后、编码前冻结。原行非负展开的数学、发现减少和同cell改善已通过，但固定执行44.690140ms>25ms已STOP；本合同不重新启动该执行或搜索数学参数。只实施以下一次有限组合，保持原P、q、rhs、单位盒、QR、族/叶/查询次序、12线程、native/strict/版本/失败门、逐步向外舍入次数及所有输出工作。

## 等价义务

1. 当前IEEE binary64内，normal有限数的绝对值严格位于min_normal和max_finite之间时，朝±∞的相邻数可由其uint64表示按符号加减1获得。仅这一区间使用memcpy位搬运；±0、所有subnormal、±min_normal、±max_finite、±∞和NaN仍调用原std::nextafter。没有浮点近似或少一次向外舍入；正常区间无underflow/overflow/errno副作用。边界回退保留标准库的异常旗标、errno及NaN行为。glibc原实现也按整数位推进并单独处理边界，参考[原实现](https://github.com/bminor/glibc/blob/master/math/s_nextafter.c)。必须逐位、fenv/errno与原std::nextafter比较，包含每一指数的边界及确定性随机位型、四种舍入模式和已有FTZ/DAZ拒绝门。
2. 展开族最多7行，每负项最多3行，最多21个目标索引。用固定21槽暂存替代每次set/map节点分配，仍按原族/反向行顺序对每一目标权重执行相同binary64正数累加（包括第一次0+value），最后按原索引升序输出。同一非法shape/重复ID/负ID/非有限/不支持/溢出行为保持。独立原map实现与确定性合成逐位比对；原617份有符号证明必须全部重核。
3. 只移动在最后一次读取后不再使用的拥有对象，减少展开结果和日志JSON的深拷贝。保留完整原200cell baseline、全部方向/原native/raw/严格点/原行族/证明/残差/物理插值/慢owner/失败前缀，CPJ编码、canonicalize、安全检查、实际flush/fsync全部执行。线程和工作安排不变，不将baseline移到免费时段或排除输出。

安全证书仍为λ≥0、U=c+bᵀλ+||q−Aᵀλ||₁的原全行逐步外包；四行展开三个rhs全付费，不截负。正常输入原所有非计时字段、类型和binary64位型须与c5e6a33唯一实际记录相同，包括upper77/native26/lower12/phase10、617 signed、7530分解/11329试算及1100/550结果。只在独立离线比较器中明确排除原有计时字段；不排除计数、状态、solver结果、来源或数学字段，不将旧档案喂运行时。

## 冻结量化门与停止

原193完整275/P/spec/171观测/参考/噪声频域物理先验/输入版本、origin1009.65、[155,160]ms保持。全局1e−9、每符号连续50e−6、5mm及改善.5mm、upper129/native30、完整core25ms/父450ms、CPU1s/父3s门不变。core包括六轴准备、全部分解/展开/发现/严格点/连续包络、原200cell baseline、全部必要编码和实际输出flush；父包括创建/导入/DOM/fsync/退出，静态原输入绑定/编码/fsync另完整保留。此非完整源50ms资格。

先前置单位/异常/时钟/逐位差分/独立数值证书、新旧共享回归、隔离构建及全仓791。然后冻结源码/ELF/库/input/flags及旧证据身份，只执行一次原必要真实事务。两个隔离复制的独立Fraction+80位读者须重核全部证书、来源、连续物理包络及几何，报告相同；比较器另核所有非计时字段逐位相同。任一等价、数学、减少、物理或完整成本失败即STOP/锁CLI，保存最小反例和成本分区，不调实现/次数/顺序/参数/精度/线程/门限重测该固定组合，不接完整源/cal/test/controller。

通过只允许进入另冻六轴完整200cell连续窗口开发；新完整窗、真实观测→发布50ms（含初始化/更新/长失效重捕获）、交接/命令采用/可达性、Terminal NMPC/原plant接触反弹连续驻留恢复、五场景/未见controller/失配非对齐/公平baseline仍独立验收。旧110−假定50=60<Tc100；当前新完整窗/发布交接采用未执行null，source/adoptable/fullgoal=false。原约5m/30s/5mm/Tc100/39或42/原solver/物理接触/GT合同及仅离线禁令不变，全部旧STOP/失败/输入/baseline/外置证据保留，不push/reset/clean，不以WAIT/拒绝COMMIT/退出代成功。
