# 连续原始支持候选：120项紧致性失败后停止

2026-10-23。实现前理论为CONTACT_CAUSAL_JOINT_SUPPORT及模块BUILD，协议SHA04696b72eb9bca57f0fafe4d452bc7f0c809cebfa54c4057a7a3a23aa5f61f60；三份独立设计审查先于代码。所有计算仅offline development，未新cal/test或接控制。证据入口见同名EVIDENCE_INDEX。

## 实现与原输入资格

新增test-only typed phase/Stream及独占进程/独立读者；phase以因果归一化QR点严格全行区间证非空，否则原完整phase与既有重试；Stream只携带实际行ID，每次fresh factor、全行数值检查，原始乘子微负也拒绝，Session内部与外层合计最多一次完整HPIPM。未截负、删物理行、改噪声/频率/先验/box、借旧oracle点/逆或用GT。phase完整输入只准备而未实际执行。

共享rebuild仅增加默认空的只读observer，原275模型JSON值逐项相同、原193所有完整P/版本逐值相同。固定准备2182组：544 base、544 refined、100与193各272 precontract、各275 state；1088phase/15340支持。原193有24批四系数内部支持未发表cap/product事件；从同版本未变完整P恢复必要q，显式inferred provenance，不补造旧λ/点/status。输入准备无QR/LP/GT。83,473,449B battery仅备份，不是已执行结果。

## 120项真实停止结果

原193模型0/1/78/96/107/268各20个固定方向，ELF与输入/读者/SHA先冻结。一次真实joint执行：96 BASIS、17因微负末基触发唯一guard backend、1 Session内部backend、6零方向；全部实际原raw和回退保留。独立读者核原275模型/新q/版本/所有行，120/120非负残差上界有效。

独立下界另行取得：36 current各一次固定HiGHS-DS并精确重建，84 future复用旧已认证精确点且在当前完整P+unitbox逐Fraction重核；原始raw/来源SHA/全部120attempt保留，新producer primal未用作L。最终紧致性117/120，失败如下（同key[0,4,0,27]，model107，rhs72，矩阵64003f167dfca687085a9595466f4b73b1e515465b7a01f4d0e3b5d8931eadc4）：

| query | 未来tau/s，正d0 | 原fresh负乘子(row208) | U−L | 原门 |
| --- | --- | --- | --- | --- |
| 2 | .135 | −2.439454888092385e−19 | 1.576060937574841e−7 | 1e−7 |
| 3 | .14 | −4.933119884809045e−18 | 1.2787457838270055e−7 | 1e−7 |
| 4 | .145 | −7.894347068410079e−18 | 1.012317971118454e−7 | 1e−7 |

**按实现前固定门STOP**。不调精度/顺序/seed/阈值，不运行完整2182电池、三对成本、200cell新窗口、完整因果源或正式cal/test。native退出0只表示120项内部候选有界，不是独立数学通过。

评价侧只读诊断：实际同7行基[31,124,208,210,212,279,378]的精确Bᵀλ=q在3条均row208=0、其他项非负，精确Bx=b在完整P+box可行。只确认舍入机制，未替换失败证书、重跑候选或翻案。旧同P/q HiGHS证书gap约4.09e−16/4.03e−16/3.46e−15；本次gap约99.66%来自后备稠密λ的非互补加权约束余量，残差盒修正仅约3.42–5.23e−10。算法失败不是物理不可行证明。

## 成本、窗口与测试边界

该一次静态六模型筛选：必要math15.022287ms，子进程摘要前24.393321ms，含输入/ELF SHA读、启动、解析、全部求解/回退/编码/flush、父等待/close/fsync的outer35.099429ms；外层解释器/收据wrapper64.729420ms另存。没有baseline配对，也未测冷初始化/更新/重捕获/全部叶/连续包络/实际输出，不能据此通过50ms。独立下界评价12.500994s不属于运行时producer。原理想窗160ms/假定50ms后110ms保持，真实旧source288.105586ms后仍0；未用这六模型重算完整窗。

开发与冻结源码隔离构建均8个CTest套件通过（67 GTest及原admission5检查）；新Python52组、玩具CLI37项通过；旧direction104组及共享重建8组通过。首次通用discover缺旧专用argv导致setUp失败，改用既有专用入口后8组通过，保留失败；首次玩具CLI缺固定lib路径加载失败亦保留。新失败夹具18,288B，SHA6443872def5c3445433999a04e93dda718fc3092b6cebe5cd73bae866d92a19a，4组无solver回归保持“上界有效但紧致性失败”。损坏XZ/中断、乱序、stale/nonfinite、版本、负乘子、一次回退、超时前缀不可采用覆盖；不冒称控制交接/plant恢复通过。

主包10,354,400B、SHAa9e444b23104fe2aeb79605506d5716091db48ffa4c24c0fffe8e4d3ea4ba8d7，1038payload+MANIFEST共1039文件已实际独占写/fsync/重开逐SHA/size/mode恢复，原payload未变；详见archive_execution/package_restore_receipt.json。包内文档为preseal快照，最终colcon/恢复测试通过状态独占补充，不回写主包。

实际恢复源码与复制vendor再次Release构建通过，恢复8/8 CTest及52 Python通过，全payload再次逐SHA/size/mode核未变；restore_completion.json SHAf455b0cbe9b63d7d4d31456c467879948a9c650a1151966292e68d2119b02d54。恢复未重跑实际120或LP。

独立构建使用复制后的固定vendor，系统C++/Eigen/GTest/json/OpenSSL依赖明确外置；不是干净机资格。归档、真实恢复及全仓colcon最终收据见证据索引，不以本段预先宣称其通过。

全仓另在独立colcon目录按原ROS/传感器环境真实构建测试：首次未给既有OSQP前缀失败，原日志/部分目录保留；按项目现有CONTACT_CONTINUOUS_DWELL_EXCLUSION_BUILD显式原solver前缀后3包build/test/test-result全部0，791测试/0错误/0失败/0跳过，固定VRX资产实际取得且未启动节点。新standalone模块不在包根CMake，不能把791替代其独立测试；收据colcon_completion.json SHA52411f6582e2c614522e742ae36b6b1e9e47eb5014e4a48e5829957059b5ee58。

H_s=0、source_gate_pass=false、adoptable=false、full_offline_goal_pass=false。完整观测→窗口/可达采用→四态/交接/NMPC/原plant接触驻留恢复、未见controller、失配非对齐与五场景公平矩阵均未完成。后续唯一任务入口为NEXT开头。
