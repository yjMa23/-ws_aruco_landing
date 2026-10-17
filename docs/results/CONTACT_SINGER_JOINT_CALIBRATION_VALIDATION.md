# 冻结Singer前瞻校准与独立测试验证

RUN build/contact_singer_joint_calibration_20261016，基于14.69冻结Producer/Filter/原config2姿态、T=.25/j=.02和同一原接纳门。先理论/构建及prospective_protocol SHA 3ef3a3265eb446d5b4837476fac10d439a07a2a677aab53d84c6586991d4b873，再实现独立sensor-only generator、21格记录工具、纯字节可逆codec和独立evaluator。GT只进入sensor generator与evaluator，预测进程仅接当前对齐observation CSV，未读profile/GT/未来样本/score/校准结果。

495cal（99/scene）全部完成、逐病例literal封存/实际全恢复/独立重放后，才求rank99并冻结calibration_artifact.json：SHA 6d150f79decf5bc7aa5b6e5d08134e9429e8640e74617a0f649aea1c552b1ccc。artifact自身再次literal封存/完整实际恢复，独立标量重核rank/bounds，再开始第一条test sensor生成；独立时间审计证明所有test均晚于封存完成。随后500test（100/scene）全部完成，原支持≥.50及每scene joint≥95/100门均通过；各scene100/100，零test联合违反，artifact SHA前后未变。这里的test_generated=false/protocol generation=false是冻结时事实，后续事实记录在独立结果与时间戳中，不回写冻结artifact。

| scene | 原99阶q | test联合通过 | 经验coverage |
|---|---:|---:|---:|
| static | 2.491276099822 | 100/100 | 1.00 |
| constant | 1.550801273742 | 100/100 | 1.00 |
| heave | 1.961646314339 | 100/100 | 1.00 |
| rollpitch | 2.306958841986 | 100/100 | 1.00 |
| combined | 2.374119814393 | 100/100 | 1.00 |

scales全部取父原development，未按新cal/test调参。保留源profile、原噪声(.01,.01,.015)m/.003rad、原可见性/15s loss、exact-image-time-odometry、20Hz/30s/601tick，三个新namespace与旧及彼此不交；仅495cal/500test已生成，controller保留100seed尚未生成/未冻完整执行协议。99%解释只在episode交换性/同源假设下，不是真实安全概率。本次为固定canonical五运动、有限episode及21-grid的仿真统计验证，不是未见controller或物理接触资格；Source仍H0/未登记。

两隔离构建最终代码通过，grid_export同原3005development coarse.bin/frame_meta逐字节同父（原Source仍计算201内部均值，实验记录/事件明确21格）。每条新轨迹执行两套实际程序，全部预测/元数据字节同一；主/副全部timing均保存。每病例独立Python以同一MT19937原整数流及解析GT核全部601观测、以SciPy重建平移KF/21预测、独立四通道几何误差；封存后完整实际恢复全部成员/fsync/重读，再独立复算，与原结果/误差字节相同。995病例共597995帧，543755 valid起点，11418855个主预测格点（两实际构建各同数），398421 supported起点。sensor最大重放差3.330669e−16，平移均值最大差9.769963e−15。

逐病例完整原始观测、全部21-grid p/v/a/q/w/alpha、age/status/支持/失效、全部supported及unsupported四通道逐点errors.bin、per-scene/每tau count/mean/RMSE/P95/P99/max、score/最坏origin/tau/channel、联合违反分类和所有命令/配置/环境/日志/退出/ELF/SHA均保留。全部995档案/25375 literal成员再次独立解码逐SHA；codec压缩1673702916B，对应原literal tar4536780800B，只有纯整数XOR/byte置换/LZMA，无数值丢失或浮点重建。成功展开缓存只在完整实际恢复/独立复算后回收，原路径→archive/member/SHA/恢复凭证在两个case-index.jsonl。915档案在HOME，80档案在/var/tmp/contact_singer_joint_calibration_20261016/cases/test，均为持久文件，不能仅复制HOME；不是全995病例同时展开。所有FAIL字节/原档案/dirty/staged/基线保持。

新future位置球最小49.232168395mm（tau=.05），1s为144.781711797mm。复核实际生产源码contact_terminal_candidate.cpp:419，原joint必要门是position_m>0.005；源码注释对应原gap幅宽10mm而不是把5mm说成总gap宽。对新20个future半径做Fraction精确比较，全部严格超过5mm必要半径门；固定姿态时允许沿单位normal的±rho平移，幅宽2rho不能容入原[0,.01]。capture_radius_necessary_exclusion.json保存原源码SHA/位置与20个精确余量。该结果是若按同一joint合同注册后的必要排除分析，不是实际窗口/controller执行，也不是物理机会不存在；原旧52mm球/捕获负结果不覆盖，原门不放宽。仅点均值改善和新统计通过仍不足以激活原精确捕获。

构建首版grid wrapper相对include路径错exit2保留，修正新wrapper路径后两套实际构建通过；首版开发核对helper的非法201字段名在解析前exit1保留，改合法名称后完整3005比对通过；原相关回归配置漏copy source_environment导致首脚本exit1，补认证原环境并用实际二进制路径后两套4stream+11estimator通过。三个非法generator角色/scene/replica是预期exit1且无输出，完整记录；不把这些工具失败当模型失败或隐藏。两套Source8、后Source8/父Singer7/两套Python joint4/codec4，以及父隔离三包791 tests通过（复用prefix，非未见controller或新空目录包）。

依据原清理授权，只清理了Zotero Firefox cache2/entries可重建HTTP缓存2105文件，释放929083392B；清理计划记录原名/size/SHA，核全部项目证据路径均未引用该目录，用户文库/项目/FAIL/档案不动。此前恢复cache共享plan仍有效，不写共享别名，新实验新目录。新代码未引入依赖，实际工具链/编译/链接/源和二进制单独封存。

下表是全部主/副每帧样本（主597995、副597995），含CSV读/parse、冻结Producer（包括内部201计算）、21格同步记录和成本字段。自身最后字段/换行在采样后，ofstream缓冲/末flush在进程中，压缩/评价/归档/恢复在帧后；所有进程和完整病例成本另表。没有像素生成/检测、owner/控制/plant，不能称完整上游或WCET。部分包回归与test末段重叠，所有实际样本保留，未择快或重跑。

| 角色/构建 | 阶段 | n | mean/ms | P95/ms | P99/ms | max/ms | >50ms |
|---|---|---:|---:|---:|---:|---:|---:|
| calibration/primary | input_parse_s | 297495 | 0.002230 | 0.003628 | 0.005454 | 0.060345 | 0 |
| calibration/primary | producer_s | 297495 | 0.151529 | 0.185530 | 0.249888 | 1.206282 | 0 |
| calibration/primary | through_output_s | 297495 | 0.156988 | 0.192643 | 0.263521 | 1.217821 | 0 |
| calibration/primary | through_cost_record_s | 297495 | 0.157951 | 0.193740 | 0.265128 | 1.225300 | 0 |
| calibration/reproduced | input_parse_s | 297495 | 0.002292 | 0.003655 | 0.005455 | 0.071624 | 0 |
| calibration/reproduced | producer_s | 297495 | 0.153915 | 0.221058 | 0.260742 | 0.490668 | 0 |
| calibration/reproduced | through_output_s | 297495 | 0.160205 | 0.233790 | 0.274079 | 0.508431 | 0 |
| calibration/reproduced | through_cost_record_s | 297495 | 0.161215 | 0.235183 | 0.275835 | 0.510276 | 0 |
| test/primary | input_parse_s | 300500 | 0.002218 | 0.003571 | 0.005400 | 0.084709 | 0 |
| test/primary | producer_s | 300500 | 0.151326 | 0.183665 | 0.249692 | 0.503592 | 0 |
| test/primary | through_output_s | 300500 | 0.156781 | 0.190846 | 0.262901 | 0.525918 | 0 |
| test/primary | through_cost_record_s | 300500 | 0.157743 | 0.191921 | 0.264662 | 0.526730 | 0 |
| test/reproduced | input_parse_s | 300500 | 0.002276 | 0.003622 | 0.005384 | 0.319482 | 0 |
| test/reproduced | producer_s | 300500 | 0.153765 | 0.213947 | 0.260700 | 4.015514 | 0 |
| test/reproduced | through_output_s | 300500 | 0.160035 | 0.226639 | 0.274014 | 4.071270 | 0 |
| test/reproduced | through_cost_record_s | 300500 | 0.161037 | 0.228139 | 0.275796 | 4.074934 | 0 |

| 角色 | 完整进程/病例阶段 | n | mean/s | P95/s | P99/s | max/s |
|---|---|---:|---:|---:|---:|---:|
| calibration | sensor | 495 | 0.004629 | 0.005237 | 0.005785 | 0.007138 |
| calibration | primary | 495 | 0.096707 | 0.101280 | 0.107649 | 0.123591 |
| calibration | reproduced | 495 | 0.098696 | 0.111106 | 0.118549 | 0.132333 |
| calibration | complete_episode_archive_restore_replay | 495 | 1.243239 | 1.280596 | 2.559954 | 2.725254 |
| test | sensor | 500 | 0.004625 | 0.005216 | 0.005802 | 0.010480 |
| test | primary | 500 | 0.096587 | 0.101453 | 0.109281 | 0.122958 |
| test | reproduced | 500 | 0.098589 | 0.112358 | 0.121489 | 0.148913 |
| test | complete_episode_archive_restore_replay | 500 | 1.270513 | 1.311576 | 2.729393 | 6.420374 |

GOAL ACTIVE。下一步必须补新source身份/生产者/连续及全运动/执行合同和登记、一般窗口/四态/NMPC及同源实际执行，并明确原5mm必要排除；进一步估计/相对状态与不确定集改进仅能在development选择，再另冻结全新cal/test，不能回调已看本轮test或把长期WAIT/恢复退出叫修复。未见controller、非对齐/像素/完整上游、全程误差/失配和公平contact仍待完成；旧Tc/全部39/42/50ms/禁令保持，landing_success=null，无stage/commit/push。
