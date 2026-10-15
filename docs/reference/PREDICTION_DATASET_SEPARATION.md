# 校准评分前的数据登记与分离守门

2026-10-11，编码前。仅离线metadata/原始数据SHA守门，不提供预测、校准或控制，不读取本轮真实Bag/保留数据。旧10/10 NOT_CALIBRATED/H0、各覆盖阈值、seed命名空间、冻结基线及运行禁令保持。

## 缺口、输入输出与假设

已有evaluate_prediction_uncertainty_calibration.py按scenario/seed检查development1/2/3、design30000+、heldout40000+并保存file/episode/dataset SHA，但heldout入口未比较校准集原始db3内容；改名或修改manifest可以使同Bag得到不同episode/dataset SHA。seed区分不足以证明数据独立。只在同evaluator增加共享validate_dataset_registry守门，复用原seed函数，不改残差、coverage、bound或trusted-H算法。

registry JSON schema=prediction_calibration_dataset_registry_v1，episodes各项包含split（development/design/heldout）、usage（DEVELOPMENT/UNUSED/DESIGN_USED/HELDOUT_USED）和原episode_evidence五个identity字段episode/scenario/seed/file_sha256/episode_sha256。file_sha256必须包含manifest.json、bag/metadata.yaml及至少一个bag/*.db3的64位小写SHA。episode SHA是原file map的排序紧凑JSON SHA；registry_sha256是去自身hash后完整排序紧凑UTF-8 JSON SHA。声明meta只能提供可审计provenance，不是签名或客观独立性证明。

输出当前registry SHA和已匹配dataset的登记信息。development原入口仍允许无registry，仅development diagnostics；design/heldout CLI必须显式--dataset-registry，formal评分前验证所有记录、namespace、identity和hash，所选formal记录usage必须UNUSED。所有episode名唯一；同原始db3 SHA在任何两个记录（包括同split）复用均拒绝；metadata/YAML hash相同不拒绝。所选dataset的完整原identity必须与登记相同。development与design必须均登记；heldout时三角色均登记，原design dataset evidence必须由校准artifact携带，和当前registry对应design identity一致且其hash原样有效。heldout artifact自身canonical SHA必须一致。

设计artifact schema追加为prediction_uncertainty_calibration_v2，保存设计dataset完整evidence和本次registry SHA；无登记纯函数输出不具数据资格。旧v1 artifact保留只读，但缺数据分离证明的formal heldout CLI拒绝，不通过新门冒充旧报告重新校准。main在创建output、调用score_episode/ROS replay/残差评分前守门；失败没有bound/trusted-H artifact或评分调用。正常结果保存登记SHA及本次使用receipt，人工/外部登记必须将使用状态更新；本模块不擅自写外部registry，不独自证明跨运行one-shot或未声明历史曝光。

此门检测原始字节复制、可见重复及已有usage记录。重新编码/裁剪/变换产生新db3 SHA、未声明共同采集来源或人工虚报UNUSED不能仅靠SHA证明独立；仍需数据采集/来源/使用登记审计和新的独立样本。未建立真实dataset registry，不晋升joint/execution EMPTY或真实H0，不声称概率安全。

## 编码前验收

1. 三角色有效合成metadata PASS；沿原合法seed/scenario生成，原byte/identity hash核对。
2. 复制db3并改episode/manifest/metadata/seed后跨split拒绝；同split重复拒绝；相同metadata、不同db3允许。
3. hash篡改/格式非法/缺db3/缺角色/namespace错误/identity与登记不符/重复episode拒绝。
4. 已用design或heldout拒绝重新作为UNUSED评分；旧artifact缺设计evidence/自身hash损坏/设计identity不匹配拒绝。原无registry development诊断保持。
5. CLI缺registry或被污染registry在score/output前拒绝；用mock断言0score/0ROS/0bound；新构造小数据实际main mock-score正流程验证artifact/receipt及heldout分离。原校准数学单测全过。
6. 新CTest注册只调用Python纯metadata单测；隔离source ROS/消息workspace、symlink-install和compile_commands包级33纯C++回归及两相关Python入口。保存command/env/exit/log/XML/sha和15历史树/dirty/index/HEAD/PX4保护。本轮不重新采集、不重读旧heldout评分、不stage/commit/push。

首次14个新单测及10个原数学单测通过后增加边界验收：已登记源在评分过程中改变必须在任何bound/coverage输出前再次hash拒绝；output独占目录可以已创建，但保持空目录，不写失败calibration。新增合成变更测试，未读取真实数据或放宽原门。artifact registry SHA格式、known scenario与embedded design唯一性一并核对。
