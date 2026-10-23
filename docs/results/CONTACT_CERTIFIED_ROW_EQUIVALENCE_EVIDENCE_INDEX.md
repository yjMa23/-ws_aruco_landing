# 固定等价行筛选证据索引

RUN：`build/contact_equivalent_rows_20261023`；前置只读设计审计在`build/contact_joint_constraint_design_20261023`。仅已见development；原producer一次后工程STOP，不因验证器字段修复重跑。

| 证据 | 身份/范围 |
| --- | --- |
| 理论/初始BUILD | 7683cec809c54bc80ccac55a7226f4094e6bc6bb7c67a95b541293cca22ca56e / 1b6572705f493924260fbcefd35af7a5edc8d9cce25c8c765ff2475c840eb008；原字节不回写，实际CLI/schema另见REPLAY |
| `protocol_before_implementation.json` | 9ddcd66722e74b7602d53a3e4bf0428d479916fe0633fa61f6c159aba9efe10a |
| 两最终design review | a1fb9711…715a50 / a8bbd456…82e62c；原row审查draft正文/时间交叉问题保留，final明确取代 |
| `preexecution_code_review.json` | aee052a908412cd6cb027de4d07a92635a451de088924a3ad1394cd6835b1dd0 |
| `frozen_execution/before_execution.json` | 8775948d6100e17f4aa0ff2a31ce6f48e34886ee7cfad6cb8d3429672e3a9969，18文件及源/ELF/原输入冻结 |
| `frozen_execution/row_probe` | 758acb023bfc39883727e9250f32c7106c9dc26791dac4911f345d4fba733a7d，实际隔离ELF，无solver链接 |
| 原83MB电池/独立历史身份 | 6708c64e…1edce1b12 / d655a469…2f895；2182完整版本与全部方向义务，原capture/模型精确SHA外置 |
| `first_battery/raw.jsonl`、command/exit与外wrapper收据 | 486332579B/SHA2a3a4fc866e879c8a43a6b60aedc9c5136c62f9d4f7e947ba1c97b8575af96dc，4365原记录；native/parent1，outer8.917749919s |
| `first_battery/stop_pending_independent_math.json` | 原工程STOP/数学未核时的真实中间状态，不回填 |
| `first_battery/independent_report.json`、`first_battery_reader.*` | v1格式覆盖FAIL，105.414864s/exit1，SHA2a1f8501369b0025e2f17763856f8cb5f565f71e3ce19910c36f8ea8946bd790 |
| `reader_input_summary_scope_repro.*`与v2 units/all_fields | 原4scope字段先合成复现FAIL，随后21项含4字段全部缺失/篡改/extra严格拒绝 |
| `reader_scope_v2_review.json` | 60e9eb885d92959c6dbedc2aa1c9cceedec6cdefb0ee9d8edfceeda9331bf189，只补字段覆盖，数学/门未改 |
| `frozen_reader_v2/before_execution.json` | 32a36e7731236361f527a90a4a52cd2e8e01246e4abefb17331af138545fd71b；reader0dae50af…b637a及test54ba473c…dd9dd、原raw/旧FAIL绑定 |
| `first_battery/independent_report_v2.json`、`first_battery_reader_v2.*` | 1219385B/SHA4f701bcfbf07da3af83dc3fa688733013810643f7942a1f0d155b8f8964fad4f，104.114227s/exit1；全2182/789500尝试/312036蕴含节点数学PASS，工程FAIL |
| `first_battery/read_only_review.json` | 5443B/SHAb7fc7f6f123a8df434fb4f98416d1be5648ba82712b1d6cc6426a91984397106；原raw字节/LF/SHA及完整数学、四帧门/六kind门审查，固定路线STOP |
| `final_build_native.*`、`final_ctest_native.*`、`final_python_units.*` | 新增test晚于首ELF后实际重建/再测，2CTest/15GTest+hash、21Python，旧记录不混算 |
| `isolated_completion.json` | eabccce785f653a3c53f1fd9230e3b487580e7e3a2dd064838fc83854ab0d87e；7源/旧头一致、隔离构建/2CTest/8拒绝、无solver；首次metadata路径误录及原script/FAIL保留 |
| `wrapper_startup_repro.*`、`wrapper_faults_fixed.*` | 先复现startup缺收据，再修完整hash/open/Popen/exit/timeout失败前缀；未执行实际case |
| 仓内`fixtures/case1684_workload_counterexample.json.xz` | 80296B/SHAd0f5596b5118c457894e17bdfcb07ac87b19f873ca8d36f1870bec176e461893，原P/current78/真实precontract77/literal/raw来源与全部629尝试 |
| `real_case1684_units.*` | 6项实际回归通过；test SHA535c7b7042b689be54bdf99254f64999a7f35cb78ea417498914822f9b7171bb；27Python总范围 |
| `build/contact_equivalent_rows_delivery_20261023/equivalent_rows_STOP_checkpoint.tar.xz` | 唯一主包53032684B/SHA94da726a431d3b1f5634819ef05d1148e0bd0d9733230bf78b2f52224b42414b；186 payload/572153566B+manifest共187文件实际独占/fsync/重开SHA/size/mode全部一致 |
| 同交付目录`archive_execution/MANIFEST.json` | SHA67882837b66fd2e5f7cf14b0d745b1fe3700dd4c11d58285ee40899a25e1b6a2；raw/原电池各一次，v1失败/v2完整数学及工程STOP/fixture全保留，系统及旧capture/模型exact-SHA外置 |
| 同交付目录`restored_python27.*`、`delivery_receipt.json` | 恢复27 Python全过，外wall9.280701161s，log SHAa59168d51a6979deee08db39355ced86a49b711f56de40e72470bc173dd21335；最终收据SHAcad054c63147cd60d1f3c6b507491ee9925bda069bd938f80b03e5b8df5a6151，测试后187文件再核未变，原件未变，无实际候选/完整Fraction/solver重跑 |

全部原失败和固定source/ELF/输入保持，不修改旧包或把已见数据标未见；最终根结果/索引/SYSTEM/NEXT/HANDOFF为postseal文档，不回写主包或另建补包，不称干净机。H0/source/adoptable/fullgoal=false，源/窗口/命令plant完整目标未完成。
