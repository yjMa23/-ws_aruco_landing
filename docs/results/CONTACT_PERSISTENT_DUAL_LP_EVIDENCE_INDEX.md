# 持久对偶LP设计与接口证据索引

RUN为`build/contact_persistent_lp_design_20261023`，交付RUN为`build/contact_persistent_lp_delivery_20261023`。本索引记录理论/依赖、唯一纯合成API原FAIL及同raw原模型读者修正；旧候选不复活，真实新候选/源资格尚未授。

| 文件/证据 | 范围与SHA |
| --- | --- |
| 理论 / 初始BUILD | 9d529cafcc256b15374d2ac48d477d6ae14e58ffdf0e2f4c6ad8133ec1d811f8 / 4569d72f8eba8dd36a4fddb257f022a1ad919b49ddacd22c07402d45fd3041b4，已冻结原字节 |
| `dual_math_design_review.json` / `final_scope_review.json` | 2b7885f09e9feed1cc0f31a8a39e14fc43a17e73f9f39bf82d970368bb1e7037 / ffe247f11779e33a798c22492c3146b33b0a17864000365cf6d541ffe7a1c82d；phase分母向外累加已消歧，只授纯合成API |
| `constraint_transaction_audit.json` / `_v2.json` | 首0case无效草稿保留；v2核2182/544keys及完整binary64 A前缀，563same/550append/525changed，不以同key推复用 |
| `independent_constraint_transaction_report.json` | 75414eeec1a895b9934c515610c720959fe1683a655f02cf4886ccd84fe550d4，独立全六字段/transition/examples一致；input/v1/v2前后不变；spec仍746次变化，不能从sameA推旧q/元数据可消费 |
| `build/contact_native_lp_interface_audit_20261023/native_lp_review.json` | c7e8e518c92b0bc8bf1540c6525d87b8e717f44708cf8b7bb777579ea2547a2d，实际dpkg/apt/readelf/nm/ldd及官方API语义，只读无solve |
| `build/contact_native_lp_transaction_design_20261023/read_only_direct_lp_transaction_review.json` | a6ab51a7a13a3db38df298288663c8fd6e987d43539db28874e709394a070751，原H0已LP/phase-coeff4-RHS-current/future依赖/完整成本排除 |
| `dependency/acquisition_before.json` / `acquisition_receipt.json` | 完全匹配liblpsolve55-dev5.5.2.5-2build2，467022B/SHA6dbbd05106558cab049632f92de961c57076cb484eac5f201b9d9dd2d8f2de18；25头逐SHA，原runtime不变，无全局安装 |
| `abi_metadata/protocol_before_compile.json` | af6df32ca9c0e953f03cd2286967f54b10a8808f8cef926a87e8a15d846d27f6，编译前源/25头/库/命令冻结 |
| `abi_metadata/public_profile.cpp` / ELF | adf41afe57baa6d4a345357d6aab64d7717606f1c6bc7a7329e623679369a93f / c9e49f1054b5ba799e203ef1eaace3d25d542716099e8e681f4aee2a0da8a374；空对象公共API，无solve导入/实际模型 |
| `abi_metadata/profile.json` | e0227eed0953ed35efd2f22adef34dcfd1b922f6aa5a3bf055d017571628c1e7，全部实际默认getter及presolve关闭前后原数值 |
| `abi_metadata/completion.json` / `linked_library_closure.json` | 2f86d7381be1d7a41beceb23157f7a18a1ba0e10430d2996f3045094c7d8b42f / 2957c00a2735a39608eb8e1812853b27f67a12dfe0f15d2a2735c8cf87120c03，编译/执行0、全部头/库前后同一及8实际依赖SHA/size/mode，系统依赖外置 |
| `synthetic_qualification_before_implementation.json` | a0c31cb32df3620a9f22130ceb27c90bc459589abb62824495186eb3874edf57，36文件及profile冻结；只允许纯合成语义/预算/中止资格 |

| `synthetic_api/protocol_before_source.json` | a241d4b8ce5b8ace745857e747040d1a822b84debd3bb4f4e324b35c86c62191，固定14solve/7对象，无实际输入/GT |
| `synthetic_api/qualification.cpp` / `qualification` | f5f46a9515d6c8d4075995c7712b29af6e0e1c54f013877f428521b5d190e269 / 2a9fb8c33b3664e83c4fdb53c3e9578ed1867b763aba116b8749e93c685f0260；全部前置草稿/编译收据保留 |
| `synthetic_api/run.stdout.jsonl` / `run_receipt.json` | 542137a312ee08204eaed99e989571764cbcacd629c9a800e48636102e7b2ba0 / f3df388774232829bc3cd16c9329d8838e8a735d11530600985d7927f12950f2；唯一native退出0/57条，58冻结文件不变 |
| `synthetic_api/verify_api.py` / `independent_report.json` / `completion.json` | 5d810b4b0e8cb329c4a2c7fe3e38b2da0878524624b284cdfc14303d8b29ec89 / d35f635ef0737f65cb06afb3421a73bd4e882a27eb407f56bc3bed543013bcd9 / 6d2405c4dfbfaae57215d39f6f66432e6a61aa06e17af349b64f8a9fe3b14863；v1成本回读身份门FAIL不回填 |
| `synthetic_api/readback_analysis.json` / `get_mat_runtime_disassembly.txt` / `unscaled_mat_runtime_disassembly.txt` | a7afc5fbb7eadca83af3e45fb2c2221f4c6351c82b6454cf4c6d7253bc479191；同raw只读和实际库静态指令核，无新增native |
| CANONICAL_CERTIFICATE / CANONICAL_REPLAY | ffe9ade0da91c85c85402444bd15a635acb25e56c9f857dd2af06a6cdc680133；只修正cost诊断，原模型/残差/门不变，源码和BUILD完整SHA在manifest |
| `canonical_reader/repro_before_fix.*` / `before_corrected_execution.json` | 同raw先复现旧FAIL；冻结新读者/测试/夹具/合同和原58文件，仅check_begin/verify更改，数学源段不变 |
| `canonical_reader/corrected_independent_report.json` / `completion.json` | 07bd1d9fbd08bf81686a08441603c6920484145b9cf16c13da6572a9a7508978 / b884c23f11890fdd3cd06be5494eeca790d506af2fb7998dce24077f49862bb0；21+隔离21通过，12差异、旧资格false、新native0 |
| `src/aruco_precision_landing_cpp/test/contact_persistent_dual_lp_offline/fixtures/scaled_cost_readback.json.xz` | 11140B/SHA2001ca2ef2202820bcdc8ca28c5191d5964ae8e0a6a802f66bb37a339a0eaed7；精确原raw/profile/协议/FAIL来源，非新观测 |
| 交付RUN `final_frozen_positive_list.json` / `persistent_lp_design_API_checkpoint.tar.xz` | f67e64040497359ad26ffc5c01460e1df6b130a10e619fb5bf734e5bef649926 / b2bab0b536bdb4d79d08c96dee7597645385ea1fb2a99a2cf155096ca1014311，792840B，165payload+manifest实际166文件恢复 |
| 交付RUN `delivery_receipt.json` / `restored_python_completion.json` | 8722c8cdf9c83986c5e5aeb6de0a8d1389b91749e66f4619dd7fb0de997c1fb7 / ff0250dd8bb9946d8c66d5a61a6ce57e21d74b7f4e0e4dfa36060cf794ca67aa；SHA/size/mode/fsync重开、原件不变，恢复21及同raw读者通过、0新增native |

原错误入口/早期测试草稿和原v1 FAIL保留。系统依赖与旧大输入外置；根postseal文档不回写主包。合成证书通过不等于一般n7/实际tightness/成本或源50ms通过；未接实际源/controller。所有原失败/输入/冻结baseline保持，H0/source/adoptable/fullgoal=false。
