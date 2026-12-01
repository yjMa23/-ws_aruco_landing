# 2026-12-01 contact-window offline interface acceptance

Scope: ACCEPT_OFFLINE_SYNTHETIC_INTERFACE_RUNTIME_ONLY. Independent acceptance at 2026-12-01T04:21:02Z; archived analytic synthetic case and software reproducibility only. No physical window, specified first-foot impact or dynamic post-contact qualification.

- Stage: contact-window-rl-runtime-20261201; stage digest 304adbfbc7efbe8aee17d962e2790c84a6bfb5fc1c80419809c11c87f49fd2f9
- Job: contact-window-rl-ru-20261201-034844-1648557f85f0; result digest 3c17cf1066136b76f774fdd229b0dd26b30af172e7dd381e28206d1e4cd539b3
- Reviewed snapshot: 61e17d8a53be1f9e5979b3a1c436e3a2b3b6258a5ccd260463727108f556720d
- Original base: e2529c2c7d9b9fd2a5b8a6af8922be8a0a4f2c57
- Frozen archive: 3237892 bytes; SHA-256 692468651288a78f93cf9a6ac13d157fd01412a306772eec88ecd5e9122d4a47
- CONTACT_POINT ELF SHA-256: 8d638b470cfcb46d2449110605fc2b3e783ee0e52e6d505f961db14e685af6e5
- CENTER_RELATIVE ELF SHA-256: 411399d924fa44dd4402bc5180d7cbcc2b9c01535ea9da565a8d54c07fcfe101

Both independently rebuilt targets and 3 safety unit tests per arm passed, and the JSONL contract tests passed (invalid inputs, provenance, query, analytic material point, identity, token, WAIT, confirmation, finite WAIT, terminal identity, sampled interval, fractional epoch, fixed Tc expiry, JSONL stderr). Independent Linux x86_64/glibc 2.41 runtime validation checked package hashes, loader paths and contract tests. Not a wlsea1 qualification. Runtime archive is preserved separately, not a Git binary payload.

## Scientific result and boundary

Known analytic heave/roll and 1 cm offset; seed 0, fixed epoch 1000 s, Tc 1001 s, absolute deadline 1002 s. Both arms timed out before first touch. Each has 18 terminal commands, 20 capture commands and 200 independent model samples. Center-relative / contact-point minimum gaps: 1.601165911 / 1.64745067 mm; tangential speed at deadline: 0.17693749 / 0.17939735 m/s. No first touch, rebound or 100 ms / 1 s continuous dwell observed. No measured impact force. This is known-motion synthetic mechanism evidence, not forecast calibration or real sea state evidence. Software acceptance does not promote the frozen 8 scientific acceptance items.

Interface: JSONL schema 1 query/execute; WAIT advances a 50 ms planning period with 5 ms plant steps, then observes and replans, retaining the original absolute deadline. Physical window remains unavailable. RL advises only COMMIT/WAIT within model feasible actions. Next: analyze positive-gap closure and tangential drift under unchanged deadline; no seed, threshold or deadline retuning.

## Exact source closure (SHA-256)

- `d7435ec72a197db559dee6d2e4e18174a76734c6ed51166bbbd658bb771d88fd`  `scripts/generate_terminal_center_relative_ablation_ocp.py`
- `79569e9c6992e71799d1ede59814f5ec1794a65a924611c31dfb036e28df06e5`  `scripts/generate_terminal_landing_ocp.py`
- `42a06528caf511cd8d2cdc12316c8bfb5529d501f809ebaa1ac8358a74dff508`  `scripts/terminal_nmpc_requirements.lock`
- `13a2814305960fe762735dce970ee5d38a4abc44bba0e83b984f79002be31466`  `src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json`
- `9ab66ad87ad117dc742a86f8507d0ce90ed15c559164d5244b72cc320cf0a53d`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/contact_approach_coverage.hpp`
- `f7e6b04d5d1e85ea05e2b15490783a548d3ccd29ca47b0d1af5cff96a130945d`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/contact_candidate_rollout.hpp`
- `1f21466de02d14f015158d1c08105ffd745934214f62cca5021e1f127c0fda02`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/contact_delay_prefix.hpp`
- `01b8d38676f8398caa67489a71cd46246fbd364736b11c190c12d39fac4e2d67`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/contact_observed_clock_grid.hpp`
- `78345e0a9f330d51dad36b48535a4db6a745c56678e2ed64c993046e77813925`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/contact_prediction_guard.hpp`
- `d2cc9e7623d3b2e97d67ab2c525660f1b7063f66fb5ab766ec62c1878c987f3c`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/contact_relative_state.hpp`
- `1cd228b6d295f66dd6452492b771cf48ae35e9df4d6056113dfa582d122b0cea`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/contact_terminal_candidate.hpp`
- `7919fa0f8dd43fdcecbda477e148186cb037deac237d2222af3f5bbe5c601ef4`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/contact_uncertainty_tightening.hpp`
- `e443034683df0ee513db9fd40b46356d1dc294db37e37b8fd8019dabc9b35a69`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/contact_window_task.hpp`
- `6c6537c08a2b9996f1456aec35eafc7378ab70cb310cbd5e6401dd98c3265410`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/coordinate_transform.hpp`
- `7503f29142c2812c001c100c6a3bf14d43dfc0cf74f03d6c3d96eab62cc1b838`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/deck_motion_estimator.hpp`
- `81a1f62a68875c3e4cb8bae2cb4034d1795759a05cd69459e801dae828d11974`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/deck_plane_geometry.hpp`
- `b224203a1834603b2792b77e41dac7efbae1c80c9276b937974bb4f12488438c`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/runtime_control_ownership_state_machine.hpp`
- `60ea3af40a89e8792ba6b512788e3ddd0fa020885b61f48e8ea15f320d9e1a54`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/terminal_nmpc_closed_loop.hpp`
- `3bf6436695d3e8994b01252f3a54042d6a13d3bf60dc69dbd4f598d8923b4e01`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/terminal_nmpc_solver.hpp`
- `40448b9260622215a0a28968f201ca8c018989595caf4bdbe5987daaae686514`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/terminal_nominal_model.hpp`
- `eec12806d2c1244d3a8af6f8ce8c7143a7eb5427f3a9e6b11d7e8eed99a05075`  `src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/terminal_synthetic_deck_trajectory.hpp`
- `2007015c0154973625afb960a7a98ccfa6053ed2d706d29eaf215d60e45163fd`  `src/aruco_precision_landing_cpp/src/contact_approach_coverage.cpp`
- `0f385983fa03649c568b888b76143960e022cf496bca13a5bd8d6c3d1ca3cb58`  `src/aruco_precision_landing_cpp/src/contact_candidate_rollout.cpp`
- `1f88a6ef8aecf3c2bd03bcfd4b05bde8199d66d5a1076737495917a28908f196`  `src/aruco_precision_landing_cpp/src/contact_delay_prefix.cpp`
- `f1f4b58d9ad5a7e188901b72303a6f6f04ec36ba37c19b700eea1f21daa702bf`  `src/aruco_precision_landing_cpp/src/contact_prediction_guard.cpp`
- `1522414cf7d4ef369d1c18915754419e94d1c6411e65d4eca1ba3c48fca69b51`  `src/aruco_precision_landing_cpp/src/contact_relative_state.cpp`
- `11f2f6492e505debe16e21a95a44845cca4a1c1cce771ddd3074edf064fb890e`  `src/aruco_precision_landing_cpp/src/contact_terminal_candidate.cpp`
- `53b194ef75c4788250878710120b288244876460ed2a737ee74260a6bbb3a1da`  `src/aruco_precision_landing_cpp/src/contact_uncertainty_tightening.cpp`
- `936fee78860be3d83f68f77fd11deb59ec95a7e6813847b076da4434be7e17d5`  `src/aruco_precision_landing_cpp/src/contact_window_task.cpp`
- `584bdd4879d4b901f8930e7cbd6646b62b4ab0000065b8b7c4e2f7cf65b92484`  `src/aruco_precision_landing_cpp/src/deck_plane_geometry.cpp`
- `6629c0f16cb22afa997eb06d9c5314a429ac7ed536a2ef6e6bb32ae42d90579d`  `src/aruco_precision_landing_cpp/src/runtime_control_ownership_state_machine.cpp`
- `4e77b2c8a0322760a1aaf28e800532379381d8aa12b2744e95f203884c18676b`  `src/aruco_precision_landing_cpp/src/terminal_nmpc_closed_loop.cpp`
- `f9f06bf9c075a285d4115bf11e443cb18c64fe21ef7870f2ef3aa49c50075cb0`  `src/aruco_precision_landing_cpp/src/terminal_nmpc_solver.cpp`
- `dddbecc60012728541d3573205d236575c10c607ae00db26571c52ae5ca449b4`  `src/aruco_precision_landing_cpp/src/terminal_nominal_model.cpp`
- `ef4e15faf0a235b63dc7500cde467ac4eae4d89796ad9025a2bc423f4957e53e`  `src/aruco_precision_landing_cpp/src/terminal_synthetic_deck_trajectory.cpp`
- `fe7e4fe7dcb744b9e2b9c958c19e2f1c6210d85256035b520383842b23586c86`  `src/aruco_precision_landing_cpp/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp`
- `7228f38f2621ab18ddcce01f87375e6313e2e2d56f25bf2a096549250dbb779e`  `src/aruco_precision_landing_cpp/test/contact_postcapture_offline/contact_postcapture_evaluator.hpp`
- `02dae87311ae988eee0bcfddf37f6a050d964e7b52265dc0ebabdc71db685131`  `src/aruco_precision_landing_cpp/test/contact_postcapture_offline/postcapture_dwell_evidence.hpp`
- `fdc23fb1b81ac1d17f39c2860bd230737cc40c0f6b510530fab9503c6d2c54a2`  `src/aruco_precision_landing_cpp/test/contact_terminal_offline/CMakeLists.txt`
- `2a8cd1dce29872af485987fd8779c28fc594143a810c8de91d5c51503023f217`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/CMakeLists.txt`
- `365cbd99e70e62f18ec39fd19272b15acf1ac7f30974949259cb03bec7e32a42`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/RUNTIME_README.md`
- `25932f5a3cc65a6e09f61493b863f2d2f9794cefe5f1654c5ebb9a44864f7571`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/contract_test.py`
- `610fb2fa59fbef08285ef44dd3c777a5dbcacfd4501c19ade5b20fc7dfa8ae77`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/example_expected.json`
- `b89dd4c01a13b2ad236d38614a32139dc307ee471f896934e3fd614652be7249`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/example_init.json`
- `ccccb10b322876242782e10e59c5e5909aabc79337f122ba6ca6282fd685101d`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/material_at_epoch.json`
- `ad9213f6ca6b05b357e90471f9a85818b4b95c41bc43c9c4cbb49f4179d019b3`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/package_runtime.py`
- `69bd09501c14ac95c09f76f461fbb29ba8a0d44af095940d75c1a9fd472ef223`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/run_pair.py`
- `1e235fd390bea3399bfe612c2baa69aa894ae8de47fcb1c45fdf2028c7e2bc02`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/window_cli.cpp`
- `6fcc6e692d20db0471988f6add95df8868441607b1df0a9a07f9e9deda7fb62b`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/window_safety.hpp`
- `dcc76ecf96fd6b8e3923c293f8525975924cb1c6699f682d88349085511f3c3e`  `src/aruco_precision_landing_cpp/test/contact_window_interface_offline/window_safety_test.cpp`
- `549b6419cc54fffcf7dfb41ec6c894c1a9d88caeb6f8ce950ddac621e2b5ae6a`  `src/aruco_precision_landing_cpp/test/contact_window_offline/CMakeLists.txt`
- `77f28fba6af06de1221d70186c6237acf8ee07849d5f7c60e851e7de436a40f6`  `src/aruco_precision_landing_cpp/test/runtime_control_ownership_test_fixture.hpp`
- `68aa4fe47b2c8309e1e1cbd78e187a0ff5483ae2b13a417ec4344eb00c88f2d2`  `src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_continuous_plant.cpp`
- `bc6e689ce63004403a769f56a52983888b8eb9d67d81e2789057d65aaa418c11`  `src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_continuous_plant.hpp`
- `a99bd1ccac44d4b722cbd3cd289d22e02cae63dcd53c1e53f386096101070644`  `src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp`
- `f14fc175edb660151c1a39b0d05fbb6a4020a7bb40fc488e7108c7ea7e1347c2`  `src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_snapshot.hpp`

Of 56 source/input files, 20 differ from the original base, including 11 interface files and 9 audited direct dependencies. Other historical dirty files and generated logs/binaries are excluded. Existing parent documents are updated only by scoped insertions. This note summarizes immutable local independent acceptance evidence, not a rewrite of the original receipt.
