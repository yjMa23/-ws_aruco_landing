# 当前状态源静态前缀复现

先读CONTACT_CURRENT_STATE_CAPTURE_PREFIX_VALIDATION及其EVIDENCE_INDEX。当前只证明同一模型的194帧前缀与理想区间；计入原实测源延迟后没有剩余Tc，不能接管控制。完整3005数学仍独立进行，不重启其原worker。

归档位于 `build/contact_current_state_capture_prefix_20261019/prefix_payload.tar.xz`，619成员的路径、SHA及权限见prefix_payload_manifest.json，实际恢复凭证见prefix_payload_actual_restore.json。源/读者代码冻结身份及逐项变换都在prefix_run中。先核archive SHA再解包到新目录，不覆盖已有证据。payload中的source_repo含模型依赖及固定HPIPM/BLASFEO；系统前提沿CONTACT_NATIVE_HALFSPACE_RUNTIME_ENV和相关构建文档，实际工具链GCC11.4/CMake3.22.1/GTest1.11/nlohmann_json3.10.5/OpenSSL3.0.2，不新增运行依赖。

设PAYLOAD为新解包目录，使用新的BUILD和OUTPUT路径：

```bash
cmake -S "$PAYLOAD/prefix_run" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release -DFROZEN_SOURCE_ROOT="$PAYLOAD/source_repo" -DHPIPM_PREFIX="$PAYLOAD/source_repo/vendor/acados"
cmake --build "$BUILD" --target export_capture_probe -j 2
python3 -c 'import json,sys; [print(json.dumps(f,separators=(",",":"),allow_nan=False)) for f in json.load(open(sys.argv[1]))]' "$PAYLOAD/prefix_run/inputs/frames.json" > "$OUTPUT.frames.jsonl"
LD_LIBRARY_PATH="$PAYLOAD/source_repo/vendor/acados/lib" "$BUILD/export_capture_probe" --current-state-taylor < "$OUTPUT.frames.jsonl" > "$OUTPUT.raw.jsonl"
```

输出包含setup、完整数值证明、194帧及summary。只屏蔽replay_cold_stream.py明确的计算时间白名单比较；H_s、origin、current_time、物理秒数、支持值、RHS版本和失败类型必须保留。原frame193应仍为同一共同二次参考和 `[0,.11]` 理想段。完整物理时间和实际采用延迟不可屏蔽。

独立数学使用reader/contact_persistent_forest_offline/verify_stream.py，原始argv/env/退出码都在prefix_run。它按RUN的两个上级推导项目根，需要原有 `build/contact_native_forest_equilibrated_20261019` 父证明；归档parent_reuse中保留该前缀消费的父report和static_100 case。按原路径布局还原后，使用新的RUN副本，保留inputs/协议/raw并删除新副本中将被排他创建的结果文件再执行，不能删除或覆盖原RUN。协议同时绑定原196源码和prefix reader路径，必须还原对应相对路径并核SHA；不能改协议跳过检查。

GT只在这份前缀数学通过后运行，使用冻结development canonical_profiles.csv和evaluate_development.py。完整原3005 raw不是本归档成员，其路径/SHA和已有实际恢复收据在manifest的external_full_source_raw中；原流字面比较还需要该明确依赖。原5mm/Tc/预算、GT边界与SITL/在线/实机禁令保持。
