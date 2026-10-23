# 原193方向支持：构建、合同与证据重放

本页仅用于离线复现。原native、double基和HiGHS发现器均已停止；其FAIL不因端点原证书转移而改变。不重跑这些候选、原39600次LP或已运行的独立读者。完整组合数学门通过前，不生产连续窗口；本页的构建验收不运行GT、SITL或控制命令。

## 现有环境与新目录构建

在仓库根目录执行。使用本机已有C++17、GCC11.4、CMake3.22、Eigen3.4、GTest1.11、nlohmann_json3.10.5、OpenSSL3、Python3.10.12、NumPy1.21.5、SciPy1.8.0、mpmath1.3.0。HPIPM/BLASFEO沿用现有pinned acados前缀，不安装或升级依赖。这是新构建目录验收，不是全新机器、无外部依赖验收。

```bash
TASK_REPO="$PWD"
TASK_VERIFY="$TASK_REPO/build/contact_direction_replay_20261023"
test ! -e "$TASK_VERIFY"
mkdir -p "$TASK_VERIFY"
cmake -S src/aruco_precision_landing_cpp/test/contact_direction_support_offline \
  -B "$TASK_VERIFY/native" -DCMAKE_BUILD_TYPE=Release \
  -DHPIPM_PREFIX="$TASK_REPO/build/terminal_nmpc_readiness_20260918/deps/acados"
cmake --build "$TASK_VERIFY/native" --target rebuild_rows basis_solve \
  native_support_test cached_basis_test reoptimized_support_test incremental_test -j2
export LD_LIBRARY_PATH="$TASK_REPO/build/terminal_nmpc_readiness_20260918/deps/acados/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
ctest --test-dir "$TASK_VERIFY/native" --output-on-failure
python3 src/aruco_precision_landing_cpp/test/contact_direction_support_offline/test_rebuild_rows.py \
  "$TASK_VERIFY/native/rebuild_rows" build/contact_current_state_capture_prefix_20261019
python3 -m unittest discover \
  -s src/aruco_precision_landing_cpp/test/contact_direction_support_offline -p test_oracle_highs.py -v
```

`test_rebuild_rows.py`只执行合成LP和原前缀上的短异常回放，不重跑完整193重建或完整数学。C++测试覆盖原native、缓存、reoptimized、fixed-leaf及新证书接纳。全部使用新ELF；不要覆盖原`build/contact_direction_matched_support_20261023/native/rebuild_rows`或基算法原ELF。

2026-10-23已在上述新目录完成配置/编译和5个CTest程序：35个GTest用例及10个接纳断言通过；8个重建异常和7个oracle合成/合同测试通过。命令、退出、测试日志和原ELF未变SHA保存在`build/contact_direction_replay_20261023/validation_report.json`及同目录文件。未执行完整数学、全LP、GT或窗口；本页后面的输入复制准备也已在独立新目录通过逐SHA检查。

## 原输入与合同身份

原RUN为`build/contact_direction_matched_support_20261023`。`protocol_before_execution.json.input_sha256`列出原帧、raw、固定power、leaf_contexts和snapshot逐SHA，准备其它空RUN时必须逐项检查，不能重新生成power替代冻结输入。关键值为：

| 输入 | SHA256 |
|---|---|
| `build/contact_direction_matched_support_probe_20261019/inputs/frames194.json` | `1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade` |
| 原前缀`native_raw.jsonl.xz` | `7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971` |
| `models.jsonl.xz` | `ee4cd459c6f692b8b72c403dd23d30aabe3b877bf3c57886d3bb4ef123b61da8` |
| `highs_complete_raw.jsonl.xz` | `e61693f8312ca8a3ebcd37fb830f2f1ec0db4177e80481746d06da4583e48357` |
| 原实际执行`oracle_highs_original_executed.py` | `5d4c600eb32374a033755784e213b6952591ef65620ba7acf4138c068d74d51e` |

原实际执行oracle源码已保存在RUN，不覆盖。当前oracle只修复历史合同的读取位置：`highs_protocol_before_implementation.json.contract_sha256`仍使用原文档路径作键，但文件读取自`RUN/highs_contracts/<basename>`。理论快照SHA为`059170f187a77078cc55b2e1719a84b7a1fd40167d3a515352868f02d6784299`，构建快照为`6c2e1fe919f97ae0d86324ff27c5eaab5cfa73a7d7b8246a372506f41360801f`。当前文档追加转移合同不会破坏旧协议；快照缺失或被改仍须拒绝。

原初始协议的两份更早合同分别保存为RUN的`theory_before_implementation.md`和`build_before_implementation.md`，由`run_direction.prepare`核对。转移合同的两份快照位于`transfer_contracts/`，SHA仍由`transfer_protocol_before_implementation.json.contract_sha256`规定；转移器的当前合同检查保持原实现，不改变已运行版本。

需要准备独立空RUN时，复制原协议、合同快照和已生成输入；不要复制任何同名生产输出后再覆盖。以下仅准备输入，不求解、不运行数学或窗口：

```bash
python3 - <<'PY'
from pathlib import Path
import hashlib, json, shutil
source = Path('build/contact_direction_matched_support_20261023')
target = Path('build/contact_direction_replay_inputs_20261023')
target.mkdir(exist_ok=False)
names = ['protocol_before_execution.json', 'theory_before_implementation.md',
         'build_before_implementation.md', 'highs_protocol_before_implementation.json',
         'transfer_protocol_before_implementation.json', 'models.jsonl.xz', 'matrices.json.xz',
         'highs_complete_raw.jsonl.xz', 'oracle_highs_original_executed.py']
for name in names:
    shutil.copyfile(source/name, target/name)
    assert hashlib.sha256((source/name).read_bytes()).digest() == hashlib.sha256((target/name).read_bytes()).digest()
for name in ['highs_contracts', 'transfer_contracts']:
    shutil.copytree(source/name, target/name)
for protocol, directory in [('highs_protocol_before_implementation.json', 'highs_contracts'),
                            ('transfer_protocol_before_implementation.json', 'transfer_contracts')]:
    for name, digest in json.loads((target/protocol).read_text())['contract_sha256'].items():
        assert hashlib.sha256((target/directory/Path(name).name).read_bytes()).hexdigest() == digest
print('INPUT_COPY_AND_CONTRACT_SHA_PASS_NO_SOLVE')
PY
```

已有原LP执行、转移和独立数学输出应直接读取其原receipt/report；复核执行器、源码与输入SHA后再解释结果。新生成器均采用创建式输出，失败输出、停止记录和旧raw不删除。

## 各入口与门

`rebuild_rows --rebuild FRAMES_JSON`从stdin读取原JSONL，只在275模型和全部版本一致后输出。`rebuild_rows --solve`与`basis_solve --solve`仅用于已冻结的算子测试；原开发候选已停止，不继续搜索。

`oracle_highs.py --run RUN --screen`是发现器历史入口，不把它作为当前继续任务。完整原发现器17条负dual保持FAIL。`transfer_current_witness.py --run RUN`仅复算原17端点证书、不调用LP，其输出为新的`certified_complete_raw.jsonl.xz`。独立读取该新raw后，只有`certified_complete_independent_report.json`完整39600项通过，才允许`finish_windows.py --run RUN`生产原200cell/三种几何。已有进行中的读者不得重启。

窗口生产另核原kernel二进制、独立证明及原geometry二进制SHA，保存原Taylor/raw joint/认证交集和各阶段成本；随后仍需独立连续证明、延迟窗口、实际可达性与完整源/控制链验收。局部证书通过不授予源注册或完整离线着陆资格。
