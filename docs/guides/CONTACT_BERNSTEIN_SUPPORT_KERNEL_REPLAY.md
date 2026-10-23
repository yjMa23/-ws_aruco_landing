# Bernstein联合支持核复现

先读CONTACT_BERNSTEIN_JOINT_SUPPORT、BUILD和KERNEL_VALIDATION/EVIDENCE_INDEX。RUN为build/contact_bernstein_support_kernel_20261019；frozen_source/repo含16冻结代码/合同依赖与原private vendor，inputs.jsonl是133条固定数学输入，不含development/cal/test/GT。使用新目录，不覆盖任何原输入或失败。

依赖沿用Ubuntu现有GCC11/C++17、CMake3.16+、GTest1.11、nlohmann_json3.10.5、Python3.10标准库和既有pinned HPIPM/BLASFEO。新增模块不调用后端solve，未安装新依赖。全部实际配置/编译器/版本与环境见configure*.log和*.command.json；不能用ACADOS_ROOT替代原HPIPM_PREFIX。编译临时目录用有余量的磁盘。

```sh
mkdir -p /tmp/contact_bernstein_replay_tmp
export TMPDIR=/tmp/contact_bernstein_replay_tmp
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
frozen="$PWD/build/contact_bernstein_support_kernel_20261019/frozen_source/repo"
cmake -S "$frozen/src/aruco_precision_landing_cpp/test/contact_bernstein_support_offline" \
  -B /tmp/contact_bernstein_replay -DCMAKE_BUILD_TYPE=Release \
  -DHPIPM_PREFIX="$frozen/vendor/acados"
cmake --build /tmp/contact_bernstein_replay -j2
export LD_LIBRARY_PATH="$frozen/vendor/acados/lib"
ctest --test-dir /tmp/contact_bernstein_replay --output-on-failure
python3 -m unittest discover \
  -s "$frozen/src/aruco_precision_landing_cpp/test/contact_bernstein_support_offline" -p 'test_*.py' -v
/tmp/contact_bernstein_replay/export_bernstein_support \
  < build/contact_bernstein_support_kernel_20261019/inputs.jsonl \
  > /tmp/contact_bernstein_replayed.jsonl
python3 "$frozen/src/aruco_precision_landing_cpp/test/contact_bernstein_support_offline/independent_kernel.py" \
  build/contact_bernstein_support_kernel_20261019/inputs.jsonl \
  /tmp/contact_bernstein_replayed.jsonl /tmp/contact_bernstein_replayed_report.json
```

正常命令exit0；两次构建均15 GTest、3读者和133记录完整独立数学通过。bad_math_input/raw及valid_hash_protocol是预期拒绝例，单独给独立读者必须exit1且不生成成功报告，不能回写原native_raw。

原始输入/输出、两套源码身份/ELF、命令/退出码、所有失败和数据恢复清单在RUN及索引。归档仅包含本核实际输入/实现/证明；真实193构造/窗口/完整source和controller不在其中。kernel_only_s排除输入parse、写出和其它模块，不可用于50ms源或完整上游验收。实际开发诊断应从原已合格193完整流重建所有行及RHS版本，不只读取最后一张稀疏pool；无收益则按理论停止该原型，不搜索阶数或段界。
