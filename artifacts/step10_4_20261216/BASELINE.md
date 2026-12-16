# B 阶段本地提交边界

运行 20261216T121338Z-9c255d9219b1 使用 master 的 bb7b056400d93e25f15e766ab8e7d815fbd17bea 及当时的工作区。后续提交只固化 Step 10.3–10.4 增量和轻量证据。规划周期统计仅为这一次 T2 的观测。

## 未跟踪的两个文件

Git 对新增路径会记录整份文件。为排除此前未纳管的代码，本次只保存[精修节点与时钟测试的增量](untracked-delta.patch)。从 Step 10.3 的 changes.patch 提取这两个路径，仅将空白上下文行改为空行。已在临时目录中对修改前副本应用，逐字节匹配实际运行文件。当前工作区已经包含增量，不要重复应用。

| 本机修改前副本（相对 artifacts/step10_3_20261216） | SHA-256 |
|---|---|
| refiner.before | af5f7892864aaf11ad1b063953430c3b5e8f9875122a291191d68fb3610e376c |
| clock.before | eb3c69f16fc27a3cb03905c9e3279b700d4765628ed21be198b369f88b4cfbd7 |

如需验证，在持有上述副本的 Ubuntu 项目根目录执行以下命令，仅向临时目录写入。

```bash
set -e
project=$PWD
temp=$(mktemp -d)
mkdir -p "$temp/src/dynamic_obstacle_sim/scripts" "$temp/src/dynamic_obstacle_sim/tests"
cp artifacts/step10_3_20261216/refiner.before "$temp/src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py"
cp artifacts/step10_3_20261216/clock.before "$temp/src/dynamic_obstacle_sim/tests/test_stage_G_clock.py"
(
  cd "$temp"
  git apply "$project/artifacts/step10_4_20261216/untracked-delta.patch"
  head -2 "$project/artifacts/step10_3_20261216/files.sha256" | sha256sum -c -
)
```

## 外部依赖及证据

本机保留原 18 项差异 base.patch（SHA-256 为 62e9b1677e09e4c90c250b2c55c95a7d744ff82b4abd1c40ca00ecacee0a2683）和 Step 10.3 原始 changes.patch（c9682ece82565621fac21861df8f573b55eccbcf16f0796921781f4214d3b1d1）。[Step 10.3 文件哈希](../step10_3_20261216/files.sha256)记录当时四份文档的版本，Step 10.4 另有追加。两阶段目录的 SHA256SUMS 对应各自收尾时的本地证据。

完整运行仍依赖既有规划器、地图、轨迹服务器及构建差异，未跟踪的 tools/sitl.py、tools/research_guard.py、动态避障包、启动文件及调度头文件等，以及 Ubuntu ROS、planenv、PX4 SITL、Gazebo 与编译产物。仅检出提交无法独立复现。见[源码清单](../sitl/20261216T121338Z-9c255d9219b1/data_fingerprint/source_sha256.txt)、[可执行文件清单](../sitl/20261216T121338Z-9c255d9219b1/data_fingerprint/executable_sha256.txt)、[配置指纹](../sitl/20261216T121338Z-9c255d9219b1/config_sha256.json)。[运行索引](run_files.sha256)含原始报告、Git 差异、bag 和 ULog 的实际路径及哈希。原件留在 Ubuntu，Git 中的索引不提供原件备份。

仅登记下一目标 C。后续优先检查 T3/T4 场景定义、真实动态冲突条件、预测管、执行许可、连续安全验证及备用制动能力。本阶段未启动 C。
