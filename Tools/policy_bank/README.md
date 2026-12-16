# raw3_h32 统一策略库

本目录把三机完成 pre+post 的 raw3_h32 checkpoint 汇集到 PX4 仓库，再生成 PC2 Gazebo catalog 和 SD tar。训练工作台仍负责采集、编号和 Final90 展示，本工具不重写工作台，也不启动训练、Gazebo、飞行或 SD 上传。

## 范围与当前状态

只接受 25 维 UAV22+raw3 观测、4 路动作、GRU hidden 32、`uav_delta_current_state_raw3_v1` 和 `raptor_crazyflie_flu_v1`。旧旋翼约定、其他观测量和其他 hidden 宽度不做兼容映射。

当前工作台快照对应：

- registry 70 份 checkpoint，全部已有 Final90 记录；另有 14 份非 hidden 32 或其他不兼容契约，不导入。
- Gazebo catalog 包含全部 70 份 validated checkpoint，S31–S36 均已完成 Final90 并转为 ready。
- `bank_v1` 共 70 个 tar；槽位 43–46 已重新导出为 `S25_*`、`S26_*`，S25–S31 的追加包使用槽位 51–60，S32–S36 的追加包使用槽位 61–70。
- 所有 policy 保持 `flight_eligible=false`，Final90 或 tar 状态变化不会自动授予飞行资格。

## 文件与身份

```text
policy_bank/
  manifest.json                 # 训练身份、契约、Final90、Gazebo 和 tar 状态
  short_names.json              # 工作台与 Gazebo 共用的短名分配表
  checkpoints/<run_id>/best.pt
  checkpoints/<run_id>/final.pt
  bank_v1/<package_id>.tar
  sd_manifest.json              # 全部 tar 的 SHA256、PX4 CRC32、槽位和回放证据
```

永久身份为小写 `run_id + "_" + role`，role 只能是 `best` 或 `final`。SD slot 只是部署编号，不能代替训练身份。相同 checkpoint SHA256 不得重复入库或占多个槽位。

`uav_ws/config/raw3_policies.json` 由本工具生成。`uav_ws/models/student_policies/` 中受管的 checkpoint 是指向 `~/PX4-Autopilot/policy_bank/checkpoints/` 的**相对符号链接**；旧路径也保留为链接。两个仓库按 `~/PX4-Autopilot` 和 `~/uav_ws` 的同级布局使用，不要在另一台机器只复制其中一套链接而没有 PX4 总库。

## 日常同步

### 1. 在 Mac 保存工作台快照并传到 PC2

```bash
python3 - <<'PY'
from urllib.request import urlretrieve
urlretrieve('http://127.0.0.1:8765/api/state', '/tmp/uav_delta_state.json')
PY
scp /tmp/uav_delta_state.json PC2:/tmp/uav_delta_state.json
```

工作台必须先识别完整 pre+post 和对应 SHA256 的 Final90。`evaluations` 为空的项仍进入 registry，但不会进入 Gazebo 或分配新 tar 槽位。

### 2. 在 PC2 生成 registry 和 Gazebo catalog

```bash
source /opt/ros/jazzy/setup.bash
source ~/uav_ws/install/setup.bash
cd ~/uav_ws
export PYTHONPATH="$HOME/PX4-Autopilot/Tools${PYTHONPATH:+:$PYTHONPATH}"
.venv/bin/python -m policy_bank.sync --state /tmp/uav_delta_state.json
```

同步优先复用现有 catalog 中 SHA256 完全一致的本地副本；没有匹配副本时，按工作台的 `PC`、`PC2`、`server` 别名通过 SCP 获取原始 checkpoint。相关 SSH 别名必须已配置非交互登录和可信 host key；不要通过关闭 host-key 校验绕过。所有复制都经过临时文件、SHA256、raw3 契约和 golden inference 校验。

重复运行不会复制条目、重排已有 SD 槽位或改变文件内容。`--px4-root`、`--workspace` 和 `--local-host` 可用于其他明确布局；默认分别是脚本所在 PX4 根目录、`~/uav_ws` 和 `PC2`。

### 3. 构建并校验 Gazebo 输入

```bash
cd ~/uav_ws
.venv/bin/python -m colcon build --symlink-install
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run uav_policy_control uav-policy list
ros2 run uav_policy_control uav-policy validate
tools/open-delta-sim-tabs
```

直接执行 `tools/open-delta-sim-tabs` 就使用 `POLICY_PROFILE=all`，不需要显式设置。可选择一个或多个正式 ID/别名，例如：

```bash
POLICY_PROFILE=s25_best,p01_best tools/open-delta-sim-tabs
POLICY_PROFILE=server-dc8042d1_best,p01_best tools/open-delta-sim-tabs
```

以上两种写法只创建一个模型实例。pending 或 profile 外的 ID/别名会被拒绝。实验 tab 按 Enter 启动，控制台 tab 再按 Enter 进入键盘控制；Gazebo 飞行效果由用户验收。

## 短名分配

工作台、Gazebo 与 SD 部署包共用 `short_names.json` 中的持久分配。原 S02–S24 已全部占用，S25–S31 已分别绑定既有 C1000 训练，S32–S36 依次绑定 `server-99433f68`、`server-df1b2c40`、`server-fe9f30c6`、`server-c3520bbe` 和 `server-a4a746af`，下一个空闲编号为 S37。S31 最初通过分配记录中的 `gazebo_review=true` 以 `manual_test` 状态加入 Gazebo，现已在 Final90 完成后转为 ready；该状态提升不改变其飞行资格。后续新发现 run 按最大已用编号加一分配，支持 S100 以后，不因重复同步或 checkpoint 路径变化而重新编号。

每项分配绑定 run ID 和 best/final SHA256。分配表的读取、编号计算和写入在同一文件锁临界区内完成，避免并发同步重复编号。同步会检查全部 completed run，包括其他 hidden；如果短名已属于另一训练，导入会失败而不是静默改名。工作台显示短名时仍保留原始 `server-<hash>`，用于详情和日志关联。

稳定别名如下；切换命令和 reset 前先转成左侧正式 ID：

| 正式 ID | 兼容别名 |
|---|---|
| `p04_best` / `p04_final` | `c100_best` / `c100_final` |
| `s08_best` | `s0_best` |
| `server-dc8042d1_best` / `server-dc8042d1_final` | `s25_best` / `s25_final` |
| `server-3d10b050_best` / `server-3d10b050_final` | `s26_best` / `s26_final` |
| `server-318c5020_best` / `server-318c5020_final` | `s27_best` / `s27_final` |
| `server-a9a4c383_best` / `server-a9a4c383_final` | `s28_best` / `s28_final` |
| `server-0440b39f_best` / `server-0440b39f_final` | `s29_best` / `s29_final` |
| `server-01aa4f0b_best` / `server-01aa4f0b_final` | `s30_best` / `s30_final` |
| `server-60243620_best` / `server-60243620_final` | `s31_best` / `s31_final` |
| `server-99433f68_best` / `server-99433f68_final` | `s32_best` / `s32_final` |
| `server-df1b2c40_best` / `server-df1b2c40_final` | `s33_best` / `s33_final` |
| `server-fe9f30c6_best` / `server-fe9f30c6_final` | `s34_best` / `s34_final` |
| `server-c3520bbe_best` / `server-c3520bbe_final` | `s35_best` / `s35_final` |
| `server-a4a746af_best` / `server-a4a746af_final` | `s36_best` / `s36_final` |

工作台、Gazebo、SD tar 文件名与 QGC 槽位标签共用同一套唯一短名。带 `short_id` 的新增或重新导出包，其 tar 内部 checkpoint 名称也使用相同短名；旧 1–42 包保留历史内部名称和字节，但部署文件名与 SHA 映射不变。S25/S26 分别使用 `S25_best.tar`、`S25_final.tar`、`S26_best.tar`、`S26_final.tar`，槽位保持 43–46；真正的 S18/S19 是其他 hidden 宽度的训练，绝不允许用其名称存放 S25/S26 权重。导出器优先使用 `short_id`，并拒绝发布名称与 registry 不匹配的既有包。

## 导出 SD tar

首次把已有 42 包迁入 PX4 时，先将其放到一个已核对 SHA256 的目录，并传入 `--existing-bank`。日常追加不再需要该参数，工具会从 `sd_manifest.json` 保留既有槽位。

在 PC2 使用与旧转换器一致的环境，固定 CPU 和单线程，不与 ROS 的 Python 3.12 环境混用：

```bash
cd ~/uav_ws
export PYTHONPATH="$HOME/PX4-Autopilot/Tools:$HOME/UAV_Delta_Foundation_V1/src:$HOME/uav_ws/src/uav_policy_control:$HOME/uav_ws/src/uav_policy_catalog"
export CUDA_VISIBLE_DEVICES=""
~/miniconda3/envs/uav-delta-exp/bin/python -m policy_bank.export \
  --state /tmp/uav_delta_state.json --update-firmware

# 仅首次迁移已有 42 包时追加：
# --existing-bank /path/to/verified/bank_v1
```

每个包都验证 checkpoint SHA256、完整 raw3 契约、参数逐字节一致、500×2 输入输出样例、原生 PyTorch/tar 回放误差 `<1e-5`、tar SHA256 和 PX4 CRC32。`bank.hpp` 与 `module.yaml` 由同一个 manifest 生成。默认只新增 validated checkpoint；既有包会保留并重新校验，但名称必须符合工作台短名，否则导出失败且不得发布。本次新增或重新导出的包为：

| 槽位 | 文件 |
|---|---|
| 43–44 | `S25_best.tar`、`S25_final.tar` |
| 45–46 | `S26_best.tar`、`S26_final.tar` |
| 51–52 | `S28_best.tar`、`S28_final.tar` |
| 53–54 | `S29_best.tar`、`S29_final.tar` |
| 55–56 | `S30_best.tar`、`S30_final.tar` |
| 57–58 | `S27_best.tar`、`S27_final.tar` |
| 59–60 | `S31_best.tar`、`S31_final.tar` |
| 61–62 | `S35_best.tar`、`S35_final.tar` |
| 63–64 | `S36_best.tar`、`S36_final.tar` |
| 65–66 | `S34_best.tar`、`S34_final.tar` |
| 67–68 | `S33_best.tar`、`S33_final.tar` |
| 69–70 | `S32_best.tar`、`S32_final.tar` |

`bank_v1` 是 PC2 和 Mac 上的**候选 tar 归档**，不代表这些文件已经写入 SD。固件只在实际选择某个槽位时检查并加载对应文件，因此固件可以保留全部 70 个候选索引，而 SD 只复制用户选中的 tar。选择了一个未复制的槽位会明确报错；该槽位不得用于飞行。选择文件、写入 SD 和实际飞行均是后续的独立人工步骤。

当前 `sd_manifest.json` 的 `qgc_policy_ids` 将 QGC 下拉列表限制为 S02、S03、S25–S36 的 best/final 共 28 项，默认槽位为 11（S02_best）。该字段只控制地面站可见项：仓库仍收集全部 70 个 policy，底层槽位与 CRC 索引不变，SD 也可只保留本次部署需要的文件。重复导出会保留这份选择，不会恢复全部候选项。

导出后回到第 2 步的 ROS 环境再运行一次 `policy_bank.sync`，让 registry 记录新槽位。第二次导出应显示 `exported: []`，且所有文件哈希不变。

PX4 与 `uav_ws` 改动均提交 `pc2-dev`（`sunray-uav-delta-test` 保留为历史只读分支）。Mac 在推送后通过 `git pull --ff-only` 获得同一权重库。`flight_eligible` 只能由用户根据 Gazebo 结果确认；本工具不会自动标记、上传 SD 或执行实飞。
