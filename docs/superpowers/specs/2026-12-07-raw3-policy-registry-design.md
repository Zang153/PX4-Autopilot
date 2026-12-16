# Raw3 H32 统一策略库与全流程同步设计（2026-12-07）

> 2026-12-09 后续修订：SD 部署包也已统一使用工作台唯一短名。S25/S26 不再使用 S18/S19 作为部署文件名；涉及旧部署命名的内容由 `2026-12-09-sd-workbench-short-names.md` 取代。


## 目标与范围

在 PX4-Autopilot 的 `sunray-uav-delta-test` 分支建立统一的 raw3_h32 策略库，把 PC、PC2、server 上完成 pre+post 训练的 checkpoint 集中管理，再同步到 PC2 `uav_ws` 的 Gazebo host，并从已验证策略中生成 SD tar。

本阶段只接受 `obs_dim=25`、`act_dim=4`、`hidden_dim=32`、`uav_delta_current_state_raw3_v1` 和 `raptor_crazyflie_flu_v1`。其他观测量、hidden 宽度、网络结构和旧旋翼约定不进入本阶段，不做兼容映射。

目标不是另建一套训练或查看系统，而是复用现有三机工作台、raw3 checkpoint 导出器、Gazebo 单 host 和 SD 回读流程，补齐自动同步和一致身份。

## 当前基线

- 工作台有 33 个 completed run、66 份 best/final，其中 52 份符合 raw3_h32。
- SD `bank_v1` 已有 42 个固定 tar 槽位。
- 另外 8 份已评测 raw3_h32 checkpoint 尚未转 tar。
- 实际 state 中有 45 份带 Final90 记录的 raw3_h32 checkpoint，7 份 pending：`server-318c5020` 两份、`S11` 两份、`S12` 两份和 `P04_final`。此前“50 份已评测、仅最新两份 pending”的估计与当前工作台不符，应以带 SHA 的评测记录为准。
- 非 32 hidden 的 14 份 checkpoint 不在本轮范围。
- PC2 PX4 已 fast-forward 到 `44aa41d6c1`，与 Mac 和远端一致。
- `uav_ws` 已有单 host 多实例、按需推理和 50 条当前策略，但来源仍依赖手工同步。

首轮完成后的目标数量：registry 52、validated 45、final90_pending 7、Gazebo 可切换实例 45、tar 50、pending 不占新槽。旧库中五份缺当前 Final90 记录的 tar 原样保留并明确标记，不把它们计为 validated。

## 唯一身份与目录

PX4 仓库新增 `policy_bank/`：

```text
policy_bank/
  manifest.json
  checkpoints/<run_id>/best.pt
  checkpoints/<run_id>/final.pt
  bank_v1/<package_id>.tar
  sd_manifest.json
```

`run_id` 使用工作台原始 ID，`policy_id=run_id + "_" + role`，其中 role 仅为 best 或 final。训练 ID 与 SD slot 分离；已有 SD slot 不重新编号。Gazebo 可保留历史别名，但 registry 必须保存原始 run_id、role 和 checkpoint SHA256，不能只靠 c100、s0、s18 等别名识别。

清单 schema 固定为 `uav_raw3_h32_policy_registry_v1`。每项至少包含：

- policy_id、run_id、role、display_name 和可选 aliases
- backend=`raw3_h32`、obs/act/hidden 维度和 rotor convention
- 源主机、源 checkpoint 路径、registry 内相对路径
- checkpoint SHA256、observation spec 和验证信息
- final90 状态与评测来源
- Gazebo 状态
- tar slot、package ID 和状态；tar SHA256、PX4 CRC32、SD 路径与回放证据保存在 `sd_manifest.json`

相同 SHA256 只能对应一个 registry entry；不同 run 的相同文件可保留来源信息，但不得重复创建槽位或复制权重。

## 同步职责

新增 `Tools/policy_bank/` 下的轻量同步工具，通过 `--state` 读取工作台 `/api/state` 的已保存 JSON，便于测试和离线复核。Mac 用 `urlretrieve` 保存快照并 SCP 到 PC2，不让同步工具猜测工作台所在主机。

同步任务负责：

1. 读取 completed run 和 best/final checkpoint 元数据。
2. 仅选择 raw3_h32，其他 hidden 明确记录为 out_of_scope 而不导入。
3. 按 source_host 通过既有 SSH 别名复制源 `.pt` 到 registry 临时文件。
4. 重新计算 SHA256，核对 observation spec、rotor、维度和 checkpoint config 契约。
5. 原子替换 registry 文件与 manifest，防止半文件和重复 ID。
6. 将 final90 状态与评测来源写入清单。
7. 让 Gazebo catalog 与 registry 同步，但不自动启动仿真或提交 Git。

工具在 PC2 运行；源路径按工作台中的 PC、PC2、server 别名解析。已有 Gazebo 副本只有在 SHA256 完全一致时才作为本地 mirror 复用，否则通过 SCP 读取训练主机原始产物。本轮实现一次性同步，不包含 `--watch`、自动 commit/push 或自动上传。

工作台继续现有三机采集、Final90、训练详情和飞行日志展示，不重写探针。

## 状态与发布门槛

每项 checkpoint 使用以下状态：

```text
completed
→ final90_pending 或 validated
→ registered
→ gazebo_ready
→ tar_ready
→ flight_eligible
```

`final90_pending` 的 checkpoint 可保留在 registry 中，但不能进入 Gazebo、分配新 tar 槽位或获得飞行资格。出现有效 Final90 后，状态提升为 validated，再执行后续同步。旧 42 包是已存在的历史产物，原字节与其 slot 保留；其中五份若当前缺 Final90，registry 同时保留 `final90_status=pending` 和 `tar_status=banked`，不把旧 tar 转换成新的评测证据。

Gazebo 测试和实际飞行结果按 checkpoint SHA256 关联。`flight_eligible` 必须来自用户确认的 Gazebo 合格策略，不能由训练完成或 Final90 自动推导。

## Gazebo 同步

`uav_ws/config/raw3_policies.json` 由 PX4 registry 生成或更新，而不是长期手工维护。受管 checkpoint 及旧兼容路径均使用相对符号链接指向 PX4 总库，不再保存第二份实际权重。生成过程保留现有 raw3 host 接口、独立 recurrent 状态、requested/active 门控和 controller 别名。

同步后只有 validated 项进入默认 Gazebo profile。Gazebo host 启动时全部 dormant，被 controller 请求后才推理；旧 raw3 per-lane 节点仍按当前 host 设计被抑制。

后续新增策略只需再次运行同步，不需要修改 launch、shell、控制台白名单或 PX4 bridge。常规短 run ID 不需要修改 Python；只有长 run ID 需要导出固件 tar 时，才需在 registry 的别名表中显式分配短别名，以满足固件文件名长度限制。

## tar 导出与 SD

复用现有 `pack.py` 及 `uav_foundation_mjlab.raptor.export` 的 raw3 转换与校验逻辑，不实现另一套二进制格式。

每个新 tar 必须完成：

- 原生 checkpoint 的 SHA256 与 config/observation/rotor 校验
- 500×2 样例输入和输出回放
- 权重逐字节一致性
- 原生 PyTorch 与 tar 的数值误差 `<1e-5`
- 记录 checkpoint SHA256、tar SHA256、PX4 CRC32 和验证结果

当前 42 个 SD slot 保持不变。另外 8 个已评测未转换策略按稳定顺序使用 slot 43–50：S18 best/final、S19 best/final、C01 best/final、P06 best/final。`server-318c5020` 的 2 份 pending checkpoint 不占槽，其他五份旧库 pending 只保留原 slot，待 Final90 记录补齐后再提升状态。

SD 上传只从用户确认的 Gazebo 合格策略中选择；上传后必须回读 tar SHA256 与 PX4 CRC32，并与 registry 一致。

## 分支与提交

- PC2 PX4 先以 fast-forward 对齐 `origin/sunray-uav-delta-test` 的 `44aa41d6c1`。
- 所有 PX4 registry、同步和 tar 改动只提交到 `sunray-uav-delta-test`。
- `uav_ws` 的 Gazebo 同步改动只提交到 `pc2-dev`。
- 不向其他分支迁移，不创建 PR，不合并 main。
- Mac 在 PX4 推送后拉取，用于后续固件编译、烧录和 SD 上传。

## 错误处理

- 清单结构错误、重复 ID、路径逃逸、哈希不符、非 raw3_h32 或缺少契约必须明确失败，不得静默替换权重。
- 任一 checkpoint 的复制、SHA 或契约失败都会中止本次 manifest 发布，不静默跳过，也不把失败项写成 ready；已通过校验的旧 manifest 和原始训练产物不被覆盖。
- pending、error、unknown policy 不得进入飞行控制或 tar 上传。
- 同步不修改训练主机原始产物，不删除历史 checkpoint。
- 不自动启动 Gazebo、起飞、提交 Git 或停止其他训练/渲染进程。

## 验证与验收

### 数据与同步

- schema、重复 ID、非法路径、非 32 hidden、错误哈希和原子写入测试。
- 使用保存的 state fixture 验证 52 项 registry、45 项 validated、7 项 pending 和 8 个新 tar 槽位。
- 对当前真实 state 运行一次同步，逐项复核源文件与 registry 文件 SHA256。
- 重复运行不产生重复项、额外槽位或内容差异。

### Gazebo 与 tar

- 45 个实例启动时全部 dormant，默认只加载 validated；控制台可选择每个 validated ID 和其稳定别名。
- raw3 host、reset、统一 output 和按需推理回归通过。
- 新 tar 的 500×2 样例、权重字节和 `<1e-5` 数值验证通过；旧 42 个 tar 不被改写。
- 完整构建、受影响测试、Ruff 和 diff 检查通过。

### 完成标准

- registry 的 52 项与当前 completed raw3_h32 完全对应。
- validated 的 45 项与 Gazebo 默认 catalog 一一对应。
- 50 个 tar 与 registry 和 SD slot 一一对应；7 项 pending 不占新 slot，旧库五份仅保留既有历史 slot。
- 完成一次幂等同步后，PC2、Mac 和 GitHub 上的 registry 提交一致。
- 不声称已经完成实际飞行验证；后续由用户按 Gazebo 结果选择飞行候选。

## 不包含

- 非 raw3_h32 的观测量、hidden 宽度和旧旋翼约定兼容。
- 自动训练、自动 Final90、自动 Gazebo 起飞或自动实机飞行。
- 未经用户确认的自动 Git 提交、自动 SD 上传或自动飞行资格判定。
