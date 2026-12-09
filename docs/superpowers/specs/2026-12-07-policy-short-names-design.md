# Policy 短名称与持久身份设计（2026-12-07）

> 2026-12-09 后续修订：SD 部署包也已统一使用工作台唯一短名。S25/S26 不再使用 S18/S19 作为部署文件名；涉及旧部署命名的内容由 `2026-12-09-sd-workbench-short-names.md` 取代。


## 背景与已核实问题

工作台当前有 66 份完成训练的 best/final checkpoint。短编号 S02–S24 已连续占用，其中 S18/S19/S20/S21/S22/S23/S24 分别为 hidden 16/64/64/64/20/24/28。当前 raw3_h32 执行范围内新增的三个 `server-<hash>` run 没有短名，之前把其中两个命名为 S18/S19 会与已有训练产生真实歧义。

直接读取 server 原始 checkpoint 已确认：原 S18 best SHA256 为 `86e75871752b1637e9b4c040281ef7e239d4450670908701b68c0c537a3d1515`、hidden 16；新 `server-dc8042d1` best SHA256 为 `18b0674eba3587550a26364a4048e6032fce328b7ef52c3200fc7dd0c0691a57`、hidden 32，二者不是同一权重。原 S19 为 hidden 64，也不能复用其名称。

工作台在 `app.py` 中为新发现训练生成 `host-<hash>` ID，没有分配短名。PX4 registry 独立维护 alias 会造成工作台与 Gazebo 命名不一致，因此需要一套共享、持久、可扩展的短名规则。

## 目标

- 每个短名只对应一个训练 run，不能跨 hidden、跨 checkpoint 复用。
- Gazebo 切换和工作台显示使用相同短名，避免输入完整 run ID。
- 保留完整 run ID、源路径和 checkpoint SHA256 作为追溯身份。
- 新短名可持续分配，重复同步不改变既有分配。
- PX4 保存完整候选库不等于全部上传 SD；本改动不修改 SD tar、slot 或上传状态。

## 非目标

- 不为 hidden 16/20/24/28/64 增加 Gazebo 或固件运行支持。
- 不改变 Final90、Gazebo、tar 或 flight eligibility 门槛。
- 不重写训练工作台的采集、评测或日志关联逻辑。
- 不启动 Gazebo、上传 SD、编译烧录固件或执行实飞。

## 身份模型

保留两类标识，职责不同：

1. `run_id + best/final`：后台永久训练身份，用于源路径、SHA256、Final90 和部署清单关联。
2. `S<number>`：面向用户的短名。Gazebo 使用 `s25_best` 等小写形式，工作台显示 `S25` 等大写形式；best/final 是角色后缀，不额外分配编号。

首次分配如下：

| 短名 | run ID | hidden | 当前门槛 |
|---|---|---|---|
| S25 | `server-dc8042d1` | 32 | validated，可进入 Gazebo |
| S26 | `server-3d10b050` | 32 | validated，可进入 Gazebo |
| S27 | `server-318c5020` | 32 | Final90 pending，经用户批准以 manual_test 加入 Gazebo |

S27 的分配不表示完成 Final90。分配记录中的 `gazebo_review=true` 明确允许 best/final 以 `manual_test` 状态进入 Gazebo，同时保留 Final90 pending、禁止新 tar slot 和 flight eligibility。下一条未分配的新发现 run 从 S28 开始。

## 持久化分配表

在 PX4 仓库新增 `policy_bank/short_names.json`，作为工作台和 Gazebo 的共享短名来源。每项记录：

- `run_id`：当前工作台用于发现的完整 ID，例如 `server-dc8042d1`。
- `short_id`：大写 `S25` 形式，编号至少两位，S100 后自然使用三位。
- `checkpoints.best/final`：分配时对应的 SHA256，防止误把短名绑定到其他权重。

初始三项按上表写入。后续同步对符合 `server-<hash>` 形式且尚无短名的 completed run 分配新编号。编号取工作台已有 `S<number>` 与分配表中编号的最大值加一，不填历史空洞，不复用旧名称。

分配表在 registry 发布前原子更新。若 registry 随后失败，已分配名称仍保留，下次继续使用，避免同一训练被反复改名。已有映射的 run ID、short ID 或 checkpoint SHA 不一致时必须失败，不得静默重绑。

## 冲突检查

同步时同时检查：

- 全部 completed 工作台 run 的正式 ID，包括当前不参与 Gazebo 的 hidden。
- 分配表中的 short ID 与 run ID 是否一一对应。
- registry canonical ID、已有 legacy aliases 和短名 aliases 是否全局唯一。
- 映射中的 best/final SHA 是否与当前工作台一致。

如果工作台以后正式出现 S25，而 S25 已分配给 `server-dc8042d1`，同步必须报告冲突，不能把其中一方静默改名。后续人工分配新训练编号时应使用分配表所示的下一个空闲编号。

## Gazebo 迁移

- `server-dc8042d1_best/final` 的 Gazebo alias 改为 `s25_best/final`。
- `server-3d10b050_best/final` 的 Gazebo alias 改为 `s26_best/final`。
- `server-318c5020_best/final` 使用分配记录中的 `gazebo_review=true` 生成 `s27_best/final` manual_test 条目；显示名称保留 Final90 pending，其他未获手动批准的 pending 仍不得生成到 Gazebo catalog。
- 删除会误导为其他 hidden 权重的 `models/student_policies/s18_*`、`s19_*` 兼容链接，新增指向同一 canonical checkpoint 的 `s25_*`、`s26_*` 相对符号链接。
- `controller s18_best`、`controller s19_best` 不再选择新 hidden 32 权重。用户改用 `controller s25_best`、`controller s26_best`。
- canonical `server-dc8042d1_best` 等 ID 仍可用于脚本和审计，但不要求日常手动输入。

切换命令、直接 select-controller service、reset 和视频录制继续使用现有 canonicalize 机制，短名只映射到一个 canonical policy 实例。

## 工作台显示

工作台继续保留 `run.id` 作为查询、日志关联和训练身份，不直接改写为短名。增加只读 `short_id` 展示字段：

- 从 Mac 已拉取的 `~/PX4-Autopilot/policy_bank/short_names.json` 读取映射。
- 在训练记录中同时显示短名和原始 `server-<hash>`。
- 文件不存在时保持原有显示；结构或绑定错误不能被解释为另一份权重。
- 工作台不自行重新编号，编号由 PX4 同步流程分配，避免两个来源互相抢号。

## SD 与飞行边界

本改动仅处理工作台与 Gazebo 的短名。现有 `bank_v1` tar 文件名、slot、CRC、SD manifest 和实际上传状态保持不变。历史 tar package ID 不作为新的 Gazebo short ID 来源。

完整候选库保存在 PX4 不表示全部上传 SD。只有用户根据 Gazebo 结果明确选择的策略才进入后续上传步骤；所有 `flight_eligible` 仍保持 false。

## 验证

- 用完整 S02–S24 fixture 证明下一编号为 S25，已有 S25–S27 后下一编号为 S28。
- 验证分配持久化、SHA 绑定、重复/冲突拒绝和 pending 不进入 Gazebo。
- 验证 S18/S19 不再选择新权重，S25/S26 canonicalize、reset 和视频路径正确；S27 的 manual_test 条目可切换但仍保持 Final90 pending 和 tar blocked。
- 验证工作台显示短名且原 run ID/日志关联不变。
- 验证 registry 52、validated 45、pending 7、Gazebo 47（45 validated+2 manual_test）、tar 50；旧 42 个 tar 字节不变，SD 文件与 slot 不变。
- 完成相关单测、Ruff、ROS 构建和回归测试，不启动 Gazebo 或留下相关后台进程。
