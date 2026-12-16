# Sunray 150 UAV Delta 单策略与 RAPTOR 双策略测试

本分支支持单独运行 UAV Delta，也可以同时运行 RAPTOR 作同机对照。机载 `delta_arm_fake` 以 50 Hz 发布 `delta_arm_state`，消息满足 `valid=true`、`sequence` 递增、`q_actual=[pi/2,pi/2,pi/2]`，与真实驱动的 DOWN 角度一致。

固定向下 90 度只表示 UAV Delta 的机械臂观测为该角度，不会模拟训练模型中的机械臂质量和惯量。RAPTOR 不使用这三个关节角。本配置验证机载控制链路以及两种策略对实际机架的适应性，不等价于重新训练无机械臂策略。

## Mac 获取分支并烧录 7-Nano

目标为 CUAV 7-Nano（board ID 7000）。先确认第二架飞机的飞控型号，在 QGC 导出该机原参数，记录原固件版本并备好可恢复的原固件。若飞控型号不同，需要用该型号对应的 PX4 target 编译并确认包含策略模块和关节输入源。

新工作目录可按以下步骤取得源码及固定版本的子模块。已安装 PX4 构建依赖和 ARM 工具链时，在 Mac 终端执行：

```bash
git clone --branch sunray-uav-delta-test --recurse-submodules https://github.com/Zang153/PX4-Autopilot.git
cd PX4-Autopilot
make cuav_7-nano_sunray_uav_delta
```

已有 checkout 可在该分支更新后运行 `git submodule update --init --recursive`。为同一个实验批次记录 `git rev-parse HEAD` 及 .px4 文件的 SHA-256，两台同型号板可用同一份固件。拆桨、飞控仅接 USB 时，可在 QGC Firmware 选择自定义文件 `build/cuav_7-nano_sunray_uav_delta/cuav_7-nano_sunray_uav_delta.px4`，或在仓库中运行 `make cuav_7-nano_sunray_uav_delta upload`。

该构建不包含 Dynamixel 驱动，包含 RAPTOR、UAV Delta、Position、Control Allocator、DDS、MAVLink 及传感器链路。两个策略只有在自己对应的外部模式激活时才发布电机动作，但未激活策略的推理仍有计算开销。

## 第二架飞机首次迁移

1. **保留新机自己的机架和标定。** 核对 `SYS_AUTOSTART`、飞控安装方向 `SENS_BOARD_ROT`、传感器与遥控器校准、动捕或其他定位源。手动倾斜、转动和移动机体，在 QGC 检查姿态和定位反馈的轴向。4070 预设包含固定的旋翼几何与悬停推力，适合使用该几何的机架。
2. **对照四个逻辑电机与实物。** 策略直接写 `actuator_motors`。以策略动作为零基 `a[0..3]`，PX4 Motor 1–4 分别取 `a[0], a[2], a[3], a[1]`，再按新机输出功能路由到实际插针。对照标准 Quad X 的前右、后左、前左、后右，在 QGC Actuators 拆桨逐路核对电机位置、转向与输出功能。按本机 ESC 和定时器选择协议；若用 BDShot 做 RPM 对照，检查四路转速与电机极数。[输出换序](mc_uav_delta.cpp) · [Quad X 几何](../../../ROMFS/px4fmu_common/init.d/airframes/4001_quad_x)
3. **复制实验权重。** 从已校验的实验归档或第一架的 SD 卡，将整个 `uav_delta/bank_v1/`（42 个 tar 和 `manifest.json`）复制到第二张 SD 卡相同位置。使用读卡器时对应卡根目录的 `uav_delta/bank_v1/`，PX4 启动后看到的是 `/fs/microsd/uav_delta/bank_v1/`。按清单中的 `sha256` 核对目标卡上的 tar。Git 分支只提供槽位定义和示例包；若选槽 0，需另外放好 `uav_delta/policy.tar`。
4. **选定关节数据源及模块。** 复现固定 90° 实验时，在地面选择 `DELTA_FAKE_EN=1`、`MC_UAVD_ENABLE=1`、`MC_RAPTOR_ENABLE=0`。若实验使用真实关节反馈，需要在所用板级目标上提供驱动或外部发布者，关闭 fake，并检查 `delta_arm_state` 的三个实际关节角（rad）、顺序、时间戳、`valid` 和连续序号。随后在 QGC 选权重并重启整机，按下节核对本机的外部模式和 Position 档位。
5. **先在新机采 shadow 日志。** 地面未解锁、处于普通模式时，用 `mc_uav_delta status` 确认实载槽位、CRC 和持续增长的 GRU 步数，用 `mc_raptor status` 确认 RAPTOR 停止。通过 `logger on` / `logger off` 录一份短 ULog，核对 `uav_delta_control.active=false`、`command_timestamp=0`、`checkpoint_crc_valid=true`、有限的 25 维输入和源序号覆盖率。保留新机原 `SDLOG_PROFILE` 其他位，做逐拍比较时启用 HIGH_RATE 位（16）或按下文指定全速话题。
6. **单独验证新机的 Position 基线。** 先用原生 Position 在本机验证定位、悬停和人工退出档，保留此时策略仅推理的完整日志，作为新机的对照。11 月 30 日首架的动捕日志中，槽 11（`S02_best`）与 14（`S03_final`）各有超过 40 s 的悬停段，可先用它们做新机的 shadow 对照。槽 12（`S02_final`）同一 CRC 既有安静悬停，也有约 9 s 后翻转的架次。板端自检覆盖权重读取与网络数值。下一步在能承受工作载荷的受约束台架上验证新机动力响应、接管和退出，核对四路 ESC 转速、回传错误、差动指令及机体角速度。首架的 10 个事故段从倾角 10° 到 45° 只用 38–238 ms；人工目视切回难以覆盖这类失稳。

## 单独运行 UAV Delta 和选择 SD 策略

保留机架现有参数，使用包含 `MC_UAVD_POLICY` 的固件。在地面未解锁时，通过 QGC 设置 `MC_UAVD_ENABLE=1`、`MC_RAPTOR_ENABLE=0`，并在 `MC_UAVD_POLICY` 下拉列表选择权重。保存后重启整台飞控。模块在初始化时加载一次策略，运行中的模块继续使用本次加载的权重。7-Nano 台架上，连续执行模块的 stop/start 曾短时出现多个同名外部模式，破坏原档位映射。每次换权重按整机重启流程，并用 `commander status` 核对编号。

| QGC 策略槽位 | SD 文件 | 对应权重 |
|---|---|---|
| 0（默认） | `/fs/microsd/uav_delta/policy.tar` | 原有独立文件，实际身份由 SD 内容决定 |
| 1–10 | `/fs/microsd/uav_delta/bank_v1/P01_best.tar` 至 `P05_final.tar` | PC2 的 P01–P05，按每组 best、final 排列 |
| 11–42 | `/fs/microsd/uav_delta/bank_v1/S02_best.tar` 至 `S17_final.tar` | server 的 S02–S17，同样每组 best、final |

42 个固定槽对应 21 个训练 run，奇数为 best，紧接的偶数为同组 final。S01 使用旧旋翼约定，未纳入 bank_v1。固件包含各包文件名和预期 CRC，权重保存在 SD 卡。例如槽 7 选 `P04_best`，槽 23 选 `S08_best`（S0），槽 35 选 `S14_best`（act15）。[完整 QGC 枚举](module.yaml) · [各槽预期 CRC](policy/bank.hpp)

重启后从启动日志核对实际加载路径和自检结果，从 `mc_uav_delta status` 核对槽位、checkpoint 名称和 CRC。在对应 ULog 中复核 `uav_delta_control.checkpoint_crc_valid` 和 `checkpoint_crc32`。固定槽的包缺失、CRC 不符或自检失败时，模块初始化失败。保留原始 `.pt` 与导出 tar 的 SHA-256 映射，便于把每次接管关联到实际权重。

**遥控器选模式，策略槽位选权重。** Commander 按注册名 `UAV_DELTA` 的持久化哈希复用外部模式槽。单独启动后它仍可能是 External Mode 2（档位值 101），新板也可能是 External Mode 1（100）。地面核对 `commander status` 中的名称和 nav_state、对应的 `COM_FLTMODE*` 以及 Position 回退档。RAPTOR 停用时，原 RAPTOR 档位不能用于接管。以下双模块示例适用于两个注册名都已确认的配置。

### 单模块配对实验的输出协议与记录

在已验证四路 ESC 均能回传 RPM 的 7 Nano 上，优先固定 **BDShot300** 作首轮诊断。MAIN1–4 同属 TIM5，`PWM_MAIN_TIM0=-7` 为 BDShot300、`-4` 为单向 DShot300、`400` 为 PWM400。两种 DShot 的 300 指 300 kbit/s。使用 BDShot 可将差动电机命令、RPM 与机体角速度按时间对齐。切协议时另设对照，记录电压、输出映射、RPM 陷波设置和实际遥测覆盖。六份同板历史日志里 PWM400 的一份缺少 RPM，同策略在两种协议下的单架次结果不足以给稳定性排序。[板级定时器](../../../boards/cuav/7-nano/src/timer_config.cpp) · [协议枚举](../../drivers/pwm_out/module.yaml)

每次接管登记飞机、固件、单/双模块、槽位、tar 哈希、参考模式与关节姿态、实测时长及退出原因。若计划 30 s，以首次激活为起点，因抖动提前切回时保留该次结果。每组报告完成数/启动数。角速度 RMS、位置误差及动作近限率用同一预定窗口比较，并注明各窗口可用架次。不同架次交错策略顺序，同一架次的多次切换分开标记。

## 双模块示例：上传两份策略

策略不嵌入固件，刷写后需分别上传。将 `<MAVLINK>` 换成实际的串口或 UDP 连接：

```bash
mavproxy.py --master <MAVLINK>
ftp mkdir /fs/microsd/raptor
ftp put src/modules/mc_raptor/blob/policy.tar /fs/microsd/raptor/policy.tar
ftp mkdir /fs/microsd/uav_delta
ftp put src/modules/mc_uav_delta/blob/policy.tar /fs/microsd/uav_delta/policy.tar
```

目录已经存在时，忽略 `ftp mkdir` 的已存在提示即可。此示例会写入槽 0 的独立文件，使用编号 bank 时可保留原文件。仓库的 `src/modules/mc_uav_delta/blob/policy.tar` 是 S0 best（CRC `fc847cb0`），与 bank_v1 的槽 23 字节相同。板上槽 0 的实际内容以 SD 回读为准，可用以下命令核对 SHA-256：

```bash
shasum -a 256 src/modules/mc_raptor/blob/policy.tar \
  src/modules/mc_uav_delta/blob/policy.tar
```

更换 checkpoint 后重启整台飞控。采用此双模块示例时，启动日志应包含两份 checkpoint 的数值自检和两个外部模式的注册结果。

## 双模块示例：选择机型

在 QGC 中选择 `Sunray 150 dual policy down-90-arm test`，或在 MAVLink Console 中执行：

```sh
param set SYS_AUTOSTART 4070
param save
reboot
```

机型默认设置：

```text
DELTA_FAKE_EN=1
MC_RAPTOR_ENABLE=1
MC_RAPTOR_OFFB=0
MC_RAPTOR_INTREF=0
MC_UAVD_ENABLE=1
MC_UAVD_GYRO_HZ=0
MC_UAVD_Q_MAXAGE=100
```

`MC_RAPTOR_OFFB=0` 使 RAPTOR 保持独立外部模式，不替换 Offboard。`MC_RAPTOR_INTREF=0` 不运行 Lissajous 内部轨迹，首次实验只用于定点悬停。

`MC_UAVD_GYRO_HZ=0` 表示读取 `IMU_GYRO_RATEMAX`。用于计算分频的配置值须为 100 Hz 的正整数倍，另外核对实测的陀螺回调率与原生 GRU 更新率。首架配置 400 Hz 时，实测两者约为 395 Hz 和 99 Hz。

若保留现有机型，例如大飞机继续使用 `SYS_AUTOSTART=4001`，不要切换到 4070。只设置上述控制器参数、`param save` 并重启。无论采用哪种方式，都要检查实际机架的旋翼几何、电机输出函数、PWM/DSHOT、传感器校准、遥控器校准和位置估计配置，不能只依赖机型默认值。

## 独立 policy 频率、两种调度、previous-action 锁定与动作平均

以下四个重启后生效的参数控制双速率调度与动作处理（`MC_UAVD_PREV_ACT` 默认开启 native 锁定，以消除中间步正反馈引起的高频抖动）：

```text
MC_UAVD_SCHED=0      # 0：角速度样本分频；1：独立 policy 定时器
MC_UAVD_CTRL_HZ=0    # 0：policy 跟随角速度配置；其他值：100 Hz 的正整数倍
MC_UAVD_PREV_ACT=1   # 1（默认）：10 ms 窗口内锁定上一 100 Hz native GRU 输出；0：窗口滑动平均（旧 RAPTOR 行为）
MC_UAVD_ACT_AVG=0    # 0：直接输出原始 action；1：按 native 窗口滑动平均
```

两种模式的 GRU native 更新率都固定为 100 Hz，`native_divider=policy_rate/100`。样本分频模式还要求 `gyro_rate/policy_rate` 为整数，并使用 `imu_divider=gyro_rate/policy_rate` 降低 UAV Delta 回调频率，PX4 原生角速度内环不受影响。400 Hz 角速度下，policy 可分别设为 400、200、100 Hz，对应 IMU 分频 1、2、4；800 Hz 角速度配 100 Hz policy 时 IMU 分频为 8。定时器模式只要求 policy 为 100 Hz 的正整数倍且不超过配置的角速度频率，因此允许 500 Hz 角速度配 200 Hz policy 这种非整除组合。

定时器模式由独立 work queue 周期项读取最新角速度，不重复处理每个 IMU 样本。`uav_delta_status` 中的 `scheduler`、两级分频、`previous_action_mode`、`angular_velocity_sample_age_us` 和 `timer_skipped_count` 用于检查实际调度；没有新样本的 tick 不重复前向或发布动作，超过新鲜度限制时禁止控制。

`MC_UAVD_PREV_ACT=1`（默认）在每个 100 Hz native GRU 窗口内把喂给网络的 4 维 `previous_action`（`uav_delta_input.observation[18..21]`）锁定为上一个已提交 native 步的输出，中间步仅根据最新陀螺与状态做前向微调，不把未提交隐状态的中间步输出回灌到 `previous_action`；这与 100 Hz 训练契约一致，避免高增益抗扰策略在中间步产生 ~25 Hz 自激或 9–11 Hz 放大抖动，且不引入额外输出滤波延迟。若需在同一固件上做旧行为配对对照，可设为 `0`（窗口滑动平均）并重启飞控。

`MC_UAVD_ACT_AVG=1` 对最近 `native_divider` 个原始 action 做因果滑动平均，400/200/100 Hz policy 分别平均 4/2/1 个动作，输出频率不变，近似群延迟分别为 3.75/2.5/0 ms。原始 action 仍用于 policy 的 previous-action 输入并记录在 `uav_delta_input.action`，实际发送给电机的结果记录在 `uav_delta_input.applied_action`。首次动作用于填满窗口，激活或 reset 时重新开始。该滤波不能解决平均推力过高，且会增加相位延迟；比较电机温升前必须先做短时受约束测试并确认姿态稳定裕度。

PC2 SITL 已验证：默认 500/500 Hz 且 native 分频 5；500 Hz 角速度下样本 100 Hz、定时器 100/200/400 Hz；200 Hz 时 native 与 intermediate 数量相近、400 Hz 时约为 1:3；两种 native 窗口平均均正确；UAV_DELTA 外部模式和 Stabilized 均能解锁。CUAV `cuav_7-nano_sunray_uav_delta` 全量构建也已通过并生成 `.px4`，FLASH 使用率 92.28%。上述仿真和构建结果不证明实机电机温升改善。

## 双模块示例：CH6 三档映射

首架使用的 RC 低、中、高档分别对应 slot 1、4、6，并分别注册了以下外部模式。其他机体先查本机注册结果和遥控器档位，再在 QGC 绑定：

```text
COM_FLTMODE6=100  # 上档：External Mode 1 / RAPTOR
COM_FLTMODE4=2    # 中档：Position
COM_FLTMODE1=101  # 下档：External Mode 2 / UAV Delta
```

该映射会移除 CH6 上原来的 Stabilized，保留 Position 作为常规接管模式。独立 kill 开关仍需单独验证。External Mode 编号由 `COM_MODE0_HASH`、`COM_MODE1_HASH` 等参数持久化，最终以 `commander status` 为准。

## 双模块示例：上电检查

使用 QGC MAVLink Console 或：

```bash
Tools/mavlink_shell.py <MAVLINK>
```

检查：

```sh
delta_arm_fake status
mc_raptor status
mc_uav_delta status
listener delta_arm_state -n 1
listener raptor_status -n 1
listener raptor_input -n 1
listener uav_delta_status -n 1
listener uav_delta_input -n 1
commander status
work_queue status
```

确认：

- fake-arm 序号持续增加，三个角度均为 `pi/2`（约 1.57080 rad）且 `valid=true`；
- 两个 checkpoint 都通过数值自检，没有观测或 checkpoint 错误；
- `uav_delta_status.can_arm=true`，`delta_arm_state_stale=false`；
- `native_step_count` 对应约 100 Hz 的 GRU 更新；
- `commander status` 分别列出 RAPTOR 与 UAV_DELTA，本机外部模式编号与配置的 RC 档位对应；
- `uav_delta_input` 的 25 维观测和 4 维动作均为有限值，RAPTOR 观测也没有 NaN/Inf；
- 两个策略同时运行时，循环间隔和 CPU 负载仍满足实时要求。未激活策略不发布电机动作，但其推理仍有计算开销。

拆桨检查电机编号、转向和输出函数，并验证 kill。`RC_MAP_KILL_SW` 对应通道触发后，电机输出应立即回到 disarmed 值。kill 会使飞机下落；策略异常且位置估计正常时，首先切回 Position。

## 双模块示例：两种策略已在本机分别验证后的飞行对照

1. 使用 Position 起飞并确认稳定悬停。
2. 摇杆回中，短暂切入 RAPTOR，随后切回 Position。
3. 确认 Position 恢复稳定后，短暂切入 UAV Delta，再切回 Position。
4. 两者分别稳定后，才按 RAPTOR → Position → UAV Delta 的顺序连续切换，不要第一次就直接在两种策略之间跳变。
5. 保存日志，检查 `raptor_input`、`raptor_status`、`uav_delta_input`、`uav_delta_status`、`delta_arm_state`、`actuator_motors`、姿态、位置、角速度和控制器耗时。

### 配对策略实验的 ULog

用 `param show SDLOG_PROFILE` 记录原参数。双策略目标的默认 profile 以 10 ms 间隔订阅 `uav_delta_control`、`raptor_control`、`raptor_input` 和 `raptor_status`。已有 `SDLOG_PROFILE=145` 包含 HIGH_RATE 位（16），两种 `*_control` 和物理输出组 `actuator_outputs` 的请求间隔均为 0。单独使用默认 profile（1）时诊断会抽样；若只需两条逐拍策略记录，可在 SD 卡 `etc/logging/logger_topics.txt` 追加 `uav_delta_control 0 0` 和 `raptor_control 0 0` 两行。文件在 profile 后处理，已有同名订阅以最后指定的间隔为准。

两份控制 trace 及两份 `*_input` 使用四条深度的独立诊断队列。零间隔时 logger 每轮对每个诊断队列最多取四条。UAV Delta 默认全速记录实际 25D 输入，精确重放前按陀螺采样时间检查 input 与 trace 的 native 步是否齐全。若还需要 RAPTOR 每步输入，可在 SD 文件中加 `raptor_input 0 0`。既有 `actuator_motors` 和 `actuator_outputs` 每轮仍最多各取一条/实例；全速订阅也可能漏样。前者记录 PX4 电机命令，后者记录驱动输出量；实际转速需另有 ESC 遥测。两份策略 trace 包含每次前向的四路动作和同一陀螺样本的 FRD 角速度，包括 shadow 前向。用本拍 `active` 和非零 `command_timestamp` 选中已发布的命令，用 `(timestamp_sample, command_timestamp)` 与 `actuator_motors.(timestamp_sample, timestamp)` 对齐。

在 Mac 上可用带 `pyulog`、`numpy` 的 Python 检查每段序号覆盖率、源端时间和逐拍动作差：

```sh
python3 Tools/bench_test/policy_control_log.py flight.ulg
```

`run_sequence` 包含提前返回的回调，`control_sequence` 只计已执行的控制步，`native_sequence` 只计提交隐状态的控制步。计数跨激活保持，`reset_sequence` 在初始化和激活重置时递增。相邻成功步的控制序号差 1 而耗时变长，说明源端间隔确实变长；这时可用回调序号和两种 status 的 `exit_reason` 定位。比较推理耗时用 `inference_end - inference_start`，含策略 wrapper；比较采样到命令用 `command_timestamp - timestamp_sample`。每条新 trace 的 ULog 数据记录为 136 字节（含 5 字节记录头）；两策略都以 400 Hz 全量留存时，仅这两条合计约 109 kB/s。硬件时延分析还需检查 `logger_status` 的累计 `message_gaps`、`dropouts`、缓冲占用，以及同配置下两模块的 cycle 耗时。

每次导出保留原 .pt、部署 policy.tar 的 SHA-256 及映射。日志中的 `checkpoint_crc_valid` 为真时，`checkpoint_crc32` 是初始化时对成功自检的同一 tar 文件计算的 PX4 CRC32。以下命令打印可与日志比对的十六进制值；CRC 用于日志关联，SHA-256 用于归档：

```sh
python3 -c 'import pathlib,sys,zlib; print("%08x" % (zlib.crc32(pathlib.Path(sys.argv[1]).read_bytes(), 0xffffffff) ^ 0xffffffff))' src/modules/mc_uav_delta/blob/policy.tar
shasum -a 256 src/modules/mc_uav_delta/blob/policy.tar
```

## SITL 单策略回归

以下 SITL 流程仍用于 UAV Delta 单策略回归，不代表本次硬件双策略配置已经完成仿真验收：

```bash
make px4_sitl_sunray_uav_delta
mkdir -p build/px4_sitl_sunray_uav_delta/rootfs/uav_delta
cp src/modules/mc_uav_delta/blob/policy.tar \
  build/px4_sitl_sunray_uav_delta/rootfs/uav_delta/policy.tar
make px4_sitl_sunray_uav_delta gz_sunray_150_vision
```

Sunray SITL 自动启用 fake-arm 和 UAV Delta，设置 `MC_UAVD_GYRO_HZ=500`，并仅为该仿真配置设置 `NAV_DLL_ACT=0` 和 `COM_DISARM_LAND=-1`，避免无 QGC 的终端测试被连接检查和落地自动上锁打断。手动 Position 仍要求有效摇杆输入，可在 QGC 中启用虚拟摇杆并回中；通过 MAVLink `MANUAL_CONTROL` 注入时，油门中位为 `z=500`。等待 EKF 就绪后，在 PX4 shell 中执行：

```sh
commander takeoff
commander mode posctl
commander status
commander mode ext1
commander mode posctl
```

运行单元测试：

```bash
make tests TESTFILTER=DeltaArmFake
make tests TESTFILTER=PolicyObservation
```
