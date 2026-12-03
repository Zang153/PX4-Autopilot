# 独立动捕链路工具

`mocap_link` 是一个运行在 macOS 上的地面端工具，用于取消机载电脑的飞机。它直接接收原生 VRPN 动捕数据，将 FLU 位姿转换为 PX4 使用的 NED/FRD 格式，再通过 OneWLink 等 Wi-Fi 串口数传发送 MAVLink 2 `ODOMETRY`。同时，它还能与 QGroundControl 共享无线链路，并在终端中显示实验状态面板。

本工具不依赖 ROS 2、Micro XRCE-DDS、`uav_ws` 或机载电脑。它不会解锁飞机、切换飞行模式、发布 Offboard 指令、隐式修改 PX4 配置或控制执行机构。

## 数据链路

```text
动捕局域网（Mac 有线连接）
  VRPN 服务器 192.168.20.46:3883
       |
       v
Mac 上的 mocap_link
  原生 VRPN -> NED/FRD -> MAVLink ODOMETRY / VISION
       |                         |
       |                         +--> QGC 127.0.0.1:14561
       |                              （工具监听 127.0.0.1:14560）
       v
OneWLink Wi-Fi 192.168.2.1:14550
       |
       v
7-Nano GPS2 /dev/ttyS6，921600，MAVLink Onboard
       |
       v
vehicle_visual_odometry -> EKF2
```

OneWLink 的 UDP 连接统一由本工具管理，QGC 和动捕发送程序不会分别争夺数传的下行回包地址。

## 环境要求

- macOS，Python 3.10 或更高版本。
- PX4 仓库中的 `.venv` 虚拟环境，或其他已经安装 `pymavlink`、NumPy、PyYAML 的 Python 环境。
- Mac 能通过有线网络访问 VRPN 服务器，同时能通过 Wi-Fi 连接 OneWLink。
- CUAV 7-Nano 或其他已经配置 MAVLink 外部视觉输入的 PX4 飞控。

将工具和测试依赖安装到 PX4 现有虚拟环境：

```bash
cd /Users/yunxiaozang/PX4-Autopilot
.venv/bin/python -m pip install -e 'Tools/mocap_link[test]'
```

此命令不会修改系统 Python。即使不安装这个包，也可以直接运行仓库中的脚本。

## 配置文件

以 `config.example.yaml` 为模板。个人配置建议复制到仓库外，例如 `~/.config/mocap_link/config.yaml`，然后按实际情况修改。

```yaml
vrpn:
  server: 192.168.20.46
  port: 3883
  rigid_body: sunray_zyx
  sensor: 0
  stale_timeout_s: 0.10

onewlink:
  upstream_ip: 192.168.2.1
  upstream_port: 14550
  qgc_listen_ip: 127.0.0.1
  qgc_listen_port: 14560
  qgc_target_ip: 127.0.0.1
  qgc_target_port: 14561

mocap:
  rate_hz: 60.0
  estimator_type: VISION
  lever_arm_frd_m: [0.0, 0.0, -0.05]
  expected_ekf2_ev_ctrl: 11
  require_disarmed: true
```

每架飞机都要单独核对刚体名称和杆臂。示例中的 `-0.05 m` 是当前已有实验的配置，不是所有飞机通用的默认值。

`estimator_type` 必须为 `VISION`，因为这条 PX4 路径会进入 `vehicle_visual_odometry`；如果设为 `MOCAP`，数据会进入另一个 uORB 输入。

只检查配置，不打开任何网络连接：

```bash
.venv/bin/python Tools/mocap_link/mocap_link.py \
  --config ~/.config/mocap_link/config.yaml --check-config
```

常用命令行覆盖参数包括 `--vrpn-server`、`--vrpn-port`、`--rigid-body`、`--onewlink-ip`、`--onewlink-port`、`--qgc-port`、`--rate-hz` 和 `--log-dir`。

## 首次配置 PX4

配置时必须拆除螺旋桨并保持飞机未解锁。先通过 USB 连接 QGC。参数名称和是否需要重启，应以飞控实际运行的固件为准。

对于 7-Nano，GPS2 对应 `/dev/ttyS6`，端口选择值为 `202`。

| 参数 | 配置值 | 作用 |
|---|---|---|
| `MAV_1_CONFIG` | `202` | 将一个空闲的 MAVLink 实例分配给 GPS2 |
| `SER_GPS2_BAUD` | `921600` | 匹配 OneWLink 原厂固件的串口波特率 |
| `MAV_1_MODE` | `2`（Onboard） | 提供 TIMESYNC、ODOMETRY、姿态和固件支持的估计器状态 |
| `MAV_1_RATE` | `80000` | 显式设置遥测发送上限，保留串口余量 |
| `MAV_1_RADIO_CTL` | `0` | OneWLink 不提供 `RADIO_STATUS`，关闭电台式节流 |
| `GPS_2_CONFIG` | `0` | 让该端口用于 MAVLink，而不是第二个 GPS |
| `EKF2_EV_CTRL` | 当前实验使用 `11` | 启用需要的外部视觉融合分量 |
| `EKF2_EV_POS_X/Y/Z` | 与 YAML 中的杆臂一致 | 在 PX4 中补偿动捕刚体原点的位置 |
| `EKF2_HGT_REF` | 使用视觉高度时设为 `3`（Vision） | 当前高度融合配置所需 |

如果 QGC/PX4 将某项标记为需要重启，应按提示重启飞控。不要用另一架飞机的完整参数文件覆盖本机的机架、传感器校准、电机映射、失效保护、遥控接管或 UAV Delta 配置。

重启后，`mavlink status` 中必须能看到 GPS2 对应的 MAVLink 实例。示例中的 OneWLink 使用原厂固件，波特率为 921600；飞控中保存的 115200 不能直接用于这条链路。

## QGC 与工具运行在同一台 Mac

QGC 和工具不能使用同一个本地监听端口：

- QGC 的 UDP 本地端口：**14561**。
- 工具的 `qgc_listen_port`：**14560**。

在 QGC 的 Comm Links 中关闭 **Automatically open a connection over UDP**，避免 QGC 绕过工具直接连接 OneWLink。手动 `ETH` 链接的目标地址填写 `127.0.0.1:14560`，本地端口填写 `14561`，并启用该链接的自动连接。工具会主动向 `127.0.0.1:14561` 转发飞控遥测，QGC 再通过 `127.0.0.1:14560` 与工具通信。

OneWLink 默认使用 14550，但它和 QGC 不应再直接关联。14561 用于把 QGC 与工具的本地转发关系同数传的默认下行分开。

面板中的 `QGC CONNECTED` 表示最近收到了有效的 QGC MAVLink 数据。即使 QGC 尚未发出第一个包，工具也能先向它转发遥测。

## 启动工具

先用网线将 Mac 接入动捕路由器，再用 Wi-Fi 连接 `ZeroOneAero_xxx`，然后运行：

```bash
.venv/bin/python Tools/mocap_link/mocap_link.py \
  --config ~/.config/mocap_link/config.yaml
```

按键说明：

- **Enter**：请求开启动捕发送，或停止动捕发送。
- **L**：在主面板和链路诊断页之间切换。
- **Q** 或 **Ctrl-C**：停止发送并退出工具。

工具启动后默认处于预览模式。只有收到新鲜的未解锁飞控心跳，才允许开启动捕发送。QGC 转发和链路诊断不需要先开启动捕发送。

不使用 curses 界面、改为周期性文本输出时：

```bash
.venv/bin/python Tools/mocap_link/mocap_link.py \
  --config ~/.config/mocap_link/config.yaml --headless --duration 10
```

`--start-mocap` 是用于安全、无桨台架环境的显式自动化选项，仍然要求新鲜的未解锁心跳。

## 面板信息的含义

主面板分别显示以下几类状态，不能相互替代：

- **VRPN**：Mac 是否持续收到新鲜的刚体数据。
- **TX ODOMETRY**：工具是否实际向外发送了新的 MAVLink 位姿。
- **EV active**：PX4 是否报告正在融合外部视觉。
- **Residual**：动捕测量值减去 EKF 预测的刚体原点，计算时包含配置的杆臂。

`TIMESYNC NOT CONVERGED` 时，残差和精确时间对齐不可用，但这本身不能证明 ODOMETRY 没有到达飞控。

`Link RTT` 是 MAVLink 链路的往返时间，不是动捕数据从相机到 EKF 的端到端延迟。

固件包含 `ESTIMATOR_SENSOR_FUSION_STATUS` 时，工具通过该消息显示整体 EV intended/active，不会伪造独立的位置、高度、航向融合标志，也不会虚构 UAV Delta 策略状态。如果实际构建未包含这个消息，例如当前 7-Nano 的 `sunray_uav_delta` 构建，面板会显示 `N/A`；这不能通过其他参数补齐，需要额外的固件消息支持。

默认会话日志为 `~/Library/Logs/PX4/mocap_link` 下的 JSONL 文件，记录 VRPN 到达、发送帧、遥测摘要、TIMESYNC 和事件。

## 拆桨台架验收顺序

1. 不依赖本工具，先通过 `ver all` 检查固件，并独立确认机架、校准、遥控接管、UAV Delta 策略和未解锁状态。
2. 使用 `--check-config` 检查配置，确认 VRPN 服务器可达、刚体名称正确、杆臂与实物一致。
3. 以预览模式启动工具。缓慢平移和转动刚体，确认 VRPN 数据持续更新，并检查 NED/FRD 转换结果。向上运动时，NED 的 Z 应减小。
4. 确认 QGC 能通过工具收到飞机遥测。
5. 确认收到新鲜的未解锁心跳后按 Enter。观察 `TX ODOMETRY` 是否达到设定频率，且采样年龄不会持续积压。
6. 在 PX4 中执行 `listener vehicle_visual_odometry`，确认外部位姿确实到达。分别检查 `EV active`、估计器解算状态和 EKF 输出，不能用 TX 成功代替融合成功。
7. 等待 TIMESYNC 收敛，再检查残差。发现坐标轴、航向、杆臂或时间戳问题时，先排查，不要直接进入 Position 或 UAV Delta 测试。
8. 停止 VRPN 数据或遮挡刚体。超过配置的断流时间后，新的 ODOMETRY 必须停止发送。恢复数据后，只能发送新的有效位姿。
9. 断开 QGC。动捕发送应继续工作。重新连接 QGC 后，确认遥测恢复。
10. 在任何飞行模式或策略测试之前，先检查本次 JSONL 会话日志。

## 自动化验证

```bash
.venv/bin/python -m pytest Tools/mocap_link/tests -q
.venv/bin/python Tools/mocap_link/mocap_link.py \
  --config Tools/mocap_link/config.example.yaml --check-config
git diff --check
```

测试覆盖原生 VRPN TCP/UDP 分帧与重连、真实 MAVLink 2 数据包解码、TIMESYNC、QGC 转发、断流行为、面板渲染、真实 CLI 连接模拟对端的端到端流程，以及伪终端中的 curses 页面切换。

这些测试不能证明真实 OneWLink、真实 VRPN 服务器、真实 QGC、GPS2 接线、PX4 融合或 UAV Delta 飞行行为已经通过验证。上述项目仍需按照前面的拆桨动捕房流程进行实机检查。
