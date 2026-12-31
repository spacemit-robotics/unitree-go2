# Go2 on SpacemiT K3

支持 Go2 定制底板和普通 K3/CoM260 开发板 USB 两种硬件方案。定制底板的大小核模式共用接线，在 `/etc/unitree-go2/robot.yaml` 中将 `robot.board_profile` 设为 `new_bigcore`（大核直连）或 `new_smallcore`（小核电机通信）；USB 方案使用 `legacy_usb`。
物料清单、接线、SDK 下载和完整配置与标定流程见 [使用说明](docs/usage.md)。
小核模式需预装匹配的 G2MR v2 电机服务固件，模型推理仍在 Linux 大核运行。

**语音控制请看 [Omni Agent 使用指南](docs/omni-agent.md)**。下方的运控流程不会启动 Agent。

[日常启动](docs/omni-agent.md#日常启动) · [配置大模型 API](docs/omni-agent.md#接入大模型) · [地点标定与导航](docs/omni-agent.md#标定地点和语音导航) · [开发者接入](integrations/omni_agent/README.md)

## 直接运行

以下命令在 K3 板端以 root 执行，SDK 位于 `/root/spacemit_robot`，两种硬件方案共用。
尚未安装模型或配置本机标定时，先完成[首次准备](#首次准备)。

**每次启动前，先摆好下图的蹲姿（Pose A），保持到程序完成启动。开机自启时，上电前就摆好。**
已启用自启服务时，手动启动前先执行 `systemctl stop go2.service`。

```bash
cd /root/spacemit_robot
bash application/ros2/unitree-go2/scripts/start-go2.sh
```

![Go2 启动蹲姿 Pose A](tool/calibration/assets/robot_replication/pose_a_overview.jpg)

程序默认使用当前 Wi-Fi。手机或 PC 连接同一网络，打开[控制网页](http://go2-sdk.local:8082/)，
在右上角选择机器狗。也可使用 `http://板端IP:8082/` 访问。
Android 手机可[下载并安装 Go2 App](https://archive.spacemit.com/ros2/prebuilt/unitree-go2/go2-web.apk)。
网页中的“打开摄像头”按钮用于预览。
默认只启动网页遥控，SBUS 遥控器不能接管或急停。需要使用遥控器时，按下文“遥控器”一节启用 SBUS。

停止时先让机器狗蹲下，再在启动终端按 `Ctrl+C`。

## 热点连接

先停止当前 Go2 程序，再通过 systemd 临时服务以热点模式启动，切换网络时 SSH 断开也能继续运行：

```bash
systemd-run --unit=go2-ap --collect \
  --working-directory=/root/spacemit_robot \
  --property=KillSignal=SIGINT --property=KillMode=mixed \
  --property=TimeoutStopSec=50 \
  --setenv=SROBOTIS_ROOT=/root/spacemit_robot \
  --setenv=GO2_NETWORK_MODE=ap \
  /bin/bash /root/spacemit_robot/application/ros2/unitree-go2/scripts/start-go2.sh
```

热点名称由本机配置的 `robot.ap_ssid` 决定，参考配置为 `Go2`，默认密码为 `go2control`。
连接后打开[热点控制网页](http://10.0.91.250:8082/)。

停止临时热点程序时，PC 连接热点后通过 `ssh root@10.0.91.250` 登录板子，
再执行 `systemctl stop go2-ap.service`。程序会尝试恢复原来的 Wi-Fi。
若停止时提示临时服务未加载，说明程序已退出。日志使用 `journalctl -u go2-ap.service -f` 查看。
需要长期使用热点时，安装下面的自启服务并切换到热点模式。

## 开机自启

先停止手动运行的程序，摆好 Pose A，再安装并启动服务。
SDK 路径不同时，先修改服务文件中的 `SROBOTIS_ROOT`、`WorkingDirectory` 和 `ExecStart`。

```bash
cd /root/spacemit_robot
install -m 644 application/ros2/unitree-go2/config/systemd/go2.service /etc/systemd/system/go2.service
systemctl daemon-reload
systemctl enable --now go2.service
```

服务默认使用 Wi-Fi；在 SDK 根目录按需执行以下命令，保存网络模式并重启服务：

| 网络模式 | 命令 |
| --- | --- |
| 热点 | `bash application/ros2/unitree-go2/scripts/start-go2.sh --switch ap` |
| Wi-Fi | `bash application/ros2/unitree-go2/scripts/start-go2.sh --switch wifi` |

| 日常管理 | 命令 |
| --- | --- |
| 查看状态 | `systemctl status go2.service` |
| 查看日志 | `journalctl -u go2.service -f` |
| 停止程序 | `systemctl stop go2.service` |
| 启动程序 | `systemctl start go2.service` |
| 取消自启并停止 | `systemctl disable --now go2.service` |

## 通过串口更换 Wi-Fi

将 K3 调试串口（UART0 / Console）接到 Linux PC，按实际板型选择对应接法：

| 板型与标记依据 | 板端到 USB 转串口模块的连接 |
| --- | --- |
| Go2 定制底板，按该板的丝印 | RX 接 RX，TX 接 TX，GND 接 GND |
| 普通 K3/CoM260 开发板，按信号方向 | 板端 TX 接模块 RX，板端 RX 接模块 TX，GND 接 GND |

1. 在 PC 上查找设备并打开串口，将 `/dev/ttyUSB0` 替换为实际设备：

   ```bash
   ls -l /dev/serial/by-id/
   sudo minicom -D /dev/ttyUSB0 -b 115200 -8
   ```

   未安装 minicom 时执行 `sudo apt install minicom`。按 `Ctrl+A`、`O` 进入串口设置，
   使用 `115200 8N1`，关闭硬件和软件流控。按回车后使用镜像提供的账号登录；
   后续系统管理命令以 root 执行，普通用户先切换到 root 或使用 `sudo`。

2. 在板端串口终端停止 Go2。服务方式执行 `systemctl stop go2.service`；
   手动运行则先停止对应程序。扫描并连接新 Wi-Fi：

   ```bash
   nmcli radio wifi on
   nmcli device wifi rescan
   nmtui connect
   ```

   用方向键选择 Wi-Fi，按 `Tab` 切到“激活”，输入密码。连接成功后退出。
   若列表没有刷新，退出 nmtui，重新扫描后再打开。

3. 查看连接名，设置自动连接，再查询 IP：

   ```bash
   nmcli -f DEVICE,TYPE,STATE,CONNECTION device status
   nmcli connection modify "Wi-Fi 连接名" connection.autoconnect yes connection.autoconnect-priority 100
   ip -br addr
   ```

   将“Wi-Fi 连接名”替换为已连接无线网卡的 `CONNECTION` 值。
   `/etc/unitree-go2/robot.yaml` 中的 `robot.wifi_connection` 留空，程序就会沿用当前连接；
   若原来指定了旧网络，只清空这一项，保留其他配置。

4. PC 连接同一 Wi-Fi，在新终端用查到的 IP 登录，例如：

   ```bash
   ssh root@192.168.1.80
   ```

   摆好 Pose A 后，按[直接运行](#直接运行)启动；使用自启服务时，执行上一节的 Wi-Fi 切换命令。
   随后即可断开串口，用网页或 App 控制。

## 遥控器

手动启动时，在 `bash application/ros2/unitree-go2/scripts/start-go2.sh` 前加 `GO2_SBUS=true`。
使用自启服务时，执行 `sudo systemctl edit go2.service`，在 `[Service]` 段添加 `Environment=GO2_SBUS=true`。
删除这行即可恢复默认设置。服务配置在下次启动时生效，启动前先摆好 Pose A，确认遥控器回中。
启用后，接收串口暂不可用时节点会自动重试。

左摇杆控制前后和横移，右摇杆左右控制转向。
B 保持暗，使用 F、E 选择常用模式；H 置中后按 C 进入：

| F | E | 模式 |
| --- | --- | --- |
| 低 | 低 | 综合地形 |
| 低 | 中 | 招手 |
| 低 | 高 | 坐下 |
| 中 | 低 | 网页控制，无需按 C |
| 中 | 中 | 导航（第 5 档），接收 `/cmd_vel` |
| 中 | 高 | [AI 档，交给 Omni Agent 控制](docs/omni-agent.md#交接控制权) |
| 高 | 低 | 前跳 |
| 高 | 高 | 平地行走 |

| 操作 | 按键 |
| --- | --- |
| 站立 / 蹲下 | 将 G 置于高位 / 低位并保持 0.5 秒 |
| 正常休眠 | H 置中后按 D，完成当前动作的退出过程后蹲下并进入被动 |
| 紧急制动 | H 高 + D，不等待动作退出，直接蹲下并进入被动 |
| 自起 | 被动或蹲下时，H 低保持 0.5 秒 |
| 白灯开关 | H 高 + C |

网页档位下由网页控制，遥控器仅保留急停和白灯操作；切出后恢复遥控器控制。
关闭遥控器或持续断连也会交给网页。G 控制的蹲下与模式表中的坐下动作不同。

## 终端控制

保持 Go2 程序运行，另开一个板端终端，加载环境和本机通信域：

```bash
cd /root/spacemit_robot
source build/envsetup.sh
sros2_setup
go2_config="${GO2_LOCAL_CONFIG:-/etc/unitree-go2/robot.yaml}"
export ROS_DOMAIN_ID="$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["robot"]["ros_domain_id"])' "$go2_config")"
```

例如切换到站立：

```bash
ros2 service call /go2/set_mode unitree_go2/srv/SetMode '{mode: stand}'
```

将 `stand` 替换为 `terrain`（综合地形）、`crouch`（蹲下）、`passive`（正常休眠）
或 `passive_direct`（紧急制动），即可执行对应操作。

## 首次准备

应用放在 SDK 的 `application/ros2/unitree-go2`。先按[使用说明](docs/usage.md#31-下载-sdk)同步 `go2-agent` 分组，再在 K3 上下载模型并构建。同一个目标包含运控、双目跟随、导航和语音控制：

```bash
cd /root/spacemit_robot
python3 application/ros2/unitree-go2/scripts/download_models_go2.py
source build/envsetup.sh
lunch k3-com260-unitree-go2
m
```

本机身份和标定保存在 `/etc/unitree-go2/robot.yaml`。已有配置继续使用；
首次部署时，按[本机配置与标定](docs/usage.md#4-本机配置与标定)创建本机配置并完成 XYZ 标定。
板型和外设路径按实际接线设置，样机标定不能直接套用到其他机器。

摄像头预览需要 FFmpeg 和 [MediaMTX riscv64](https://github.com/Fitz8863/spacemit-mediamtx/releases/tag/v1.20.1-riscv64)，
将 `mediamtx` 放入 `/usr/local/bin/`。

双目跟随需先[配置相机和标定](docs/usage.md#双目跟随可选)。语音控制另按 [Agent 首次安装](docs/omni-agent.md#首次安装)部署，之后可[用语音开启和退出跟随](docs/omni-agent.md#人员跟随)。

## 许可

源码和项目自训模型采用 Apache-2.0，第三方综合地形模型采用 MIT。
模型来源、版本和校验值见 [config/policies.yaml](config/policies.yaml) 的 `model_manifest`，
版权声明和许可原文见 [NOTICE](NOTICE) 与 [LICENSE](LICENSE)。
