# 在 Go2 上接入 Omni Agent

安装、语音控制和地点标定见 [Omni Agent 使用指南](../../docs/omni-agent.md)。

这个目录提供一个独立的 Python 进程，把 Omni Agent 的 `body/1` 请求转为 Go2 的 ROS 2 操作。
原有 `go2.service` 不启动此进程。Go2 目标在 SDK 中安装适配器及配套工具。

## 从 Robotics SDK 安装

在 K3 的 Bianbu 系统上同步完整的 `go2-agent` 组。首次全量编译需要联网获取第三方源码及模型。按 SDK 要求准备依赖，使用与系统 Python 小版本一致的扩展和系统 ORT、SpaceMiT EP。

升级时一并更新 `components/omni_agent`、`application/ros2/unitree-go2` 和 `target`。旧版 Omni Agent 不识别口令表，混用时配置检查会失败。

```bash
source build/envsetup.sh
lunch k3-com260-unitree-go2
m -j2
sudo output/rootfs/bin/go2-agent install
```

`m` 准备 8 个运控模型、`laya-go2-pilot-q-v1`、YOLOv8n、AVTrack 和 LAS2。检测与跟踪权重随运控策略放在 `share/unitree_go2/policy/`，导航和[人员跟随](../../docs/omni-agent.md#人员跟随)共用 `models/vision/` 下的 LAS2。WebRTC 网关从同一份 VSLAM 源码构建，也可指定已编译的 `RTSP_PREVIEW_WEBRTC_GATEWAY_BINARY`。

已有离线压缩包时可在构建前设置 `GO2_AGENT_INTENT_ARCHIVE` 为包的绝对路径。若模型、策略和依赖 wheel 已在 staging 就绪，`GO2_AGENT_OFFLINE=1` 仅复用并校验它们。这个开关不影响编译器获取第三方源码，也不负责语音模型。

单独使用 Intent 时，`IntentEngine()` 仍默认下载通用的 `laya-multilingual-v1`。本目标通过 `[plugins.judge]` 显式选择 Go2 发布包。若要在已安装 SDK wheel 的环境中单独下载或复核，可执行以下命令。缓存放在当前用户的 `~/.cache/models/intent/`，与整机安装目录分开。

```bash
python3 -m spacemit_intent.models laya-go2-pilot-q-v1
python3 -m spacemit_intent.models laya-go2-pilot-q-v1 --offline
```

安装时不访问模型站点。完整启动前通过 `check --prepare-audio` 另行准备语音模型。错误的模型 ID、压缩包或缓存文件会阻止准备或加载，不会改用通用 Laya。

本目标在构建时下载并校验[“我在”提示音](https://archive.spacemit.com/spacemit-ai/model_zoo/assets/audio/006_im_here.wav)。离线构建时请预先将文件放进 staging 的 `share/unitree_go2/omni_agent/audio/006_im_here.wav`。普通运控目标不下载该文件。

首次安装会在 VoiceKit 设备模板上应用 Go2 的唤醒配置。已有的 `/etc/voicekit/voicekit.json` 保持不变。已有设备升级时，可将以下字段合并到 `audio`，保留现场声卡、通道和授权设置。删除 `wake_ack` 可关闭应答。

```json
{
  "kws": {"model_dir": "/var/lib/voicekit/.cache/models/kws/xiaojin-ft06j-s3e9-t070"},
  "wake_ack": {
    "file": "/opt/unitree-go2-agent/share/unitree_go2/omni_agent/audio/006_im_here.wav",
    "gain_db": -18
  }
}
```

首次执行 `check --prepare-audio` 或 `start` 时，KWS 会按需下载并核验 [Go2 微调模型](https://archive.spacemit.com/spacemit-ai/model_zoo/kws/xiaojin-ft06j-s3e9-t070.tar.gz)。离线设备可提前把压缩包解到 `/var/lib/voicekit/.cache/models/kws/`，确保 voicekit 账号可读。词表中“小进小进”的阈值为 0.70。其他设备仍可使用通用的 `xiaojin-v1`。提示音播放期间仍会收音，实际音量和回声应在目标设备验证。

Bianbu 4.0.8 的系统版 h11 低于 httpcore 的 Python 依赖要求。完整目标在首次构建时从 [PyPI](https://pypi.org/project/h11/0.16.0/) 下载 h11 0.16.0 并校验 SHA-256，随原始许可一起放入 `share/unitree_go2/omni_agent/wheels/`。离线构建时请预先把该 wheel 放进 staging 的同名目录。安装使用 `--no-index`，按需将它装入私有虚拟环境，保留系统包。新建 VoiceKit 配置的 API 和慢脑使用同一虚拟环境。

`install` 只做首次安装，目标为 `/opt/unitree-go2-agent`。它建立服务账号和独立 Python 环境，保留原有本机配置，拒绝覆盖已安装的程序。设备已有独立的 VoiceKit 或 Omni Agent 服务时，先核对配置和套接字归属，避免同时运行两套服务。

- **完整模式**。安装器从本机 `/etc/unitree-go2/robot.yaml` 读取机器人 ID 和 ROS 域，请按实际启动参数复核。在 `/etc/unitree-go2-agent/body.json` 填地图，在 `/etc/omni-agent/robot.toml` 填真实模型名称、地址和停止来源，另将 `LLM_API_KEY=...` 写入 root 所有的 `/etc/omni-agent/secrets.env`，权限 0600。按下文单独启动导航。仅在需要给模型看图时启动快照节点。
- **本地模式**。首次安装时改用 `sudo output/rootfs/bin/go2-agent install --fast-only`。新建配置只启用语音、快脑和本体，关闭慢脑、相机和导航。仍需真实机器人标识、ROS 域和独立停止手段。已有配置会保留，请勿用该选项切换现有部署。

在设备上检查本机配置。先核对 `/etc/voicekit/voicekit.json` 的音频设备、唤醒词和授权。首次准备会以 voicekit 账号打开本地语音模型，可能下载资源，期间不打开声卡。完整模式可单独选择向配置的慢脑发送一条合成测试请求，可能产生推理费用。

```bash
cd /opt/unitree-go2-agent
sudo bin/go2-agent check --prepare-audio
sudo bin/go2-agent check --probe-planner   # 完整模式按需执行
```

### 升级已安装的程序

已有 `/opt/unitree-go2-agent` 的设备，在新 SDK 中完成 `m` 后按以下步骤升级。先处理未应用的模型修改。确认遥控接管、机器狗停稳且 AI 和导航档都关闭，再[停止交互服务](../../docs/omni-agent.md#结束使用)。如另有独立的 Omni Agent 或 VoiceKit 服务，也要先停止。期间语音停机不可用。

```bash
cd ~/spacemit_robot
sudo output/rootfs/bin/go2-agent upgrade
```

升级会保留 `/etc` 的配置和密钥、地点数据、停止锁存和模型缓存，以原配置检查新版程序并准备语音模型。检查报错时会还原旧程序。升级成功后旧程序保存在 `/opt/unitree-go2-agent.previous`，再次升级前请先归档该目录。升级不会启动服务。核对结果后按[日常启动](../../docs/omni-agent.md#日常启动)运行新版，刷新服务定义。若使用开机自启且暂不启动，请执行 `sudo /opt/unitree-go2-agent/bin/go2-agent enable` 刷新定义。

### 启动地图导航

`m` 已编译导航并准备 LAS2，`go2-agent start` 只启动交互服务。先退出跟随，等双目相机释放。以下示例使用原生描述子地图，视觉地图与 PCT 规划图共用坐标系。其他地图的变换、建图和标定见[导航工作流](https://github.com/spacemit-robotics/ros2_spacemit_vslam/blob/main/src/navigation_bridge/navigation_workflow.md)。

把 `root` 和 `site` 改为实际目录，`body_height` 改为站立行走时的实测机身高度（米）。确认相机空闲、遥控可独立停机，机器人站稳且 AI 和导航档均关闭。首次验证时隔离底盘速度输入，关闭其他目标发布者。另开 Bash 终端，按 `body.json` 设置 `ROS_DOMAIN_ID`，保持以下进程在前台运行。旧版安装若缺少 `share/bringup/launch/navigation_launch.py`，请先更新整机软件。

```bash
source /opt/ros/humble/setup.bash
source /opt/unitree-go2-agent/local_setup.bash
export MPP_PLUGIN_DIR=/opt/unitree-go2-agent/lib
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
root="$HOME/spacemit_vslam"
site="$root/maps/office-1f"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:?请先设置为机器人的 ROS 域}" \
ros2 launch bringup navigation_launch.py source:=live profile:=saved_map \
    go2_cpu_affinity:=true enable_screen:=false cmd_vel_topic:=/navigation/cmd_vel \
    camera_config_file:="$root/config/camera.json" calibration_file:="$root/config/2.yaml" \
    imu_calibration_file:="$root/config/2.yaml" bridge_config:="$root/config/stereo_navigation.yaml" \
    body_height:=0.4 model_path:="/opt/unitree-go2-agent/models/vision/LAS2_M_288x384.fp16.onnx" \
    visual_map_directory:="$site/visual" visual_map_is_planning_map:=true \
    tomogram_file:="$site/planning/nav_map.npz" pct_config_file:="$site/planning/pct.yaml"
```

使用 CosPlace + ALIKED 地图时，按[学习特征配置](https://github.com/spacemit-robotics/ros2_spacemit_vslam/blob/main/src/navigation_bridge/README.md#配置-cosplace-和-aliked)下载完整模型，核对 DeformConv 支持并传入三个重定位参数。保留上面的 `cmd_vel_topic`。切勿同时运行两套导航。

等待定位后按[标定地点和语音导航](../../docs/omni-agent.md#标定地点和语音导航)验证。退出前由遥控接管并停稳，确认没有活动目标，再结束交互和导航。退出进程不能替代制动。

### 验证快照

Go2 目标先编译 SDK 的 MPP 和 `mpp_msgs`，再编译 `unitree_go2/left_snapshot`。节点只消费导航发布的左目帧，不启动相机或运控。

先确认导航栈在 `/camera/left/frame_desc` 发布配套的 `mpp_msgs/msg/MppVideoFrameDesc`。帧描述里只有缓冲区令牌，两个进程还要共享同一份 MPP 控制区。若相机使用随导航交付的独立 MPP 库，请先核对下面的[相机库兼容性](#相机库兼容性)。

同一域只启动一个 `/go2_runtime/camera/snapshot` 服务端。仅有客户端时也可能看到服务名，应以实际取图为准。在有权访问 MPP 的终端前台运行以下命令。`ROS_DOMAIN_ID` 要与相机一致，并对应 `body.json` 的 `camera.ros_domain_id`，未指定时使用本体的 `ros_domain_id`。

```bash
source /opt/ros/humble/setup.bash
source /opt/unitree-go2-agent/local_setup.bash
: "${ROS_DOMAIN_ID:?请先设置相机的 ROS_DOMAIN_ID}"
export ROS_DOMAIN_ID
ros2 run unitree_go2 left_snapshot
```

话题或服务改名时可经 `--ros-args -p input_topic:=... -p service:=...` 传入。另开终端运行 `sudo /opt/unitree-go2-agent/bin/go2-agent check --probe-camera`。该操作仅经 Trigger 取一帧，在内存中检查时钟和 JPEG 解码，不存图、不发送给模型。常规 `check` 不拍照，也不会验证 PCT 是否定位。若启用可选的 `camera.direct`，服务会给本体进程添加 `video` 组。导航启动脚本也必须使用相同的独占锁，默认路径为 `/run/unitree-go2-agent/camera-direct.lock`。

#### 相机库兼容性

快照通过 `pkg-config spacemit_mpp` 查找 MPP。整机目标应让相机和快照加载同一份 `libspacemit_mpp.so.1`。部分旧相机组件使用自带的 `libmpp.so.1`，共享内存布局可能不同。即使消息定义相同，快照也可能在 `SYS_Init` 阶段报 `bad shared memory header`。不要删除正在使用的 `/dev/shm/mpp_ctrl`，也不要替换系统库。

对照相机组件的直接依赖和发布进程实际加载的路径选择库。若进程同时加载了两套 MPP，先确认负责帧分配的组件用哪套。下面的变量分别指向相机组件的 ELF 文件、相机进程号和确认过的 MPP 共享库绝对路径。

```bash
readelf -d "$CAMERA_COMPONENT" | grep -E 'NEEDED.*(libmpp|libspacemit_mpp)[.]so'
awk '/\/(libmpp|libspacemit_mpp)[.]so/ {print $NF}' "/proc/$CAMERA_PID/maps" | sort -u
```

若该库提供与系统开发包相同的 SYS 和 VB 接口，可在 K3 上单独编译本目录的快照节点。需要 CMake、C++17、ROS 2 开发环境、配套的 `mpp_msgs`、系统 `mpp` 开发头、libjpeg 和 nlohmann-json。以下操作从 Robotics SDK 根目录执行，保留已安装的快照和运控。

```bash
source /opt/ros/humble/setup.bash
source output/staging/local_setup.bash
: "${CAMERA_MPP_LIB:?请指定相机正在使用的 MPP 共享库绝对路径}"
: "${ROS_DOMAIN_ID:?请设置为相机的 ROS 域}"
export ROS_DOMAIN_ID
build_dir="$PWD/output/go2-camera-snapshot"
cmake -S application/ros2/unitree-go2/integrations/omni_agent/native -B "$build_dir" \
  -DCMAKE_BUILD_TYPE=Release -DGO2_SNAPSHOT_MPP_LIBRARY="$CAMERA_MPP_LIB"
cmake --build "$build_dir" --target left_snapshot -j2
ldd -r "$build_dir/left_snapshot"
```

确认没有未解析的符号，且只解析到选定的 MPP 库后，用 `"$build_dir/left_snapshot"` 代替上面的 `ros2 run` 命令，再执行一次 `check --probe-camera`。指定的库不会被复制进 SDK。切回系统库时使用新的构建目录或用 `-UGO2_SNAPSHOT_MPP_LIBRARY` 清除缓存选项。若用 systemd 启动，请为服务设置可写的 `ROS_LOG_DIR`，例如配对使用 `RuntimeDirectory=go2-snapshot` 和 `Environment=ROS_LOG_DIR=/run/go2-snapshot`。

相机重启后，等待左目恢复发布，再重启对应的快照节点并重新取图。定位单独用 `run.sh ctl place list` 核对，确认地图匹配、状态为 `LOCALIZED`、位姿持续更新。取图和定位通过后再做受控导航测试。

### 运行交互服务

在机器人已安全停稳、独立停止手段已现场验证、原运控处于允许联调的状态后，由操作员单独启动。启动器不会启动运控、解锁或布防。默认只启动本次会话。状态命令报告开机设置和进程存活，不能证明本体可动或能停。操作员入口用于读取真实的锁存、控制权与现场问题。

```bash
sudo bin/go2-agent start
bin/go2-agent status
sudo share/unitree_go2/omni_agent/run.sh ctl status
sudo bin/go2-agent stop   # 退出交互服务，不代替独立急停
```

### 开机和故障恢复

先完成手动启动和现场验证。需要开机启动交互服务时，用 `sudo bin/go2-agent enable`。它检查配置并启用 `go2-agent.target`，不立即启动。`sudo bin/go2-agent disable` 只取消开机启动。`stop` 只停止当前服务。更改慢脑或直连相机开关后，停止再手动启动一次以更新单元。

`start` 和 `enable` 将受管单元写入 `/etc/systemd/system`。每次启动先检查配置、语音模型、Intent 和服务冲突。检查失败时查 `journalctl -u go2-agent-preflight.service`。独立安装的 VoiceKit、Omni Agent 不应与这套服务同时启动。交互进程异常退出后，systemd 等 2 秒再试，每个单元在 60 秒内最多启动 5 次。若有进程失效，请使用独立停止手段并检查控制权、锁存和服务状态。进程重启不保证语音停止通道已经恢复，也不会主动解除锁存。运控、导航和相机仍由现场单独管理。

### 切换设备模型

在 `/opt/unitree-go2-agent` 下执行。先看[停服和切换步骤](../../docs/omni-agent.md#切换模型)。`models list` 显示设备配置、暂存项和本机 VoiceKit 向 Model Zoo 查询的预设。注册成功不代表权重已下载或已通过推理验证。以下各行按需选用，可一次暂存多项。

```bash
sudo bin/go2-agent models list tts
sudo bin/go2-agent models set tts kokoro_zh --voice zf_001
sudo bin/go2-agent models set kws xiaojin-v1
sudo bin/go2-agent models set vad silero
sudo bin/go2-agent models set voiceprint campplus --database /var/lib/voicekit/speakers.db
sudo bin/go2-agent models set planner your-model-name --base-url https://example.org/v1 --no-vision
```

- **语音**沿用声卡、用户授权和“我在”提示音。KWS 使用回声消除后的单声道输入，`xiaojin-v1` 和 Go2 微调版 `xiaojin-ft06j-s3e9-t070` 都使用 `xiaojin` 预设。VAD 请使用 `silero`，当前 SDK 注册了 `energy` 但尚未实现推理。`models set voiceprint off` 关闭声纹，保留原数据库。
- **慢脑**需要先[配置 API 和密钥](../../docs/omni-agent.md#接入大模型)。`planner` 只更新已有的 `[planner.model]`，可选 `--vision`、`--no-vision` 和 `--context-window`。换地址后原密钥会用于新服务，请先核对目的地。`models apply` 不探测云端，另用 `check --probe-planner` 验证。
- **Intent** 的模型与快脑标签配套，整机版本只允许查看。运控策略和导航模型由各自服务管理。

交互服务停止后，`models apply` 会检查整机配置，并以 voicekit 账号准备本地语音模型，首次可能下载。切换失败会恢复原配置，已下载的缓存保留。若手工修改过配置，先用 `models discard` 放弃旧暂存，再重新选择。应用和回退都不会自动启停服务。

#### Qwen3-ASR

首次安装默认使用 SenseVoice。`install --asr qwen3-asr --backend gguf` 可与 `--fast-only` 同用。已安装设备使用 `models set asr qwen3-asr --backend gguf --a100-cores 4,5`。这两种方式都需要 SDK 中支持 `--check-runtime` 的 `spacemit-asr-qwen3`。本地 Qwen 仅改绑核时沿用原后端。首次选择未指定后端时使用 SMT。

| 后端 | 已验证的 llama.cpp-tools-spacemit | 模型包 |
|---|---|---|
| `gguf` | `0.2.5+20261202`、`0.2.6+20261215` | `qwen3-asr-0.6B-gguf-q80-q40-mixed`，约 680 MiB |
| `smt` | 支持 `--media-backend` 和 `--smt-config-dir` 的原版 `0.2.5` | `qwen3-asr-0.6B-dynq-q40`，约 580 MiB |

预检会核对 llama 启动参数并拦截已知不兼容的版本，不加载权重。首次 `models apply` 或 `check --prepare-audio` 时下载缺少的权重，启动后请实际试说一句。离线时将模型包解压到 `/var/lib/voicekit/.cache/models/asr/`，确保 voicekit 账号可读。

本地模式由 `go2-agent-asr.service` 监听 127.0.0.1 的 8063 端口。服务就绪后才启动语音和核心，端口被占用时启动失败。用 `journalctl -u go2-agent-asr.service -b` 核对 `core_ids`，SMT 模式下还可查看编码器 EP。使用外部服务时，在 `models set asr qwen3-asr` 后给出 `--endpoint` 和完整的 Chat Completions URL，按需加 `--server-model`，由对方管理进程和绑核。录音会发送给该服务，只配置可信地址。

### K3 资源配置

Go2 要求系统包 `spacemit-onnxruntime >= 2.0.8`，建议使用 `2.0.8+20261215` 或更新版本。旧包 `2.0.7+2` 的 Laya 输出曾与 CPU 参考结果不一致。`check` 和启动前检查用 `dpkg-query` 核对已安装版本，不使用临时动态库路径。

交互服务默认使用 CPU 6、7。首次安装给 VoiceKit 的 ASR 和 TTS 配置两线程和 `a100_cores = [4, 5]`（Linux CPU 12、13），采集回调请求 FIFO 优先级 5。Intent 默认两线程，使用 CPU 14、15。保留已有设备配置时，请核对相应字段。需要调整单元时使用 `systemctl edit go2-agent-voice.service` 等 drop-in，避免直接修改生成文件。可用 `systemctl show go2-agent-voice.service -p CPUAffinity -p LimitRTPRIO` 核对服务属性。实际线程位置和调度策略还需在采集、推理运行时用 `ps -L -o tid,psr,cls,rtprio,comm -p <PID>` 核对。

## 服务分工

| 由谁负责 | 接口和配置 |
| --- | --- |
| Omni Agent | 通过 [robot.toml](config/robot.toml) 选择语音服务、快脑白名单、视觉模型和现场任务。作为客户端连接本体套接字。 |
| 本目录 | 读取 [body.json](config/body.json)，提供动作、地点标定、导航和拍照能力，管理控制权、租约、速度闸门和停止锁存。 |
| 独立运行的服务 | Go2 负责运控和遥控切档。VSLAM 提供定位，PCT 和 SCAN 负责全局与局部规划，快照节点消费相机左目帧。语音和模型由各自服务负责。 |

## 在开发机上验证

使用装有 `spacemit-omni-agent[conformance,vision]` 的 Python 3.11 或更高版本。测试需要提供 `--strict` 的版本及其内置契约。
在本目录执行以下命令。测试进程只用临时套接字、假 Go2 和模拟传感器，不需要 ROS、模型或机器人。

```bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
# 文字前进和叫停，再通过本机模拟模型接口完成四站导航和拍照
python3 -B -m unittest discover -s tests -p test_interaction.py -v
# 完整回归，包含 body/1 的 33 项严格契约测试
python3 -B -m unittest discover -s tests -v
```

测试配置在 [tests/conformance](tests/conformance)。只有测试进程能使用假驱动和测试口。
正式入口不提供离线清除锁存的命令。

### SDK 持续集成

[test.yaml](../../test.yaml) 在 PR 和定时检查中分别运行原有运控回归和 `go2-omni-agent-regression`。
后者在临时 Python 虚拟环境中安装同一 SDK 工作区的 Omni Agent 及 `conformance`、`vision` 依赖，
运行上述完整回归。安装依赖需要可用的 Python 包源，测试期间使用模拟设备和本机模型接口。

SDK 应同步 Python 版 `omni-agent` 项目。测试优先使用 `components/omni_agent`，
迁移前的清单可使用 `application/native/omni_agent`。两处都缺少 `pyproject.toml` 时该项检查失败。
`go2-software-regression` 去掉目标里的 Agent 和跟随，只编译运控，不需要安装 Omni Agent。

## 在 K3 上用 colcon 单独重编 Go2 和消息包

完整 SDK 构建由目标配置选择 Agent，无需额外设置。若 SDK 组件已安装到 `output/staging`，可在 SDK 根目录重编两个 ROS 包。先确认已有 `middleware/ros2/mpp_msgs` 源码，以及 `mpp`、`libjpeg-dev` 和 `pkg-config`。

```bash
source /opt/ros/humble/setup.bash
GO2_INSTALL_AGENT=ON MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 \
  colcon build --paths middleware/ros2/mpp_msgs application/ros2/unitree-go2 \
  --packages-up-to unitree_go2 --merge-install --install-base "$PWD/output/staging" \
  --build-base output/build/ros2/go2-agent --cmake-force-configure \
  --cmake-args "-DCMAKE_PREFIX_PATH=$PWD/output/staging"
```

`colcon` 在运行 CMake 之前读取 `package.xml`。命令前的 `GO2_INSTALL_AGENT=ON` 让它先构建 `mpp_msgs`，再构建带快照的 Go2。仅传 `-DGO2_INSTALL_AGENT=ON` 时，CMake 需要能找到已安装的 `mpp_msgs`。

## 单独集成适配器

先由现场操作员确认机器人已趴稳、独立停止手段有效，再安排切换。保留原配置和状态备份。
停用上一套本体适配器和旧大脑，避免同时发布 AI 速度或争用语音控制权。继续使用原来的运控、导航、定位和相机服务。

1. 将本目录作为只读代码交付给本机，使用能导入现有 ROS 2 环境和 `unitree_go2.srv.SetMode` 的系统 Python。
   在 SDK 工作区可先加载已有的 `output/staging/setup.bash`。不需要编译本目录，运行时也不导入 Omni Agent。
2. 由整机集成方准备专用非特权用户和同名主组 `unitree-go2-agent`。本体进程用该用户运行。
   Omni Agent 的核心加入本体访问组，操作员入口默认只允许 root。慢脑直接读取 JPEG，需单独赋予目录读取权限。
3. 复制两份配置到现场目录。不要把密钥、机器编号或标定坐标提交到仓库。

| 路径 | 属主与权限 | 用途 |
| --- | --- | --- |
| `/etc/unitree-go2-agent/body.json` | root 拥有，服务用户可读 | 现场本体配置 |
| `/run/unitree-go2-agent` | 本体用户，组 `omni-agent`，2750，每次开机重建 | `body.sock` 0660，组 `unitree-go2-agent`。操作员入口 0600 |
| `/run/unitree-go2-agent/frames` | 本体用户，组 `omni-agent`，2750 | 帧文件继承目录组，0640 |
| `/var/lib/unitree-go2-agent` | 本体用户，0700，持久保存 | `latch.json`、`places.json` 和实例锁 |
| `/etc/omni-agent/robot.toml` | 按 Omni Agent 安装要求 | 对话、模型和现场技能 |
| `/etc/omni-agent/secrets.env` | 由管理员保管 | `LLM_API_KEY`，由慢脑读取 |

使用 deb 的设备可以在两个用户都就绪后，手动安装[目录权限示例](config/tmpfiles.d/unitree-go2-agent.conf)。
这两条命令只准备目录，不启动进程。

```bash
sudo install -m 0644 config/tmpfiles.d/unitree-go2-agent.conf /etc/tmpfiles.d/
sudo systemd-tmpfiles --create /etc/tmpfiles.d/unitree-go2-agent.conf
```

单独使用 wheel 时，把示例中的 `omni-agent` 组改成两个大脑进程所在的实际组。

### 对齐现场接口

- 按 `/go2/status` 的 `robot` 和 `ros_domain_id` 填写 `go2_robot`、`ros_domain_id`，按导航实际地图填写 `navigation.map`。
  示例的占位值会阻止本体启动。更换地图后先核对或重新标定地点。
- 导航选 `pct`，读取 `/navigation/global_route_status`、`/navigation/localization_state`、`/navigation/map_to_odom`、
  `/planning/body_odom` 和 `/navigation/cmd_vel`，向 `/move_base_simple/goal` 发送目标。不接导航时将整个 `navigation` 换成 `{"backend":"none"}`。
- 升级时优先把导航的 `cmd_vel_topic` 改为 `/navigation/cmd_vel`。旧服务若固定发布到 `/cmd_vel`，必须显式设置 `navigation.topics.velocity` 为 `/cmd_vel`，保持底盘导航档关闭。适配器只订阅一个速度源。
- 相机选 `snapshot`，调用已有的 `std_srvs/srv/Trigger` 快照服务。按现场值校对 `camera.service` 和可选的 `camera.ros_domain_id`。
  响应要提供 `front` 的 JPEG，格式见 [parse_reply](src/go2_runtime/camera/snapshot.py)。适配器不直接打开相机。节点启动与服务检查见[验证快照](#验证快照)。
  没有快照服务时将整个 `camera` 换成 `{"backend":"none"}`，并从交互配置去掉依赖照片的技能。
- `[runtime]` 只填 `socket` 和 `group`，必须与本体的 `socket` 和 `socket_group` 一致。不要指定 `template` 或 `runtime.name`。
  按现场填写模型地址、名称、上下文窗口、唤醒词和真实停止来源。视觉任务需要支持图像输入的模型。
- 默认使用设备模式的 VoiceKit，控制角色授予 `omni-agent`。默认判断服务通过 `model_id` 逐文件核验 `model_dir`。目录和清单必须对应，校验失败拒绝启动。
- 独立集成时可更换语音服务或判断插件。只在独立配置里使用 `direct`、外部套接字或其他模型，整机工具会校验随包提供的配置约定。

### 校验和启动

在配置和权限准备完成后先校验。检查只验证静态配置与依赖，无法证明硬件停止、ROS 通信或导航接管有效。

```bash
# 在本目录、使用本体账号和已加载 ROS 的环境
./run.sh check /etc/unitree-go2-agent/body.json
# 使用已安装的 Omni Agent，按其要求配置模型密钥
omni-agent check --config /etc/omni-agent/robot.toml
```

现场获准联调后，单独在前台启动适配器。它不会启动其他服务。

```bash
./run.sh run /etc/unitree-go2-agent/body.json
```

在另一终端由操作员查看状态。首次启动、异常退出或锁存记录损坏时默认锁定。
先检查故障、实际静止和独立停止手段，再由操作员决定是否执行 `sudo ./run.sh ctl unlock`。
解锁不授予 AI 控制权，必须由现场操作员明确交接。

```bash
sudo ./run.sh ctl status
sudo ./run.sh ctl place list
# 遥控到目标位置，朝向要观察的位置，待定位稳定并完全停稳后标记
sudo ./run.sh ctl place add 会议室A
```

配置中的会议室A、会议室B、会议室C、会议室D 是示例名称。请在自己的地图上逐个标定，并将技能步骤和 `face_on_arrival` 同步改为实际地点名。只有列入 `face_on_arrival` 的地点会在到达后转向标记时的朝向。
现场已有地名表时，核对地图名、坐标系、地名和朝向，保留原文件，迁入新目录的 `places.json` 或配置 `navigation.places_file`。
不要复制旧的解锁状态。

使用 Omni Agent 的 deb 时，由管理员运行 `omni-agent enable` 配置服务和核心的附加组，核对后单独启动 `omni-agent.target`。
使用 wheel 时，在拥有套接字和帧目录访问权限的环境分别运行 `omni-agent run core` 和 `omni-agent run planner`。
选择文字交互时，在 TOML 顶层写 `interaction = "text"`，移除 `robot.wake_word` 和整个 `[plugins.voice]`。
先核实独立停止来源，再通过 `omni-agent chat` 操作。

## 交互和接管验收

1. 先核实遥控接管、物理停止、语音打断、失联和锁存。对照 `ctl status` 检查所有权和故障。未确认停止时不得继续发动作。
2. 在受控空场地验证短距离行走、转向、取消和接管。AI 档和导航档共用平地步态 `walk`，通过 `ai_agent_enabled` 和 `navigation_enabled` 区分速度来源。
   旧版控制器也可能报告 `supermimic_rough`、`free_walk` 或 `b_v2_stand`。步幅里程需要按实际步态复测，沿用的 `GO2_STRIDE_SCALE` 不能代替实测。
   横移未指定距离时默认 1 米，例如“往左挪一点”。“向右平移半米”按 0.5 米执行。横移距离按下发速度估算，无法核验实际位移。
3. 验证 PCT 到点、转向、定位掉线和抢占。检查快照能被模型读取后，再验证“找会议室”。每站 `look: true`，最后留在路线的最后一站。
   `planner.context.keep_frames = 4` 让汇报时仍可看到四站的照片。若新增观察点，请同时核对图像数量和模型上下文预算。
   如需回程顺路拍照，先标好“起点”和“转角”，将返程步骤写成去起点并带 `look_near: "转角"`，进入 1 米时取图。
   继续已挂起任务使用 `resume: true`。远程通知没有发送服务，当前只在对话中汇报。

**停止边界**　只有明确交接、AI 档有效且导航档关闭时才转发速度。常规动作经 `/cmd_vel_ai` 和 `/go2/set_mode`，人员跟随经 `/go2/person_follow/agent`。跟随速度先经过同一安全闸门，再由运控核对会话和原始观测时间。速度超过 250 毫秒没有更新就归零，适配器断联 1 秒则结束跟随并关闭相机。重新进入 AI 档不会恢复旧跟随。
适配器要求独占目标发布，等回执后才跟随。取消时用当前 `odom` 位姿替换本次已确认的目标。若起终点在同一栅格，`ctl place list` 可能显示“原地目标回执 failed”。请核对 `request_id` 递增、旧路径清空及机身停稳。普通目标的 `failed` 仍表示规划失败。
检测到其他目标发布者或编号异常会放弃跟随。DDS 发现和回执都有延迟，无法排除同时发目标的竞争。联调时请关闭其他目标发布者。

Go2 的导航档会直接使用 `/cmd_vel`，终端工具也能通过 `/cmd_vel_direct` 和 `/go2/set_mode` 绕开本进程。
停止锁存只约束该适配器。切档前确认旧路线已清理、没有其他控制程序在发指令，始终保留独立的现场停止手段。
退出时先停止 Omni Agent，确认动作和导航已停，再向适配器发送 SIGTERM 或按 Ctrl+C。
