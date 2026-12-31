# Go2 语音控制指南

[首次安装](#首次安装) · [日常启动](#日常启动) · [语音试用](#验证语音) · [人员跟随](#人员跟随) · [切换模型](#切换模型) · [大模型 API](#接入大模型) · [地点导航](#标定地点和语音导航) · [排障](#常见问题)

| 想做什么 | 需要准备 |
| --- | --- |
| 唤醒、前进、转向、坐下 | K3 本地语音，免 API 密钥 |
| 说“跟着我” | 已标定的双目相机，免地图和 API 密钥 |
| 对话、多步任务 | 大模型 API |
| 标记地点 | 双目相机、IMU、标定和已定位的场地地图，免 API 密钥 |
| 说“去前台” | 在上述基础上启用大模型 API、PCT 导航并标记前台，无需视觉大模型或拍照服务 |

> **先确认遥控器能独立制动。** 在空旷平地操作，保持遥控器在线。按默认 [SBUS 映射](usage.md#55-遥控器)，紧急时将 H 置高并按 D。不要依赖语音或停止服务来紧急制动。

## 首次安装

在联网的 K3（Bianbu）上准备麦克风、扬声器、遥控器，以及 Git、repo、Python 3.11+、ROS 2 Humble 和 [Go2 软件依赖](usage.md#32-软件依赖)。构建还需要 `spacemit-onnxruntime` ≥ 2.0.8、`mpp`、`libjpeg-dev` 和 `pkg-config`。

在空目录中用 Bash 编译。Go2 目标包含运控、定位、导航、快照、双目跟随和 Agent。首次构建需下载模型和 WebRTC 网关依赖（Go 1.26.3 或更高版本）。`m -C` 会跳过 ROS 2 包。允许 SDK 自动安装缺少的系统依赖时，可用 `AUTO_INSTALL_DEPS=yes m -j2`。

```bash
mkdir -p ~/spacemit_robot
cd ~/spacemit_robot
repo init -u https://github.com/spacemit-robotics/manifest.git -b main -g go2-agent
repo sync -j4
source build/envsetup.sh
lunch k3-com260-unitree-go2
m -j2
```

先完成[本机配置与关节标定](usage.md#4-本机配置与标定)，核对 `/etc/unitree-go2/robot.yaml` 中的机器人 ID 和 ROS 域。首次安装建议先用本地语音，后续可改配置接入模型和导航。

```bash
cd ~/spacemit_robot
sudo output/rootfs/bin/go2-agent install --fast-only
cd /opt/unitree-go2-agent
sudo bin/go2-agent check --prepare-audio
```

首次检查会下载并加载语音模型，请等命令成功结束。同版本已安装时跳过 `install`。重新编译后，已有设备请按[升级流程](../integrations/omni_agent/README.md#升级已安装的程序)更新 `/opt/unitree-go2-agent`。

默认使用 SenseVoice。首次安装也可加 `--asr qwen3-asr --backend gguf`。旧版 SMT 设备将 `gguf` 换为 `smt`。[如何选择后端](../integrations/omni_agent/README.md#qwen3-asr)

## 日常启动

**运控**。启动前摆好 [Pose A](usage.md#43-启动姿态-pose-a)，摇杆、G、H 回中，关闭 AI 和导航档。运控自启时需在上电前摆好。仅在确认运控未运行时执行以下命令，并保持终端打开。

```bash
cd ~/spacemit_robot
sudo bash application/ros2/unitree-go2/scripts/start-go2.sh
```

**交互服务**。关节检查通过后另开终端。若 `bin/go2-agent status` 显示服务已运行，跳过 `start`。避免同时运行独立的 VoiceKit 或 Omni Agent。

```bash
cd /opt/unitree-go2-agent
sudo bin/go2-agent start
bin/go2-agent status
```

`voice`、`judge`、`body`、`core` 应为 `active`。使用本地 Qwen3-ASR 时还应看到 `asr active`，接入大模型后应看到 `planner active`。

## 验证语音

保持静止，遥控器持有控制权，首次试用保留停止锁存。说“小进小进”，听见“我在”后说“退下”，应听见“好的”。**“退下”只结束对话。要请求停止动作，请说“停下”或“别动”。**

## 交接控制权

清空行走路径，确认没有其他程序发运动指令。用遥控器让机器狗站稳，摇杆、G、H 回中。

```bash
cd /opt/unitree-go2-agent/share/unitree_go2/omni_agent
sudo ./run.sh ctl status
```

1. 确认实际静止，`stopped`、`ready` 为 `true`，`issues` 为空。
2. 若 `latch.latched` 为 `true`，查明并排除原因、确认遥控可停后，现场操作员才可执行 `sudo ./run.sh ctl unlock`。
3. 选 **AI 档（第 6 档）**。B 暗、F 中、E 高、H 中，按 C 确认。保持导航档关闭，导航档会绕过 Agent 的停止锁存。
4. 再查 `ctl status`。确认 `latch.latched` 为 `false`，`owned`、`ready`、`motion_ready` 均为 `true`，`blockers` 为空。

唤醒后说“往前走半米”，停稳后再试“左转三十度”“坐下”或“站起来”。横移距离为估算值，“往左挪一点”默认移动 **1 米**，建议说清“向左平移半米”。

## 人员跟随

按[双目跟随](usage.md#双目跟随可选)准备相机和标定文件。模型已随 SDK 构建准备好，无需单独编译跟随。运控默认读取运行账号的 `$HOME/camera.json`。若配置在当前用户的 `~/spacemit_vslam/config/`，可用以下命令替换[日常启动](#日常启动)里的运控命令。

```bash
sudo env GO2_PERSON_FOLLOW_NAVIGATION_ROOT="$HOME/spacemit_vslam/config" bash application/ros2/unitree-go2/scripts/start-go2.sh
```

1. 先退出导航档并结束占用双目的导航或预览程序。完成上面的控制权交接，保持 AI 档。
2. 前后留出空间，说“小进小进，跟着我”。回答“好的”后就会开始，不再确认。相机和模型加载约需 10 秒，锁定目标后才会移动。跟随沿用原生选人逻辑，丢失后可能跟上其他人，靠得太近时可能后退。
3. 再次唤醒即停下，也可说“小进小进，别跟了”。语音退出后仍在 AI 档。遥控接管会结束 Agent 跟随，切回 AI 档不会自动恢复。单次跟随最长 30 分钟，到时自己停下。
4. 没能开始时会说“这件事没办成”。接了大模型可以直接问原因，也可查看运控日志。

希望每次都先确认，在 `body.json` 写 `"follow": {"risk_class": "elevated"}`。确认由大模型完成，不接大模型时不能语音开启。

升级保留已有配置。将[配置模板](../integrations/omni_agent/config/robot.toml)的 `[core.fast.phrases]` 一段合入 `/etc/omni-agent/robot.toml`，停稳后重启交互服务。

## 结束使用

遥控接管并停稳，确认 `ctl status` 显示 `owned` 为 `false`，再停止交互服务。

```bash
cd /opt/unitree-go2-agent
sudo bin/go2-agent stop
```

运控仍在运行。手动启动的运控，先让机器狗蹲下，再回原终端按 `Ctrl+C`。验证手动启停后，可用 `sudo bin/go2-agent enable` 开启交互服务自启，`sudo bin/go2-agent disable` 取消，下次开机生效。

## 切换模型

旧版没有 `models` 命令时，先[升级一次](../integrations/omni_agent/README.md#升级已安装的程序)。切换已支持的模型无需重新编译，首次使用可能需要联网下载权重。

```bash
cd /opt/unitree-go2-agent
sudo bin/go2-agent models list
```

识别和合成可以一起换。用本地 Qwen3-ASR 时，先用 `dpkg-query -W llama.cpp-tools-spacemit` 查版本，按下表选一行。其他版本见[后端要求](../integrations/omni_agent/README.md#qwen3-asr)。

| 语音模型 | 切换命令 |
| --- | --- |
| Qwen3-ASR 识别（原版 `0.2.5`） | `sudo bin/go2-agent models set asr qwen3-asr --backend smt` |
| Qwen3-ASR 识别（`0.2.5+20261202`、`0.2.6+20261215`） | `sudo bin/go2-agent models set asr qwen3-asr --backend gguf` |
| SenseVoice 识别（默认） | `sudo bin/go2-agent models set asr sensevoice` |
| Kokoro 中文合成 | `sudo bin/go2-agent models set tts kokoro_zh --voice zf_001` |
| Matcha 中英混读 | `sudo bin/go2-agent models set tts matcha_zh_en` |

`set` 只暂存，报错时无需停服。用 `sudo bin/go2-agent models list` 核对 `pending` 项。`apply` 会应用整批修改，`sudo bin/go2-agent models discard` 可全部取消。

确认遥控已接管、机器狗停稳、AI 和导航档关闭，遥控能独立停机。停止交互期间语音停机不可用。逐行执行，成功后再执行下一行。首次启动前或已停服时跳过 `stop`。

```bash
sudo bin/go2-agent stop
sudo bin/go2-agent models apply
sudo bin/go2-agent start
bin/go2-agent status
```

启动后[试说一句](#验证语音)。要恢复上一整版配置，停服后执行 `sudo bin/go2-agent models rollback`，成功后手动启动。另见[唤醒、声纹、大模型和离线准备](../integrations/omni_agent/README.md#切换设备模型)。

## 接入大模型

先[停止交互服务](#结束使用)。在 `/etc/omni-agent/robot.toml` 添加或修改以下段落，填入兼容 OpenAI Chat Completions、支持流式输出和工具调用的服务参数。

```toml
[planner.model]
base_url = "http://127.0.0.1:8000/v1"
model = "your-model-name"
context_window = 32768
vision = false
```

`127.0.0.1` 指 K3 本机，程序会自动追加 `/chat/completions`。云端请用 HTTPS，确认允许发送对话和地名。看图还需图像模型、`vision = true` 和[快照服务](../integrations/omni_agent/README.md#验证快照)。

在下面打开的编辑器中填写 `LLM_API_KEY=实际密钥`，密钥不能为空。不要把密钥写进 TOML 或命令历史。

```bash
sudo touch /etc/omni-agent/secrets.env
sudo chown root:root /etc/omni-agent/secrets.env
sudo chmod 600 /etc/omni-agent/secrets.env
sudoedit /etc/omni-agent/secrets.env
```

`--probe-planner` 会发送一条测试消息，可能计费。通过后按[日常启动](#日常启动)启动交互服务，保持遥控器控制，唤醒后问“你叫什么名字”。

```bash
cd /opt/unitree-go2-agent
sudo bin/go2-agent check --probe-planner
```

## 标定地点和语音导航

Go2 目标已编入导航。新设备按[启动地图导航](../integrations/omni_agent/README.md#启动地图导航)准备模型、相机标定和地图。用遥控器让狗站稳，关闭 AI 和导航档，再单独启动 `saved_map`。只运行 `local` 无法按地名导航。

通过[网页管理地图](usage.md#59-web-服务与地图可选)时，已配置 PCT 的设备可停服后在第 7 页点“地图管理”中的“选用”。网页会更新 `body.json` 的地图标识和地点表路径，保留其他配置。预览地图不会切换地点表。

导入地图时，每个地图目录应使用唯一的地图标识。若多个可导航目录共用同一标识，或该标识已关联其他目录，网页会拒绝关联地点表。

手动配置时，[停止交互服务](#结束使用)后，替换 `/etc/unitree-go2-agent/body.json` 中的 `navigation`。把 `office-1f` 换成现场地图标识。这个字段只绑定地名表，地图由导航进程加载。`face_on_arrival` 中的地点到达后会转向标定朝向。

```json
{
  "navigation": {
    "backend": "pct",
    "map": "office-1f",
    "face_on_arrival": ["前台"]
  }
}
```

手动修改 `body.json` 后，如果使用网页管理，先确认导航、录制和建图均已结束，再执行 `sudo systemctl restart go2-web-services.service` 重新加载配置。到第 7 页“地图管理”核对已选地图。通过网页选用地图无需重启。

在 `/opt/unitree-go2-agent` 执行 `sudo bin/go2-agent check`，通过后[启动服务](#日常启动)。标定时保留遥控权，无需解锁或切 AI 档。

```bash
cd /opt/unitree-go2-agent/share/unitree_go2/omni_agent
sudo ./run.sh ctl place list
```

核对地图与现场一致、定位为 `LOCALIZED`、位姿可信且持续更新。首次启动规划器应能看到 `idle` 和 `request_id=0`。用遥控器带狗到每个地点，朝向目标方向，停稳至少 2 秒后分别标记。

| 操作 | 命令 |
| --- | --- |
| 在起点标记 | `sudo ./run.sh ctl place add 起点` |
| 到前台后标记 | `sudo ./run.sh ctl place add 前台` |
| 核对坐标、朝向和直线距离 | `sudo ./run.sh ctl place list` |
| 删除前台（按需） | `sudo ./run.sh ctl place rm 前台` |

同一地图内重标同名地点会覆盖旧位置，修改后无需重启。地点表默认使用 `/var/lib/unitree-go2-agent/places.json`。网页选用新地图后，独立的地点表路径由 `navigation.places_file` 指定，地图与路径的对应关系保存在板端 `/etc/unitree-go2-agent/web-places.json`。备份时保留各图的地点表和关联文件。手动换图时也要同步切换地点表。

**试走**。配好[大模型 API](#接入大模型)，遥控回到起点附近，确认路线空旷、定位稳定、旧目标已清除且没有其他程序发目标。按[交接控制权](#交接控制权)切到 AI 档，唤醒后说“去前台”。到达并停稳后，可再次唤醒说“去起点”。

## 常见问题

| 现象 | 先检查 |
| --- | --- |
| 启动失败 | `sudo journalctl -u go2-agent-preflight.service -b -n 60` |
| 本地 Qwen3-ASR 启动失败 | `sudo journalctl -u go2-agent-asr.service -b -n 60` |
| 唤醒无声或不回应 | 检查 `/etc/voicekit/voicekit.json` 的声卡、`audio.wake_ack` 和 `omni-agent` 的 `controller` 授权 |
| 能说话但不动 | 查看 `ctl status` 的 `issues`、`blockers` 和锁存原因，不要反复解锁 |
| 能走但不能去前台 | 检查 `planner`、`ctl place list`、AI 档和导航的 `/navigation/cmd_vel` 输出 |
