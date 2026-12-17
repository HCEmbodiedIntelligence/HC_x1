# HC_X1 · X1L 分支

本分支的 `start.sh` 面向 X1L，默认加载 `hardware_x1l.yaml`。X1L 的腰部有四轴，使用 JointDriver 的 `body_flex` 和 `body_twist` 通道。原版 X1 用 `hardware.yaml`，腰部只有三轴，使用 `waist_move`。两者的关节名、回零位置和控制协议不同。

硬件侧提供 `/action`、`/observation`、`/control` 和 `/status` 接口，包含 ROS 包和 aarch64 厂商运行库。腰部和底盘依赖机器人本机的 Redis 和硬件服务。

## 目录

```text
HC_X1/
├── hc_x1/                 # 独立控制/相机适配与 100 Hz 关节命令执行器
├── config/                # X1 和 X1L 的备用 Python 平滑参数
├── src/                   # ROS 2 驱动与消息包
├── vendor/                # Marvin、OmniHand、相机 aarch64 SDK
├── docs/                  # 接口和部署文档
├── build.sh
├── start.sh
└── check.sh
```

## 离线检查

以下命令仅检查脚本语法和配置逻辑，不连接设备或启动 ROS 节点。

```bash
cd ~/HC_X1
for script in start.sh check.sh scripts/x1l_ros_env.sh; do bash -n "$script" || exit 1; done
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=215 /usr/bin/python3 -m pytest -q tests/test_launch_config.py tests/test_yaml_inheritance.py
```

## 构建与启动

在 X1L Jetson 上用 `./build.sh` 构建。**默认启动会使能控制，且 X1L 默认配置启用启动回零。** 真机启动前应确认设备、运行区域和急停状态。下方控制开关可单独禁用各组输出。

`./start.sh` 和只读的 `./check.sh` 共用 `scripts/x1l_ros_env.sh`。默认主控域为 **0**，使用 Fast DDS。两个脚本忽略继承的 `ROS_DOMAIN_ID` 和 `RMW_IMPLEMENTATION`，以免误用相机域。若部署要求使用其他主控域，在两个终端设置相同的 `HC_X1_ROS_DOMAIN_ID`，例如 `export HC_X1_ROS_DOMAIN_ID=13`。可用 `HC_X1_RMW_IMPLEMENTATION` 显式指定 RMW。相机域由 `HC_X1L_CAMERA_DOMAIN_ID` 指定，默认 21，启用相机时须与主控域不同。

`./check.sh` 检查标准关节、底盘和双手话题的发布者或订阅者数量。主动关闭某个设备时，对应话题可能显示缺失。

### 设备与控制开关

设备开关决定是否启动相应接口。控制开关关闭时保留反馈，但禁止该组下发命令、
启动回零和手动复位回零。机械臂只读时也不会切换该侧控制模式。

| 参数 | 效果 |
| --- | --- |
| `arms:=false` | 不连接 Marvin 双臂，仅保留其他已启用设备 |
| `arms_control:=false` | 双臂只读，保留 14 关节反馈 |
| `left_arm_control:=false` | 左臂只读，右臂仍可控制 |
| `right_arm_control:=false` | 右臂只读，左臂仍可控制 |
| `waist:=false` | 不连接腰部 Redis，不发布腰部关节 |
| `waist_control:=false` | 腰部只读，禁止两个腰部通道下发运动命令 |
| `chassis:=false` | 不启动底盘桥接 |
| `chassis_control:=false` | 底盘只读，只发布 `agvState`，不写 `taskGroupCmd` |
| `hands:=false` | 不启动 OmniHand 灵巧手桥接 |
| `hands_control:=false` | 双手只读 |
| `camera:=false` | 不启动相机压缩和转发 |
| `head_camera:=false` | 不启动头部相机 |
| `wrist_cameras:=false` | 关闭腕部相机压缩节点 |

以下示例保留设备反馈并关闭各运动组的控制，执行后会连接真机。

```bash
./start.sh arms_control:=false waist_control:=false chassis_control:=false hands_control:=false
```

可随时运行 `./start.sh --help` 查看支持的参数，即使另一个 HC_X1 实例正在运行。

`start.sh` 会在前台等待双臂初始化、启动回零（启用时）和标准关节接口就绪，
通过后才打印“HC_X1L 已启动”。若控制模式验证失败，会直接打印原始
`A/B(ERR, State, ImpType)` 错误、详细日志路径，以非零状态退出并清理本次启动的进程。
即使驱动节点仍存活，也不会把双臂连接失败视为启动成功。
等待上限默认 60 秒，可通过 `HC_X1_STARTUP_TIMEOUT_SEC` 调整（最大 600 秒）。
`arms:=false`、`waist:=false` 和配置中的腰部禁用会相应调整反馈检查。
启动检查只读取日志和 ROS 状态。驱动自身的回零行为仍由控制开关和硬件配置决定。

中间件可与驱动部署在不同机器，两端实际主控域必须一致。跨机时还需允许 DDS 在目标网络通信。

## 控制链路

| 关节平滑后端 | 消息路径 |
| --- | --- |
| 默认 C++ | `/action/joint_states` → Marvin 驱动内置的 100 Hz 平滑器 |
| 备用 Python | `/action/joint_states` → Python 平滑器 → `/control/joint_cmd` → 关闭内置平滑的 Marvin 驱动 |

启动器在准备硬件前解析 `hardware_config:=...` 或已安装的默认配置。配置中 `command_smoothing.enabled: false` 或显式指定 `HC_X1_FORCE_PYTHON_SMOOTHER=1` 时使用 Python。强制切换时，启动器在本次日志目录生成继承原配置的 YAML，仅关闭内置平滑。驱动和启动检查读取同一份生效配置，原始文件保持不变。

Python 平滑器按 `robot_name` 选择 `config/x1l_hardware.yaml` 或 `config/x1_hardware.yaml`，并校验腰部关节组。相机压缩和跨域转发由独立进程执行。

## 仅适用于原版 X1 的旧工具

`tools/redis_move_waist.py` 使用原版 X1 的三轴腰部协议。**请勿用于 X1L。**
