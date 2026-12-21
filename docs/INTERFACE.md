# X1 标准接口映射

## 控制输入

| 标准输入 | X1 私有输出 | 类型 |
| --- | --- | --- |
| `/action/joint_states` | `/io_teleop/joint_cmd` | `sensor_msgs/msg/JointState` |
| `/action/base/command` | 底盘 Redis 桥 | `std_msgs/msg/Float64MultiArray` |
| `/action/left_hand/joint_states` | 左 OmniHand 驱动（10 物理手指关节连续值 + `gripper_bin`） | `sensor_msgs/msg/JointState` |
| `/action/right_hand/joint_states` | 右 OmniHand 驱动（10 物理手指关节连续值 + `gripper_bin`） | `sensor_msgs/msg/JointState` |

关节命令是专用平滑节点唯一拥有的 X1 私有输出。控制适配器不会转发机械臂关节命令；它与相机适配器分属独立进程，图像回调不会阻塞关节反馈、手指或底盘。关节反馈使用 Reliable + `KEEP_LAST(1)`，兼容 IK 订阅者且不积压旧帧。

## 状态输出

| X1 私有输入 | 标准输出 | 类型 |
| --- | --- | --- |
| `/io_teleop/joint_states` | `/observation/joint_states` | `sensor_msgs/msg/JointState` |
| OmniHand 驱动 | `/observation/hands/joint_states` | `sensor_msgs/msg/JointState` |
| 中间件 VR 输入 | `/observation/hands/triggers` | `geometry_msgs/msg/PoseArray` |
| 底盘 Redis 桥 | `/status/base` | `std_msgs/msg/String` |
| `/io_teleop/camera_head/color[/compressed]` | `/observation/cameras/head/color/compressed` | `sensor_msgs/msg/CompressedImage` |
| `/io_teleop/camera_head/depth` | `/observation/cameras/head/depth/compressed` | `sensor_msgs/msg/CompressedImage` |
| `/cameras/eye/param` | `/observation/cameras/head/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `/observation/joint_states` + 头部配置 | `/observation/cameras/head/extrinsics` | `geometry_msgs/msg/TransformStamped` |
| D405 `{left,right}` 驱动 | `/observation/cameras/{left,right}_wrist/color/compressed` | `sensor_msgs/msg/CompressedImage` |
| D405 `{left,right}` 驱动 | `/observation/cameras/{left,right}_wrist/depth/compressed` | `sensor_msgs/msg/CompressedImage` |
| D405 `{left,right}` 驱动 | `/observation/cameras/{left,right}_wrist/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `/observation/joint_states` + 手眼配置 | `/observation/cameras/{left,right}_wrist/extrinsics` | `geometry_msgs/msg/TransformStamped` |

底盘和 OmniHand 驱动直接使用标准接口，不再经过控制适配器二次转发。相机适配器只转发 `CompressedImage`，不订阅 raw `sensor_msgs/Image`，也不在 Python 中进行 JPEG 编码。

### X1L 头部相机外参

`/observation/cameras/head/extrinsics` 的父帧是 `base_link`，子帧是 `eye_rgb_optical`，与头部彩色图、对齐深度图及 `CameraInfo` 一致。变换将光学坐标中的点映射到基座坐标，时间戳取自同一帧关节反馈。

X1L 的 URDF 末端 `TBXJ_Link` 的 X 轴向左，Y 轴向上，Z 轴向前。发布端在正运动学结果右侧乘以 `head_to_depth_optical_xyz_rpy` 配置的安装变换。当前配置绕相机自身 Z 轴旋转 π，使 X 向右、Y 向下，光轴和原点保持不变。此项只校正轴向，RGB 光心偏移需另行标定。

读取旧录包时，先核对机型、子帧和实际旋转。已是光学坐标的外参无需再旋转。X1 的 `camera_head` 和两腕外参各自沿用原有安装定义。
