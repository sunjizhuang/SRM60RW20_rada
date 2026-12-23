# SRM60RW20 雷达 ROS 2 服务包调试命令手册

> **适用环境**：RK3588 / LPA3588 · Ubuntu 24.04 (noble) · ROS 2 Jazzy
> **数据话题**：`/radar/points`（`sensor_msgs/msg/PointCloud2`）
> **节点名称**：`/radar_node`

---

## 0. 使用前准备

**每个新终端都要先加载环境**（`~` 在 root 下会展开成 `/root`，若失败请改用绝对路径 `/home/neardi/...`）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/SRM60RW20_rada/project/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0
```

---

## 目录

| 部分 | 内容 |
| --- | --- |
| [第一部分](#第一部分命令用途说明) | 命令用途说明（按场景分类） |
| [第二部分](#第二部分实测示例与回显) | 实测示例与回显 |
| [第三部分](#第三部分当前实测结论) | 当前实测结论 |
| [第四部分](#第四部分常见问题) | 常见问题 |

---

## 第一部分：命令用途说明

### 一、节点与包检查

| 命令 | 用途 |
| --- | --- |
| `ros2 node list` | 列出当前运行的节点，确认 `/radar_node` 是否启动 |
| `ros2 node info /radar_node` | 查看节点的发布者、订阅者、服务接口 |
| `ros2 pkg list \| grep srm60` | 确认 `srm60_radar` 包已安装 |
| `ros2 pkg executables srm60_radar` | 查看包内可执行程序 |
| `ros2 pkg prefix srm60_radar` | 查看包安装路径 |
| `ros2 launch srm60_radar radar.launch.py` | 通过 launch 启动雷达节点 |

### 二、话题与点云检查

| 命令 | 用途 |
| --- | --- |
| `ros2 topic list` | 列出所有话题 |
| `ros2 topic info /radar/points -v` | 查看消息类型、发布者数量、QoS |
| `ros2 topic hz /radar/points` | 查看点云发布频率 |
| `ros2 topic bw /radar/points` | 查看带宽与消息大小 |
| `ros2 interface show sensor_msgs/msg/PointCloud2` | 查看 PointCloud2 标准字段 |
| `ros2 topic echo /radar/points --once` | 查看一帧点云内容 |
| `ros2 topic echo /radar/points --once --no-arr` | 查看一帧点云但省略 data 数组 |

### 三、TF 坐标变换检查

| 命令 | 用途 |
| --- | --- |
| `ros2 run tf2_ros tf2_echo base_link radar_link` | 查询 `base_link → radar_link` 变换 |
| `ros2 run tf2_tools view_frames` | 生成 TF 树 PDF |
| `ros2 topic echo /tf_static --once` | 查看静态 TF 消息 |
| `ros2 run tf2_ros tf2_monitor` | 监控 TF 延迟与广播状态 |

### 四、参数与配置

| 命令 | 用途 |
| --- | --- |
| `ros2 param list /radar_node` | 列出全部参数 |
| `ros2 param get /radar_node <参数名>` | 查看参数当前值 |
| `ros2 param set /radar_node queue_size 3` | 运行时修改参数 |
| `ros2 param dump /radar_node` | 导出参数快照 |

### 五、服务与动作

| 命令 | 用途 |
| --- | --- |
| `ros2 service list` | 列出当前服务 |
| `ros2 action list` | 列出当前动作 |
| `ros2 service type /xxx` | 查看指定服务类型 |

### 六、消息与接口调试

| 命令 | 用途 |
| --- | --- |
| `ros2 interface list \| grep srm60` | 查看包内自定义接口 |
| `ros2 interface show sensor_msgs/msg/PointCloud2` | 查看点云消息结构 |
| `ros2 interface show tf2_msgs/msg/TFMessage` | 查看 TF 消息结构 |

### 七、运行与启动

| 命令 | 用途 |
| --- | --- |
| `ros2 run srm60_radar radar_node --ros-args -p ...` | 命令行直接启动节点并传参 |
| `ros2 launch srm60_radar radar.launch.py` | launch 启动 |
| `ros2 run srm60_radar radar_node --ros-args --params-file radar.yaml` | 使用 YAML 参数文件启动 |

### 八、录制与回放

| 命令 | 用途 |
| --- | --- |
| `ros2 bag record /radar/points /tf_static /tf -o radar_bag` | 录制点云与 TF |
| `ros2 bag info radar_bag` | 查看 bag 内容 |
| `ros2 bag play radar_bag` | 回放 bag |

### 九、分布式与网络排查

| 命令 | 用途 |
| --- | --- |
| `echo $ROS_DOMAIN_ID` | 查看 ROS Domain ID |
| `echo $RMW_IMPLEMENTATION` | 查看当前 RMW 实现 |
| `ros2 node list` / `ros2 topic list` | 检查跨设备节点与话题是否可见 |
| `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` | 切换 RMW 以排查跨设备发现问题 |

---

## 第二部分：实测示例与回显

> 约定：`$` 开头为执行的命令，其下为对应回显，直接照此对照阅读。

### 一、节点与包

```text
$ ros2 node list
/radar_node

$ ros2 node info /radar_node
/radar_node
  Publishers:
    /parameter_events: rcl_interfaces/msg/ParameterEvent
    /radar/points: sensor_msgs/msg/PointCloud2
    /rosout: rcl_interfaces/msg/Log
    /tf_static: tf2_msgs/msg/TFMessage

  Service Servers:
    /radar_node/describe_parameters
    /radar_node/get_parameter_types
    /radar_node/get_parameters
    /radar_node/get_type_description
    /radar_node/list_parameters
    /radar_node/set_parameters
    /radar_node/set_parameters_atomically

$ ros2 pkg list | grep srm60
srm60_radar

$ ros2 pkg executables srm60_radar
srm60_radar parser_selftest
srm60_radar radar_node

$ ros2 pkg prefix srm60_radar
/home/neardi/SRM60RW20_rada/project/ros2_ws/install/srm60_radar
```

### 二、话题与点云

```text
$ ros2 topic list
/ackermann_cmd
/cmd_vel
/parameter_events
/radar/points
/rosout
/tf_static

$ ros2 topic info /radar/points -v
Type: sensor_msgs/msg/PointCloud2
Publisher count: 1

Node name: radar_node
Node namespace: /
Topic type: sensor_msgs/msg/PointCloud2
QoS profile:
  Reliability: RELIABLE
  Durability: VOLATILE
  History (Depth): UNKNOWN
Subscription count: 0

$ ros2 topic hz /radar/points
average rate: 9.910
        min: 0.000s max: 0.206s std dev: 0.09975s window: 10
average rate: 9.902
        min: 0.000s max: 0.208s std dev: 0.09993s window: 20
average rate: 9.902
        min: 0.000s max: 0.208s std dev: 0.09933s window: 30

$ ros2 topic bw /radar/points
Subscribed to [/radar/points]
1.95 KB/s from 10 messages
        Message size mean: 0.18 KB min: 0.17 KB max: 0.19 KB
1.86 KB/s from 20 messages
        Message size mean: 0.18 KB min: 0.17 KB max: 0.21 KB

$ ros2 interface show sensor_msgs/msg/PointCloud2
std_msgs/Header header
uint32 height
uint32 width
PointField[] fields
bool is_bigendian
uint32 point_step
uint32 row_step
uint8[] data
bool is_dense

$ ros2 topic echo /radar/points --once
header:
  stamp:
    sec: 1797909590
    nanosec: 732204676
  frame_id: radar_link
height: 1
width: 1
fields:
- name: x
  offset: 0
  datatype: 7
  count: 1
- name: y
  offset: 4
  datatype: 7
  count: 1
- name: z
  offset: 8
  datatype: 7
  count: 1
- name: intensity
  offset: 12
  datatype: 7
  count: 1
- name: doppler
  offset: 16
  datatype: 7
  count: 1
is_bigendian: false
point_step: 20
row_step: 20
data: [...]
is_dense: true
```

> 当前实测每帧 `width=1`，字段为 `x, y, z, intensity, doppler`，`point_step=20`。

### 三、TF 静态变换

```text
$ ros2 topic echo /tf_static --once
transforms:
- header:
    stamp:
      sec: 1797901880
      nanosec: 136472108
    frame_id: base_link
  child_frame_id: radar_link
  transform:
    translation:
      x: 0.0
      y: 0.0
      z: 0.5
    rotation:
      x: 0.9961946980917455
      y: 0.0
      z: 0.08715574274765817
      w: 0.0

$ ros2 run tf2_ros tf2_echo base_link radar_link
At time 0.0
- Translation: [0.000, 0.000, 0.500]
- Rotation: in Quaternion (xyzw) [0.996, 0.000, 0.087, 0.000]
- Rotation: in RPY (radian) [3.142, -0.175, 0.000]
- Rotation: in RPY (degree) [180.000, -10.000, 0.000]
- Matrix:
  0.985  0.000  0.174  0.000
  0.000 -1.000  0.000  0.000
  0.174  0.000 -0.985  0.500
  0.000  0.000  0.000  1.000

$ ros2 run tf2_tools view_frames
radar_link:  parent='base_link', rate=10000.000
base_link:   parent='odom',      rate=60.222
odom:        parent='map',       rate=10000.000
Chassis:     parent='base_link', rate=30.222
back_camera_optical:             parent='base_link', rate=30.222
front_stereo_camera_left_optical:  parent='base_link', rate=30.222
front_stereo_camera_imu:           parent='base_link', rate=30.222
front_stereo_camera_right_optical: parent='base_link', rate=30.222
dynobs_red/green/blue: parent='World', rate=30.224

$ ros2 run tf2_ros tf2_monitor
Frames:
Frame: radar_link, Average Delay: 7751.28, Max Delay: 7751.28
```

### 四、参数配置

```text
$ ros2 param list /radar_node
  baud
  enable_udp
  frame_id
  mount_height
  mount_pitch_deg
  mount_x
  mount_y
  mount_yaw_deg
  parent_frame
  port
  publish_tf
  queue_size
  read_timeout
  replay
  start_type_description_service
  topic_name
  udp_format
  udp_host
  udp_port
  use_sim_time

$ ros2 param get /radar_node publish_tf
Boolean value is: True

$ ros2 param get /radar_node port
String value is: /dev/ttyACM0

$ ros2 param get /radar_node queue_size
Integer value is: 2

$ ros2 param set /radar_node queue_size 3
Set parameter successful

$ ros2 param get /radar_node queue_size
Integer value is: 3
```

### 五、服务与动作

```text
$ ros2 service list
/radar_node/describe_parameters
/radar_node/get_parameter_types
/radar_node/get_parameters
/radar_node/get_type_description
/radar_node/list_parameters
/radar_node/set_parameters
/radar_node/set_parameters_atomically
/twist_to_ackermann/describe_parameters
/twist_to_ackermann/get_parameter_types
/twist_to_ackermann/get_parameters
/twist_to_ackermann/list_parameters
/twist_to_ackermann/set_parameters
/twist_to_ackermann/set_parameters_atomically

$ ros2 action list
（空）
```

### 六、消息接口

```text
$ ros2 interface list | grep srm60
（空）

$ ros2 interface show tf2_msgs/msg/TFMessage
geometry_msgs/TransformStamped[] transforms
        std_msgs/Header header
        string child_frame_id
        Transform transform
                Vector3 translation
                        float64 x
                        float64 y
                        float64 z
                Quaternion rotation
                        float64 x 0
                        float64 y 0
                        float64 z 0
                        float64 w 1
```

### 七、录制与回放

```text
$ ros2 bag record /radar/points /tf_static /tf -o radar_bag
Recording to 'radar_bag'
Subscribed to topic '/radar/points'
Subscribed to topic '/tf_static'
Recording stopped

$ ros2 bag info radar_bag
Files:            radar_bag_0.mcap
Bag size:         86.6 KiB
Storage id:       mcap
ROS Distro:       jazzy
Duration:         15.457800563s
Messages:         153
Topic: /radar/points | Count: 152
Topic: /tf_static    | Count: 1

$ ros2 bag play radar_bag
Set rate to 1
Press SPACE for Pause/Resume
Playback until timestamp: -1
Stopping playback.
```

### 八、分布式环境

```text
$ echo $ROS_DOMAIN_ID
0

$ echo $RMW_IMPLEMENTATION
rmw_fastrtps_cpp
```

如跨设备不可见，可执行并确认两端配置一致：

```text
$ export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# 并确保两端 ROS_DOMAIN_ID、RMW、局域网网段一致
```

---

## 第三部分：当前实测结论

| 项目 | 结果 |
| --- | --- |
| 节点 | `/radar_node` 正常运行 |
| 点云话题 | `/radar/points`（`sensor_msgs/msg/PointCloud2`） |
| 发布频率 | 平均约 9.9 Hz（≈10 Hz） |
| 带宽 | 约 1.9 KB/s，单帧约 0.18 KB |
| 点云字段 | `x, y, z, intensity, doppler`，`point_step=20` |
| frame_id | `radar_link` |
| 静态 TF | `base_link → radar_link`，平移 `[0,0,0.5]`，RPY `[180°,-10°,0°]` |
| QoS | `RELIABLE / VOLATILE` |
| bag 录制 | 正常，mcap 格式，15.46 s / 153 条消息 |

---

## 第四部分：常见问题

**Q1：`tf2_echo` 首次报 `Invalid frame ID "base_link"`**
启动瞬间 TF 缓存未就绪，随后正常输出，可忽略。

**Q2：跨设备看不到 `/radar/points`**
检查两端 `ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION`、是否同网段；多网卡时先关闭 4G/多余网卡，或切换 `rmw_cyclonedds_cpp`。

**Q3：频率调整**
约 10 Hz 由雷达硬件出帧率决定；`radar_node.py` 中 `create_timer(0.01)` 只是 100 Hz 检查队列，不是发布频率来源。若需降低延迟/抖动，可把串口 `timeout=0.2` 改小并将 `read(4096)` 改小，但平均频率仍由雷达决定。
