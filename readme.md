# SRM60RW20 毫米波雷达点云采集与解析（RK3588 / Ubuntu 24.04）

本文档记录 SRM60RW20 毫米波雷达经 USB 转串口接入 RK3588 的完整流程，以及 ROS2 `PointCloud2` 话题与 UDP 旁路的上层输出方案（§5）。解析与发布链路已在 RK3588（Ubuntu 24.04 noble / ROS2 Jazzy）现场验证：`colcon build`、`parser_selftest`、`radar_node` 发布均通过，UDP 旁路可用。

**版本对应**：Ubuntu 24.04 (noble) → ROS2 **Jazzy Jalisco**；Humble 仅支持 22.04 (jammy)，在 noble 上无法安装。全文命令以 Jazzy 为准。

## 文档导航

| 需求                                 | 对应章节                                                      |
| ---------------------------------- | --------------------------------------------------------- |
| 系统分层与数据流                           | [1. 系统架构](#1-系统架构)                                        |
| 接线、供电、共地、串口节点                      | [2. 硬件与驱动速览](#2-硬件与驱动速览)                                |
| **依赖安装、工程结构与编译**                   | **[3. 软件依赖与安装](#3-软件依赖与安装)**                              |
| 采集命令与自检输出                          | [4. 采集与解析入口](#4-采集与解析入口当前工程)、4.3                        |
| **ROS2 / UDP 上层输出（实施）**            | **[5. ROS2 上层输出接口](#5-ros2-上层输出接口)**                      |
| **接口契约（消费者如何取用点云）**                | **[5.1 接口定义](#51-接口定义)**，含 5.1.0 速查、5.1.2 字段契约、5.1.3 消费示例 |
| 坐标转换 / PointCloud2 字段 / doppler 用法 | 5.1.2、5.2.1、5.2.2                                         |
| **两端话题连通性检查**                      | **[5.7 一键检查脚本](#57-两端话题连通性一键检查脚本)**                       |
| 分层验证 / 故障排查                        | [5.6 分层验证](#56-分层验证流程确认能正常跑)、[7. 故障排查速查表](#7-故障排查速查表)     |

## 快速开始（RK3588 已部署环境）

发布端：

```bash
cd /home/neardi/SRM60RW20_rada/project/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch srm60_radar radar.launch.py
```

消费端（或同一台板卡的另一终端）：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
ros2 topic list
ros2 topic echo /radar/points --once
ros2 topic hz /radar/points
```

若某一帧显示 `width: 0 / data: []`，表示该帧没有检测到目标，属正常现象；在雷达前放置目标后继续观察即可。首次部署或异常时按 §5.6 分层验证、§7 故障排查速查表。

---

## 1. 系统架构

![系统架构上下文](assets/system_architecture.svg)

本工程处在「雷达硬件 → srm60_radar 功能包 → ROS 2 DDS → 上层消费应用」链路的中间两层：

- **设备驱动层**：`radar_node.py` 在独立线程读取 `/dev/ttyACM0` 串口字节流。
- **协议解析层**：`parser.py` 按 magicWord + `totalPacketLen` 切帧，解析 TLV 1020 点云并做球坐标→局部 XYZ 换算。
- **ROS 发布层**：发布 `sensor_msgs/PointCloud2` 到 `/radar/points`，广播静态 TF，并提供 UDP 旁路。

上层消费（RViz2、Nav2、点云融合等）由对端设备实现，本工程只负责发布数据。跨设备 WiFi 场景见 §5.4。

---

## 2. 硬件与驱动速览

### 2.1 三条核心约束

1. **电平**：雷达串口为 TTL（非 RS232），模块须设 3.3V TTL；接 RS232（±12V）会烧毁。
2. **供电**：雷达独立 5V / 0.45–0.6A；模块 VCC 电流不足，不能给雷达供电。
3. **共地**：雷达 GND、模块 GND、电源 GND 必须连通。

### 2.2 接线

| 雷达 | 接往 | 说明 |
| --- | --- | --- |
| Pin3 DBG | 模块 RXD | 点云，921600 8N1，单向输出 |
| Pin4 GND | 模块 GND + 电源 GND | 三方共地 |
| Pin5 VCC | 独立 5V（≥0.6A） | 禁止用模块 VCC |
| Pin1/Pin2 | 悬空 | 命令口 115200，点云采集不用 |

模块侧 RXD 接雷达 DBG；TXD、VCC 悬空（模块由 USB 供电）。

![RK3588 经 USB 转串口模块连接 SRM60RW20](assets/connection_diagram.svg)

### 2.3 串口节点

实测设备 `1a86:55d3`（第三代 WCH，非经典 CH340）由 `cdc-acm` 接管为 **`/dev/ttyACM0`**，无需编译驱动。

```bash
lsusb                                        # 看 1a86:55d3
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null   # 确认节点
dmesg | grep -i -E "cdc|acm|ch34|tty"         # 确认驱动绑定
```

`modprobe ch341 not found` 是内置驱动（`=y`）的正常现象，不代表缺驱动。换用 CP2102 / FT232 等模块时节点为 `/dev/ttyUSB0`，改 `config/radar.yaml` 的 `port` 即可。

---

## 3. 软件：依赖与安装

本章给出从零部署到编译验证的完整流程，覆盖 ROS2 安装、系统依赖、工程结构与编译。所有命令在 RK3588 上执行；apt 安装为系统全局，与登录用户无关；若当前是 root 且提示 `sudo: command not found`，直接去掉 `sudo`。

### 3.1 环境与版本对应

- 单板：RK3588（实测主机名 LPA3588）
- 内核：6.1.118（厂商定制，一体化编译，无 `/lib/modules` 目录）
- 系统：Ubuntu 24.04 (noble) / ARM64

**版本对应（必须匹配）**：ROS2 发行版由 Ubuntu 版本决定，不可随意指定。

| Ubuntu 版本         | ROS2 发行版  | 包名前缀           | 安装路径              |
| ----------------- | --------- | -------------- | ----------------- |
| 22.04 (jammy)     | Humble    | `ros-humble-*` | `/opt/ros/humble` |
| **24.04 (noble)** | **Jazzy** | `ros-jazzy-*`  | `/opt/ros/jazzy`  |

本机实测为 **noble**，故以下全部使用 Jazzy。若在 jammy 上操作，把 `jazzy` 统一替换为 `humble`。Humble 在 noble 上 `apt install ros-humble-*` 会报 `Unable to locate package`。

### 3.2 工程结构

```text
project/
├── readme.md                      # 本文档
├── check_topic.sh                 # 两端话题连通性一键检查脚本（§5.7）
├── SSCOM_log/                     # 离线回放 hex 日志
├── assets/                        # 示意图（SVG / PNG）
├── systemd/srm60-radar.service    # 上电常驻服务模板（可选）
└── ros2_ws/src/srm60_radar/
    ├── srm60_radar/
    │   ├── parser.py          # 帧切分与解析核心（无 ROS2 依赖；实时串口模式需 python3-serial）
    │   ├── radar_node.py      # ROS2 主节点：串口线程 + 发布 + TF + UDP
    │   └── udp_bridge.py      # UDP 旁路（json / binary）
    ├── launch/radar.launch.py # 一键启动
    ├── config/radar.yaml      # 全部可配置参数
    ├── package.xml
    ├── setup.py
    ├── setup.cfg              # 关键：把入口脚本装到 lib/srm60_radar/，否则 ros2 run 找不到
    └── resource/srm60_radar
```

`parser.py` 的帧头 / TLV 1020 解析逻辑源自 TI Industrial_Visualizer，按 SRM60RW20 规格书裁剪；已用 §4.2 的 SSCOM 日志做过逐帧验证，输出为 frame 31066 首点 `XYZ=(-0.116, 0.224, 0.023)`、`range=0.253`、`snr=5.24`。

### 3.3 确认并安装 ROS2 Jazzy

#### 第 0 步：确认 Ubuntu 版本与 ROS2 是否已安装

```bash
. /etc/os-release && echo "$VERSION_ID $VERSION_CODENAME"   # 应输出 24.04 noble
ls /opt/ros/jazzy/setup.bash 2>/dev/null && echo "ROS2 Jazzy 已安装" || echo "ROS2 Jazzy 未安装"
```

- 输出「已安装」→ 跳到 §3.4。
- 输出「未安装」→ 执行下面的第 1 步。

#### 第 1 步（仅当未安装）：安装 ROS2 Jazzy

```bash
# 1.1 设置 locale
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 1.2 添加 ROS2 apt 源（arm64 会自动匹配官方包）
sudo apt update
sudo apt install -y curl gnupg lsb-release software-properties-common
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo ${UBUNTU_CODENAME:-$VERSION_CODENAME}) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 1.3 安装 ROS2（ros-base 无 GUI，适合单板；若需在本机跑 RViz2 改装 ros-jazzy-desktop）
sudo apt update
apt-cache policy ros-jazzy-ros-base     # 应先看到 Candidate 版本号；为空说明 apt 源 codename 与系统不匹配
sudo apt install -y ros-jazzy-ros-base
```

若 `ros.key` 下载失败（网络受限），检查网络代理或从国内镜像获取该 key 文件。若 `apt-cache policy` 无 Candidate，先核对 `/etc/apt/sources.list.d/ros2.list` 中的 codename 与 `/etc/os-release` 的 `VERSION_CODENAME` 是否一致。


### 3.4 安装构建工具与项目依赖

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  ros-jazzy-sensor-msgs \
  ros-jazzy-geometry-msgs \
  ros-jazzy-tf2-ros \
  ros-jazzy-tf2-tools \
  python3-serial
```

| 包                                  | 用途                                                  |
| ---------------------------------- | --------------------------------------------------- |
| `python3-colcon-common-extensions` | 提供 `colcon build` 构建命令                              |
| `ros-jazzy-sensor-msgs`            | `PointCloud2` / `PointField` 消息                     |
| `ros-jazzy-geometry-msgs`          | `TransformStamped` 静态 TF 消息                         |
| `ros-jazzy-tf2-ros`                | `StaticTransformBroadcaster`                        |
| `ros-jazzy-tf2-tools`              | `view_frames` 验证工具                                  |
| `python3-serial`                   | pyserial 串口读取（`radar_node` 与 `parser.py --port` 依赖） |

其中 `python3-serial` 是唯一的第三方运行时依赖；解析核心为零第三方依赖的纯 Python 标准库实现。若 apt 源不可达，可用 pip 备用安装：

```bash
pip3 install pyserial
# 若报 externally-managed-environment：
pip3 install --break-system-packages pyserial
```

验证：

```bash
python3 -c "import serial; print(serial.VERSION)"
```

### 3.5 串口权限

```bash
sudo usermod -aG dialout $USER    # 重新登录生效
# 临时：sudo chmod 666 /dev/ttyACM0
```

本次实测以 root 运行，无需权限处理。

### 3.6 编译与验证

```bash
# 把 project/ros2_ws 整个目录拷到 RK3588（若已拷贝可跳过）
# 例如 /home/neardi/SRM60RW20_rada/project/ros2_ws
cd /home/neardi/SRM60RW20_rada/project/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select srm60_radar
source install/setup.bash
```

**关键：`setup.cfg` 不可删除。** 包根目录的 `setup.cfg` 把 console_scripts 安装到 `lib/srm60_radar/`（`ros2 run` 的唯一查找路径）。Python 3.12 + 新版 setuptools 默认装到 `bin/`，若缺此文件会出现「编译成功、`entry_points.txt` 正确，但 `ros2 pkg executables` 为空 / `ros2 run` 报 `No executable found`」。`setup.cfg` 内容：

```ini
[develop]
script_dir=$base/lib/srm60_radar

[install]
install_scripts=$base/lib/srm60_radar
```

验证安装：

```bash
source /opt/ros/jazzy/setup.bash
source /home/neardi/SRM60RW20_rada/project/ros2_ws/install/setup.bash
ros2 pkg executables srm60_radar     # 应列出 radar_node、parser_selftest
python3 -c "import serial; print(serial.VERSION)"   # 打印 pyserial 版本
```

注意：`source install/setup.bash` 是相对路径，只在 `ros2_ws` 目录下有效；换目录时改用上面的绝对路径。**每开一个新终端都要重新 source**。

---

## 4. 采集与解析入口（当前工程）

当前工程串口读取与解析由 ROS2 包内文件完成，实际分工是：

- `srm60_radar/radar_node.py`：打开 `/dev/ttyACM0 @ 921600`，在独立线程中读取串口字节流。
- `srm60_radar/parser.py`：`FrameReader` 按 magicWord + `totalPacketLen` 切帧，`parse_frame()` 完成 40B 帧头、TLV 1020 点云解析和球坐标→局部 XYZ 换算。
- 自检入口：`ros2 run srm60_radar parser_selftest`，既可读 `SSCOM_log/` 中的 hex 日志离线回放，也可用 `--port` 直接实时读取串口并解析。

### 4.0 实际代码入口

| 功能               | 文件 / 函数                                                   |
| ---------------- | --------------------------------------------------------- |
| 串口打开与读取线程        | `radar_node.py` → `_serial_loop()`                        |
| 帧切分              | `parser.py` → `FrameReader.read_frame()`                  |
| 帧解析与点云换算         | `parser.py` → `parse_frame()`                             |
| 自检（离线 / 实时）      | `parser.py` → `selftest_main()`                           |
| ROS2 发布 / UDP 旁路 | `radar_node.py` → `_publish_from_queue()`、`udp_bridge.py` |

`parse_frame()` 返回的点元组为 `(frame, x, y, z, dopp, snr, range, azi_deg)`，共 8 项；全部点进入 `res["points"]`，由节点发布到 `/radar/points` 和 UDP，不再输出 CSV。

### 4.1 在线采集（实际运行入口）

```bash
cd /home/neardi/SRM60RW20_rada/project/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch srm60_radar radar.launch.py
```

若只想看解析输出而不启动 ROS2 发布，可用 §4.2（B）的 `--port` 方式直接跑 `parser.py`。

参数在 `config/radar.yaml` 中配置，关键项：

| 参数           | 默认值             | 说明           |
| ------------ | --------------- | ------------ |
| `port`       | `/dev/ttyACM0`  | 串口设备名，按实际节点改 |
| `baud`       | `921600`        | 点云口波特率       |
| `topic_name` | `/radar/points` | ROS2 话题      |
| `enable_udp` | `true`          | UDP 旁路开关     |

### 4.2 自检：离线回放与实时串口解析

`selftest_main()` 支持两种输入，二选一。

**（A）离线回放（不接硬件，先验证解析链）**

```bash
ros2 run srm60_radar parser_selftest \
  /home/neardi/SRM60RW20_rada/project/SSCOM_log/SSCOM_20261216_155710.txt --frames 5
```

也可直接跑源码，不需 ROS2 环境：

```bash
python3 /home/neardi/SRM60RW20_rada/project/ros2_ws/src/srm60_radar/srm60_radar/parser.py \
  /home/neardi/SRM60RW20_rada/project/SSCOM_log/SSCOM_20261216_155710.txt --frames 5
```

**（B）实时串口读取并解析（不启动 ROS2 节点）**

```bash
python3 /home/neardi/SRM60RW20_rada/project/ros2_ws/src/srm60_radar/srm60_radar/parser.py \
  --port /dev/ttyACM0 --baud 921600 --frames 0
```

### 4.3 自检输出字段含义

| 字段          | 来源                            | 含义                              |
| ----------- | ----------------------------- | ------------------------------- |
| `frame`     | 帧头 `frameNumber`              | 帧编号，用于检查帧号是否连续                  |
| `nobj`      | 帧头 `numDetectedObj`           | 雷达在帧头中声明的检测点数                   |
| `parsed`    | TLV 1020 实际解析结果               | `parser.py` 从点云 TLV 中真实解出的点数    |
| `len_ok`    | TLV 结束位置与 `totalPacketLen` 比较 | 帧长是否自洽；不代表逐点数值校验通过              |
| `error`     | `parse_frame()` 返回码           | `0` 表示未触发当前定义的解析错误              |
| `first XYZ` | `res["points"][0]`            | 本帧第一个点的雷达局部笛卡尔坐标，并非最近点或 SNR 最高点 |
| `range`     | 同一点的距离字段反量化                   | 该点到雷达的直线距离，不是 Y 坐标              |
| `snr`       | 同一点的 SNR 字段反量化                | 该点信噪比                           |

其中 `nobj` 来自帧头声明，`parsed` 来自 TLV 实际数据；两者相等说明帧头声明与点云 TLV 数量一致。所有点均已进入 `res["points"]`，由节点发布到 ROS2 话题与 UDP。

判读：

- `len_ok=True` 且 `error=0` → 帧结构完整，解析正确。
- 帧号连续递增 → 无丢帧。
- `first XYZ` 行 → 点云反量化与坐标转换成功。

---

## 5. ROS2 上层输出接口

本章为已实施的完整方案：在 RK3588 上新增 ROS2 节点，复用 `parser.py`（§3.2）的解析逻辑，把每帧点云发布为 `sensor_msgs/PointCloud2`，同时保留 UDP 旁路供局域网非 ROS2 设备消费。工程源码位于 `project/ros2_ws/src/srm60_radar/`。


### 5.1 接口定义

本节是**消费者契约**：订阅方只需按本节即可完整取用点云，不需要阅读解析实现。

#### 5.1.0 接口速查

| 项目             | 定义                                         |
| -------------- | ------------------------------------------ |
| 话题名            | `/radar/points`                            |
| 消息类型           | `sensor_msgs/msg/PointCloud2`              |
| 坐标系 `frame_id` | `radar_link`                               |
| QoS            | 深度 10，rclpy 默认可靠 QoS                       |
| 发布频率           | 跟随雷达帧率，当前板卡实测约 10 Hz                       |
| `header.stamp` | 主机接收时间（雷达 `timeStamp` 实测恒为 0，不可用）          |
| TF             | `base_link → radar_link` 静态变换，含安装高度与下倾角    |
| UDP 旁路         | 默认 `192.168.1.255:5005`，JSON/binary，见 §5.4 |

#### 5.1.1 帧结构定义

`/radar/points` 每帧都是一条 

sensor_msgs/msg/PointCloud2, 它是 ROS 2 中标准的、固定的消息格式，其结构固定如下（字段值随帧变化，结构和类型不变）：

```text
sensor_msgs/msg/PointCloud2
├── header
│   ├── stamp        builtin_interfaces/Time   时间戳（主机接收时间, 雷达上报数据无效）
│   └── frame_id     string                    固定 "radar_link"
├── height           uint32                    固定 1（无序点云=1，有序点云=图像行数）
├── width            uint32                    本帧点数，0 = 空帧
├── fields[]         PointField[]              通道定义，固定 5 项（见 §5.1.2）
│   └── name / offset / datatype / count
├── is_bigendian     bool                      固定 false（小端序）
├── point_step       uint32                    固定 20（每点字节数）
├── row_step         uint32                    = point_step × width
├── data[]           uint8[]                   点云二进制，长度 = row_step × height
└── is_dense         bool                      固定 true（无 NaN 无效点）
```

消息级字段的取值约定与消费者用法：

| 字段                | 类型             | 取值                  | 定义                  | 消费者用法                               |
| ----------------- | -------------- | ------------------- | ------------------- | ----------------------------------- |
| `header.stamp`    | `Time`         | 主机接收时间              | 发布时刻的主机时钟           | 做时间同步、计算帧间隔；雷达 `timeStamp` 恒为 0，不可用 |
| `header.frame_id` | `string`       | `radar_link`        | 点所在的坐标系             | 用 tf2 转到 `base_link` / 地图系          |
| `height`          | `uint32`       | `1`                 | 行数，1 表示无序点云         | 遍历时用 `width` 即可                     |
| `width`           | `uint32`       | `0..N`              | 本帧点数；`0` 表示空帧       | 循环次数；空帧直接跳过                         |
| `fields`          | `PointField[]` | 5 项                 | 每个点的通道定义            | 见 §5.1.2，确定 name/offset/datatype    |
| `is_bigendian`    | `bool`         | `false`             | 小端序                 | 解包格式串用 `<` 前缀                       |
| `point_step`      | `uint32`       | `20`                | 每个点占 20 字节          | 第 `i` 个点起始位置 `i × point_step`       |
| `row_step`        | `uint32`       | `20 × width`        | 一行字节数               | 校验 `data` 长度；每帧重算，非累加               |
| `data`            | `uint8[]`      | `row_step × height` | 点云二进制，按 `fields` 排布 | 按 `<5f` 解包，规则见 §5.1.2               |
| `is_dense`        | `bool`         | `true`              | 无 NaN 无效点           | 可直接使用，无需过滤 NaN                      |

#### 5.1.2 点字段契约与解包规则

每个点固定 20 字节，5 个 `float32`（`datatype: 7` = `PointField.FLOAT32`，`count: 1`）：

| 字段          | offset | 字节范围  | 单位  | 含义                          | 来源         |
| ----------- | -----: | ----- | --- | --------------------------- | ---------- |
| `x`         |      0 | 0–3   | m   | ROS 坐标前方距离                  | 雷达局部 `y`   |
| `y`         |      4 | 4–7   | m   | ROS 坐标左侧距离                  | 雷达局部 `−x`  |
| `z`         |      8 | 8–11  | m   | ROS 坐标上方距离，相对雷达安装面          | 雷达局部 `z`   |
| `intensity` |     12 | 12–15 | dB  | 信噪比 SNR，采用常见 intensity 字段承载 | `snr_dB`   |
| `doppler`   |     16 | 16–19 | m/s | 沿视线的径向速度，正/负极性需实测标定         | `dopp_mps` |

**解包规则**：`data` 是无符号字节数组，需按 `fields` 的偏移与类型还原为浮点数。由于 5 个字段连续排列且类型相同，可直接用 `<5f` 一次解出一点：

```python
import struct

# 空帧直接跳过；否则遍历 i = 0 .. width-1
if msg.width > 0:
    for i in range(msg.width):
        start = i * msg.point_step           # 本点起始字节 = i × 20
        x, y, z, intensity, doppler = struct.unpack_from(
            "<5f",                           # < : 小端序；5f : 连续 5 个 float32
            msg.data,                        # 字节数据源
            start,                           # 从本点起始处读取 20 字节
        )
```

规则要点：

- `<` 对应 `is_bigendian=false`，RK3588 与接收端均为小端；若平台为大端则改为 `>`。
- `5f` 一次读取 20 字节，顺序严格对应 `fields` 的 `x, y, z, intensity, doppler`；不要用雷达局部坐标顺序。
- 起始偏移必须用 `point_step`（本工程为 20）计算，不能假设固定值；`width` 为 0 时 `data` 为空，跳过解析。
- 若只需单个字段，可按 `offset` 单独取，例如 `struct.unpack_from("<f", msg.data, start + 16)[0]` 得到 `doppler`。
- `ros2 topic echo` 会把 `data` 按无符号字节打印并对长数组用 `'...'` 截断，加 `--no-array-truncate` 可看全；实际 `data` 长度恒为 `row_step × height`。

字节布局见 §5.2 与 `assets/pointcloud2_layout.svg`。`doppler` 的用法见 §5.2.2。完整订阅示例见 §5.1.3。

坐标转换在解析后、发布前完成：

```text
x_ros = y_radar
y_ros = -x_radar
z_ros = z_radar
```

`parser.py` 输出的原始 XYZ 以雷达局部轴定义（+Y 正前方、+X 方位 +90°、+Z 上方），节点发布的是 ROS 标准轴（+X 前、+Y 左、+Z 上）。安装高度与下倾角不写入点坐标，而是通过静态 TF 表达，避免重复变换。

![雷达局部坐标到 ROS 标准坐标的映射](assets/coordinate_transform.svg)

#### 5.1.3 消费端最小示例

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import struct

class RadarConsumer(Node):
    def __init__(self):
        super().__init__("radar_consumer")
        self.create_subscription(PointCloud2, "/radar/points", self.cb, 10)

    def cb(self, msg):
        if msg.width == 0:
            return
        for i in range(msg.width):
            x, y, z, intensity, doppler = struct.unpack_from(
                "<5f", msg.data, i * msg.point_step)
            if abs(doppler) > 0.1:          # 示例：只看运动目标
                self.get_logger().info(
                    f"p{i}: xyz=({x:.3f},{y:.3f},{z:.3f}) "
                    f"snr={intensity:.2f}dB dop={doppler:.3f}m/s")

rclpy.init()
node = RadarConsumer()
rclpy.spin(node)
```

运行前需 source 环境并设置同一 `ROS_DOMAIN_ID`：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
python3 radar_consumer.py
```

非 ROS2 设备按 §5.4 的 UDP 接口消费，字段顺序为 `[x, y, z, doppler, snr]`，与这里的 `x, y, z, intensity, doppler` 第 4、5 项位置不同。

### 5.2 `PointCloud2` 字段布局

每个点 5 个 `float32`，`point_step = 20` 字节：

| 字段          | 偏移 | 来源         | 说明                      |
| ----------- | -: | ---------- | ----------------------- |
| `x`         |  0 | 转换后 XYZ    | ROS 轴，单位 m              |
| `y`         |  4 | 转换后 XYZ    | ROS 轴，单位 m              |
| `z`         |  8 | 转换后 XYZ    | ROS 轴，单位 m              |
| `intensity` | 12 | `snr_dB`   | 采用常见 intensity 约定承载 SNR |
| `doppler`   | 16 | `dopp_mps` | 自定义字段，径向速度 m/s          |

#### 5.2.1 字段图例与字节布局

![PointCloud2 data 字段布局](assets/pointcloud2_layout.svg)

`ros2 topic echo` 把 `data` 按无符号字节打印，需要用 `<5f` 解包：

```python
import struct
x, y, z, intensity, doppler = struct.unpack_from("<5f", msg.data, i * msg.point_step)
```

`row_step = point_step × width`，例如每点 20B、某帧 70 点时 `row_step = 1400`；它每帧重新计算，不是跨帧累加。`data` 总长度 = `row_step × height`。注意 `ros2 topic echo` 对长数组会用 `'...'` 截断显示，加 `--no-array-truncate` 可看全。

注意字段顺序：ROS2 / PointCloud2 为 `x, y, z, intensity, doppler`，而 UDP JSON 点为 `[x, y, z, doppler, snr]`，第 4、5 项位置不同。

#### 5.2.2 doppler 径向速度的使用

![多普勒径向速度示意](assets/doppler_radial_velocity.svg)

`doppler` 是沿雷达视线的径向速度，单位 m/s，正负号表示靠近/远离（具体极性需实测标定）。常见用途：

- 动静态区分：`abs(doppler) > 阈值` 判定运动目标，抑制近零速杂波。
- 接近告警：`TTC = range / 接近速度`。
- 跟踪滤波：作为 Kalman 观测量辅助数据关联。
  |   |   |   |
  | - | - | - |
- 真实速度估计：已知夹角 θ 时 `v = |v_r| / cosθ`；θ 未知时只能使用径向分量。
- 车载场景：需减去自车速度在视线方向的投影，否则静止物也会被判为运动。

### 5.3 运行与验证

```bash
source /opt/ros/jazzy/setup.bash
source /home/neardi/SRM60RW20_rada/project/ros2_ws/install/setup.bash

# 一键启动（加载 config/radar.yaml）
ros2 launch srm60_radar radar.launch.py

# 或直接用参数运行，便于调试
ros2 run srm60_radar radar_node --ros-args \
  -p port:=/dev/ttyACM0 -p baud:=921600 \
  -p frame_id:=radar_link -p mount_height:=0.50 -p mount_pitch_deg:=10.0

# 离线回放验证（不接硬件）
ros2 run srm60_radar radar_node --ros-args \
  -p replay:=/home/neardi/SRM60RW20_rada/project/SSCOM_log/SSCOM_20261216_155710.txt \
  -p enable_udp:=false
```

另开终端验证：

```bash
ros2 topic list                    # 应见 /radar/points
ros2 topic hz /radar/points        # 以实测为准；当前板卡约 10 Hz（非 0 即正常）
ros2 topic echo /radar/points --once   # 应见 x/y/z/intensity/doppler
ros2 run tf2_tools view_frames     # 应含 base_link -> radar_link
```

若某一帧 `width: 0 / data: []`，表示该帧没有检测到目标，属正常现象；在雷达前放置目标后继续观察即可。

**RViz2**：Fixed Frame 设为 `base_link` 或 `radar_link`，添加 PointCloud2 显示，Topic 选 `/radar/points`。

**线程模型**：`serial.read()` 是阻塞调用，放在独立串口线程执行；定时器仅做队列出队与发布，不阻塞 executor。队列深度由 `queue_size` 控制（默认 2），积压时丢弃最旧帧，保证输出始终为最新数据。

### 5.4 UDP 旁路（局域网非 ROS2 设备）

配置 `config/radar.yaml`：

```yaml
enable_udp: true
udp_host: 192.168.1.255     # 广播地址；定向单播填对端 IP
udp_port: 5005
udp_format: json            # 或 binary
```

**JSON 格式**（每行一帧，点顺序 `[x, y, z, doppler, snr]`）：

```json
{"frame":236752,"stamp":1766299200.0,"frame_id":"radar_link","count":1,
 "points":[[1.0,2.0,3.0,-0.5,7.2]]}
```

**二进制格式**：

| 段   | 格式        | 说明                                                                |
| --- | --------- | ----------------------------------------------------------------- |
| 帧头  | `<4sIdH`  | magic=`SRM6`(4B)、frame(uint32)、stamp(float64)、count(uint16)，共 18B |
| 点数据 | `<5f` × N | 每点 20B：x, y, z, dopp, snr                                         |

**WiFi 传输结论**：带宽不是约束（点云约 0.5–0.6 Mbps，远低于 WiFi 能力）。UDP 旁路为单播/广播，WiFi 下即插即用。ROS2 DDS 话题的发现阶段依赖 UDP multicast（`239.255.0.1`），部分 AP 会屏蔽组播导致双方看不到话题；若遇此情况，优先用 UDP 旁路，或在 AP 开启 multicast 转发 / 部署 Discovery Server。

**本项目的 `ROS_DOMAIN_ID`**：取值为 **`0`**。唯一显式定义在 `systemd/srm60-radar.service` 的 `Environment=ROS_DOMAIN_ID=0`；手动执行 `ros2 run/launch` 时该变量来自当前 shell 环境，ROS2 未设置时默认也是 `0`。因此：

- 默认场景（手动启动 + 对端不设该变量）：双方同为 `0`，无需额外操作。
- systemd 常驻场景：服务内已固定为 `0`，对端（导航/具身智能设备）须设为相同值才能发现话题：

```bash
export ROS_DOMAIN_ID=0        # 对端设置，与 RK3588 一致
ros2 topic list               # 应能看到 /radar/points
```

- 若现场有其他 ROS2 系统造成话题串扰，可在两端同时改为同一非 0 值（范围 0–101），例如统一设为 `10`：改 `srm60-radar.service` 中的值并 `systemctl daemon-reload && systemctl restart srm60-radar`，对端执行 `export ROS_DOMAIN_ID=10`。

注意：`ROS_DOMAIN_ID` 是环境变量，不是节点参数，因此**不在** `config/radar.yaml` 中，也不能用 `-p` 传入。

Python 接收示例：

```python
import socket, json
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(('0.0.0.0', 5005))
while True:
    data, addr = s.recvfrom(65535)
    msg = json.loads(data)
    print(msg['frame'], msg['count'], msg['points'][:1])
```

### 5.5 systemd 常驻服务（可选）

```bash
sudo cp project/systemd/srm60-radar.service /etc/systemd/system/
sudo vim /etc/systemd/system/srm60-radar.service   # 核对 User/Group/路径与本机一致
sudo systemctl daemon-reload
sudo systemctl enable --now srm60-radar
journalctl -u srm60-radar -f        # 查看日志
```

服务文件已预置 ROS2 `source` 步骤与 `ROS_DOMAIN_ID=0`；若 ROS2 版本或工作目录不同，需相应修改。


### 5.6 分层验证流程（确认能正常跑）

按顺序执行，每层通过后再进入下一层。任一层失败，先看该层的「失败含义」定位，不要跳到下一层。

#### 第 1 层：包注册（确认编译产物已加载）

```bash
source /opt/ros/jazzy/setup.bash
source /home/neardi/SRM60RW20_rada/project/ros2_ws/install/setup.bash
ros2 pkg prefix srm60_radar        # 应输出 .../install/srm60_radar
ros2 pkg executables srm60_radar   # 应列出 radar_node、parser_selftest
```

**失败含义**：命令不存在或输出为空 → 编译失败、忘记 `source install/setup.bash`，或缺少 `setup.cfg`。若 `ros2 pkg prefix` 正常但 `executables` 为空，且 `install/srm60_radar/bin/` 下有脚本而 `lib/srm60_radar/` 没有，即为 `setup.cfg` 缺失导致脚本装到了 `bin/`（Python 3.12 默认行为）——补回 `setup.cfg` 后删除 `build/ install/ log/` 重新编译。详见 §3.6。

#### 第 2 层：解析自检（不接硬件，验证解析链）

```bash
ros2 run srm60_radar parser_selftest \
  /home/neardi/SRM60RW20_rada/project/SSCOM_log/SSCOM_20261216_155710.txt --frames 5
```

如需接硬件直接验证解析，可用 `python3 .../parser.py --port /dev/ttyACM0 --baud 921600 --frames 0`（见 §4.2B），`Ctrl+C` 停止。

期望输出：

```text
frame= 31065 nobj=  0 parsed=  0 len_ok=True error=0
frame= 31066 nobj=  1 parsed=  1 len_ok=True error=0
  first XYZ=(-0.116, 0.224, 0.023) range=0.253 snr=5.24
```

**失败含义**：输出与上述不一致 → parser.py 迁移或编译问题，与硬件无关。

#### 第 3 层：离线回放发布（验证 ROS2 发布链，不接硬件）

终端 A：

```bash
ros2 run srm60_radar radar_node --ros-args \
  -p replay:=/home/neardi/SRM60RW20_rada/project/SSCOM_log/SSCOM_20261216_155710.txt \
  -p enable_udp:=false
```

终端 B：

```bash
ros2 topic list                          # 应见 /radar/points
ros2 topic echo /radar/points --once     # 应见 x/y/z/intensity/doppler 字段
```

说明：回放模式受 100Hz 定时器限制，`ros2 topic hz` 会接近 100Hz，而非在线实测约 10Hz，属正常。本层只验证发布链是否通，不看频率。

**失败含义**：列表无 `/radar/points` → 节点未启动或参数名错误；echo 无数据 → 回放文件路径错误。

#### 第 4 层：在线采集（接硬件，验证串口链路）

```bash
ls -l /dev/ttyACM0    # 应存在且当前用户可读写
```

终端 A（先停掉第 3 层的回放节点）：

```bash
ros2 launch srm60_radar radar.launch.py
```

期望日志：

```text
serial opened: /dev/ttyACM0 @ 921600
static TF: base_link -> radar_link (h=0.50m pitch=10.0deg yaw=0.0deg)
radar_node ready: /dev/ttyACM0 @ 921600 -> /radar/points
```

**失败含义**：报 `serial open failed` → 节点名不对或无权限；无 `serial opened` → 检查 `config/radar.yaml` 的 `port` 值。

#### 第 5 层：话题与频率验证（在线）

终端 B：

```bash
ros2 topic hz /radar/points          # 以实测为准；当前板卡约 10 Hz（非 0 即正常）
ros2 topic info /radar/points        # 应见 1 publisher
ros2 topic echo /radar/points --once # 5 个字段
```

**失败含义**：`hz` 为 0 → 串口线程未读到数据，回头查接线/供电/波特率；有话题但点数为 0 → 场景无有效目标。

#### 第 6 层：TF 与可视化

```bash
ros2 run tf2_tools view_frames        # 生成 frames.pdf，应含 base_link -> radar_link
```

RViz2：Fixed Frame 设为 `base_link`，添加 PointCloud2，Topic 选 `/radar/points`。

#### 第 7 层：UDP 旁路（可选）

局域网另一台机器：

```python
import socket, json
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(('0.0.0.0', 5005))
data, addr = s.recvfrom(65535)
print(json.loads(data))    # 应见 frame / count / points
```

**失败含义**：收不到 → 检查 `udp_host` 是否为广播地址或对端 IP，防火墙是否放行 5005。

#### 第 8 层：systemd 常驻（可选）

```bash
systemctl status srm60-radar          # 应 active (running)
journalctl -u srm60-radar -f          # 应持续有帧日志
```

#### 快速判断表

| 现象                                                            | 最可能原因                                                  | 定位层级     |
| ------------------------------------------------------------- | ------------------------------------------------------ | -------- |
| `Package 'srm60_radar' not found` 或 `ros2 pkg executables` 为空 | 当前终端未 source ROS2 与工作空间环境                              | 1        |
| `ros2 pkg executables` 为空但 `install/srm60_radar/` 存在          | 缺少 `setup.cfg`，脚本装到了 `bin/`                            | 1        |
| parser_selftest 输出不符                                          | 解析/编译问题                                                | 2        |
| 启动即崩溃并报 `PyBool_Check(field)` 断言失败                            | `PointCloud2.is_bigendian` 被赋值为整数 `0/1`，ROS2 要求 `bool` | 4        |
| 有话题但 `hz=0`                                                   | 串口未读到数据                                                | 4、5      |
| `hz≈100` 而非约 10Hz                                             | 处于回放模式                                                 | 3（正常）    |
| 点数为 0 但帧正常                                                    | 场景无有效目标                                                | 5        |
| 远端看不到话题                                                       | DDS 组播被 AP 屏蔽                                          | 7，见 §5.4 |

### 5.7 两端话题连通性一键检查脚本

`check_topic.sh` 用于在 RK3588（发布端）和局域网消费端**各运行一次**，输出格式一致便于对照。它自动检查 ROS2 环境、`ROS_DOMAIN_ID`、网络与组播、话题可见性、发布/订阅数量、数据流，并判断本机角色、给出诊断结论。

```bash
# 两端各执行一次（"-" 表示把脚本拷到该机器后运行）
bash check_topic.sh                    # 本机自检
bash check_topic.sh 192.168.1.10       # 加做对端 ping 检查

# 非默认 ROS2 版本或路径时，用环境变量覆盖
ROS_DISTRO_NAME=jazzy WS_SETUP=/home/neardi/SRM60RW20_rada/project/ros2_ws/install/setup.bash bash check_topic.sh
```

三种结论：

| 结论           | 含义        | 处置                                     |
| ------------ | --------- | -------------------------------------- |
| `LINK OK`    | 话题可见且有数据流 | 两端均 OK 即链路打通                           |
| `TOPIC ONLY` | 话题可见但无数据  | 发布端查串口链路；消费端查 RK3588 节点日志              |
| `LINK FAIL`  | 话题不可见     | 查 Domain ID 一致、发布端节点、AP 组播；必要时改 UDP 旁路 |

脚本还会打印 `PASS/FAIL/WARN` 计数与角色判断（发布端/消费端），便于快速定位问题在哪一端。脚本为 POSIX bash，无额外依赖（仅需 `ip`、`ping`、`timeout` 等标准命令）。

### 5.8 当前未纳入

自车速度补偿、IMU 动态姿态修正、目标跟踪/聚类、地面点过滤、二进制 UDP 的上层解析库、多雷达时间同步——均留作第二阶段。

---

## 6. 后续可扩展

- **目标跟踪**：需先确认雷达是否输出跟踪 TLV（1010/1012），当前 TLV 1021 恒为 0。
- **自车运动补偿**：车载场景接入轮速计/IMU，补偿多普勒与姿态。
- **地面点过滤**：基于 `Z车 ≈ 0` 剔除地面回波。
- **DDS 多机发现加固**：若 AP 屏蔽组播，部署 Discovery Server 或 Zenoh 桥接（见 §5.4）。

ROS2 话题输出、UDP 旁路、systemd 常驻与两端连通性检查脚本均已在 §5 实施并在 RK3588 现场验证；§5.6 可用于后续复核。

---

## 7. 故障排查速查表

| 现象                                 | 可能原因                   | 处理                                   |
| ---------------------------------- | ---------------------- | ------------------------------------ |
| `lsusb` 无 `1a86` 设备                | USB 线/供电/接口            | 换数据线、换 Host 口、查模块电源灯                 |
| `/dev/ttyUSB*` 不存在                 | 节点名不同                  | 查 `/dev/ttyACM*`、`/dev/ttyCH343USB*` |
| `modprobe: Module ch341 not found` | 内置驱动（=y），无 .ko         | 正常现象，无需处理                            |
| `/lib/modules/6.1.118` 不存在         | 一体化内核                  | 正常现象                                 |
| 有节点但 `cat` 无输出                     | 未设 921600 波特率          | 用 `radar_node` 验证                    |
| 帧号不连续 / `len_ok=False`             | 波特率不匹配 / 线材 / 芯片品质     | 先换 USB 线，再换模块；优先 CP2102/FT232        |
| 雷达反复重启                             | 用模块 VCC 供电             | 改独立 5V 电源（≥0.6A）                     |
| 有帧头但无点云                            | 场景无有效目标                | 放置运动目标复测                             |
| `ModuleNotFoundError: serial`      | 缺 pyserial             | `apt install -y python3-serial`      |
| `Package 'srm60_radar' not found`  | 未 source ROS2 / 工作空间环境 | 每个新终端执行 §3.6 的 source 命令             |
