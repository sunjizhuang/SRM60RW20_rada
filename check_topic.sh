#!/usr/bin/env bash
# SRM60RW20 毫米波雷达 —— ROS2 话题两端连通性一键检查
#
# 用途：在 RK3588（发布端）与局域网消费端各运行一次，输出格式一致，便于对照。
#       检查项涵盖 ROS2 环境、ROS_DOMAIN_ID、网络与组播、话题可见性、
#       发布/订阅数量、数据流，并自动判断本机角色、给出诊断建议。
#
# 用法：
#   bash check_topic.sh                    # 本机自检
#   bash check_topic.sh 192.168.1.10       # 加做对端 ping 检查
#
# 可选环境变量（覆盖默认值）：
#   ROS_DISTRO_NAME   ROS2 发行版，默认 jazzy（Ubuntu 24.04）；若在 jammy 上需设为 humble
#   WS_SETUP          工作区 setup.bash 路径
#   TOPIC_NAME        话题名，默认 /radar/points
#   HZ_SECONDS        hz 采样秒数，默认 5

set -u

TOPIC="${TOPIC_NAME:-/radar/points}"
# 版本对应：Ubuntu 24.04(noble) -> jazzy；Ubuntu 22.04(jammy) -> humble
DISTRO="${ROS_DISTRO_NAME:-jazzy}"
# 用绝对路径：现场以 root 登录时 ~/$HOME 会展开成 /root，而项目位于 /home/neardi
WS_SETUP="${WS_SETUP:-/home/neardi/SRM60RW20_rada/project/ros2_ws/install/setup.bash}"
PEER="${1:-}"
HZ_SECONDS="${HZ_SECONDS:-5}"

PASS=0
FAIL=0
WARN=0

p() { printf '  [PASS] %s\n' "$*"; PASS=$((PASS + 1)); }
f() { printf '  [FAIL] %s\n' "$*"; FAIL=$((FAIL + 1)); }
w() { printf '  [WARN] %s\n' "$*"; WARN=$((WARN + 1)); }
i() { printf '         %s\n' "$*"; }
h() { printf '\n=== %s ===\n' "$*"; }

printf 'SRM60RW20 ROS2 话题连通性检查\n'
printf '时间: %s\n' "$(date '+%F %T %Z')"
printf '主机: %s\n' "$(hostname)"
printf '用户: %s\n' "$(id -un)"

# ---------------------------------------------------------------- 1. ROS2 环境
h '1. ROS2 环境'
if [ -f "/opt/ros/$DISTRO/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "/opt/ros/$DISTRO/setup.bash"
    p "ROS2 $DISTRO 环境已加载"
else
    f "未找到 /opt/ros/$DISTRO/setup.bash（ROS2 未装或版本不符）"
    i "安装: apt install ros-$DISTRO-ros-base"
fi

if [ -f "$WS_SETUP" ]; then
    # shellcheck disable=SC1090
    source "$WS_SETUP"
    p "工作区环境已加载: $WS_SETUP"
else
    w "工作区未找到或未编译: $WS_SETUP"
fi

if command -v ros2 >/dev/null 2>&1; then
    p "ros2 命令可用"
else
    f "ros2 命令不可用，后续检查无法进行"
    printf '\n结论: LINK FAIL —— 先安装 ROS2 并 source 环境。\n'
    exit 1
fi

# ---------------------------------------------------------------- 2. ROS_DOMAIN_ID
h '2. ROS_DOMAIN_ID（两端必须一致）'
if [ -n "${ROS_DOMAIN_ID:-}" ]; then
    i "当前值: $ROS_DOMAIN_ID（显式设置）"
    p "ROS_DOMAIN_ID=$ROS_DOMAIN_ID 已设置"
else
    i "当前值: 未设置（ROS2 默认 0）"
    w "未显式设置 ROS_DOMAIN_ID，将使用默认值 0"
fi
i "本项目约定值为 0；有效范围 0-101，两端必须相同。"

# ---------------------------------------------------------------- 3. 网络与组播
h '3. 网络与组播'
i "本机 IPv4 地址:"
ip -4 -br addr 2>/dev/null | grep -v '^lo' | while read -r line; do i "  $line"; done

if ip route 2>/dev/null | grep -q '^224\.0\.0\.0/4'; then
    p "组播路由存在（224.0.0.0/4）"
else
    w "未发现组播路由 224.0.0.0/4（DDS 发现可能失败）"
    i "检查: ip route | grep 224"
fi

if [ -n "$PEER" ]; then
    if ping -c 2 -W 1 "$PEER" >/dev/null 2>&1; then
        p "对端 $PEER 可达"
    else
        f "对端 $PEER 不可达（检查 IP / 防火墙 / 网线 / WiFi 隔离）"
    fi
else
    i "未指定对端 IP；如需检查连通性: bash check_topic.sh <对端IP>"
fi

# ---------------------------------------------------------------- 4. 话题可见性
h '4. 话题可见性'
TOPICS="$(ros2 topic list 2>/dev/null)"
VISIBLE=0
if printf '%s\n' "$TOPICS" | grep -qxF "$TOPIC"; then
    p "话题 $TOPIC 可见"
    VISIBLE=1
else
    f "话题 $TOPIC 不可见"
    if [ -z "$TOPICS" ]; then
        i "话题列表为空 → 本节点与对端均未发布任何话题，或 DDS 发现完全失败"
    else
        i "当前可见话题: $(printf '%s' "$TOPICS" | tr '\n' ' ')"
    fi
    i "排查: 两端 ROS_DOMAIN_ID 是否一致 / AP 是否屏蔽组播 / 发布端节点是否运行"
fi

# ---------------------------------------------------------------- 5. 发布/订阅数量
h '5. 发布/订阅数量'
NPUB=0
NSUB=0
if [ "$VISIBLE" -eq 1 ]; then
    INFO="$(ros2 topic info "$TOPIC" 2>&1)"
    i "$(printf '%s' "$INFO" | tr '\n' ' ')"
    NPUB="$(printf '%s\n' "$INFO" | sed -n 's/.*Publisher count: *\([0-9][0-9]*\).*/\1/p')"
    NSUB="$(printf '%s\n' "$INFO" | sed -n 's/.*Subscription count: *\([0-9][0-9]*\).*/\1/p')"
    [ -z "$NPUB" ] && NPUB=0
    [ -z "$NSUB" ] && NSUB=0
    i "Publisher=$NPUB  Subscription=$NSUB"
    if [ "$NPUB" -ge 1 ]; then
        p "发现发布端 ($NPUB)"
    else
        w "未发现发布端"
    fi
    if [ "$NSUB" -ge 1 ]; then
        p "发现订阅端 ($NSUB)"
    else
        i "未发现订阅端（对端可能未启动或未跨机发现）"
    fi
else
    i "话题不可见，跳过"
fi

# ---------------------------------------------------------------- 6. 数据流
h '6. 数据流'
DATA_OK=0
if [ "$VISIBLE" -eq 1 ]; then
    HZOUT="$(timeout "$HZ_SECONDS" ros2 topic hz "$TOPIC" 2>&1 || true)"
    if printf '%s\n' "$HZOUT" | grep -q 'average rate'; then
        RATE="$(printf '%s\n' "$HZOUT" | grep 'average rate' | tail -1)"
        p "收到数据: $RATE"
        DATA_OK=1
    else
        f "在 ${HZ_SECONDS}s 内未收到任何数据"
        i "hz 输出尾部: $(printf '%s' "$HZOUT" | tail -2 | tr '\n' ' ')"
    fi

    ECHOOUT="$(timeout 6 ros2 topic echo "$TOPIC" --once 2>&1 || true)"
    if printf '%s\n' "$ECHOOUT" | grep -q 'header:'; then
        p "echo 成功收到一帧 PointCloud2"
    else
        f "echo 未收到数据帧"
    fi
else
    i "话题不可见，跳过"
fi

# ---------------------------------------------------------------- 7. 结论
h '7. 结论与建议'
printf '  本机自检: PASS=%d  FAIL=%d  WARN=%d\n' "$PASS" "$FAIL" "$WARN"

if [ "$NPUB" -ge 1 ] && [ "$NSUB" -eq 0 ]; then
    i "角色判断: 本机为发布端（RK3588）；尚无订阅端发现"
elif [ "$NPUB" -eq 0 ] && [ "$NSUB" -ge 1 ]; then
    i "角色判断: 本机为消费端；未发现发布端 → 检查 RK3588 节点是否运行"
elif [ "$NPUB" -ge 1 ] && [ "$NSUB" -ge 1 ]; then
    i "角色判断: 发布端与订阅端均已发现 → DDS 跨机发现正常"
else
    i "角色判断: 未发现话题参与者 → 检查节点是否启动、Domain ID、组播"
fi

if [ "$VISIBLE" -eq 1 ] && [ "$DATA_OK" -eq 1 ]; then
    printf '\n结论: LINK OK —— 话题可见且有数据流。\n'
    i "两端对照：在另一台机器运行同样脚本，若同样 LINK OK 则链路完全打通。"
elif [ "$VISIBLE" -eq 1 ] && [ "$DATA_OK" -eq 0 ]; then
    printf '\n结论: TOPIC ONLY —— 话题可见但无数据。\n'
    i "若本机为发布端：检查串口链路（§10.8 第 4 层）与雷达供电。"
    i "若本机为消费端：发布端可能未实际发送数据，检查 RK3588 节点日志。"
else
    printf '\n结论: LINK FAIL —— 话题不可见。\n'
    i "按顺序排查: ① 两端 ROS_DOMAIN_ID 一致 ② 发布端节点运行 ③ AP 放行组播"
    i "④ 若组播不可用，改用 UDP 旁路（§10.6）或在 AP 部署 Discovery Server。"
fi
printf '\n'
