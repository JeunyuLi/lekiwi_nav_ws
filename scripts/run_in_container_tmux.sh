#!/usr/bin/env bash
# 容器内 tmux：sensor / slam / nav / ctrl / record。
# 命令只预填，不按回车。在容器里执行本脚本会创建或直接 attach 会话。
# 可选环境变量:
#   LEKIWI_TMUX_NO_ATTACH=1 或无控制终端时：创建/复用会话后不 attach，前台 tail 保活。
set -euo pipefail

cd /overlay_ws/lekiwi_nav_ws

session="lekiwi_nav_ws"

if ! command -v tmux >/dev/null 2>&1; then
    echo "run_in_container_tmux: tmux 未安装，请使用含 tmux 的 dev 镜像" >&2
    exec bash -l
fi

# 等目标 pane 的交互式 shell 打出提示符再发命令。否则 send-keys 会抢在
# ~/.bashrc 之前到达，被 tty 裸回显并与横幅粘连。
# 轮询 capture-pane 直到末行出现提示符（$ / #），最多 ~5s；超时也继续。
wait_pane_ready() {
    local target="$1"
    local tries=0
    while [ "$tries" -lt 100 ]; do
        if tmux capture-pane -p -t "$target" 2>/dev/null \
            | grep -qE '[#$][[:space:]]*$'; then
            return 0
        fi
        sleep 0.05
        tries=$((tries + 1))
    done
}

# 等 pane 就绪后把命令留在提示符上，不发送 Enter。
send_cmd() {
    local target="$1"
    local command="$2"
    wait_pane_ready "$target"
    tmux send-keys -t "$target" "$command"
}

# 当前行留下 shown。alternate 写入该 pane 的 bash 历史，并清掉更早的历史，
# 所以上下箭头只在这两条命令之间切换。两条命令都不执行。
offer_cmd() {
    local target="$1"
    local shown="$2"
    local alternate="$3"
    wait_pane_ready "$target"
    tmux send-keys -t "$target" " HISTCONTROL=ignoreboth" C-m
    wait_pane_ready "$target"
    tmux send-keys -t "$target" " history -c" C-m
    wait_pane_ready "$target"
    tmux send-keys -t "$target" " history -s '${alternate}'" C-m
    wait_pane_ready "$target"
    tmux send-keys -t "$target" "$shown"
}

if ! tmux has-session -t "$session" 2>/dev/null; then
    tmux new-session -d -s "$session" -n sensor

    tmux new-window -t "$session" -n slam
    tmux split-window -h -t "${session}:slam.0"
    # 左格建图，右格定位。提示符上是 Cartographer，上箭头换成 cuVSLAM。
    # use_sim_time 默认 false（跟墙钟）。放 rosbag 时改成 true，并 ros2 bag play --clock。
    offer_cmd "${session}:slam.0" \
        "ros2 launch robot_slam_bringup cartographer_slam.launch.py use_sim_time:=false" \
        "ros2 launch robot_slam_bringup cuvslam_slam.launch.py use_sim_time:=false"
    offer_cmd "${session}:slam.1" \
        "ros2 launch robot_slam_bringup cartographer_localization.launch.py use_sim_time:=false" \
        "ros2 launch robot_slam_bringup cuvslam_localization.launch.py use_sim_time:=false"

    tmux new-window -t "$session" -n nav
    # 提示符上是 Cartographer，上箭头换成 cuVSLAM。两条命令都不执行。
    offer_cmd "${session}:nav.0" \
        "ros2 launch robot_navigation_bringup navigation.launch.py slam:=cartographer" \
        "ros2 launch robot_navigation_bringup navigation.launch.py slam:=cuvslam"

    tmux new-window -t "$session" -n ctrl
    tmux split-window -h -t "${session}:ctrl.0"
    send_cmd "${session}:ctrl.0" \
        "ros2 launch lekiwi_ros2 lekiwi_base.launch.py"
    send_cmd "${session}:ctrl.1" \
        "ros2 run teleop_twist_keyboard teleop_twist_keyboard"

    tmux new-window -d -t "$session" -n record

    send_cmd "${session}:sensor.0" \
        "ros2 launch robot_sensor_bringup robot_sensor_bringup.launch.py"

    tmux select-window -t "${session}:sensor"
else
    # 会话在这次改动之前就存在时，nav 窗格仍是空提示符。
    # 末行只有提示符才预填，已经输入或正在跑的命令不动。
    if tmux list-panes -t "${session}:nav" >/dev/null 2>&1; then
        nav_last="$(tmux capture-pane -p -t "${session}:nav.0" | sed '/^[[:space:]]*$/d' | tail -1)"
        if printf '%s\n' "$nav_last" | grep -qE '[#$][[:space:]]*$'; then
            offer_cmd "${session}:nav.0" \
                "ros2 launch robot_navigation_bringup navigation.launch.py slam:=cartographer" \
                "ros2 launch robot_navigation_bringup navigation.launch.py slam:=cuvslam"
        fi
    fi
    if ! tmux list-panes -t "${session}:record" >/dev/null 2>&1; then
        tmux new-window -d -t "$session" -n record
    fi
fi

# 点底部状态栏上的 sensor / slam / nav / ctrl / record 即可切换窗口。
tmux set-option -t "$session" mouse on

if [ "${LEKIWI_TMUX_NO_ATTACH:-0}" = "1" ] || [ ! -t 1 ]; then
    echo "run_in_container_tmux: session ${session} running in background (no attach); use: tmux attach -t ${session}" >&2
    exec tail -f /dev/null
fi

tmux attach-session -t "$session"
