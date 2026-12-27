#!/usr/bin/env bash
if [[ ! -t 1 ]]; then
	if command -v x-terminal-emulator >/dev/null 2>&1; then
		exec x-terminal-emulator -e bash "$0" "$@"
	fi
	printf 'No terminal emulator found; run this script from a terminal.\n' >&2
	exit 1
fi

set -Eeuo pipefail

# 保证出错时绝对不闪退
pause_exit() {
	printf '\n发生错误，按回车键关闭窗口 ...\n' >&2
	read -r _ < /dev/tty || sleep 10
	exit 1
}

WORKSPACE="/home/action/code/27volleyballmcu/PC2"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
PACKAGES=(action_planner control mcu d455_camera)
MCU_IP="${MCU_IP:-192.168.1.100}"
MCU_PORT="${MCU_PORT:-5000}"


usage() {
	printf 'Usage: MCU_IP=<address> MCU_PORT=<port> bash %s [--build]\n' "$0"
	printf '  MCU_IP    MCU Ethernet IPv4 address (default: %s).\n' "$MCU_IP"
	printf '  MCU_PORT  MCU TCP port (default: %s).\n' "$MCU_PORT"
	printf '  --build  Rebuild runtime packages before starting.\n'
}

case "${1:-}" in
	--build) BUILD=true ;;
	--help|-h) usage; exit 0 ;;
	'') BUILD=false ;;
	*) usage >&2; exit 2 ;;
esac

if [[ ! "$MCU_IP" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ || ! "$MCU_PORT" =~ ^[0-9]+$ ]] ||
	(( MCU_PORT < 1 || MCU_PORT > 65535 )); then
	printf 'Invalid MCU_IP or MCU_PORT: %s:%s\n' "$MCU_IP" "$MCU_PORT" >&2
	usage >&2
	exit 2
fi

if [[ ! -f "$ROS_SETUP" ]]; then
	printf 'ROS setup not found: %s\n' "$ROS_SETUP" >&2
	pause_exit
fi
set +u
source "$ROS_SETUP"
set -u

if ! command -v colcon >/dev/null 2>&1; then
	printf 'colcon is not available. Install the ROS 2 Jazzy colcon tools first.\n' >&2
	pause_exit
fi

cd "$WORKSPACE"

if ! command -v gnome-terminal >/dev/null 2>&1; then
	printf 'gnome-terminal is not available.\n' >&2
	pause_exit
fi

# 启动前检查是否已有实例，避免重复启动节点
list_running_nodes() {
	local proc cmd
	for proc in /proc/[0-9]*; do
		[[ "$proc" == "/proc/$$" ]] && continue
		cmd=$(tr '\0' ' ' <"$proc/cmdline" 2>/dev/null) 2>/dev/null || continue
		if [[ "$cmd" == *"${WORKSPACE}/install/"* || "$cmd" == *"${WORKSPACE}/build/"* ]]; then
			printf '  pid %s: %s\n' "${proc#/proc/}" "$cmd"
		fi
	done
	return 0
}

running="$(list_running_nodes)"
if [[ -n "$running" ]]; then
	printf '检测到已有 ROS 2 节点在运行，本次启动已取消：\n%s\n' "$running" >&2
	printf '请先在原终端按 Ctrl-C 停止，或结束上述进程后重试。\n' >&2
	pause_exit
fi

if [[ "$BUILD" == false && -f install/setup.bash ]]; then
	set +u
	source install/setup.bash
	set -u
fi

NEED_BUILD="$BUILD"
if [[ "$NEED_BUILD" == false ]]; then
	for package in "${PACKAGES[@]}"; do
		if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
			printf 'ROS package not installed: %s\n' "$package"
			NEED_BUILD=true
			break
		fi
	done
fi

# 编译前先建日志目录
LOG_DIR="$HOME/robocon_logs/startup_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"

if [[ "$NEED_BUILD" == true ]]; then
	printf '发现未编译的包或指定了 --build，开始编译 ...\n'
	BUILD_LOG="$LOG_DIR/build.log"
	
	# 捕获 colcon build 的失败，防止直接退出
	if ! colcon build --symlink-install --packages-up-to "${PACKAGES[@]}" \
		--cmake-args "-DCMAKE_CXX_FLAGS=-I/opt/ros/${ROS_DISTRO}/include" 2>&1 | tee "$BUILD_LOG"; then
		printf '\n编译失败！请检查上方报错信息。' >&2
		printf '\n完整编译日志已保存到：%s\n' "$BUILD_LOG" >&2
		pause_exit
	fi
fi

if [[ ! -f install/setup.bash ]]; then
	printf 'Workspace build did not produce install/setup.bash.\n' >&2
	pause_exit
fi
set +u
source install/setup.bash
set -u

printf 'MCU TCP endpoint: %s:%s\n' "$MCU_IP" "$MCU_PORT"

WINDOW_INDEX=0
start_node() {
	local name="$1"
	shift
	local x=$((50 + (WINDOW_INDEX % 3) * 450))
	local y=$(((WINDOW_INDEX / 3) * 450))
	WINDOW_INDEX=$((WINDOW_INDEX + 1))
	printf 'Starting %-18s log: %s/%s.log\n' "$name" "$LOG_DIR" "$name"
	gnome-terminal --geometry="50x25+${x}+${y}" --title="$name" -- bash -c '
		workspace=$1; ros_setup=$2; logfile=$3
		shift 3
		if cd "$workspace" && source "$ros_setup" && source install/setup.bash; then
			set -o pipefail
			trap ":" INT
			"$@" 2>&1 | tee "$logfile"
			status=${PIPESTATUS[0]}
			trap - INT
			printf "\n节点已退出，状态码：%s；日志：%s\n" "$status" "$logfile"
		else
			printf "环境加载失败，请检查工作空间和 ROS 安装。\n" >&2
		fi
		exec bash
	' bash "$WORKSPACE" "$ROS_SETUP" "$LOG_DIR/$name.log" "$@"
}

# 启动节点
start_node mcu ros2 run mcu mcu --ros-args -p "mcu_ip:=$MCU_IP" -p "mcu_port:=$MCU_PORT"
start_node control ros2 launch control control_node_launch.py mode:=run
start_node action_planner ros2 launch action_planner action_planner_launch.py \
    mode:=run upper_task:=leg_pvt serve_mode:=high
    #自己改名，leg_vel arm slide serve high low 等等等等
start_node d455_camera ros2 run d455_camera camera

printf '\n启动检查结束。日志：%s\n' "$LOG_DIR"
printf '各节点在独立终端运行，请在对应窗口按 Ctrl-C 停止。\n'
if [[ -t 0 ]]; then
	read -r -p '按回车关闭启动检查窗口 ...' _ || true
fi
