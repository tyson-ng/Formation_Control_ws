#!/usr/bin/env bash
set -e

WS_DIR="$HOME/Son_Data/Workspace/Formation_Control_ws"
source /opt/ros/jazzy/setup.bash
source "$WS_DIR/install/setup.bash"

RES=$(xrandr | grep '\*' | awk '{print $1}' | head -n1)
SCREEN_W=${RES%x*}
SCREEN_H=${RES#*x}
SCREEN_W=${SCREEN_W:-1920}
SCREEN_H=${SCREEN_H:-1080}

TOP_BAR=32
HALF_W=$((SCREEN_W / 2))
USABLE_H=$((SCREEN_H - TOP_BAR))
HALF_H=$((USABLE_H / 2))

cleanup() {
    trap - EXIT INT TERM
    echo "Dang tat toan bo mo phong, cac node V0.3 va PlotJuggler..."
    pkill -INT -f "formation_node" 2>/dev/null || true
    pkill -INT -f "actuator_sim_node" 2>/dev/null || true
    sleep 0.2
    pkill -9 -f "gz sim" 2>/dev/null || true
    pkill -9 -f "ruby.*gz" 2>/dev/null || true
    pkill -9 -f "parameter_bridge" 2>/dev/null || true
    pkill -9 -f "formation_observer" 2>/dev/null || true
    pkill -9 -f "formation_node" 2>/dev/null || true
    pkill -9 -f "actuator_sim_node" 2>/dev/null || true
    pkill -9 -f "odom_realism_node" 2>/dev/null || true
    pkill -9 -f "lidar_realism_filter" 2>/dev/null || true
    pkill -9 -f "rviz2" 2>/dev/null || true
    pkill -9 -f "plotjuggler" 2>/dev/null || true
    kill 0 2>/dev/null || true
}
trap cleanup EXIT INT TERM

ros2 launch amr_formation_bringup sim_bringup.launch.py gui:=true "$@" &
ros2 run plotjuggler plotjuggler --layout "$WS_DIR/src/amr_formation_bringup/config/plotjuggler_layout.xml" &

tile_window() {
    local title="$1"
    local x="$2"
    local y="$3"
    local w="$4"
    local h="$5"
    wmctrl -r "$title" -b remove,maximized_vert,maximized_horz 2>/dev/null || true
    wmctrl -r "$title" -e "0,$x,$y,$w,$h" 2>/dev/null || true
}

for _ in $(seq 1 40); do
    sleep 0.5
    tile_window "Gazebo"      0         "$TOP_BAR"             "$HALF_W" "$HALF_H"
    tile_window "RViz"        0         "$((TOP_BAR + HALF_H))" "$HALF_W" "$HALF_H"
    tile_window "PlotJuggler" "$HALF_W" "$TOP_BAR"             "$HALF_W" "$USABLE_H"
done

wait
