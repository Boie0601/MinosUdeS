#!/usr/bin/env bash
set -eo pipefail
# Launch each MINOS node in its own GNOME Terminal window for debugging.
# ROS Jazzy must be sourced before the MINOS workspace overlay.

MINOS_DIR="${MINOS_DIR:-$HOME/Minos}"
SIM="false"
LAUNCH_RVIZ="true"
LAUNCH_EKF="false"  # The EKF node is commented out in the original launch file.
RVIZ_CONFIG=""

usage() {
    cat <<'EOF'
Usage: ./launch_minos_debug.sh [options]

Options:
  --sim                 Pass sim:=true to the Xacro model
  --no-rviz             Do not launch RViz
  --rviz-config PATH    Use a custom RViz configuration
  --ekf                  Also launch robot_localization/ekf_node
  -h, --help            Show this help

Environment:
  MINOS_DIR             Workspace path, default: $HOME/Minos
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --sim)
            SIM="true"
            shift
            ;;
        --no-rviz)
            LAUNCH_RVIZ="false"
            shift
            ;;
        --rviz-config)
            [[ $# -ge 2 ]] || { echo "Error: --rviz-config requires a path." >&2; exit 2; }
            RVIZ_CONFIG="$2"
            shift 2
            ;;
        --ekf)
            LAUNCH_EKF="true"
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if ! command -v gnome-terminal >/dev/null 2>&1; then
    echo "Error: gnome-terminal is required." >&2
    exit 1
fi

if [[ ! -d "$MINOS_DIR" ]]; then
    echo "Error: workspace not found: $MINOS_DIR" >&2
    exit 1
fi

if [[ ! -f "$MINOS_DIR/install/setup.bash" ]]; then
    echo "Error: $MINOS_DIR/install/setup.bash not found. Build the workspace first." >&2
    exit 1
fi

# Source once here so ros2 can locate the installed package share directory.
set +u
source /opt/ros/jazzy/setup.bash
source "$MINOS_DIR/install/setup.bash"
set -u

PKG_SHARE="$(ros2 pkg prefix --share minos_application)"
MODEL_PATH="$PKG_SHARE/description/minos_urdf/minos_robot.xacro"
EKF_CONFIG="$PKG_SHARE/config/ekf.yaml"

if [[ -z "$RVIZ_CONFIG" ]]; then
    RVIZ_CONFIG="$PKG_SHARE/rviz/minos.rviz"
fi

[[ -f "$MODEL_PATH" ]] || { echo "Error: Xacro file not found: $MODEL_PATH" >&2; exit 1; }
if [[ "$LAUNCH_RVIZ" == "true" ]]; then
    [[ -f "$RVIZ_CONFIG" ]] || { echo "Error: RViz config not found: $RVIZ_CONFIG" >&2; exit 1; }
fi
if [[ "$LAUNCH_EKF" == "true" ]]; then
    [[ -f "$EKF_CONFIG" ]] || { echo "Error: EKF config not found: $EKF_CONFIG" >&2; exit 1; }
fi

# Opens one node per terminal. exec bash keeps the terminal open after Ctrl+C
# or after a node exits, so its output remains available for debugging.
open_terminal() {
    local title="$1"
    local command="$2"
    local workspace_q
    printf -v workspace_q '%q' "$MINOS_DIR"

    gnome-terminal --window --title="$title" -- bash -lc \
        "cd $workspace_q && \
         source /opt/ros/jazzy/setup.bash && \
         source install/setup.bash && \
         echo '[MINOS] $title' && \
         $command; \
         status=\$?; \
         echo; echo '[MINOS] $title exited with status' \$status; \
         exec bash" &
}

printf -v model_q '%q' "$MODEL_PATH"
printf -v sim_q '%q' "$SIM"
printf -v rviz_q '%q' "$RVIZ_CONFIG"
printf -v ekf_q '%q' "$EKF_CONFIG"

# Equivalent to the robot_state_publisher Node with Xacro-generated description.
open_terminal "MINOS - robot_state_publisher" \
    "ROBOT_DESCRIPTION=\$(xacro $model_q sim:=$sim_q) && ros2 run robot_state_publisher robot_state_publisher --ros-args -p use_sim_time:=false -p \"robot_description:=\$ROBOT_DESCRIPTION\""

if [[ "$LAUNCH_RVIZ" == "true" ]]; then
    open_terminal "MINOS - RViz2" \
        "ros2 run rviz2 rviz2 -d $rviz_q --ros-args -p use_sim_time:=false"
fi

open_terminal "MINOS - motor_to_odom" \
    "ros2 run minos_application motor_to_odom --ros-args -r __node:=motor_to_odom -p use_sim_time:=false"

open_terminal "MINOS - state_machine" \
    "ros2 run minos_application state_machine --ros-args -r __node:=state_machine -p use_sim_time:=false"

open_terminal "MINOS - plc_com" \
    "ros2 run minos_application plc_com --ros-args -r __node:=plc_com -p use_sim_time:=false"

# Not launched by default because it was commented out in the supplied launch file.
if [[ "$LAUNCH_EKF" == "true" ]]; then
    open_terminal "MINOS - EKF" \
        "ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node --params-file $ekf_q -p use_sim_time:=false"
fi

wait
echo "MINOS debug terminals launched."
