#!/usr/bin/env bash
# Launch Minos robot bringup (tag localization) and Nav2 in two terminals.
# Usage: ./launch_robot_nav.sh [nav_delay_seconds]   (default delay: 5)

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
NAV_DELAY="${1:-5}"

SETUP="source /opt/ros/jazzy/setup.bash && source '$WS_DIR/install/setup.bash'"

if [ ! -f "$WS_DIR/install/setup.bash" ]; then
    echo "Erreur: $WS_DIR/install/setup.bash introuvable. Lance 'colcon build' d'abord." >&2
    exit 1
fi

# Terminal 1: robot bringup
gnome-terminal --title="Minos bringup" -- bash -c "
$SETUP
ros2 launch minos_bringup robot.launch.py localization:=true localization_tags_only:=true
exec bash"

# Terminal 2: navigation (small delay so bringup/TF is up first)
gnome-terminal --title="Minos navigation" -- bash -c "
$SETUP
sleep $NAV_DELAY
ros2 launch minos_navigation navigation.launch.py
exec bash"
