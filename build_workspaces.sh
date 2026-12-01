#!/usr/bin/env bash
set -e
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash

python3 - <<'PY'
from ament_index_python.packages import get_package_share_directory
for package in ('rmf_building_map_tools', 'turtlebot4_gz_bringup',
                'rmf_building_sim_gz_plugins', 'rmf_robot_sim_gz_plugins',
                'ros_gz_bridge', 'rmf_demos_assets', 'rmf_demos_tasks',
                'rmf_demos_fleet_adapter'):
    try:
        get_package_share_directory(package)
    except LookupError:
        raise SystemExit(f'Missing {package}. Run bash install_dependencies.sh first.')
PY

cd "$PROJECT_ROOT/rmf_ws"
# Build demo launch files and generated maps; use binary dependencies for the rest.
# Map generation also downloads models and requires internet access.
colcon build --symlink-install --packages-select rmf_demos_maps rmf_demos rmf_demos_gz
source install/setup.bash

cd "$PROJECT_ROOT/social_nav_ws"
colcon build --symlink-install --packages-select sicnav_airport_bringup
# Gazebo state reader plugin lives in a nested folder that colcon does not scan by default.
colcon build --base-paths src/sicnav-rmf-airport/ros2 --packages-select sicnav_state_reader
echo 'Build completed. Next: bash run_airport.sh'
