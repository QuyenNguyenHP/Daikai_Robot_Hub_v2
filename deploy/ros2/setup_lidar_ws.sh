#!/usr/bin/env bash
# Build the ROS2 Foxy lidar and SLAM workspace without sudo.
#
# Builds from source into ~/ros2_lidar_ws (override with R1_LIDAR_WS):
#   sllidar_ros2 (Slamtec driver, RPLIDAR A2M12), rf2o_laser_odometry (odometry
#   from laser scans; the humanoid has no wheel odometry) and slam_toolbox.
# Nav2 (amcl, map_server, planner, controller, bt_navigator) comes from the
# installed /opt/ros/foxy packages.
#
# Re-running is safe: existing checkouts are kept and only rebuilt.
set -euo pipefail

WS="${R1_LIDAR_WS:-$HOME/ros2_lidar_ws}"
JOBS="${R1_LIDAR_JOBS:-2}"     # slam_toolbox needs about 1.5 GB per compiler job
SRC="$WS/src"
mkdir -p "$SRC"

clone() {  # url branch directory
  if [ ! -d "$SRC/$3/.git" ]; then
    git clone --depth 1 --branch "$2" "$1" "$SRC/$3"
  fi
}

clone https://github.com/Slamtec/sllidar_ros2.git main sllidar_ros2
clone https://github.com/MAPIRlab/rf2o_laser_odometry.git ros2 rf2o_laser_odometry
clone https://github.com/SteveMacenski/slam_toolbox.git foxy-devel slam_toolbox

# Foxy ships tf2_geometry_msgs.h only; rf2o's ros2 branch includes the .hpp.
if [ ! -f /opt/ros/foxy/include/tf2_geometry_msgs/tf2_geometry_msgs.hpp ]; then
  grep -rl 'tf2_geometry_msgs/tf2_geometry_msgs.hpp' "$SRC/rf2o_laser_odometry" | \
    xargs -r sed -i 's#tf2_geometry_msgs/tf2_geometry_msgs.hpp#tf2_geometry_msgs/tf2_geometry_msgs.h#'
fi

unset PYTHONPATH CMAKE_PREFIX_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_PACKAGE_PATH \
      ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION || true
set +u
# shellcheck disable=SC1091
source /opt/ros/foxy/setup.bash
set -u
cd "$WS"
export MAKEFLAGS="-j$JOBS"
colcon build --merge-install --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
echo "ROS2 lidar workspace ready: source $WS/install/setup.bash"
