#!/usr/bin/env bash
# Build the ROS1 Noetic lidar, SLAM and navigation workspace without sudo.
#
# Installs from source into ~/ros1_ws (override with R1_ROS1_WS):
#   rplidar_ros (Slamtec, A2M12), hector_mapping, navigation (move_base, amcl,
#   costmap_2d, navfn, dwa_local_planner, recoveries), move_base_msgs and
#   tf2_sensor_msgs. map_server is skipped because it needs libSDL; the Hub
#   worker saves and loads maps itself.
#
# Re-running is safe: existing checkouts are kept and only rebuilt.
set -euo pipefail

WS="${R1_ROS1_WS:-$HOME/ros1_ws}"
JOBS="${R1_ROS1_JOBS:-4}"
SRC="$WS/src"
mkdir -p "$SRC"

clone() {  # url branch directory
  if [ ! -d "$SRC/$3/.git" ]; then
    git clone --depth 1 --branch "$2" "$1" "$SRC/$3"
  fi
}

clone https://github.com/Slamtec/rplidar_ros.git master rplidar_ros
clone https://github.com/tu-darmstadt-ros-pkg/hector_slam.git noetic-devel hector_slam
clone https://github.com/ros-planning/navigation.git noetic-devel navigation
clone https://github.com/ros-planning/navigation_msgs.git ros1 navigation_msgs
clone https://github.com/ros/geometry2.git noetic-devel geometry2

ignore() { for p in "$@"; do [ -d "$p" ] && touch "$p/CATKIN_IGNORE"; done; }
# Only hector_mapping is needed; the other hector packages need Qt/GeoTIFF.
ignore "$SRC"/hector_slam/hector_geotiff* "$SRC"/hector_slam/hector_trajectory_server \
       "$SRC"/hector_slam/hector_imu_attitude_to_tf "$SRC"/hector_slam/hector_imu_tools \
       "$SRC"/hector_slam/hector_slam_launch "$SRC"/hector_slam/hector_map_server \
       "$SRC"/hector_slam/hector_compressed_map_transport "$SRC"/hector_slam/hector_marker_drawing \
       "$SRC"/hector_slam/hector_nav_msgs "$SRC"/hector_slam/hector_map_tools \
       "$SRC"/hector_slam/hector_slam
# map_server needs libSDL-image; fake_localization is unused.
ignore "$SRC"/navigation/map_server "$SRC"/navigation/fake_localization "$SRC"/navigation/navigation
# Use the installed Noetic geometry2; build only the missing tf2_sensor_msgs.
for p in "$SRC"/geometry2/*/; do
  [ "$(basename "$p")" = tf2_sensor_msgs ] || touch "$p/CATKIN_IGNORE"
done

# Keep ROS2 variables out of the Noetic build.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH RMW_IMPLEMENTATION ROS_VERSION ROS_DISTRO \
      ROS_PYTHON_VERSION PYTHONPATH CMAKE_PREFIX_PATH ROS_PACKAGE_PATH || true
set +u
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
set -u
cd "$WS"
catkin_make -DCMAKE_BUILD_TYPE=Release -j"$JOBS"
echo "ROS1 workspace ready: source $WS/devel/setup.bash"
