#!/bin/bash
# Builds everything in ./work without root, Docker or Gazebo (tested on Ubuntu 24.04, 2 cores, about 5 minutes).
set -e
HERE=$(cd "$(dirname "$0")" && pwd); W=$HERE/work; mkdir -p $W/src; cd $W
export MAMBA_ROOT_PREFIX=$W/root
[ -x bin/micromamba ] || curl -sL https://conda.anaconda.org/conda-forge/linux-64/micromamba-2.0.5-0.tar.bz2 | tar xj bin/micromamba
[ -d root/envs/ros ] || ./bin/micromamba create -y -q -n ros -c robostack-staging -c conda-forge \
  ros-humble-ros-base ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-tf2-ros ros-humble-tf2-eigen ros-humble-tf2-geometry-msgs \
  ros-humble-nav-msgs ros-humble-visualization-msgs ros-humble-example-interfaces ros-humble-message-filters compilers cmake make pkg-config \
  colcon-common-extensions nlohmann_json "setuptools=68" eigen "fast_float=8" utfcpp fmt libgl-devel libegl-devel libopengl-devel xorg-libx11 xorg-libxt matplotlib
get() { [ -d src/$3 ] || { git clone -q $1 src/$3 && git -C src/$3 checkout -q $2; }; }
get https://github.com/mit-acl/mighty.git 565ac01 mighty                  # first public version, 7 Nov 2025, one week before the paper
get https://github.com/kotakondo/dynus_interfaces.git 8b7237d dynus_interfaces
get https://github.com/kotakondo/DecompROS2.git a2bc42e DecompROS2
grep -q make_ros_timer src/mighty/src/mighty/mighty_node.cpp || python3 $HERE/prepare.py src/mighty
# The RViz display plug-ins are not needed for flying: keep their headers, skip their build.
cat > src/DecompROS2/decomp_rviz_plugins/CMakeLists.txt <<'C'
cmake_minimum_required(VERSION 3.8)
project(decomp_rviz_plugins)
foreach(p ament_cmake decomp_ros_msgs decomp_util nav_msgs sensor_msgs geometry_msgs pcl_conversions)
  find_package(${p} REQUIRED)
endforeach()
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_dependencies(decomp_ros_msgs decomp_util nav_msgs sensor_msgs geometry_msgs pcl_conversions)
ament_package()
C
printf 'cmake_minimum_required(VERSION 3.8)\nproject(decomp_test_node)\nfind_package(ament_cmake REQUIRED)\nament_package()\n' > src/DecompROS2/decomp_test_node/CMakeLists.txt
eval "$(./bin/micromamba shell hook -s bash)"; micromamba activate ros
export CXXFLAGS="$CXXFLAGS -isystem $CONDA_PREFIX/include/eigen3 -Wno-error -include cassert" CPLUS_INCLUDE_PATH=$CONDA_PREFIX/include/eigen3
export CMAKE_PREFIX_PATH=$W/install/decomp_util:$CMAKE_PREFIX_PATH:$CONDA_PREFIX
colcon build --base-paths src --executor sequential --packages-up-to mighty --cmake-args -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=$CONDA_PREFIX/bin/python
echo "Done. Try: RATE=0.25 bash run.sh static_test.py first 60 60"
