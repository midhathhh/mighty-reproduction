# MIGHTY (MIT ACL) without Gazebo, following the authors' own --jetson build path.
FROM ros:humble
ENV DEBIAN_FRONTEND=noninteractive ROS_DISTRO=humble
RUN apt-get update && apt-get install -y --no-install-recommends \
    git tmux tmuxp make wget xterm build-essential python3-vcstool python3-pip python3-numpy \
    ros-humble-desktop ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-tf2-tools \
    ros-humble-tf-transformations ros-humble-example-interfaces python3-colcon-common-extensions \
    libpcl-dev libeigen3-dev libomp-dev libarmadillo-dev nlohmann-json3-dev \
 && rm -rf /var/lib/apt/lists/*
ENV C=/root/code
WORKDIR $C/mighty_ws/src
RUN git clone --depth 1 --branch v0.0.8 https://github.com/mit-acl/mighty.git
WORKDIR $C/mighty_ws
RUN vcs import src < src/mighty/mighty.repos \
 && mkdir -p $C/decomp_ws/src $C/livox_ws/src \
 && mv src/DecompROS2 $C/decomp_ws/src/ \
 && mv src/livox_ros_driver2 $C/livox_ws/src/ \
 && mv src/Livox-SDK2 $C/Livox-SDK2
SHELL ["/bin/bash", "-c"]
ENV MAKEFLAGS=-j2
WORKDIR $C/decomp_ws
RUN source /opt/ros/humble/setup.bash && A="--executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release" \
 && colcon build --packages-select decomp_util $A && source install/setup.bash && colcon build $A && rm -rf log
RUN cd $C/Livox-SDK2 && mkdir -p build && cd build && cmake .. && make && make install && make clean
RUN source /opt/ros/humble/setup.bash && cd $C/livox_ws/src/livox_ros_driver2 && ./build.sh humble
WORKDIR $C/mighty_ws
RUN source /opt/ros/humble/setup.bash && source $C/decomp_ws/install/setup.bash \
 && export CMAKE_PREFIX_PATH=$C/livox_ws/install/livox_ros_driver2:$C/decomp_ws/install/decomp_util:$CMAKE_PREFIX_PATH \
 && colcon build --executor sequential \
    --packages-ignore gazebo_dev gazebo_ros gazebo_plugins gazebo_ros_pkgs realsense_gazebo_plugin ros2_livox_simulation mighty \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_SIMULATION=OFF
RUN source /opt/ros/humble/setup.bash && source $C/decomp_ws/install/setup.bash && source install/setup.bash && export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 CXXFLAGS="--param ggc-min-expand=10 --param ggc-min-heapsize=32768" && colcon build --executor sequential --packages-ignore gazebo_dev gazebo_ros gazebo_plugins gazebo_ros_pkgs realsense_gazebo_plugin ros2_livox_simulation --packages-select mighty --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_SIMULATION=OFF
RUN echo 'source /opt/ros/humble/setup.bash; source /root/code/decomp_ws/install/setup.bash; source /root/code/mighty_ws/install/setup.bash; export LD_LIBRARY_PATH=/root/code/livox_ws/install/livox_ros_driver2/lib:$LD_LIBRARY_PATH' >> /root/.bashrc
