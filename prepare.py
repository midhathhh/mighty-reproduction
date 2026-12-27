#!/usr/bin/env python3
"""Prepares MIT's paper-era planner (mit-acl/mighty, commit 565ac01) for a build without Gazebo.
Two changes only: 1) build just the planner program, 2) run its timers on the ROS clock so a simulated clock can drive it.
The planning code itself is not touched.   usage: prepare.py PATH_TO_MIGHTY"""
import re, sys
r = sys.argv[1]
s = open(r + "/CMakeLists.txt").read(); s = s[:s.index("# Add the fake_sim executable")]
s = re.sub(r"find_package\((gazebo|gazebo_ros|gazebo_msgs)\b.*\n", "", s).replace("${GAZEBO_INCLUDE_DIRS} ", "").replace(" ${GAZEBO_LIBRARY_DIRS}", "")
s += "install(DIRECTORY config worlds DESTINATION share/${PROJECT_NAME})\ninstall(TARGETS mighty DESTINATION lib/${PROJECT_NAME})\nament_package()\n"
open(r + "/CMakeLists.txt", "w").write(s)
H = """
template <typename R, typename P, typename F>
static rclcpp::TimerBase::SharedPtr make_ros_timer(rclcpp::Node *n, std::chrono::duration<R, P> d, F &&f, rclcpp::CallbackGroup::SharedPtr g = nullptr)
{
  return rclcpp::create_timer(n, n->get_clock(), rclcpp::Duration(std::chrono::duration_cast<std::chrono::nanoseconds>(d)), std::forward<F>(f), g);
}
"""
p = r + "/src/mighty/mighty_node.cpp"; s = open(p).read(); n = s.count("this->create_wall_timer("); assert n == 5, n
s = s.replace("this->create_wall_timer(", "make_ros_timer(this, ")
k = [m.end() for m in re.finditer(r"^#include .*\n", s, re.M)][-1]; open(p, "w").write(s[:k] + H + s[k:])
