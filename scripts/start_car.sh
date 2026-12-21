#!/usr/bin/env bash
ROS_SETUP="/opt/ros/$(ls /opt/ros | head -n1)/setup.bash"
WORLD="$HOME/gz_yolo_project/worlds/car_world.sdf"
SW="GALLIUM_DRIVER=llvmpipe LIBGL_ALWAYS_SOFTWARE=1"

pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f yolo_node.py; pkill -f capture_node.py; pkill -f teleop_twist_keyboard
sleep 1

open_term() {
  gnome-terminal --title="$1" -- bash -c "source $ROS_SETUP; $2; exec bash"
}

open_term "1 Server" "$SW gz sim -r -s --headless-rendering $WORLD"
sleep 4
open_term "2 Gazebo Window" "$SW gz sim -g --render-engine-gui ogre"
sleep 2
open_term "3 Bridge" "ros2 run ros_gz_bridge parameter_bridge '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'"
sleep 2
open_term "4 Keyboard Drive" "echo 'Click here, then use i j k l , keys. k = stop.'; ros2 run teleop_twist_keyboard teleop_twist_keyboard"
