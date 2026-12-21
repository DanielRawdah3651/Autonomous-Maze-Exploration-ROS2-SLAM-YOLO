#!/usr/bin/env bash
ROS_DISTRO_DIR="$(ls /opt/ros | head -n1)"
ROS_SETUP="/opt/ros/$ROS_DISTRO_DIR/setup.bash"
WORLD="$HOME/gz_yolo_project/worlds/ball_world_gui.sdf"
SW="GALLIUM_DRIVER=llvmpipe LIBGL_ALWAYS_SOFTWARE=1"

if ! command -v gnome-terminal >/dev/null; then
  echo "Installing gnome-terminal..."
  sudo apt install -y gnome-terminal dbus-x11 || exit 1
fi

pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f yolo_node.py; pkill -f capture_node.py
sleep 1

open_term() {
  local title="$1" cmd="$2"
  gnome-terminal --title="$title" -- bash -c "source $ROS_SETUP; $cmd; exec bash"
}

open_term "1 Server" "$SW gz sim -r -s --headless-rendering $WORLD"
sleep 4
open_term "2 Gazebo Window" "$SW gz sim -g --render-engine-gui ogre"
sleep 2
open_term "3 Bridge + Capture" "ros2 run ros_gz_bridge parameter_bridge '/camera@sensor_msgs/msg/Image[gz.msgs.Image' & sleep 3; python3 $HOME/gz_yolo_project/nodes/capture_node.py"
sleep 2
open_term "4 YOLO" "source $HOME/yolo_env/bin/activate; python3 $HOME/gz_yolo_project/nodes/yolo_node.py --ros-args -p image_topic:=/camera"

echo "Started. Capture with:  ros2 service call /capture std_srvs/srv/Trigger"
