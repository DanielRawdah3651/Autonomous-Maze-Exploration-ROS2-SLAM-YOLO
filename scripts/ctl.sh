#!/usr/bin/env bash
P="$HOME/gz_yolo_project"
SW="GALLIUM_DRIVER=llvmpipe LIBGL_ALWAYS_SOFTWARE=1"
source /opt/ros/$(ls /opt/ros | head -n1)/setup.bash

closeall() { pkill -f gnome-terminal-server; }

killall_procs() {
  for p in "gz sim" parameter_bridge yolo_node.py capture_node.py mission_node.py \
           teleop_twist_keyboard auto_explore.py online_async_launch \
           async_slam_toolbox_node rviz2 static_transform_publisher; do
    pkill -f "$p"
  done
}

start() {
  killall_procs; sleep 1
  python3 $P/scripts/make_ball_maze.py ${1:+"$1"}
  source "$P/scripts/tabs.sh"; touch "$TABDIR/RUNNING"

  open_term "1 Server" "$SW gz sim -r -s --headless-rendering $P/worlds/maze_balls.sdf"; sleep 4
  open_term "2 Gazebo Window" "$SW gz sim -g --render-engine-gui ogre"; sleep 2
  open_term "3 Bridge + TF" "ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.12 --frame-id base_link --child-frame-id lidar_link & ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' '/camera@sensor_msgs/msg/Image[gz.msgs.Image' '/model/car/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' --ros-args -r /model/car/tf:=/tf"; sleep 5
  open_term "4 SLAM Toolbox" "ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$P/config/slam_params.yaml use_sim_time:=true"; sleep 4
  open_term "5 RViz" "$SW rviz2 -d $P/config/slam.rviz --ros-args -p use_sim_time:=true"; sleep 4
  open_term "6 Capture" "python3 $P/nodes/capture_node.py"
  open_term "7 YOLO" "source $HOME/yolo_env/bin/activate; python3 $P/nodes/yolo_node.py --ros-args -p image_topic:=/camera"; sleep 10
  open_term "8 Mission" "python3 $P/nodes/mission_node.py --ros-args -p use_sim_time:=true -p min_size_px:=55.0 -p spin_min_px:=30.0"; sleep 2
  open_term "9 Auto Explore" "python3 $P/nodes/auto_explore.py --ros-args -p use_sim_time:=true"
  echo "Started. Use: ctl.sh stop (save map + close all) or ctl.sh kill (close all)"
}

view() {
  f=$(ls -t $P/maps/*.pgm 2>/dev/null | head -1)
  [ -z "$f" ] && { echo "No maps found"; return; }
  echo "Opening $f"
  python3 -c "import sys; from PIL import Image; Image.open(sys.argv[1]).save('/tmp/map.png')" "$f" \
    && explorer.exe "$(wslpath -w /tmp/map.png)"
}

stop() {
  mkdir -p "$P/maps"
  NAME="$P/maps/room_$(date +%Y%m%d_%H%M%S)"
  pkill -f auto_explore.py; pkill -f mission_node.py; sleep 1
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
  echo "Saving map..."
  timeout 40 ros2 run nav2_map_server map_saver_cli -f "$NAME" || echo "Map save failed"
  killall_procs
  rm -f /tmp/gz_tabs/RUNNING
  view
  closeall
  echo "Finished."
}

case "$1" in
  start) start "$2" ;;
  stop)  stop ;;
  map)   view ;;
  kill)  killall_procs; rm -f /tmp/gz_tabs/RUNNING; closeall ;;
  *) echo "Usage: ctl.sh {start [maze_arg] | stop | map | kill}" ;;
esac
