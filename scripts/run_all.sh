#!/usr/bin/env bash
source /opt/ros/$(ls /opt/ros | head -n1)/setup.bash
P="$HOME/gz_yolo_project"
export GALLIUM_DRIVER=llvmpipe LIBGL_ALWAYS_SOFTWARE=1
LOGDIR="$P/logs/$(date +%Y%m%d_%H%M%S)"; mkdir -p "$LOGDIR" "$P/maps"

for p in "gz sim" parameter_bridge yolo_node.py capture_node.py mission_node.py \
         teleop_twist_keyboard auto_explore.py online_async_launch \
         async_slam_toolbox_node rviz2 static_transform_publisher; do
  pkill -f "$p"
done
sleep 1

python3 $P/scripts/make_ball_maze.py $1

run() {  # run <label> <command...>
  local label="$1"; shift
  ( "$@" 2>&1 | sed -u "s/^/[$label] /" | tee "$LOGDIR/$label.log" ) &
}

cleanup() {
  trap - INT TERM
  echo; echo "Stopping..."
  pkill -f auto_explore.py; pkill -f mission_node.py; sleep 1
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
  NAME="$P/maps/room_$(date +%Y%m%d_%H%M%S)"
  echo "Saving map to $NAME ..."
  timeout 40 ros2 run nav2_map_server map_saver_cli -f "$NAME" || echo "Map save failed"
  for p in rviz2 online_async_launch async_slam_toolbox_node yolo_node.py capture_node.py \
           static_transform_publisher parameter_bridge "gz sim"; do pkill -f "$p"; done
  echo "Done. Logs: $LOGDIR"
  exit 0
}
trap cleanup INT TERM

run server  gz sim -r -s --headless-rendering $P/worlds/maze_balls.sdf
sleep 4
run gazebo  gz sim -g --render-engine-gui ogre
sleep 2
run tf      ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.12 --frame-id base_link --child-frame-id lidar_link
run bridge  ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' '/camera@sensor_msgs/msg/Image[gz.msgs.Image' '/model/car/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' --ros-args -r /model/car/tf:=/tf
sleep 5
run slam    ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$P/config/slam_params.yaml use_sim_time:=true
sleep 4
run rviz    rviz2 -d $P/config/slam.rviz --ros-args -p use_sim_time:=true
sleep 4
run capture python3 $P/nodes/capture_node.py
run yolo    bash -c "source $HOME/yolo_env/bin/activate; python3 $P/nodes/yolo_node.py --ros-args -p image_topic:=/camera"
sleep 10
run mission python3 $P/nodes/mission_node.py --ros-args -p use_sim_time:=true -p min_size_px:=55.0 -p spin_min_px:=30.0
sleep 2
run explore python3 $P/nodes/auto_explore.py --ros-args -p use_sim_time:=true

echo "=== All running. Press Ctrl+C to stop and save the map. ==="
wait
