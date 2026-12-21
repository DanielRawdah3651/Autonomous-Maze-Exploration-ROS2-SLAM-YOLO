#!/usr/bin/env bash
pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f yolo_node.py; pkill -f capture_node.py; pkill -f teleop_twist_keyboard
echo "Stopped."
