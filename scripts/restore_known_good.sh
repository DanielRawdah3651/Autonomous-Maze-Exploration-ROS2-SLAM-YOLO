#!/bin/bash
G=~/gz_yolo_project/known_good_slam
P=~/gz_yolo_project
cp $G/nodes/* $P/nodes/
cp $G/config/* $P/config/
cp $G/worlds/* $P/worlds/
cp $G/scripts/* $P/scripts/
chmod +x $P/scripts/*.sh
echo "Restored known-good SLAM setup."
