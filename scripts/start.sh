#!/bin/zsh

cd ~/workspace/gazebo_class_sim_ws
source ./install/setup.zsh
source /home/xsxin/workspace/2026_radar_ws/install/setup.zsh

ros2 launch class_simulator sim.launch.py