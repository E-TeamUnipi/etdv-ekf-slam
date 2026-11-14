#!/bin/bash
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

#colcon build --symlink-install
# Start Foxglove bridge for visualization
echo "Starting Foxglove Bridge..."
ros2 launch foxglove_bridge foxglove_bridge_launch.xml &
sleep 5

# echo "Choose controller type:"
# echo "1 -> pid with preloaded trajectory"
# echo "2 -> pid with real time trajectory"
# read -r -p "Enter choice [1-2]: " CHOICE

# Legge la variabile CHOICE da Docker, se non c'è usa "1" di default
CHOICE=${CHOICE:-1}

if [ "$CHOICE" = "1" ]; then
    CONTROLLER_TYPE="pid"
elif [ "$CHOICE" = "2" ]; then
    CONTROLLER_TYPE="firstLap_pid"
else
    CONTROLLER_TYPE="none"
fi

# Launch based on controller type
if [ "$CONTROLLER_TYPE" = "pid" ]; then
    echo "========================================="
    echo "Starting PACSim with PID Controller"
    echo "========================================="
    ros2  launch etdv_pid pid_pacsimlaunch.py
elif [ "$CONTROLLER_TYPE" = "firstLap_pid" ]; then
    echo "========================================="
    echo "Starting PACSim with PID Controller"
    echo "========================================="
    ros2  launch etdv_pid pid_pacsimlaunch_firstLap.py
else 
    echo "Unknown controller type: $CONTROLLER_TYPE"
    echo "Valid options: pid, firstLap_pid"
    exit 1
fi
exit 0
