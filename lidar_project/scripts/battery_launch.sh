#!/bin/bash

# Launch publisher and subscriber nodes for the battery wth cleanup


cleanup() {
    echo "Restarting ROS 2 daemon to cleanup before shutting down"
    ros2 daemon stop
    sleep 1
    ros2 daemon start
    echo "Terminating all ROS 2 related processes"
    kill 0
    exit
}

trap 'cleanup' SIGINT #Ctrl + C kör cleanup funktionen
ros2 run lidar_project battery_publisher &
sleep 2
ros2 run lidar_project battery_subscriber