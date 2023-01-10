#!/bin/bash

# TODO now have to hardcode robot names, remove once refactoring into perform_action
ros2 run rmf_demos_tasks dispatch_delivery -p B1_trolley_holding_dropoff_1 -ph trolley_1_dispensable -d L3_service_corridor_dropoff_1 -dh trolley_1_dispensable -pp deliveryRobot_0,1 -dp deliveryRobot_0,1 --use_sim_time -F deliveryRobot -R deliveryRobot_0
sleep 1
ros2 run rmf_demos_tasks dispatch_delivery -p B1_trolley_holding_dropoff_2 -ph trolley_2_dispensable -d L3_service_corridor_dropoff_2 -dh trolley_2_dispensable -pp deliveryRobot_1,1 -dp deliveryRobot_1,1 --use_sim_time -F deliveryRobot -R deliveryRobot_1
# sleep 1
# ros2 run rmf_demos_tasks dispatch_delivery -p B1_trolley_holding_dropoff_3 -ph trolley_3_dispensable -d L3_service_corridor_dropoff_3 -dh trolley_3_dispensable -pp deliveryRobot_2,1 -dp deliveryRobot_2,1 --use_sim_time -F deliveryRobot -R deliveryRobot_2
# sleep 1
# 
# ros2 run rmf_demos_tasks dispatch_delivery -p B1_trolley_holding_dropoff_4 -ph trolley_4_dispensable -d L3_service_corridor_dropoff_4 -dh trolley_4_dispensable -pp deliveryRobot_0,1 -dp deliveryRobot_0,1 --use_sim_time -F deliveryRobot -R deliveryRobot_0
# sleep 1
# ros2 run rmf_demos_tasks dispatch_delivery -p B1_trolley_holding_dropoff_5 -ph trolley_5_dispensable -d L3_service_corridor_dropoff_5 -dh trolley_5_dispensable -pp deliveryRobot_1,1 -dp deliveryRobot_1,1 --use_sim_time -F deliveryRobot -R deliveryRobot_1
# sleep 1
# ros2 run rmf_demos_tasks dispatch_delivery -p B1_trolley_holding_dropoff_6 -ph trolley_6_dispensable -d L6_service_corridor_dropoff_6 -dh trolley_6_dispensable -pp deliveryRobot_2,1 -dp deliveryRobot_2,1 --use_sim_time -F deliveryRobot -R deliveryRobot_2
# sleep 1
# 
# ros2 run rmf_demos_tasks dispatch_delivery -p B1_trolley_holding_dropoff_7 -ph trolley_7_dispensable -d L3_service_corridor_dropoff_7 -dh trolley_7_dispensable -pp deliveryRobot_0,1 -dp deliveryRobot_0,1 --use_sim_time -F deliveryRobot -R deliveryRobot_0
