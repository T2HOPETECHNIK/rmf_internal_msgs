#!/bin/bash

ros2 run rmf_demos_tasks dispatch_cart_delivery -p B1_trolley_holding_dropoff_1 -d L3_service_corridor_dropoff_1 --use_sim_time
sleep 10
ros2 run rmf_demos_tasks dispatch_cart_delivery -p B1_trolley_holding_dropoff_2 -d L3_service_corridor_dropoff_2 --use_sim_time
sleep 10
ros2 run rmf_demos_tasks dispatch_cart_delivery -p B1_trolley_holding_dropoff_3 -d L3_service_corridor_dropoff_3 --use_sim_time
sleep 10
ros2 run rmf_demos_tasks dispatch_cart_delivery -p B1_trolley_holding_dropoff_4 -d L3_service_corridor_dropoff_4 --use_sim_time
sleep 10
ros2 run rmf_demos_tasks dispatch_cart_delivery -p B1_trolley_holding_dropoff_5 -d L3_service_corridor_dropoff_5 --use_sim_time
sleep 10
ros2 run rmf_demos_tasks dispatch_cart_delivery -p B1_trolley_holding_dropoff_6 -d L3_service_corridor_dropoff_6 --use_sim_time
sleep 10
ros2 run rmf_demos_tasks dispatch_cart_delivery -p B1_trolley_holding_dropoff_7 -d L3_service_corridor_dropoff_7 --use_sim_time
