#!/bin/bash

ros2 run rmf_demos_tasks dispatch_cart_delivery -p MC_Linen_5 -d MC_Linen_1A --use_sim_time
sleep 10
ros2 run rmf_demos_tasks dispatch_cart_delivery -p MC_Linen_1 -d MC_Linen_2D --use_sim_time
