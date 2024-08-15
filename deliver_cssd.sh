#!/bin/bash

# Send one robot to level 1 and one to level 3 then back to charger
ros2 run rmf_demos_tasks dispatch_patrol -p CSSD_Parking_1 MC_CSSD_1A --use_sim_time
sleep 10
ros2 run rmf_demos_tasks dispatch_patrol -p CSSD_Parking_2 MC_CSSD_3D --use_sim_time
