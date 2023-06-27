# romih-production-cgh
RoMi-H deployment at Changi General Hospital (RoMi-H = Production RMF + Specific customizations for Hospitals)


## Simulation

To run the simulation (gz fortress) use the launch file:

```
# source workspace
source ~/cgh_ws/install/setup.bash

# launch simulation
ros2 launch cgh cgh_sim.launch.xml
```

You can use the `deliver_all.sh` script to submit a series of tasks to pickup and dropoff trolleys
