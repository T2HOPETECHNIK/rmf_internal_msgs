# romih-production-cgh
RoMi-H deployment at Changi General Hospital (RoMi-H = Production RMF + Specific customizations for Hospitals)

## Setup

Follow the instructions in the main rmf repo to install [RMF](https://github.com/open-rmf/rmf), ROS 2 Humble on Ubuntu 22.04 is the officially supported configuration.
When prompted to download a rmf.repos file, use the one contained in this repository instead.

Additionally, clone the `romih-production-cgh` repo under your `src` folder and checkout this branch, finally build the workspace following the official instructions.

## Simulation

To run the simulation (gz fortress) use the launch file:

```
ros2 launch cgh cgh_sim.launch.xml
```

You can use the `deliver_all.sh` script to submit a series of tasks to pickup and dropoff trolleys
