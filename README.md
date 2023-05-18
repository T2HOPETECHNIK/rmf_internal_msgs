# romih-production-cgh
RoMi-H deployment at Changi General Hospital (RoMi-H = Production RMF + Specific customizations for Hospitals)

## Setup
- Install ROS2 Humble on Ubuntu 22.04 - binary install per [official instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html) is recommended.
- Follow the instructions in the main [RMF repo]((https://github.com/open-rmf/rmf)) to install RMF - installing from source per [official instructions](https://github.com/open-rmf/rmf#building-from-sources-recommended) is recommended
- Clone this repo under your `src` folder and checkout this branch
- Import `rmf.repos` from this repo 
```
cd ~/rmf_ws
vcs import src < src/<cloned_repo_name>/rmf.repos
```
- Finally build the workspace following the official instructions. For reference -
```
cd ~/rmf_ws
source /opt/ros/humble/setup.bash
export CXX=clang++
export CC=clang
colcon build --mixin release lld
```

## Simulation

To run the simulation (gz fortress) use the launch file:

```
ros2 launch cgh cgh_sim.launch.xml
```

You can use the `deliver_all.sh` script to submit a series of tasks to pickup and dropoff trolleys
