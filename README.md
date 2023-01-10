# romih-production-cgh
RoMi-H deployment at Changi General Hospital (RoMi-H = Production RMF + Specific customizations for Hospitals)

## Simulation

To run the simulation (gz fortress) use the launch file:

```
ros2 launch cgh cgh_sim.launch.xml
```

You can use the `deliver_all.sh` script to submit a series of tasks to pickup and dropoff trolleys

### Notes

Work on `rmf_simulation` is in progress, attaching carts will not work for now, the recommended branch to use to make lifts work is [luca/open_loop_doors](https://github.com/open-rmf/rmf_simulation/tree/luca/open_loop_doors).
