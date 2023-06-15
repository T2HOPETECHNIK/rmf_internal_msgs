# CGH Adapters

## Docker

Make sure you have navigated to this current directory before executing the `docker build` commands below.
```bash
cd ~/cgh_ws/src/romih-production-cgh/cgh_adapters/
```

### Fleet adapter
```bash
docker build -t cgh-fleet-adapter:latest -f docker/fleet_adapter.Dockerfile .
```

### Door adapter
```bash
docker build -t cgh-door-adapter:latest -f docker/door_adapter.Dockerfile .
```

### Lift adapter
```bash
docker build -t cgh-lift-adapter:latest -f docker/lift_adapter.Dockerfile .
```