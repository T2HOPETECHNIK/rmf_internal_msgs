## PerformAction task JSON

### delivery_pickup

Phases:
1. `GoToPlace` to the desired pickup point of the pickup lot, usually named after the lot with a `_Pickup` appended at the end
2. `delivery_pickup` specifying the requested cart ID and lot name
3. `GoToPlace` to the dropoff lot
4. `delivery_dropoff` to release the cart and move out of the lot

```json
{
  "type": "dispatch_task_request",
  "request": {
    "unix_millis_earliest_start_time": 1696327283712,
    "category": "compose",
    "description": {
      "category": "delivery_pickup",
      "phases": [
        {
          "activity": {
            "category": "sequence",
            "description": {
              "activities": [
                {
                  "category": "go_to_place",
                  "description": "Some_Lot_Name_Pickup"
                },
                {
                  "category": "perform_action",
                  "description": {
                    "unix_millis_action_duration_estimate": 60000,
                    "category": "delivery_pickup",
                    "description": {
                      "cart_id": "1",
                      "pickup_lot": "Some_Lot_Name"
                    }
                  }
                },
                {
                  "category": "go_to_place",
                  "description": "Some_Lot_Name"
                },
                {
                  "category": "perform_action",
                  "description": {
                    "unix_millis_action_duration_estimate": 60000,
                    "category": "delivery_dropoff",
                    "description": {}
                  }
                }
              ]
            }
          }
        }
      ]
    }
  }
}
```

### delivery_sequential_lot_pickup

Phases:
1. `GoToPlace` to a waypoint in the pickup zone, which will be named after the zone
2. `delivery_sequential_lot_pickup` specifying the requested cart ID and zone name
3. `GoToPlace` to the dropoff lot
4. `delivery_dropoff` to release the cart and move out of the lot

```json
{
  "type": "dispatch_task_request",
  "request": {
    "unix_millis_earliest_start_time": 1696349501911,
    "category": "compose",
    "description": {
      "category": "delivery_sequential_lot_pickup",
      "phases": [
        {
          "activity": {
            "category": "sequence",
            "description": {
              "activities": [
                {
                  "category": "go_to_place",
                  "description": "L3_SCM"
                },
                {
                  "category": "perform_action",
                  "description": {
                    "unix_millis_action_duration_estimate": 60000,
                    "category": "delivery_sequential_lot_pickup",
                    "description": {
                      "cart_id": "1",
                      "pickup_zone": "L3_SCM"
                    }
                  }
                },
                {
                  "category": "go_to_place",
                  "description": "Some_Lot_Name"
                },
                {
                  "category": "perform_action",
                  "description": {
                    "unix_millis_action_duration_estimate": 60000,
                    "category": "delivery_dropoff",
                    "description": {}
                  }
                }
              ]
            }
          }
        }
      ]
    }
  }
}
```

### delivery_area_pickup

Phases:
1. `GoToPlace` to a waypoint in the pickup zone, which will be named after the zone
2. `delivery_area_pickup` specifying the requested cart ID and zone name
3. `GoToPlace` to the dropoff lot
4. `delivery_dropoff` to release the cart and move out of the lot

```json
{
  "type": "dispatch_task_request",
  "request": {
    "unix_millis_earliest_start_time": 1696349464813,
    "category": "compose",
    "description": {
      "category": "delivery_area_pickup",
      "phases": [
        {
          "activity": {
            "category": "sequence",
            "description": {
              "activities": [
                {
                  "category": "go_to_place",
                  "description": "L3_SCM"
                },
                {
                  "category": "perform_action",
                  "description": {
                    "unix_millis_action_duration_estimate": 60000,
                    "category": "delivery_area_pickup",
                    "description": {
                      "cart_id": "1",
                      "pickup_zone": "L3_SCM"
                    }
                  }
                },
                {
                  "category": "go_to_place",
                  "description": "Some_Lot_Name"
                },
                {
                  "category": "perform_action",
                  "description": {
                    "unix_millis_action_duration_estimate": 60000,
                    "category": "delivery_dropoff",
                    "description": {}
                  }
                }
              ]
            }
          }
        }
      ]
    }
  }
}
```
