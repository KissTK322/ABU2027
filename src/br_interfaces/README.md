# br_interfaces

Messages, services and the action of the BR autonomy stack.

Build :
```
colcon build --packages-select br_interfaces
```
Show :
```
ros2 interface show br_interfaces/msg/WorldState
```

## Interfaces
- ```msg/WorldState``` ```SpotState``` ```TransferAreaState``` ```StartCmd``` match state, building spots, transfer area, start command.
- ```msg/SkyTop``` ```SkyTopArray``` colour facing up on the Sky block of a tower, from br_vision.
- ```srv/PlanPath``` path to a POI or pose with the estimated time. ```srv/SetWorldFact``` edit the world state (refused in match mode).
- ```action/Mechanism``` pick, place, climb and the other mechanism operations.
