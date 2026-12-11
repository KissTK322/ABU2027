# br_bt

BehaviorTree.CPP v4 node library of the Builder Robot (BR), the main tree `trees/br_main.xml` and the `IRobotBackend`
contract. The same tree runs on the ROS backend (`br_autonomy`) and on the simulator backend (`br_sim`). No ROS dependency.

Build :
```
colcon build --packages-select br_bt
```
Test :
```
colcon test --packages-select br_bt
```
