# br_core

Pure C++17 core of the Builder Robot (BR): field spec loader with Red mirroring, tier grids, A* path search, world state,
rules, scoring and the planner. No ROS dependency. `config/` holds the field (`field_2027.yaml`), grid and planner data,
`tools/br_grid_tool` prints the tier grids.

Build :
```
colcon build --packages-select br_core
```
Run :
```
ros2 run br_core br_grid_tool --field src/br_stack/br_core/config/field_2027.yaml --params src/br_stack/br_core/config/grid_params.yaml --team blue --tier L1 --ascii
```
Test :
```
colcon test --packages-select br_core
```
