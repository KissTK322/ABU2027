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

## Max tier (play ground and L1 only)
`config/planner.yaml` key `planner.max_tier`, `L1` (default) or `L2`. It is the one setting: `PlannerParams::max_tier` is copied into
`RuleOptions::max_tier` by `br_bt` (`BrContext`) and `br_sim`. With `L1` the BR never generates or accepts `ClimbUp`, `Place` on an L2 spot,
`GetMustika` and `Enshrine` (`checkLegal` rejects them, `ActionModel::candidates` does not offer them), and the leaf heuristic has no Mustika,
mandate or L2 terms (the mandate gives no points by itself). Tower, transfer and Sky-colour values stay. With `L2` everything works as before.
To change it: edit the key, or pass `max_tier:=L2` to the launch files of `br_autonomy`, or `--max-tier L2` to `br_sim`.
In tests `RuleOptions{}` and `PlannerParams{}` are L1, the L2 tests set `max_tier = Tier::L2`.
