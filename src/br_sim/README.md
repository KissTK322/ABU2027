# br_sim

Headless discrete-event simulator and Monte Carlo command line tool for the BR planner and behavior tree. Needs `br_core`
and `br_bt` only. Scenarios are in `scenarios/`, `scripts/t17_stats.sh` turns the JSON output into table rows.

Build :
```
colcon build --packages-up-to br_sim
```
Run :
```
ros2 run br_sim br_sim --scenario src/br_stack/br_sim/scenarios/tr_follow_no_opp.yaml --strategy lookahead --runs 2000 --seed 1 --out runs.json --quiet
```
`--quiet` prints the summary only. Same seed gives byte-identical JSON.
