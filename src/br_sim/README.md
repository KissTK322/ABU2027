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
`SimPlayer` (`src/sim_player.hpp`) plays one team step by step on a clock from outside, `br_opponent` uses it.

`--quiet` prints the summary only. Same seed gives byte-identical JSON.

`--max-tier L1|L2` (or `max_tier:` in the scenario YAML) sets the highest tier the BR plays, default is `planner.max_tier` of `planner.yaml`
(L1). With L1 the TR does not fetch the Mustika. The summary has `max_tier` and `sky_tops_mean` (complete towers with our colour up);
the per-run CSV (`--scores`) has a `sky_tops` column. Results: `docs/strategy_eval.md`, section 12.
