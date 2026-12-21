#!/bin/sh
# T17: all strategy-evaluation runs. Usage: t17_run.sh <install-prefix> [outdir]. Seed 1, 2000 runs per point.
# Raw output (JSON summaries, per-run score CSVs) goes to OUT (default /tmp/br_build/t17_runs), never into the workspace.
PREFIX=${1:?install prefix}
OUT=${2:-/tmp/br_build/t17_runs}
RUNS=${RUNS:-2000}
SEED=${SEED:-1}
BIN=$PREFIX/br_sim/lib/br_sim/br_sim
mkdir -p "$OUT"
. /opt/ros/jazzy/setup.sh
. "$PREFIX/setup.sh"

# run NAME SCENARIO STRATEGY [extra br_sim args]       single point, writes NAME.json and NAME.csv
run() {
	n=$1; sc=$2; st=$3; shift 3
	nice -n 10 "$BIN" --scenario "$sc.yaml" --strategy "$st" --runs "$RUNS" --seed "$SEED" --threads 3 \
		--out "$OUT/$n.json" --scores "$OUT/$n.csv" --quiet "$@" || echo "FAILED $n"
}
# sweep NAME SCENARIO STRATEGY SPEC [extra args]       grid sweep, writes NAME.json (all points) and NAME.csv (point,run,score,..)
sweep() {
	n=$1; sc=$2; st=$3; sp=$4; shift 4
	nice -n 10 "$BIN" --scenario "$sc.yaml" --strategy "$st" --runs "$RUNS" --seed "$SEED" --threads 3 \
		--sweep "$sp" --out "$OUT/$n.json" --scores "$OUT/$n.csv" --quiet "$@" > "$OUT/$n.tab" || echo "FAILED $n"
}

if [ "$PART" = "" ] || [ "$PART" = "A" ]; then
	# A. strategies x opponent scenarios (the *_script scenarios differ from the plain ones only by br_script)
	for sc in tr_follow_no_opp_script tr_follow_opp_medium_script tr_follow_opp_strong_script tr_script_slow; do
		for st in script script+greedy greedy; do run "A_${sc}_$st" $sc $st; done
		run "A_${sc}_la2" $sc lookahead --depth 2
		run "A_${sc}_la3" $sc lookahead --depth 3
	done
	for b in 2 4 16; do run "A_beam${b}_la3" tr_follow_opp_medium_script lookahead --depth 3 --beam $b; done
	run "A_la4" tr_follow_opp_medium_script lookahead --depth 4
fi
if [ "$PART" = "" ] || [ "$PART" = "B" ]; then
	# B. ramp vs stairs
	for st in script+greedy greedy lookahead; do
		run "B_stairs_$st" tr_follow_opp_medium_script $st --stairs
		run "B_ramp_$st" tr_follow_opp_medium_script $st
	done
	run "B_stairs_noopp_la3" tr_follow_no_opp_script lookahead --stairs
fi
if [ "$PART" = "" ] || [ "$PART" = "C" ]; then
	# C. scripted plan variants (medium opponent, and without opponent via opp.enabled=0)
	for v in mustika_first l1_only l1_l2; do
		for st in script script+greedy; do
			run "C_${v}_$st" tr_follow_opp_medium_$v $st
			sweep "C_${v}_${st}_noopp" tr_follow_opp_medium_$v $st "opp.enabled=0"
		done
	done
	run "C_baseline_script+greedy" tr_follow_opp_medium_script script+greedy
fi
if [ "$PART" = "" ] || [ "$PART" = "D" ]; then
	# D. sensitivity on the medium-opponent scenario; one-at-a-time, nominal = first value where it is a point
	for st in lookahead greedy script+greedy; do
		S=tr_follow_opp_medium_script
		sweep "D_place_$st" $S $st "time.place_scale=0.5|1|1.5"
		sweep "D_trspeed_fast_$st" $S $st "tr.first_delivery_s=10.8,tr.earth_trip_s=8.4,tr.sky_trip_s=9.6"
		sweep "D_trspeed_slow_$st" $S $st "tr.first_delivery_s=27,tr.earth_trip_s=21,tr.sky_trip_s=24"
		sweep "D_trspeed_vslow_$st" $S $st "tr.first_delivery_s=36,tr.earth_trip_s=28,tr.sky_trip_s=32"
		sweep "D_rules_a1_$st" $S $st "rules.a1=0|1"
		sweep "D_rules_a2_$st" $S $st "rules.a2=0|1"
		sweep "D_rules_a3_$st" $S $st "rules.a3=0|1"
		sweep "D_rules_sky_$st" $S $st "rules.mandate_requires_own_sky=0|1"
		sweep "D_noise_$st" $S $st "noise.scale=0|0.5|1|1.5|2"
		sweep "D_fail2x_$st" $S $st "time.p_fail_pick=0.06,time.p_fail_place_earth=0.10,time.p_fail_place_sky=0.16,time.p_fail_climb=0.10"
		sweep "D_pick_lo_$st" $S $st "time.pick_one_s=1.25,time.pick_two_s=2"
		sweep "D_pick_hi_$st" $S $st "time.pick_one_s=3.75,time.pick_two_s=6"
		sweep "D_climb_lo_$st" $S $st "time.climb_up_s=3,time.climb_down_s=2"
		sweep "D_climb_hi_$st" $S $st "time.climb_up_s=9,time.climb_down_s=6"
		sweep "D_speed_$st" $S $st "time.v_max_ground=0.75|1.5|2.25"
		sweep "D_mfail_$st" $S $st "noise.p_fail_mustika=0|0.03|0.1|0.2"
		sweep "D_oppflip_$st" $S $st "opp.flip_rate=0|0.0125|0.03|0.06"
	done
	# robot radius changes the grid and so the route lengths (grid_params copy with another robot_radius)
	for r in 0.30 0.35 0.40 0.45; do
		sed "s/robot_radius: 0.30 /robot_radius: $r /" "$PREFIX/br_core/share/br_core/config/grid_params.yaml" > "$OUT/grid_r$r.yaml"
		for st in lookahead greedy script+greedy; do run "D_radius${r}_$st" tr_follow_opp_medium_script $st --grid-params "$OUT/grid_r$r.yaml"; done
	done
fi
