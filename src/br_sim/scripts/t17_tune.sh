#!/bin/sh
# T17 planner weight tuning. Usage: t17_tune.sh <install-prefix> [outdir]
# Step 1 screens every weight one at a time around the ORIGINAL planner.yaml (p_mustika 0.5, w_mandate_progress 10),
# step 2 sweeps the four most influential weights on a grid, step 3 validates candidates on independent seeds and on
# changed model parameters. 2000 runs per point; lookahead D=3. Raw output goes to OUT, not into the workspace.
PREFIX=${1:?install prefix}
OUT=${2:-/tmp/br_build/t17_runs}
BIN=$PREFIX/br_sim/lib/br_sim/br_sim
mkdir -p "$OUT"
. /opt/ros/jazzy/setup.sh
. "$PREFIX/setup.sh"
# the original weights, whatever planner.yaml holds now
sed 's/^  p_mustika: [0-9.]*/  p_mustika: 0.5/; s/^  w_mandate_progress: [0-9.]*/  w_mandate_progress: 10.0/' \
	"$PREFIX/br_core/share/br_core/config/planner.yaml" > "$OUT/planner_orig.yaml"
run() { # name scenario seed sweep [fixed extra args]
	n=$1; sc=$2; sd=$3; sp=$4; shift 4
	nice -n 10 "$BIN" --scenario "$sc.yaml" --strategy lookahead --depth 3 --runs 2000 --seed "$sd" --threads 3 \
		--sweep "$sp" --out "$OUT/$n.json" --scores "$OUT/$n.csv" --quiet "$@" > "$OUT/$n.tab"
}
if [ "$STEP" = "" ] || [ "$STEP" = "1" ]; then
	for spec in "w_partial=0|0.5|1|2|3" "partial_bonus.1=0|2.5|5|10|20" "partial_bonus.2=0|7.5|15|30|60" "w_mandate=0|0.5|1|1.5|2" \
		"p_mustika=0.2|0.35|0.5|0.7|0.9" "p_mustika_held=0.5|0.9|1" "t_mustika_chain_s=20|35|45|60|80" "t_mustika_held_s=10|20|30" \
		"w_mandate_progress=0|5|10|20|40" "w_shared_risk=0|2.5|5|10|20" "w_carry_hold=0|2|4|8|16" "w_carry_end=0|4|8|16" \
		"carry_end_window_s=10|25|40" "eps_s=0.5|1|2|4" "endgame_margin_s=3|6|10"; do
		run "T_med_${spec%%=*}" tr_follow_opp_medium_script 1 "planner.weights.$spec" --planner "$OUT/planner_orig.yaml"
	done
fi
if [ "$STEP" = "" ] || [ "$STEP" = "2" ]; then
	run G1 tr_follow_opp_medium_script 1 "planner.weights.p_mustika=0.5|0.6|0.7|0.8,planner.weights.w_mandate_progress=0|5|10,planner.weights.w_partial=0.75|1|1.25,planner.weights.partial_bonus.2=10|15|20" --planner "$OUT/planner_orig.yaml"
fi
if [ "$STEP" = "" ] || [ "$STEP" = "3" ]; then
	SPEC="planner.weights.p_mustika=0.5|0.7,planner.weights.w_mandate_progress=0|5|10"
	v() { n=$1; sc=$2; sd=$3; ex=$4; sp=$SPEC; [ -n "$ex" ] && sp="$SPEC,$ex"; run "V_$n" "$sc" "$sd" "$sp"; }
	M=tr_follow_opp_medium_script
	v med_s2 $M 2 ""
	v med_s3 $M 3 ""
	v noopp_s2 tr_follow_no_opp_script 2 ""
	v strong_s2 tr_follow_opp_strong_script 2 ""
	v slow_s2 tr_script_slow 2 ""
	v place15_s2 $M 2 "time.place_scale=1.5"
	v place05_s2 $M 2 "time.place_scale=0.5"
	v trslow_s2 $M 2 "tr.first_delivery_s=27,tr.earth_trip_s=21,tr.sky_trip_s=24"
	v trfast_s2 $M 2 "tr.first_delivery_s=10.8,tr.earth_trip_s=8.4,tr.sky_trip_s=9.6"
	v noise15_s2 $M 2 "noise.scale=1.5"
	v fail2x_s2 $M 2 "time.p_fail_pick=0.06,time.p_fail_place_earth=0.10,time.p_fail_place_sky=0.16,time.p_fail_climb=0.10"
fi
