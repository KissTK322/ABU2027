#!/bin/bash
# Summary of the odometry experiment csv files (br_odom_exp.sh, pose_check csv of br_gz_pose_check)
# Per csv: xy error mean / max in m on the ground, the ramp and L1 (region from the truth floor height,
# floor = truth z - 0.5: ground under 0.05 m, ramp 0.05 to 0.55 m, L1 above, like localization_howto.md 6.3).
# Then the mean over the runs of every group <odom>_<lua> (files <odom>_<lua>_r<k>.csv)
# usage: br_odom_summary.sh file.csv...   or   br_odom_summary.sh dir   (all csv files of the dir)
[ $# -gt 0 ] || { echo "usage: br_odom_summary.sh file.csv... | dir" >&2; exit 2; }
FILES=()
for a in "$@"; do
	if [ -d "$a" ]; then
		for f in "$a"/*.csv; do [ -f "$f" ] && FILES+=("$f"); done
	else
		FILES+=("$a")
	fi
done
[ ${#FILES[@]} -gt 0 ] || { echo "no csv files" >&2; exit 2; }

# Columns: t,tx,ty,tz,tyaw,ex,ey,ez,eyaw,err_xy,err_yaw,truth_tier,est_tier,age
awk -F, '
FNR == 1 { next }
{
	name = FILENAME
	sub(/.*\//, "", name)
	sub(/\.csv$/, "", name)
	grp = name
	sub(/_r[0-9]+$/, "", grp)
	fl = $4 - 0.5
	r = (fl < 0.05) ? 1 : ((fl < 0.55) ? 2 : 3)
	k = name SUBSEP r
	n[k]++
	s[k] += $10
	if($10 > m[k]) m[k] = $10
	if(!(name in seen)){ seen[name] = 1; order[++cnt] = name; group[name] = grp }
	if(!(grp in gseen)){ gseen[grp] = 1; gorder[++gcnt] = grp }
}
END{
	split("ground ramp L1", rn, " ")
	printf "%-28s %-7s %7s %10s %10s\n", "run", "region", "samples", "xy mean m", "xy max m"
	for(i = 1; i <= cnt; i++){
		nm = order[i]
		for(r = 1; r <= 3; r++){
			k = nm SUBSEP r
			if(n[k] > 0){
				printf "%-28s %-7s %7d %10.3f %10.3f\n", nm, rn[r], n[k], s[k] / n[k], m[k]
				gn[group[nm], r]++
				gm[group[nm], r] += s[k] / n[k]
				gx[group[nm], r] += m[k]
			}
		}
	}
	print ""
	printf "%-28s %-7s %5s %14s %14s\n", "group (mean over runs)", "region", "runs", "mean of means", "mean of maxes"
	for(i = 1; i <= gcnt; i++){
		g = gorder[i]
		for(r = 1; r <= 3; r++){
			if(gn[g, r] > 0) printf "%-28s %-7s %5d %14.3f %14.3f\n", g, rn[r], gn[g, r], gm[g, r] / gn[g, r], gx[g, r] / gn[g, r]
		}
	}
}' "${FILES[@]}"
