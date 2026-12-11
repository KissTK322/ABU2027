#!/bin/sh
# T17 helpers: markdown rows from br_sim JSON and paired (common random numbers) differences from --scores CSV.
#   t17_stats.sh row LABEL summary.json          one row (mean, 95% CI, std, p10/p50/p90, P(mandate), P(mustika), violations)
#   t17_stats.sh sweep summary.json              one row per sweep point (label = params)
#   t17_stats.sh scores FILE.csv [POINT]         score column (single run: scores CSV; sweep: rows of one point)
#   t17_stats.sh diff A.txt B.txt                paired mean(B-A), standard error, z (A, B = outputs of "scores")
ROW='def r: . as $s | ($s.score.std / ($s.runs | sqrt)) as $se | [($s.score.mean*10|round/10), (1.96*$se*10|round/10), ($s.score.std*10|round/10), ($s.score.p10|round), ($s.score.p50|round), ($s.score.p90|round), ($s.p_mandate*1000|round/1000), ($s.p_mustika*1000|round/1000), $s.violations] | "| \(.[0]) | \(.[1]) | \(.[2]) | \(.[3]) / \(.[4]) / \(.[5]) | \(.[6]) | \(.[7]) | \(.[8]) |";'
case "$1" in
row) printf '| %s ' "$2"; jq -r "$ROW"' r' "$3" ;;
sweep) jq -r "$ROW"' .sweep[] | "| \(.params | to_entries | map("\(.key|sub("planner.weights.";"")|sub("planner.";""))=\(.value)") | join(" ")) " + (.summary | r)' "$2" ;;
scores) if [ -n "$3" ]; then awk -F, -v p="$3" 'NR>1 && $1==p {print $3}' "$2"; else awk -F, 'NR>1 {print $3}' "$2"; fi ;;
diff) paste -d' ' "$2" "$3" | awk '{d=$2-$1; s+=d; q+=d*d; n++} END{m=s/n; v=(q-n*m*m)/(n-1); se=sqrt(v/n); printf "%.1f %.2f %.1f\n", m, se, (se>0? m/se : 0)}' ;;
esac
