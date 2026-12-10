#!/bin/bash
# usage: run_series_trial.sh LABEL PROFILE START_UP [NOTE] [EXTRA_ARGS...]
cd "$(dirname "$0")/../.." || exit 1
L=$1; P=$2; U=$3; N=${4:-flexible cable hands-off}; shift 4 2>/dev/null
robot/.venv/bin/python -c "import sys; sys.path.insert(0,'robot'); from standup_robot.client import Robot; r=Robot('${STANDUP_HOST:-standup.local}'); r.clear_faults()" >/dev/null
OUT=$(robot/.venv/bin/python -u robot/scripts/trial.py --host "${STANDUP_HOST:-standup.local}" --max-s 15 --profile robot/profiles/$P.json --start-up=$U --note "series $L, profile $P, $N" "$@" 2>&1)
echo "$OUT" | grep -E "REJECTED|not applied|post-arm|END:|archived|kept on|Error"
D=$(echo "$OUT" | grep -o "records/trials/[0-9_]*" | tail -1)
[ -n "$D" ] && robot/.venv/bin/python -c "
import json; j=json.load(open('$D/summary.json')); s=j['summary']; o=s.get('onboard',{}); m=j['meta']
line=dict(label='$L',profile='$P',dir='$D',end=s['end_reason'],stood=s['stood'],faults=s['faults_after'],post_up=[round(x,3) for x in m.get('post_acc',[])],post_tilt=m.get('post_tilt_deg'),post_from_target=m.get('post_angle_from_target_deg'),pre_acc=[round(x,3) for x in m.get('pre_acc',[])],twin=m.get('twin_record','').split('/')[-1],**{k:o.get(k) for k in ['peak_roll_rate_rad_s','t_upright_s','t_standing_latch_s','hold_max_tilt_deg','final_tilt_deg']})
print(line); open('records/trials/series.jsonl','a').write(json.dumps(line)+'\n')"
