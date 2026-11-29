#!/usr/bin/env bash

# Runs drivebrain on the sim of one track automatically.
# Exits 0 if the car finishes the laps, nonzero if it doesn't. 
# Usage ./scripts/run_sim_test.sh [track] [laps] [timeout_seconds]

set -euo pipefail

TRACK="${1:-acceleration}"
LAPS="${2:-1}"
TIMEOUT_S="${3:-300}"

cd "$(dirname "$0")/.." #move into main drivebrain folder from wherever you are 


#drivebrain starts with the controller disabled, so make a copy of the config with it on

python3 -c ' 
import json
c = json.load(open("config/drivebrain_config.json"))
c["DrivebrainControllerInterface"]["enabled"] = True
json.dump(c, open("/tmp/drivebrain_sim_config.json", "w"), indent = 4)
'

cleanup() {
    docker stop drivebrain-sim > /dev/null 2>&1 || true
}
trap cleanup EXIT



# Start drivebrain in the background inside the container.
# SIM_HOST only gets passed in if it was set (needed on Windows, not on GitHub).
# Output goes to drivebrain_sim.log so it doesn't mix with the sim's output.

mkdir -p recordings
echo "Starting drivebrain"

docker compose run --rm -T --name drivebrain-sim ${SIM_HOST:+-e SIM_HOST=$SIM_HOST} dev \
    ./build-native/drivebrain -c /tmp/drivebrain_sim_config.json -d dbc/ht_can.dbc \
    > drivebrain_sim.log 2>&1 &

# Run the sim until the car finishes the laps or the time limit is reached.
# The output is shown in the log and also saved to sim_output.log so we can pull the results out after.
# Its exit code is result: 0 = finished, 1 = didn't finish, 124 = timed out

echo "Running sim: track=$TRACK laps=$LAPS timeout=${TIMEOUT_S}s"
set +e
(cd simulation && timeout "$TIMEOUT_S" uv run main.py --track "$TRACK" --laps "$LAPS" --logless) 2>&1 | tee sim_output.log
RESULT=${PIPESTATUS[0]}

set -e

# Pull the results out of the sim's summary (from simulation/sim/race.py) 
# If the summary output changes then these come out as empty and will have to fix.
LAP=$(grep -m1 '^best:' sim_output.log | awk '{print $2}' || true)
DOO=$(grep -m1 '^DOO:' sim_output.log | awk '{print $2}' || true)
OC=$(grep -m1 '^DOO:' sim_output.log | sed 's/.*OC: //' || true)
PEN=$(grep -m1 '^penalties:' sim_output.log | awk '{print $2}' || true)



# Add this track's results to the GitHub run's Summary page

if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then
    if [ "$RESULT" -eq 0 ]; then STATUS="PASS"; else STATUS="FAIL"; fi
    {
        echo "### $TRACK: $STATUS"
        echo "| Lap time | Cones hit | Off course | Penalties |"
        echo "|---|---|---|---|"
        echo "| ${LAP:--} | ${DOO:--} | ${OC:--} | ${PEN:--} |"
    } >> "$GITHUB_STEP_SUMMARY"
fi



if [ "$RESULT" -eq 0 ]; then 
    echo "PASS: finished $LAPS lap(s) on $TRACK"
elif [ "$RESULT" -eq 124 ]; then
    echo "FAIL: hit the ${TIMEOUT_S}s time limit on $TRACK"
else 
    echo "FAIL: sim exited with code $RESULT on $TRACK (check the output above)"
fi 

exit "$RESULT"