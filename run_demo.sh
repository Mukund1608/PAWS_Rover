#!/usr/bin/env bash
# Launches the PAWS Rover dashboard, detection worker, and simulation
# together for demos and presentations -- one command instead of
# juggling three terminals.
#
# Order matters:
#   1. Dashboard server first -- we wait for it to actually respond
#      before starting anything else, since the sim's dashboard
#      connection only tries once (see connect_dashboard in
#      simulate_pet_rescue.py) and the detection worker needs a server
#      to connect to as well.
#   2. Detection worker second -- a standalone process that runs YOLO on
#      the onboard camera frames the sim will send. Kept as its own
#      process deliberately: running YOLO inference in either the sim's
#      process or the dashboard's process was tried and both reliably
#      crash on this machine (see detection_worker.py's docstring for
#      the full story) -- this isolation is required, not optional.
#   3. Live sim last, connected to the dashboard.
# The dashboard opens in your default browser automatically.
#
# Ctrl+C stops all three.
#
# Usage: ./run_demo.sh
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DASHBOARD_DIR="$REPO_ROOT/paws-dashboard"
NAV_DIR="$REPO_ROOT/nav"
DASHBOARD_URL="http://127.0.0.1:5001"
CONDA_ENV="paws_sim3d"

DASHBOARD_PID=""
DETECTION_PID=""
SIM_PID=""

cleanup() {
    echo ""
    echo "Stopping..."
    [[ -n "$SIM_PID" ]] && kill "$SIM_PID" 2>/dev/null
    [[ -n "$DETECTION_PID" ]] && kill "$DETECTION_PID" 2>/dev/null
    [[ -n "$DASHBOARD_PID" ]] && kill "$DASHBOARD_PID" 2>/dev/null
    wait 2>/dev/null
}
trap cleanup EXIT INT TERM

echo "== PAWS Rover demo launcher =="
echo "Starting dashboard server (paws-dashboard/app.py)..."
(cd "$DASHBOARD_DIR" && conda run --no-capture-output -n "$CONDA_ENV" python -u app.py) &
DASHBOARD_PID=$!

echo "Waiting for the dashboard to come up at $DASHBOARD_URL ..."
DASHBOARD_READY=0
for _ in $(seq 1 45); do
    if ! kill -0 "$DASHBOARD_PID" 2>/dev/null; then
        echo "Dashboard process exited before it came up -- check the output above."
        exit 1
    fi
    if curl -s -o /dev/null -w "%{http_code}" "$DASHBOARD_URL/" 2>/dev/null | grep -q "200"; then
        DASHBOARD_READY=1
        break
    fi
    sleep 1
done

if [[ "$DASHBOARD_READY" -ne 1 ]]; then
    echo "Dashboard didn't come up after 45s -- check the output above. Continuing anyway."
else
    echo "Dashboard is up."
fi

open "$DASHBOARD_URL" 2>/dev/null

echo "Starting detection worker (YOLO on the sim's onboard camera feed)..."
(cd "$NAV_DIR" && conda run --no-capture-output -n "$CONDA_ENV" python -u scripts/detection_worker.py --dashboard-url "$DASHBOARD_URL") &
DETECTION_PID=$!
sleep 3

echo "Starting live simulation, connected to the dashboard..."
(cd "$NAV_DIR" && conda run --no-capture-output -n "$CONDA_ENV" python -u scripts/simulate_pet_rescue.py --live --dashboard-url "$DASHBOARD_URL") &
SIM_PID=$!

wait "$SIM_PID"
