#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
export PLANNER_CONTAINER=autoware-devel
container=$PLANNER_CONTAINER
if [[ $(docker inspect --format '{{.State.Running}}' "$container") != true ]]; then
  echo 'Start the planning simulator first.' >&2
  exit 1
fi
docker cp collector.py "$container":/tmp/planner_web_collector.py
docker exec -u aw "$container" bash -c '
  if ! pgrep -f "^python3 /tmp/planner_web_collector.py$" >/dev/null; then
    source /opt/autoware/setup.bash
    nohup python3 /tmp/planner_web_collector.py >/tmp/planner_web_collector.log 2>&1 </dev/null &
  fi
'
if python3 -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8765/api/state',timeout=1)" 2>/dev/null; then
  echo 'Viewer already running at http://localhost:8765'
  exit 0
fi
echo 'Planner viewer: http://localhost:8765'
exec python3 server.py
