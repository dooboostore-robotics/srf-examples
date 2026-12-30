#!/usr/bin/env bash
# Puts the program of the robot on robots, in ~/khh/multi-snake-formation-driving. Build it first: ./tools/cross/build-robot.sh
#   ./deploy.sh pak@pak.local sik@sikpi.local     CONTROL_ROOM=<address>:9100 (default: this PC as the robot sees it)
#   Then on the robot: cd ~/khh/multi-snake-formation-driving && setsid -f ./run.sh > logs/run.log 2>&1 < /dev/null   (goes on when the connection ends)
# A program that runs is not touched: start it again for the new one. The maps on the robot stay
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
to=khh/multi-snake-formation-driving
program="$here/build-aarch64/snake_formation_robot.stripped"
[ -f "$program" ] || { echo "no program: run ./tools/cross/build-robot.sh first" >&2; exit 1; }
[ "$#" -ge 1 ] || { echo "usage: ./deploy.sh <user@robot> [...]" >&2; exit 2; }
for host in "$@"; do
  name="$(ssh "$host" "mkdir -p $to/bin $to/configs $to/logs && hostname")"
  rsync -az --delete --mkpath "$here/engine/description/" "$host:$to/engine/description/"
  rsync -az --mkpath "$here/artifacts/viz/maps/lab/" "$host:$to/artifacts/$name/maps/lab/"
  if [ -d "$here/firmware/$name" ]; then rsync -az --mkpath --exclude build --exclude 'README*' "$here/firmware/$name/" "$host:$to/firmware/$name/"; fi
  rsync -az "$here/configs/robot.yaml" "$host:$to/configs/app.yaml"
  rsync -az "$program" "$host:$to/bin/.new"
  room="${CONTROL_ROOM:-$(ssh "$host" 'echo "${SSH_CONNECTION%% *}"'):9100}"
  sed "s|@CONTROL_ROOM@|$room|" "$here/tools/cross/run.sh" | ssh "$host" "cat > $to/run.sh && chmod +x $to/run.sh && mv $to/bin/.new $to/bin/snake_formation_robot && $to/bin/snake_formation_robot --help > /dev/null && echo '[deploy] $name: ready'"
done
