#!/usr/bin/env bash
set -euo pipefail
NAVIBRIDGER_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CITYSIM_RUNTIME="$NAVIBRIDGER_ROOT/citysim_runtime"
if [[ ! -S /tmp/.X11-unix/X99 ]]; then
  echo "Gazebo RGB needs the existing X99 display socket; /tmp/.X11-unix/X99 is absent." >&2
  exit 1
fi
if [[ "${CITYSIM_NO_DYNAMIC_AGENTS:-0}" == "1" ]]; then
  /usr/bin/python3 "$NAVIBRIDGER_ROOT/scripts/prepare_citysim_world.py" --no-dynamic-agents
  CITYSIM_WORLD=/tmp/navibridger_city_no_dynamic_agents.world
elif [[ "${CITYSIM_NO_DYNAMIC_CARS:-0}" == "1" ]]; then
  /usr/bin/python3 "$NAVIBRIDGER_ROOT/scripts/prepare_citysim_world.py" --no-dynamic-cars
  CITYSIM_WORLD=/tmp/navibridger_city_no_dynamic_cars.world
else
  /usr/bin/python3 "$NAVIBRIDGER_ROOT/scripts/prepare_citysim_world.py"
  CITYSIM_WORLD=/tmp/navibridger_city.world
fi
/usr/bin/python3 "$NAVIBRIDGER_ROOT/scripts/prepare_citysim_jackal.py"
export CITYSIM_WORLD
exec "$CITYSIM_RUNTIME/proot/usr/bin/proot" -0 \
  -r "$CITYSIM_RUNTIME/rootfs" \
  -b /dev -b /proc -b /sys \
  -b /tmp/.X11-unix:/tmp/.X11-unix \
  -b "$CITYSIM_RUNTIME/gazebo_models:/models" \
  -b "$NAVIBRIDGER_ROOT:/workspace" \
  -w /tmp /bin/bash -lc '
    source /usr/share/gazebo/setup.sh
    export GAZEBO_RESOURCE_PATH=/usr/local/share/citysim-0:$GAZEBO_RESOURCE_PATH
    export GAZEBO_MODEL_PATH=/models:/usr/local/share/citysim-0/models:$GAZEBO_MODEL_PATH
    export GAZEBO_PLUGIN_PATH=/tmp/bridge-build:/usr/local/lib/citysim-0/plugins:$GAZEBO_PLUGIN_PATH
    export DISPLAY=:99
    export ALSOFT_DRIVERS=null
    exec gzserver --verbose "$CITYSIM_WORLD"
  '
