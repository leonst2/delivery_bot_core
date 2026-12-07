#!/usr/bin/env bash
# Viewer entrypoint (delivery_bot_core#6): builds the two packages RViz needs from the mounted source, starts the
# virtual display, VNC and noVNC, then RViz with the shipped config. RViz is restarted if it is closed.
#
# Source: /host_src (read-only), containing delivery_bot_core somewhere below it (the repo itself or a workspace
# src/ with it as a submodule). Only delivery_bot (meshes for package://delivery_bot/...) and delivery_bot_viz (the
# config) are built; the rest of the stack isn't needed to look at its topics.
# VIZ_SIM_TIME=true: RViz follows /clock (the Unity simulation). VIZ_CONFIG: another .rviz file.
set -eo pipefail

source /opt/ros/jazzy/setup.bash

ws=/viz_ws
mkdir -p "$ws/src"
for package in delivery_bot delivery_bot_viz; do
  found=$(find /host_src -name package.xml -path "*/$package/package.xml" -not -path '*/install/*' \
            -not -path '*/build/*' | head -n 1)
  if [ -z "$found" ]; then
    echo "viz: package $package not found below /host_src (mount the delivery_bot_core checkout there)" >&2
    exit 1
  fi
  rm -rf "${ws:?}/src/$package"
  cp -r "$(dirname "$found")" "$ws/src/$package"
done
(cd "$ws" && colcon build --packages-select delivery_bot delivery_bot_viz --event-handlers console_cohesion+ \
   > /tmp/viz_build.log 2>&1) || { cat /tmp/viz_build.log >&2; exit 1; }
source "$ws/install/setup.bash"

config=${VIZ_CONFIG:-$(ros2 pkg prefix delivery_bot_viz)/share/delivery_bot_viz/rviz/delivery_bot.rviz}
sim_time=false
if [ "${VIZ_SIM_TIME}" = "true" ]; then sim_time=true; fi

Xvfb "$DISPLAY" -screen 0 "${VIZ_RESOLUTION}x24" -nolisten tcp &
for _ in $(seq 50); do
  if [ -e "/tmp/.X11-unix/X${DISPLAY#:}" ]; then break; fi
  sleep 0.1
done
openbox &
x11vnc -display "$DISPLAY" -forever -shared -nopw -quiet -localhost -rfbport 5900 &
websockify --web /usr/share/novnc "$VIZ_PORT" localhost:5900 > /tmp/websockify.log 2>&1 &
echo "viz: RViz at http://localhost:${VIZ_PORT} (config $config, use_sim_time $sim_time)"

while true; do
  rviz2 -d "$config" --ros-args -p "use_sim_time:=$sim_time" || true
  echo "viz: rviz2 exited, restarting in 2 s"
  sleep 2
done
