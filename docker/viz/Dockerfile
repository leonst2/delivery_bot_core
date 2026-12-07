# RViz viewer for the stack (delivery_bot_core#6): rviz2 on a virtual display, shown in the browser through noVNC.
#
# Separate from the development image on purpose: RViz is only an optional debug viewer, and the stack image stays
# free of GUI packages. Same ros-core base, so check_forbidden_packages.sh holds here too (rviz2 brings urdf, which
# is a parser library, not one of the forbidden packages).
#
#   docker build -t delivery_bot_viz:jazzy -f docker/viz/Dockerfile docker/
#   docker run --rm --network host -v $PWD:/host_src/delivery_bot_core:ro delivery_bot_viz:jazzy
#   then open http://localhost:6080
FROM ros:jazzy-ros-core

ARG DEBIAN_FRONTEND=noninteractive
# build-essential: ament_cmake needs a compiler and make even for the data-only delivery_bot package.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        novnc \
        openbox \
        python3-colcon-common-extensions \
        python3-setuptools \
        ros-jazzy-ament-cmake \
        ros-jazzy-rviz2 \
        websockify \
        x11vnc \
        xvfb \
    && rm -rf /var/lib/apt/lists/*

# Opens the viewer directly instead of the noVNC file listing.
RUN printf '%s\n' '<!DOCTYPE html><meta http-equiv="refresh" content="0; url=vnc.html?autoconnect=1&resize=scale">' \
    > /usr/share/novnc/index.html

COPY check_forbidden_packages.sh /usr/local/bin/
COPY viz/viz_entrypoint.sh /usr/local/bin/
RUN chmod +x /usr/local/bin/check_forbidden_packages.sh /usr/local/bin/viz_entrypoint.sh \
    && check_forbidden_packages.sh

# Software OpenGL on the virtual display (no GPU in the container).
# UDPv4 only: next to the stack's container on host networking, Fast DDS sees the same host and would send the data
# over shared memory, but each container has its own /dev/shm. Discovery then works and no sample ever arrives
# (RViz: "No tf data"). Without shared-memory locators, the publishers fall back to UDP.
ENV FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    LIBGL_ALWAYS_SOFTWARE=1 \
    DISPLAY=:99 \
    VIZ_RESOLUTION=1600x1000 \
    VIZ_PORT=6080 \
    VIZ_SIM_TIME=false
EXPOSE 6080
ENTRYPOINT ["viz_entrypoint.sh"]
