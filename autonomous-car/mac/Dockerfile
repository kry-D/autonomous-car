FROM ros:humble-ros-base-jammy
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-humble-ros-gz ros-humble-rviz2 ros-humble-cv-bridge ros-humble-tf2-ros \
    ros-humble-visualization-msgs python3-opencv libgl1-mesa-dri mesa-utils \
    xvfb xauth openbox x11vnc novnc websockify libegl-mesa0 \
    && rm -rf /var/lib/apt/lists/*
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends x11-utils \
    && install -d -m 1777 /tmp/.X11-unix /tmp/.ICE-unix \
    && test -r /usr/share/novnc/vnc.html \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /project
COPY . /project
CMD ["bash", "run-demo.sh", "mission", "--headless", "--turn=left"]
