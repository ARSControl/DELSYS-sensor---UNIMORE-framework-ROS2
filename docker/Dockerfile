FROM ros:humble-ros-base

SHELL ["/bin/bash", "-c"]

ARG GODOT_VERSION=4.3
ARG GODOT_RELEASE=stable
ARG GODOT_ZIP=Godot_v${GODOT_VERSION}-${GODOT_RELEASE}_linux.x86_64.zip
ARG GODOT_BIN_NAME=Godot_v${GODOT_VERSION}-${GODOT_RELEASE}_linux.x86_64
ARG GODOT_URL=https://github.com/godotengine/godot/releases/download/${GODOT_VERSION}-${GODOT_RELEASE}/${GODOT_ZIP}

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    unzip \
    python3-pip \
    python3-colcon-common-extensions \
    ros-humble-rosbridge-server \
    dotnet-runtime-8.0 \
    wmctrl \
    xdotool \
    sudo \
    usbutils \
    psmisc \
    libusb-1.0-0 \
    libudev1 \
    libasound2 \
    libpulse0 \
    libxcb-xinerama0 \
    libxkbcommon-x11-0 \
    libgl1 \
    libglib2.0-0 \
    libfontconfig1 \
    libx11-xcb1 \
    libxcb-cursor0 \
    libxcb1 \
    libxcb-render0 \
    libxcb-shape0 \
    libxcb-xfixes0 \
    libxcb-keysyms1 \
    libxcb-image0 \
    libxcb-shm0 \
    libxcb-icccm4 \
    libxcb-sync1 \
    libxcb-render-util0 \
    libxcb-randr0 \
    libxcb-util1 \
    libxrender1 \
    libxi6 \
    libdbus-1-3 \
    libxcursor1 \
    libwayland-cursor0 \
    libxinerama1 \
    libxrandr2 \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir PyQt5 pyparsing pythonnet

RUN mkdir -p /opt/godot \
    && curl -fsSL "${GODOT_URL}" -o /tmp/godot.zip \
    && unzip -q /tmp/godot.zip -d /opt/godot \
    && chmod +x "/opt/godot/${GODOT_BIN_NAME}" \
    && ln -sf "/opt/godot/${GODOT_BIN_NAME}" /usr/local/bin/godot \
    && rm -f /tmp/godot.zip

WORKDIR /workspace/delsys-unimore

ENV DOTNET_ROOT=/usr/lib/dotnet
ENV DELSYS_APP_ROOT=/workspace/delsys-unimore
ENV ROS_WS=/workspace/delsys-unimore/ros2_ws
ENV GODOT_BIN=/usr/local/bin/godot
ENV GODOT_PROJECT_DIR=/workspace/delsys-unimore/drone-game
ENV PUBLIC_IMAGES_DIR=/workspace/delsys-unimore/public/images
ENV LD_LIBRARY_PATH=/workspace/delsys-unimore/delsys_bridge/resources

ENTRYPOINT ["bash", "-lc", "source /opt/ros/humble/setup.bash && if [ -f \"$ROS_WS/install/setup.bash\" ]; then source \"$ROS_WS/install/setup.bash\"; fi && cd \"$DELSYS_APP_ROOT\" && exec \"$@\"", "bash"]
CMD ["bash"]
