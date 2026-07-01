FROM ros:humble-ros-base

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-colcon-common-extensions \
    ros-humble-rosbridge-server \
    dotnet-runtime-8.0 \
    wmctrl \
    xdotool \
    sudo \
    usbutils \
    psmisc \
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

WORKDIR /root/delsys-unimore

ENV DOTNET_ROOT=/usr/lib/dotnet

CMD ["bash", "-c", "source /opt/ros/humble/setup.bash && cd /root/delsys-unimore/ros2_ws && colcon build --symlink-install && source install/setup.bash && cd /root/delsys-unimore && python3 drone_launcher.py"]
