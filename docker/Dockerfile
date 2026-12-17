# syntax=docker/dockerfile:1
FROM ros:jazzy-ros-base AS base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-rviz2 ros-jazzy-topic-tools \
      ros-jazzy-robot-state-publisher ros-jazzy-geographic-msgs ros-jazzy-sdformat-urdf \
      ros-jazzy-nav2-map-server ros-jazzy-rviz-default-plugins \
      python3-numpy python3-scipy python3-matplotlib python3-pytest python3-pytest-cov python3-yaml \
      libgl1-mesa-dri libegl1 mesa-utils xvfb openbox xdotool wmctrl ffmpeg x11vnc novnc websockify \
      fonts-dejavu-core procps net-tools \
    && rm -rf /var/lib/apt/lists/*

FROM base AS builder
ARG ARDUPILOT_SHA=2badacc9a607b2d45c42f28006e68a4424192fe3
ARG ARDUPILOT_GAZEBO_SHA=08b6199d7bfd16a984ed91b5bfb494533ad2720b
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git openjdk-17-jdk-headless rapidjson-dev \
      python3-pip python3-dev python3-pexpect python3-future python3-lxml python3-setuptools
RUN pip install --break-system-packages --no-cache-dir empy==3.3.4 dronecan pymavlink

RUN git clone --depth 1 --recurse-submodules -b v4.7.1 https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git /opt/xrcegen \
    && cd /opt/xrcegen && ./gradlew --no-daemon assemble

RUN git init -q /opt/ardupilot && cd /opt/ardupilot \
    && git remote add origin https://github.com/ArduPilot/ardupilot.git \
    && git fetch -q --depth 1 origin $ARDUPILOT_SHA && git checkout -q FETCH_HEAD \
    && git submodule update --init --recursive --depth 1 modules/waf modules/mavlink modules/gtest \
         modules/gbenchmark modules/DroneCAN modules/Micro-XRCE-DDS-Client modules/Micro-CDR modules/lwip modules/littlefs
RUN cd /opt/ardupilot && export PATH=/opt/xrcegen/scripts:$PATH \
    && ./waf configure --board sitl --enable-DDS && ./waf copter \
    && install -D build/sitl/bin/arducopter /opt/stage/bin/arducopter

RUN git init -q /opt/ardupilot_gazebo && cd /opt/ardupilot_gazebo \
    && git remote add origin https://github.com/ArduPilot/ardupilot_gazebo.git \
    && git fetch -q --depth 1 origin $ARDUPILOT_GAZEBO_SHA && git checkout -q FETCH_HEAD
COPY docker/ardupilot_plugin /opt/plugin
RUN . /opt/ros/jazzy/setup.sh && cmake -S /opt/plugin -B /opt/plugin/build -DSRC=/opt/ardupilot_gazebo \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/stage \
    && cmake --build /opt/plugin/build -j4 --target install \
    && mkdir -p /opt/stage/models && cp -r /opt/ardupilot_gazebo/models/iris_with_standoffs /opt/stage/models/

RUN mkdir -p /opt/agent_ws/src && cd /opt/agent_ws/src \
    && git clone --depth 1 -b jazzy https://github.com/micro-ROS/micro-ROS-Agent.git \
    && git clone --depth 1 -b jazzy https://github.com/micro-ROS/micro_ros_msgs.git \
    && cp -r /opt/ardupilot/Tools/ros2/ardupilot_msgs . \
    && cd .. && . /opt/ros/jazzy/setup.sh \
    && colcon build --merge-install --install-base /opt/stage/ros --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

FROM base AS runtime
COPY --from=builder /opt/stage /opt/stage
COPY docker/entrypoint.sh /entrypoint.sh
ENV LIBGL_ALWAYS_SOFTWARE=1 \
    GALLIUM_DRIVER=llvmpipe \
    QT_X11_NO_MITSHM=1 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PATH=/opt/stage/bin:$PATH \
    GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/stage/lib
WORKDIR /ws
ENTRYPOINT ["/bin/bash", "/entrypoint.sh"]
CMD ["bash"]
