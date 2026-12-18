FROM osrf/ros:humble-desktop

ENV GZ_VERSION=harmonic DEBIAN_FRONTEND=noninteractive PIP_ROOT_USER_ACTION=ignore
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y curl wget gnupg lsb-release \
 && wget -q https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/gazebo.gpg \
 && echo "deb [arch=amd64 signed-by=/usr/share/keyrings/gazebo.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
    > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update && apt-get install -y gz-harmonic

RUN apt-get install -y git build-essential ccache gawk rsync default-jre default-jdk \
    python3-pip python3-dev python3-vcstool python3-colcon-common-extensions \
    libgz-sim8-dev rapidjson-dev libopencv-dev libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl \
    xvfb xdotool imagemagick x11-utils openbox mesa-utils procps \
 && pip3 install "empy==3.3.4" pexpect future lxml pymavlink MAVProxy dronecan

RUN git clone --depth 1 --recurse-submodules -b v4.7.0 \
      https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git /opt/Micro-XRCE-DDS-Gen \
 && cd /opt/Micro-XRCE-DDS-Gen && ./gradlew assemble
ENV PATH="/opt/Micro-XRCE-DDS-Gen/scripts:${PATH}"

WORKDIR /opt/ardu_ws
RUN mkdir -p src && git config --global --add safe.directory '*' \
 && curl -fsSL https://raw.githubusercontent.com/ArduPilot/ardupilot_gz/main/ros2_gz.repos -o ros2_gz.repos \
 && vcs import --shallow --recursive --input ros2_gz.repos src

RUN curl -fsSL https://raw.githubusercontent.com/osrf/osrf-rosdep/master/gz/00-gazebo.list \
      -o /etc/ros/rosdep/sources.list.d/00-gazebo.list \
 && source /opt/ros/humble/setup.bash && apt-get update && rosdep update \
 && rosdep install --from-paths src --ignore-src -y --rosdistro humble

RUN source /opt/ros/humble/setup.bash && export MAKEFLAGS=-j4 \
 && colcon build --executor sequential --packages-up-to ardupilot_sitl ardupilot_gazebo ros_gz_interfaces \
    --cmake-args -DBUILD_TESTING=OFF
RUN source /opt/ros/humble/setup.bash && export MAKEFLAGS=-j1 \
 && colcon build --executor sequential --packages-skip-build-finished --cmake-args -DBUILD_TESTING=OFF

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
 && echo "source /opt/ardu_ws/install/setup.bash" >> /root/.bashrc
WORKDIR /lab
