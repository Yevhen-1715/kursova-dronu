ARG BASE_IMAGE=uav-sim-base
FROM ${BASE_IMAGE}

RUN apt-get update \
 && apt-get install -y --no-install-recommends ros-humble-slam-toolbox \
 && rm -rf /var/lib/apt/lists/* \
 && pip3 install "pytest-cov==5.0.0"
