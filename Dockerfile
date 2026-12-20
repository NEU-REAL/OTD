# OTD (Observation Time Difference, ICRA 2024) - headless replication image
#
# Build (at most 3 parallel jobs):
#   docker build --progress=plain --build-arg JOBS=3 -t osrr/neu-real__otd:demo .
#
# Run the SemanticKITTI benchmark windows of the paper (Table I), CPU only:
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=24 \
#     -v <data>:/data:ro --name osrr_otd osrr/neu-real__otd:demo
#
# <data> must contain SemanticKITTI-style folders sequences/<SEQ>/{velodyne,labels,poses.txt}
# (see docker/prepare_semantickitti.py). Choose sequences with -e SEQS="00 05 07".
# The demo prints PR/RR/F1 per sequence and "[demo] RESULT: PASS|FAIL".
FROM ros:noetic-perception-focal

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive

# The base image points apt at snapshots.ros.org, which now answers 403; packages.ros.org
# still serves Noetic for focal (current ros.key).
ADD https://raw.githubusercontent.com/ros/rosdistro/master/ros.key /tmp/ros.key
RUN gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg /tmp/ros.key \
    && rm /tmp/ros.key \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
        > /etc/apt/sources.list.d/ros1-latest.list \
    && rm -f /etc/apt/sources.list.d/ros1-snapshots.list

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libtbb-dev libgflags-dev libgoogle-glog-dev \
        libyaml-cpp-dev libeigen3-dev libpcl-dev ros-noetic-pcl-ros \
        python3-yaml \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m -s /bin/bash otd && mkdir -p /home/otd/catkin_ws/src && chown -R otd:otd /home/otd/catkin_ws
WORKDIR /home/otd/catkin_ws
COPY --chown=otd:otd . src/otd
USER otd
RUN . /opt/ros/noetic/setup.sh && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -j${JOBS}

# OpenMP would start one thread per host core; match it to --cpus=3 (override with -e OMP_NUM_THREADS).
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 \
    OMP_NUM_THREADS=3 \
    DATA_ROOT=/data \
    SEQS="00 01 02 05 07"
CMD ["bash", "/home/otd/catkin_ws/src/otd/docker/run_demo.sh"]
