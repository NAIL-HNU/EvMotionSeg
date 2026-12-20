# EvMotionSeg (ICRA 2026, "Real-time Motion Segmentation with Event-based Normal Flow") --
# ROS 1 Noetic catkin package `motion_segmentation` (graph-cut motion segmentation on
# precomputed VecKM normal flow). CPU only.
#
# Build (from the repo root; at most 3 parallel compile jobs):
#   docker build --progress=plain -t osrr/nail-hnu__evmotionseg:demo .
#
# Demo: runs the node headless on the authors' EED normal-flow files (Google Drive folder
# linked in README.md, EED/<seq>/{events,flow_xy,undistorted_normalized_xy}.txt, 190 MB) for
# the four EED sequences of Table II, with the per-sequence parameters listed in cfg/EED.yaml,
# then scores the detection rate against the EED ground-truth boxes
# (IROS_Dataset-2018-independent-motion.zip from prg.cs.umd.edu, 62 MB).
# Prints "[demo] RESULT: PASS|FAIL".
#   docker run --rm --name osrr_evmotionseg --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#       -v <data>:/data -v <out>:/out -e OUT_DIR=/out osrr/nail-hnu__evmotionseg:demo
#   <data> must be writable: if <data>/EED or <data>/IROS_Dataset is missing, the demo
#   downloads it (docker/fetch_data.sh, needs network).
#   env: DATA_DIR=/data  OUT_DIR (default: a mktemp dir)
#        SEQS="fast_drone light_variations occlusions what_is_background"
#        PASS_MEAN=88.75 (PASS threshold on the mean detection rate [%]; paper 98.75)
#
# Interactive shell:
#   docker run --rm -it osrr/nail-hnu__evmotionseg:demo bash

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# The base image points apt at snapshots.ros.org, which now answers 403; packages.ros.org
# still serves Noetic for focal (current ros.key).
ADD https://raw.githubusercontent.com/ros/rosdistro/master/ros.key /tmp/ros.key
RUN gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg /tmp/ros.key \
    && rm /tmp/ros.key \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
        > /etc/apt/sources.list.d/ros1-latest.list \
    && rm -f /etc/apt/sources.list.d/ros1-snapshots.list

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-catkin-tools python3-vcstool python3-numpy python3-opencv python3-pip \
        git ca-certificates curl unzip autoconf automake libtool \
        libgoogle-glog-dev libgflags-dev libeigen3-dev libceres-dev libopencv-dev \
        ros-noetic-cv-bridge ros-noetic-image-geometry ros-noetic-image-transport \
        ros-noetic-pcl-ros ros-noetic-tf ros-noetic-tf-conversions ros-noetic-tf2-ros \
        ros-noetic-eigen-conversions ros-noetic-geometry-msgs ros-noetic-cmake-modules \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir gdown==5.2.0

# Dependencies named in package.xml (EMSGC environment), pinned to fixed commits.
WORKDIR /catkin_ws
COPY docker/deps.repos /tmp/deps.repos
RUN mkdir -p src && cd src && vcs import < /tmp/deps.repos \
    && touch minkindr/minkindr_python/CATKIN_IGNORE minkindr_ros/minkindr_python/CATKIN_IGNORE 2>/dev/null; \
    for d in rpg_dvs_ros/*/; do [ "$d" = "rpg_dvs_ros/dvs_msgs/" ] || touch "$d/CATKIN_IGNORE"; done; \
    find /catkin_ws/src -maxdepth 2 -name package.xml | sort
COPY . /catkin_ws/src/EvMotionSeg

ENV MAKEFLAGS=-j3
RUN source /opt/ros/noetic/setup.bash \
    && catkin init && catkin config --extend /opt/ros/noetic \
        --cmake-args -DCMAKE_BUILD_TYPE=Release && catkin config --merge-devel \
    && catkin build --no-status -j3 -p 3 motion_segmentation

COPY docker /evms_docker
RUN chmod +x /evms_docker/*.sh && useradd -m -s /bin/bash evms \
    && mkdir -p /out /data && chown evms /out /data
USER evms
ENTRYPOINT ["/evms_docker/entrypoint.sh"]
CMD ["/evms_docker/run_demo.sh"]
