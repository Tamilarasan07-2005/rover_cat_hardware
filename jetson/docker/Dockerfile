# rover_cat hardware image for the Jetson Xavier NX (aarch64).
#
# Built ON TOP of your working image jetson_ros_humble:humble (det.txt): it already has ROS 2
# Humble, CycloneDDS and the RealSense wrapper with the RSUSB librealsense build that makes the
# D455 IMU work without --privileged.  Nothing in that image is changed; this only adds packages.
# No such image on this machine?  Build it first:  ./scripts/build.sh --base   (Dockerfile.base)
ARG BASE_IMAGE=jetson_ros_humble:humble
FROM ${BASE_IMAGE}

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-joy-linux \
      ros-humble-robot-state-publisher \
      ros-humble-tf2-ros \
      ros-humble-image-transport-plugins \
      ros-humble-rmw-cyclonedds-cpp \
      python3-numpy python3-opencv python3-yaml python3-serial python3-pip \
      can-utils iproute2 usbutils \
 && rm -rf /var/lib/apt/lists/* \
 && pip3 install --no-cache-dir "python-can>=4.2,<5"

COPY entrypoint.sh /rover_entrypoint.sh
RUN chmod +x /rover_entrypoint.sh
WORKDIR /workspace
ENTRYPOINT ["/rover_entrypoint.sh"]
CMD ["bash"]
