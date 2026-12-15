# Optional: the laptop side in Docker (if you'd rather not install packages natively).
FROM osrf/ros:humble-desktop
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-joy-linux ros-humble-rmw-cyclonedds-cpp ros-humble-ros-gz \
      ros-humble-image-transport-plugins python3-opencv python3-yaml python3-numpy python3-serial \
      iproute2 iputils-ping \
 && rm -rf /var/lib/apt/lists/*
RUN printf '#!/bin/bash\nsource /opt/ros/humble/setup.bash\nif [ -d /workspace/src ] && [ ! -f /workspace/install/setup.bash ]; then (cd /workspace && colcon build --symlink-install); fi\n[ -f /workspace/install/setup.bash ] && source /workspace/install/setup.bash\nexec "$@"\n' > /entrypoint.sh && chmod +x /entrypoint.sh
WORKDIR /workspace
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
