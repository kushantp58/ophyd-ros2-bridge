# ROS2 Jazzy + Universal Robots driver + the ophyd bridge.
FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive

# UR driver (pulls in ur_msgs, controllers), tf2 python, pip.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ur \
        ros-jazzy-tf2-ros-py \
        ros-jazzy-tf2-tools \
        python3-pip \
        python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

# Install the Python package (ophyd/bluesky come from PyPI).
COPY pyproject.toml README.md /workspace/
COPY ur_ophyd_bridge /workspace/ur_ophyd_bridge
# PEP 668: base image marks the env externally-managed; this is a container.
RUN pip install --no-cache-dir --break-system-packages -e ".[dev]"

# Bring examples/tests along for interactive use.
COPY examples /workspace/examples
COPY tests /workspace/tests

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
