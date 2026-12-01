FROM ros:jazzy-ros-base

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-jazzy-gz-sim-vendor ros-jazzy-gz-tools-vendor \
        ros-jazzy-ros-gz-bridge ros-jazzy-rosidl-default-generators \
        python3-pytest \
    && rm -rf /var/lib/apt/lists/*

RUN git clone --depth 1 --branch v1.18.0 https://github.com/PX4/px4_msgs.git /tmp/px4/src/px4_msgs \
    && cd /tmp/px4 \
    && bash -ec 'source /opt/ros/jazzy/setup.bash; CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build --merge-install --install-base /opt/forestpilot-px4' \
    && rm -rf /tmp/px4

COPY scripts/phase1/check-workspace.sh /usr/local/bin/forestpilot-check-workspace
COPY scripts/phase1/check-core.py /usr/local/bin/forestpilot-check-core.py
COPY scripts/phase1/check-adapters.sh /usr/local/bin/forestpilot-check-adapters
COPY scripts/phase1/check-adapters.py /usr/local/bin/forestpilot-check-adapters.py
CMD ["bash", "/usr/local/bin/forestpilot-check-workspace"]
