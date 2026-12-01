FROM ros:jazzy-ros-base

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-jazzy-rosidl-default-generators \
        python3-pytest \
    && rm -rf /var/lib/apt/lists/*

COPY scripts/phase1/check-workspace.sh /usr/local/bin/forestpilot-check-workspace
COPY scripts/phase1/check-core.py /usr/local/bin/forestpilot-check-core.py
CMD ["bash", "/usr/local/bin/forestpilot-check-workspace"]
