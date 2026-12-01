ARG ROS_IMAGE=forestpilot-phase1:local
FROM ${ROS_IMAGE}

# Use Jazzy's DDS libraries and the logger version expected by this agent.
RUN git clone --depth 1 --branch v1.9.2 https://github.com/gabime/spdlog.git /tmp/spdlog \
    && cmake -S /tmp/spdlog -B /tmp/spdlog-build -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/tmp/spdlog-install -DSPDLOG_BUILD_EXAMPLE=OFF \
    && cmake --build /tmp/spdlog-build --parallel 4 \
    && cmake --install /tmp/spdlog-build \
    && git clone --depth 1 --branch v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/xrce \
    && bash -ec 'source /opt/ros/jazzy/setup.bash; \
        cmake -S /tmp/xrce -B /tmp/xrce-build -DCMAKE_BUILD_TYPE=Release \
            -DCMAKE_INSTALL_PREFIX=/opt/forestpilot-xrce -DBUILD_SHARED_LIBS=OFF \
            -Dspdlog_DIR=/tmp/spdlog-install/lib/cmake/spdlog \
            -DUAGENT_SUPERBUILD=OFF -DUAGENT_USE_SYSTEM_FASTDDS=ON \
            -DUAGENT_USE_SYSTEM_FASTCDR=ON -DUAGENT_USE_SYSTEM_LOGGER=ON \
            -DUAGENT_P2P_PROFILE=OFF; \
        cmake --build /tmp/xrce-build --parallel 4; cmake --install /tmp/xrce-build' \
    && rm -rf /tmp/spdlog /tmp/spdlog-build /tmp/spdlog-install /tmp/xrce /tmp/xrce-build

WORKDIR /opt/forestpilot
COPY ros2_ws/colcon_defaults.yaml ./
COPY ros2_ws/src/ ./src/
RUN bash -ec 'source /opt/ros/jazzy/setup.bash; source /opt/forestpilot-px4/local_setup.bash; \
    colcon build --parallel-workers 2'
