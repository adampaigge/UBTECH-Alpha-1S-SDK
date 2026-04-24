# Alpha 1S development container
#
# Includes: ROS 2 Jazzy, ros2_control, MoveIt 2, Gazebo Harmonic
# Does NOT include Isaac Lab (requires NVIDIA runtime — use host install)
#
# Build:  docker build -t alpha1s-dev .
# Run:    docker run -it --net=host --privileged alpha1s-dev
#         (--privileged needed for Bluetooth access)

FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

# ── System dependencies ─────────────────────────────────────────
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip \
    python3-pytest \
    libbluetooth-dev \
    bluetooth \
    bluez \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-rviz2 \
    ros-jazzy-ros-gz \
    ros-jazzy-moveit \
    ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

# ── Python dependencies ─────────────────────────────────────────
RUN pip3 install --break-system-packages \
    pybluez2 \
    bleak \
    numpy

# ── Copy project ────────────────────────────────────────────────
WORKDIR /alpha1s
COPY . .

# Install SDK
RUN pip3 install --break-system-packages -e ".[all]"

# Build ROS 2 workspace
RUN /bin/bash -c "\
    source /opt/ros/jazzy/setup.bash && \
    cd ros2_ws && \
    colcon build --packages-select alpha1s_ros2 \
"

# ── Entrypoint ──────────────────────────────────────────────────
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc
RUN echo 'source /alpha1s/ros2_ws/install/setup.bash 2>/dev/null' >> /root/.bashrc

CMD ["/bin/bash"]
