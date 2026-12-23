# The ROS 2 side of the project, reproducible: build the workspace and run the
# headless Gazebo tests.
#   docker build -t robotic-arm . && docker run --rm robotic-arm
FROM ros:lyrical-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
    make python3-numpy python3-yaml \
    ros-lyrical-xacro ros-lyrical-robot-state-publisher \
    ros-lyrical-ros-gz ros-lyrical-gz-ros2-control \
    ros-lyrical-ros2-control ros-lyrical-ros2-controllers \
    ros-lyrical-moveit ros-lyrical-moveit-configs-utils \
    ros-lyrical-launch-testing ros-lyrical-launch-testing-ament-cmake \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /repo
COPY Makefile ./
COPY armkit armkit
COPY robot robot
COPY ros2_ws/src ros2_ws/src
RUN make ros-build

CMD ["make", "ros-test"]
