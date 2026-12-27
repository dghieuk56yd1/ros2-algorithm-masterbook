# Build from my_robot_ws:  docker build -f docker/Dockerfile -t my_robot:humble .
# --8<-- [start:deps]
FROM ros:humble-ros-base AS deps
WORKDIR /ws
COPY src src
RUN apt-get update && rosdep update && \
    rosdep install --from-paths src --ignore-src -y --skip-keys "ros_gz_sim ros_gz_bridge ign_ros2_control rviz2 joint_state_publisher_gui" && \
    rm -rf /var/lib/apt/lists/*
# --8<-- [end:deps]

# --8<-- [start:build]
FROM deps AS build
RUN . /opt/ros/humble/setup.sh && colcon build --merge-install
RUN . /opt/ros/humble/setup.sh && . install/setup.sh && colcon test --merge-install && colcon test-result --verbose
# --8<-- [end:build]

# --8<-- [start:run]
FROM deps AS robot
RUN rm -rf src && useradd --create-home robot && usermod -aG dialout robot
COPY --from=build /ws/install install
COPY docker/entrypoint.sh /entrypoint.sh
USER robot
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "my_robot_bringup", "nav.launch.py", "use_sim_time:=false"]
# --8<-- [end:run]
