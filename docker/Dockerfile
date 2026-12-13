# Build-and-test image (same steps as CI). Gazebo runs headless with software rendering,
# so the integration test can also be run inside it:
#   docker build -f docker/Dockerfile -t ros2-moveit-pick-place .
#   docker run --rm ros2-moveit-pick-place                      # unit tests
#   docker run --rm ros2-moveit-pick-place integration          # + Gazebo launch test
FROM ros:jazzy

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    LIBGL_ALWAYS_SOFTWARE=1

WORKDIR /ws
COPY src/ src/
RUN apt-get update && rosdep update --rosdistro jazzy && \
    rosdep install --from-paths src --ignore-src -y --rosdistro jazzy && \
    rm -rf /var/lib/apt/lists/*
# MoveIt-heavy translation units need ~1.5 GB each; raise BUILD_JOBS on big machines.
ARG BUILD_JOBS=2
RUN source /opt/ros/jazzy/setup.bash && \
    MAKEFLAGS=-j${BUILD_JOBS} colcon build --parallel-workers ${BUILD_JOBS} \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DPNP_INTEGRATION_TESTS=ON \
      --event-handlers console_cohesion+

COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/bin/bash", "/entrypoint.sh"]
CMD ["unit"]
