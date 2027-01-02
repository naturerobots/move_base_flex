# Move Base Flex (ROS 2 Humble branch) - build, unit/integration tests and a headless navigation demo.
#
# Build:
#   docker build -t move_base_flex:demo .
#
# Run the default demo (colcon test of all MBF packages, then a live demo: the real
# mbf_simple_server node with the upstream test plugins + the mbf_test_utility robot
# simulator, driven through the get_path / refine_path / exe_path / recovery / move_base
# actions by docker/demo/mbf_demo_client.py). Prints "[demo] RESULT: PASS|FAIL":
#   docker run --rm -e ROS_DOMAIN_ID=57 move_base_flex:demo
#
# Only the live action demo (skip colcon test):
#   docker run --rm move_base_flex:demo /mbf/docker/demo/run_demo.bash --no-tests
#
# Interactive shell with the workspace sourced:
#   docker run --rm -it move_base_flex:demo bash
#
# rviz_mbf_plugins is skipped (needs RViz/Qt; not used headless).

ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base

ARG ROS_DISTRO
ARG BUILD_JOBS=3
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=${ROS_DISTRO} \
    MAKEFLAGS=-j${BUILD_JOBS}

WORKDIR /mbf
# Only the ROS packages (rviz_mbf_plugins left out), so that edits in docker/ keep the build cache
COPY move_base_flex /mbf/src/move_base_flex/move_base_flex
COPY mbf_msgs /mbf/src/move_base_flex/mbf_msgs
COPY mbf_utility /mbf/src/move_base_flex/mbf_utility
COPY mbf_abstract_core /mbf/src/move_base_flex/mbf_abstract_core
COPY mbf_abstract_nav /mbf/src/move_base_flex/mbf_abstract_nav
COPY mbf_simple_core /mbf/src/move_base_flex/mbf_simple_core
COPY mbf_simple_nav /mbf/src/move_base_flex/mbf_simple_nav
COPY mbf_test_utility /mbf/src/move_base_flex/mbf_test_utility

# Dependencies of all packages except the RViz plugin
RUN apt-get update \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install -y --rosdistro "${ROS_DISTRO}" --ignore-src \
        --from-paths src \
    && apt-get install -y --no-install-recommends python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# One package at a time, make -j${BUILD_JOBS} (at most 3 compile jobs by default).
# BUILD_TESTING=ON (colcon default) also installs the mbf_simple_nav test plugins used by the demo
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build \
        --parallel-workers 1 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
        --event-handlers console_direct+

COPY docker /mbf/docker
RUN chmod +x /mbf/docker/demo/run_demo.bash /mbf/docker/demo/mbf_demo_client.py \
    && useradd -m -u 1000 mbf \
    && chown -R mbf:mbf /mbf/build /mbf/install /mbf/log

USER mbf
ENV HOME=/home/mbf
CMD ["/mbf/docker/demo/run_demo.bash"]
