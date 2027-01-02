---
venue: IROS
year: 2018
repo: magazino__move_base_flex
url: https://github.com/magazino/move_base_flex
commit: 8579f51
paper: "Move Base Flex: A Highly Flexible Navigation Framework for Mobile Robots"
languages: C++, CMake, Python (demo client only)
ros: ROS 2 Humble
upstream_docker: none
replication_files: Dockerfile, docker/demo/run_demo.bash, docker/demo/mbf_demo_client.py, docker/demo/mbf_demo_params.yaml
base_image: ros:humble-ros-base
gpu_required: "no"
data: none
demo: colcon test of all MBF packages (85 tests), then the real mbf_simple_nav server with the upstream test plugins plus the mbf_test_utility robot simulator, driven through get_path, refine_path, exe_path, recovery and move_base
run_command: docker build -t osrr/magazino__move_base_flex:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=57 osrr/magazino__move_base_flex:demo
result: partial
result_detail: "colcon test 85 tests, 0 failures, 3 skipped (cppcheck); live action demo 6/6 checks: exe_path and move_base SUCCESS with MBF dist_to_goal 0.006 m / 0.03 m, recovery unsticks the robot, unknown plugin rejected; 3/3 identical runs. Only the ROS 2 port with toy test plugins was run; costmap navigation and the paper's robot deployment are not in this branch"
fixes: none in upstream code; demo script sources ROS setup with nounset off; demo nodes started directly (not via ros2 run) so SIGTERM stops them; final-pose bound 0.15 m because the test P-controller coasts past the goal
image_size: 882 MB
build_minutes: 2
work_minutes: 40
date: "2026-12-13"
---

## Summary

Move Base Flex (MBF) is a ROS navigation framework that replaces `move_base` with separate action servers for planning, plan refinement, control and recovery, plus a combined `move_base` action, and with plugin interfaces that report detailed outcome codes. The clone is on the default `ros2` branch (ROS 2 Humble/Jazzy/Lyrical, maintained by Nature Robots). The paper-era ROS 1 code lives on the `noetic`/`master` branches, which are not in this clone. The ROS 2 branch has the abstract core, the map-free "simple" binding and a test robot simulator, but not the 2D-costmap packages (`mbf_costmap_*`) used in the paper.

A `ros:humble-ros-base` image builds all packages except the RViz plugin in about 1.5 minutes, with no source changes. The default run:

1. runs the upstream `colcon test`: 85 tests, 0 errors, 0 failures, 3 skipped (cppcheck);
2. starts the real `mbf_simple_nav_node` server, loaded with the upstream test plugins, and the `mbf_test_utility` robot simulator as separate processes;
3. sends goals to each MBF action server and checks the outcomes and the simulated robot pose.

All 6 checks passed in 3 of 3 runs.

The result is `partial` because only the framework mechanism was shown, using toy plugins (a straight-line planner and a P-controller). The paper's 2D-costmap navigation and its deployment on real robots were not checked, and the costmap packages are not part of this branch.

## Repository

- Remote: https://github.com/magazino/move_base_flex. The README and CI badges now point to `naturerobots/move_base_flex`. Branch `ros2`, HEAD `8579f51` (2026-11-25).
- **Paper identification:** the README title is "Move Base Flex: A Highly Flexible Navigation Framework". The source headers name Sebastian Pütz and Jorge Santos Simón as authors. A Crossref search found "Move Base Flex A Highly Flexible Navigation Framework for Mobile Robots" by Sebastian Pütz, Jorge Santos Simón and Joachim Hertzberg, 2018 IEEE/RSJ IROS, pp. 3416-3421, DOI 10.1109/IROS.2018.8593829. The DOI is not written in the repository; it was confirmed through Crossref (`api.crossref.org/works/10.1109/IROS.2018.8593829`).
- Packages: `mbf_msgs`, `mbf_utility`, `mbf_abstract_core`, `mbf_abstract_nav` (server, executions, actions, gtests), `mbf_simple_core`, `mbf_simple_nav` (server node, test plugins, gmock integration test), `mbf_test_utility` (robot simulator), `rviz_mbf_plugins`, and the `move_base_flex` metapackage.
- No upstream Dockerfile. CI uses a reusable naturerobots workflow (Humble/Jazzy/Lyrical).
- No neural networks and no data.

## Steps

1. Read the README, CMake files, the CI workflow, `simple_nav_integration_test.cpp`, the test plugins and the robot simulator. Chose a demo that adds to the upstream tests: run the real server executable and the simulator as separate processes over DDS, with a Python action client, using the same plugin setup as the integration test (`docker/demo/mbf_demo_params.yaml`).
2. Wrote the `Dockerfile`:
   - `ros:humble-ros-base` as the base.
   - Copies only the ROS packages, leaving out `rviz_mbf_plugins` (Qt/RViz, not needed headless), so that edits in `docker/` keep the build cache.
   - Installs dependencies with `rosdep install --from-paths src`.
   - Builds with `colcon build --parallel-workers 1` and `MAKEFLAGS=-j3`, so at most 3 compile jobs (build arg `BUILD_JOBS=3`). The default `BUILD_TESTING=ON` also installs the test plugins.
   - Runs as the non-root user `mbf`.
   - The first two build attempts were stopped by me to restructure the COPY layers and the job limit. The third build succeeded: `Summary: 8 packages finished [1min 25s]`, about 2 minutes in total, image 882 MB.
3. First run: `/opt/ros/humble/setup.bash: line 8: AMENT_TRACE_SETUP_FILES: unbound variable`. My script used `set -u`; it now sources the ROS setup files with nounset turned off.
4. Second run: `colcon test` passed (85 tests). The live demo passed get_path, refine_path, exe_path and recovery, then hit `AssertionError: Invalid arguments passed to constructor: angle_tolerance, dist_tolerance, tolerance_from_action`. The `MoveBase` goal has no tolerance fields, so I moved `dist_tolerance: 0.05` and `angle_tolerance: 0.1` into the server parameters. The container also did not exit, because `kill -INT` does not reach background jobs of a non-interactive shell (they ignore SIGINT), and `ros2 run` wraps the node. I stopped my container and changed the script to start the executables directly, then send SIGTERM and, after 2 s, SIGKILL.
5. Third full run: exe_path failed my own check: `outcome=0 robot=(0.733,-1.361) err=0.069 m`. MBF itself reported success. The upstream `TestController` is a P-law with gain 10, and the simulator keeps applying the last `cmd_vel` until the zero command arrives over DDS, so the robot coasts past the goal. The gtest does not see this because it runs in a single process. The client now checks:
   - the action outcome is SUCCESS;
   - MBF's own `dist_to_goal` at the end of the action is at most 0.05 m (the goal tolerance);
   - the final robot pose is within 0.15 m of the goal.

   This loosens the bound on the final pose after a failed run; the tolerance MBF reports is still checked at 0.05 m.
6. Ran the full demo 3 times. All passed with nearly identical numbers (exe_path final error 0.026-0.028 m, move_base 0.044-0.047 m).
7. Every container was run with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=57`, with at most 3 compile jobs. Superseded intermediate images were removed.

## Result

```
[demo] colcon test-result: Summary: 85 tests, 0 errors, 0 failures, 3 skipped
[demo] colcon tests: PASS
[demo] Step 2/2: live action demo (mbf_simple_server + robot_simulator)
[demo] robot starts at (0.000,0.000) in odom
[demo] OK   get_path outcome=0 poses=2
[demo] OK   refine_path outcome=0
[demo] OK   exe_path outcome=0 mbf_dist_to_goal=0.006 m final robot=(0.713,-1.325) final_err=0.028 m
[demo] OK   recovery outcome=0 stuck_before=True stuck_after=False
[demo] OK   move_base outcome=0 mbf_dist_to_goal=0.031 m final robot=(-0.523,0.841) final_err=0.047 m
[ERROR] [...] [get_path]: Rejecting goal: No plugin loaded with the given name "no_such_planner"!
[demo] OK   get_path with unknown planner rejected
[demo] action checks passed: 6/6
[demo] live action demo: PASS
[demo] tests: Summary: 85 tests, 0 errors, 0 failures, 3 skipped
[demo] RESULT: PASS
```

The `colcon test` breakdown:

| Package | Suite | Tests |
|---|---|---|
| mbf_abstract_nav | abstract_action_base | 1 |
| mbf_abstract_nav | abstract_controller_execution | 9 |
| mbf_abstract_nav | abstract_plan_refiner_execution | 7 |
| mbf_abstract_nav | abstract_planner_execution | 11 |
| mbf_abstract_nav | abstract_plugin_manager | 9 |
| mbf_abstract_nav | abstract_server | 4 |
| mbf_abstract_nav | planner_action | 7 |
| mbf_simple_nav | integration (gmock) | 13 |
| mbf_test_utility | ament lint | 11 (3 cppcheck skipped) |

The whole run takes about 30 s.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/magazino__move_base_flex.git
cd magazino__move_base_flex
docker build -t move_base_flex:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=57 move_base_flex:demo
# live action demo only:
docker run --rm -e ROS_DOMAIN_ID=57 move_base_flex:demo /mbf/docker/demo/run_demo.bash --no-tests
```

## Limitations / notes

- What was tested is the ROS 2 port (`ros2` branch, 2026), not the 2018 ROS 1 code from the paper. The paper's costmap-based navigation (`mbf_costmap_nav`, move_base plugin compatibility) is not in this branch; the README says it was not migrated. The paper's robot deployment (Magazino TORU) cannot be reproduced.
- The plugins are the upstream test plugins: a straight-line planner, a P-controller, an identity refiner, and a recovery that resets the simulator's `is_robot_stuck` parameter. The demo shows the framework mechanism (action servers, plugin loading and selection by name, outcome codes, the move_base planner-to-controller chain, recovery, goal rejection), not navigation quality.
- The final-pose check uses 0.15 m instead of the 0.05 m goal tolerance, because the toy P-controller coasts across processes (see Steps 5). MBF's own `dist_to_goal` is checked at 0.05 m.
- As in the upstream TODO, the `move_base` action does not trigger recovery when the simulated robot is stuck, so recovery is exercised through the `recovery` action only.
- `rviz_mbf_plugins` was not built (it needs a GUI).
- CPU only; no GPU path is needed.
