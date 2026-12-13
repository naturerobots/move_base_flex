#!/bin/bash
# Headless Move Base Flex demo: (1) colcon test of all built MBF packages,
# (2) live action demo with mbf_simple_server + robot simulator.
# Usage: run_demo.bash [--no-tests]
set -u
WS=/mbf
DEMO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# ROS setup scripts reference unset variables: source them with nounset off
set +u
# shellcheck disable=SC1090,SC1091
source "/opt/ros/${ROS_DISTRO}/setup.bash"
# shellcheck disable=SC1091
source "${WS}/install/setup.bash"
set -u

status=0
tests_summary="skipped"

if [ "${1:-}" != "--no-tests" ]; then
  echo "[demo] Step 1/2: colcon test (upstream gtest/gmock suites)"
  cd "${WS}" || exit 1
  colcon test --parallel-workers 1 \
      --event-handlers console_cohesion+ > "${WS}/log/colcon_test_stdout.log" 2>&1
  tail -n 40 "${WS}/log/colcon_test_stdout.log"
  tests_summary="$(colcon test-result --all 2>/dev/null | tail -n 1)"
  colcon test-result --all --verbose | grep -E '^(build/|  - )' | head -n 40
  echo "[demo] colcon test-result: ${tests_summary}"
  if ! colcon test-result --all > /dev/null 2>&1; then
    echo "[demo] colcon tests: FAIL"
    status=1
  else
    echo "[demo] colcon tests: PASS"
  fi
fi

echo "[demo] Step 2/2: live action demo (mbf_simple_server + robot_simulator)"
# Executables are started directly (not via "ros2 run") so SIGTERM reaches the nodes;
# background jobs of a non-interactive shell ignore SIGINT.
"$(ros2 pkg prefix mbf_test_utility)/lib/mbf_test_utility/mbf_test_utility_sim_node" --ros-args \
    -r __node:=robot_simulator -r '~/cmd_vel:=/mbf_simple_server/cmd_vel' &
SIM_PID=$!
"$(ros2 pkg prefix mbf_simple_nav)/lib/mbf_simple_nav/mbf_simple_nav_node" --ros-args \
    --params-file "${DEMO_DIR}/mbf_demo_params.yaml" &
SRV_PID=$!

timeout 120 python3 "${DEMO_DIR}/mbf_demo_client.py"
client_status=$?

kill -TERM "${SRV_PID}" "${SIM_PID}" 2>/dev/null
sleep 2
kill -KILL "${SRV_PID}" "${SIM_PID}" 2>/dev/null
wait "${SRV_PID}" "${SIM_PID}" 2>/dev/null

if [ "${client_status}" -ne 0 ]; then
  echo "[demo] live action demo: FAIL (exit ${client_status})"
  status=1
else
  echo "[demo] live action demo: PASS"
fi

echo "[demo] tests: ${tests_summary}"
if [ "${status}" -eq 0 ]; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"
fi
exit "${status}"
