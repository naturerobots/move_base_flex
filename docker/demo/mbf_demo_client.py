#!/usr/bin/env python3
"""Headless Move Base Flex demo client.

Talks to a running mbf_simple_server node (loaded with the upstream test
plugins) and to the mbf_test_utility robot simulator, and exercises every MBF
action server: get_path, refine_path, exe_path, recovery and move_base.
Checks outcomes and the simulated robot pose; exits 0 when all checks pass.
"""

import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from mbf_msgs.action import ExePath, GetPath, MoveBase, Recovery, RefinePath
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node

SERVER = "/mbf_simple_server"
SIM = "/robot_simulator"
TOL = 0.05
# Final-pose bound after the action finished: the upstream TestController is a plain
# P-law (gain 10) and the simulator keeps integrating the last cmd_vel until the
# zero command arrives over DDS, so the robot can coast a few cm past the goal.
FINAL_TOL = 0.15


def make_pose(x, y):
    pose = PoseStamped()
    pose.header.frame_id = "odom"
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.w = 1.0
    return pose


class DemoClient(Node):
    def __init__(self):
        super().__init__("mbf_demo_client")
        self.odom = None
        self.create_subscription(Odometry, SIM + "/odom", self._on_odom, 10)
        self.action_clients = {
            "get_path": ActionClient(self, GetPath, SERVER + "/get_path"),
            "refine_path": ActionClient(self, RefinePath, SERVER + "/refine_path"),
            "exe_path": ActionClient(self, ExePath, SERVER + "/exe_path"),
            "recovery": ActionClient(self, Recovery, SERVER + "/recovery"),
            "move_base": ActionClient(self, MoveBase, SERVER + "/move_base"),
        }
        self.set_params = self.create_client(SetParameters, SIM + "/set_parameters")
        self.get_params = self.create_client(GetParameters, SIM + "/get_parameters")
        self.checks = []

    def _on_odom(self, msg):
        self.odom = msg

    def wait_ready(self, timeout=30.0):
        for name, client in self.action_clients.items():
            if not client.wait_for_server(timeout_sec=timeout):
                self.get_logger().error(f"action server {name} not available")
                return False
        if not self.set_params.wait_for_service(timeout_sec=timeout):
            return False
        if not self.get_params.wait_for_service(timeout_sec=timeout):
            return False
        end = self.get_clock().now().nanoseconds + int(timeout * 1e9)
        while self.odom is None and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.odom is not None

    def call(self, name, goal, timeout=20.0):
        client = self.action_clients[name]
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return None
        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut, timeout_sec=timeout)
        res = res_fut.result()
        return None if res is None else res.result

    def robot_xy(self):
        # let a few odometry messages arrive
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.02)
        pos = self.odom.pose.pose.position
        return pos.x, pos.y

    def check(self, label, ok, detail=""):
        self.checks.append(ok)
        print(f"[demo] {'OK  ' if ok else 'FAIL'} {label} {detail}", flush=True)

    def sim_bool_param(self, name):
        fut = self.get_params.call_async(GetParameters.Request(names=[name]))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result().values[0].bool_value

    def set_sim_bool_param(self, name, value):
        param = Parameter(name=name)
        param.value.type = ParameterType.PARAMETER_BOOL
        param.value.bool_value = value
        fut = self.set_params.call_async(SetParameters.Request(parameters=[param]))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result().results[0].successful

    def run(self):
        x0, y0 = self.robot_xy()
        print(f"[demo] robot starts at ({x0:.3f},{y0:.3f}) in odom", flush=True)
        start = make_pose(x0, y0)
        target = make_pose(0.7, -1.3)

        # 1) get_path
        goal = GetPath.Goal(planner="test_planner", use_start_pose=True,
                            start_pose=start, target_pose=target)
        res = self.call("get_path", goal)
        ok = res is not None and res.outcome == GetPath.Result.SUCCESS and len(res.path.poses) >= 2
        n_poses = len(res.path.poses) if res is not None else 0
        self.check("get_path", ok, f"outcome={getattr(res, 'outcome', None)} poses={n_poses}")
        path = res.path if ok else None

        # 2) refine_path
        if path is not None:
            res = self.call("refine_path", RefinePath.Goal(refiner="test_plan_refiner", path=path))
            ok = res is not None and res.outcome == RefinePath.Result.SUCCESS
            self.check("refine_path", ok, f"outcome={getattr(res, 'outcome', None)}")

        # 3) exe_path: drive the simulated robot along the plan
        if path is not None:
            goal = ExePath.Goal(controller="test_controller", path=path, angle_tolerance=0.1,
                                dist_tolerance=TOL, tolerance_from_action=True)
            res = self.call("exe_path", goal)
            x, y = self.robot_xy()
            err = math.hypot(x - 0.7, y + 1.3)
            ok = res is not None and res.outcome == ExePath.Result.SUCCESS \
                and res.dist_to_goal <= TOL and err <= FINAL_TOL
            self.check("exe_path", ok,
                       f"outcome={getattr(res, 'outcome', None)} "
                       f"mbf_dist_to_goal={getattr(res, 'dist_to_goal', float('nan')):.3f} m "
                       f"final robot=({x:.3f},{y:.3f}) final_err={err:.3f} m")

        # 4) recovery: make the simulated robot stuck, the recovery plugin unsticks it
        stuck_set = self.set_sim_bool_param("is_robot_stuck", True) and \
            self.sim_bool_param("is_robot_stuck")
        res = self.call("recovery", Recovery.Goal(behavior="test_recovery"))
        stuck_after = self.sim_bool_param("is_robot_stuck")
        ok = stuck_set and res is not None and res.outcome == Recovery.Result.SUCCESS \
            and not stuck_after
        self.check("recovery", ok,
                   f"outcome={getattr(res, 'outcome', None)} stuck_before={stuck_set} "
                   f"stuck_after={stuck_after}")

        # 5) move_base: plan + control in one action, to a second goal
        #    (MoveBase has no tolerance fields: dist_tolerance comes from mbf_demo_params.yaml)
        goal = MoveBase.Goal(target_pose=make_pose(-0.5, 0.8), planner="test_planner",
                             controller="test_controller", recovery_behaviors=["test_recovery"])
        res = self.call("move_base", goal, timeout=40.0)
        x, y = self.robot_xy()
        err = math.hypot(x + 0.5, y - 0.8)
        ok = res is not None and res.outcome == MoveBase.Result.SUCCESS \
            and res.dist_to_goal <= TOL and err <= FINAL_TOL
        self.check("move_base", ok,
                   f"outcome={getattr(res, 'outcome', None)} "
                   f"mbf_dist_to_goal={getattr(res, 'dist_to_goal', float('nan')):.3f} m "
                   f"final robot=({x:.3f},{y:.3f}) final_err={err:.3f} m")

        # 6) a goal naming an unknown plugin must be rejected (or at least not succeed)
        res = self.call("get_path", GetPath.Goal(planner="no_such_planner", use_start_pose=True,
                                                 start_pose=start, target_pose=target))
        ok = res is None or res.outcome != GetPath.Result.SUCCESS
        self.check("get_path with unknown planner rejected", ok)

        print(f"[demo] action checks passed: {sum(self.checks)}/{len(self.checks)}", flush=True)
        return all(self.checks)


def main():
    rclpy.init()
    node = DemoClient()
    try:
        if not node.wait_ready():
            print("[demo] FAIL: MBF action servers / simulator not available", flush=True)
            return 1
        return 0 if node.run() else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
