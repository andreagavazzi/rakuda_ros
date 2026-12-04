#!/usr/bin/env python3
"""
pose_player_server.py

Resident node that plays named poses from poses.yaml on the
ros2_control controllers (FollowJointTrajectory for arms/head/torso,
GripperCommand for grippers).

Requests arrive on a UNIX socket (see pose_player.py for the CLI client):
  client -> "<pose_name>"            server -> "OK\n" then "DONE <msg>" | "ERR <msg>"
  client -> "list"                   server -> "OK <pose1>, <pose2>, ..."

Behaviour:
- The YAML is re-read on every request: edit poses without restarting the server.
- Controllers that are not *active* in controller_manager are skipped with a warning
  (e.g. head_controller while head_motion_filter owns the head).
- All goals of a pose are sent in parallel and awaited together.
- One pose at a time; a second request while busy gets "ERR busy".

Parameters:
  poses_file (str)               default: <rakuda_tools share>/config/poses.yaml
  check_active_controllers (bool) default: true
"""
import math
import os
import socket
import threading
import time

import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory, GripperCommand
from controller_manager_msgs.srv import ListControllers
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

SOCK_PATH = "/tmp/pose_player.sock"

_JTC_ERRORS = {
    0: "SUCCESSFUL",
    -1: "INVALID_GOAL",
    -2: "INVALID_JOINTS",
    -3: "OLD_HEADER_TIMESTAMP",
    -4: "PATH_TOLERANCE_VIOLATED",
    -5: "GOAL_TOLERANCE_VIOLATED",
}


def default_poses_file() -> str:
    return os.path.join(get_package_share_directory("rakuda_tools"), "config", "poses.yaml")


def load_poses(path: str) -> dict:
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data.get("poses"), dict) or not data["poses"]:
        raise ValueError(f"{path}: missing or empty 'poses' section")
    return data


def is_gripper_controller(ctrl_name: str) -> bool:
    return ctrl_name.endswith("_gripper_controller")


class PoseExecutor(Node):
    """
    Node that can execute a pose. Reused by the CLI client in standalone mode.
    `execute()` blocks the calling thread; the node must be spun by an executor
    in another thread (MultiThreadedExecutor) so action callbacks can run.
    """

    def __init__(self, node_name: str = "pose_player"):
        super().__init__(node_name)
        self.poses_file = str(self.declare_parameter("poses_file", default_poses_file()).value)
        self.check_active = bool(self.declare_parameter("check_active_controllers", True).value)

        self._action_clients = {}  # ctrl_name -> ActionClient (lazy)
        self._list_client = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self._exec_lock = threading.Lock()

        self.get_logger().info(f"Poses file: {self.poses_file}")
        self.get_logger().info(f"Available poses: {', '.join(self.pose_names())}")

    # ---------------------------------------------------------------- yaml

    def _load(self) -> dict:
        return load_poses(self.poses_file)

    def pose_names(self):
        return list(self._load()["poses"].keys())

    # ------------------------------------------------------------- clients

    def _client(self, ctrl_name: str) -> ActionClient:
        c = self._action_clients.get(ctrl_name)
        if c is None:
            if is_gripper_controller(ctrl_name):
                c = ActionClient(self, GripperCommand, f"/{ctrl_name}/gripper_cmd")
            else:
                c = ActionClient(self, FollowJointTrajectory, f"/{ctrl_name}/follow_joint_trajectory")
            self._action_clients[ctrl_name] = c
        return c

    def warm_up(self, timeout_sec: float = 10.0):
        """Create clients for every controller in the file and wait for their servers (non-fatal)."""
        names = set()
        for pose in self._load()["poses"].values():
            names.update((pose.get("controllers") or {}).keys())
        deadline = time.monotonic() + timeout_sec
        for name in sorted(names):
            remaining = max(0.0, deadline - time.monotonic())
            if self._client(name).wait_for_server(timeout_sec=remaining):
                self.get_logger().info(f"Action server ready: {name}")
            else:
                self.get_logger().warn(f"Action server for '{name}' not available yet; will retry when used.")

    def _active_controllers(self, timeout_sec: float = 1.0):
        """Set of active controller names, or None if controller_manager is unreachable."""
        if not self._list_client.wait_for_service(timeout_sec=timeout_sec):
            return None
        fut = self._list_client.call_async(ListControllers.Request())
        deadline = time.monotonic() + timeout_sec
        while not fut.done():
            if time.monotonic() > deadline:
                return None
            time.sleep(0.01)
        try:
            return {c.name for c in fut.result().controller if c.state == "active"}
        except Exception:
            return None

    # ------------------------------------------------------------- execute

    def execute(self, pose_name: str):
        """Blocking. Returns (ok: bool, message: str)."""
        if not self._exec_lock.acquire(blocking=False):
            return False, "busy"
        try:
            return self._execute_locked(pose_name)
        finally:
            self._exec_lock.release()

    def _execute_locked(self, pose_name: str):
        data = self._load()
        poses = data["poses"]
        if pose_name not in poses:
            return False, f"unknown pose '{pose_name}'. Available: {', '.join(poses)}"

        pose = poses[pose_name]
        move_time = float(pose.get("move_time", 2.0))
        unit = str(pose.get("unit", "rad")).lower()
        scale = math.pi / 180.0 if unit.startswith("deg") else 1.0
        controllers = pose.get("controllers") or {}
        joints_map = data.get("controller_joints") or {}

        self.get_logger().info(f"Executing '{pose_name}' (move_time={move_time:.2f}s)")

        active = None
        if self.check_active:
            active = self._active_controllers()
            if active is None:
                self.get_logger().warn("controller_manager not reachable: skipping active-controller check")

        pending = {}   # ctrl_name -> (Event, result dict)
        problems = []

        for ctrl_name, cfg in controllers.items():
            if active is not None and ctrl_name not in active:
                self.get_logger().warn(f"{ctrl_name} is not active: skipped")
                problems.append(f"{ctrl_name} inactive")
                continue

            client = self._client(ctrl_name)
            if not client.wait_for_server(timeout_sec=2.0):
                self.get_logger().error(f"Action server for {ctrl_name} not available")
                problems.append(f"{ctrl_name} unavailable")
                continue

            try:
                positions = [float(p) * scale for p in cfg["positions"]]
            except (KeyError, TypeError, ValueError) as e:
                problems.append(f"{ctrl_name}: bad positions ({e})")
                continue

            if is_gripper_controller(ctrl_name):
                goal = GripperCommand.Goal()
                goal.command.position = positions[0]
                goal.command.max_effort = float(cfg.get("max_effort", 1.5))
            else:
                joints = cfg.get("joints") or joints_map.get(ctrl_name)
                if not joints:
                    problems.append(f"{ctrl_name}: no joint list (set controller_joints in the YAML)")
                    continue
                if len(joints) != len(positions):
                    problems.append(f"{ctrl_name}: {len(joints)} joints vs {len(positions)} positions")
                    continue
                goal = self._jtc_goal(list(joints), positions, move_time)

            ev = threading.Event()
            result = {}
            pending[ctrl_name] = (ev, result)
            client.send_goal_async(goal).add_done_callback(
                lambda f, c=ctrl_name, e=ev, r=result: self._on_goal_response(f, c, e, r)
            )

        for ctrl_name, (ev, result) in pending.items():
            if not ev.wait(timeout=move_time + 5.0):
                self.get_logger().warn(f"{ctrl_name} timed out")
                problems.append(f"{ctrl_name} timed out")
            elif result.get("error"):
                problems.append(f"{ctrl_name}: {result['error']}")

        if problems:
            msg = f"pose '{pose_name}' finished with problems: " + "; ".join(problems)
            self.get_logger().warn(msg)
            return False, msg

        msg = f"pose '{pose_name}' complete"
        self.get_logger().info(msg)
        return True, msg

    @staticmethod
    def _jtc_goal(joints, positions, move_time):
        traj = JointTrajectory()
        traj.joint_names = joints
        pt = JointTrajectoryPoint()
        pt.positions = positions
        pt.velocities = [0.0] * len(positions)
        pt.time_from_start.sec = int(move_time)
        pt.time_from_start.nanosec = int((move_time - int(move_time)) * 1e9)
        traj.points = [pt]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        return goal

    # ----------------------------------------------------------- callbacks

    def _on_goal_response(self, fut, ctrl_name, ev, result):
        try:
            gh = fut.result()
        except Exception as e:
            result["error"] = f"send failed: {e}"
            ev.set()
            return
        if not gh.accepted:
            result["error"] = "goal rejected (controller inactive?)"
            self.get_logger().error(f"{ctrl_name}: goal rejected")
            ev.set()
            return
        gh.get_result_async().add_done_callback(lambda f: self._on_result(f, ctrl_name, ev, result))

    def _on_result(self, fut, ctrl_name, ev, result):
        try:
            res = fut.result().result
            if hasattr(res, "error_code"):  # FollowJointTrajectory
                if res.error_code != 0:
                    name = _JTC_ERRORS.get(res.error_code, str(res.error_code))
                    detail = getattr(res, "error_string", "")
                    result["error"] = f"{name}" + (f" ({detail})" if detail else "")
                    self.get_logger().error(f"{ctrl_name}: {result['error']}")
                else:
                    self.get_logger().info(f"{ctrl_name} done")
            else:  # GripperCommand
                if res.stalled and not res.reached_goal:
                    self.get_logger().info(f"{ctrl_name} stalled at {res.position:.3f} (holding an object?)")
                else:
                    self.get_logger().info(f"{ctrl_name} done (pos={res.position:.3f})")
        except Exception as e:
            result["error"] = f"result failed: {e}"
        finally:
            ev.set()


class PosePlayerServer(PoseExecutor):

    def __init__(self):
        super().__init__("pose_player_server")
        self.warm_up()
        self._srv_socket = None
        threading.Thread(target=self._socket_server, daemon=True).start()
        self.get_logger().info(f"Listening on {SOCK_PATH}")

    def _socket_server(self):
        if os.path.exists(SOCK_PATH):
            os.unlink(SOCK_PATH)
        self._srv_socket = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._srv_socket.bind(SOCK_PATH)
        self._srv_socket.listen(4)
        while True:
            try:
                conn, _ = self._srv_socket.accept()
            except OSError:
                break  # socket closed on shutdown
            threading.Thread(target=self._handle_conn, args=(conn,), daemon=True).start()

    def _handle_conn(self, conn):
        with conn:
            try:
                request = conn.recv(256).decode().strip()

                if request == "list":
                    conn.sendall(f"OK {', '.join(self.pose_names())}".encode())
                    return
                if request not in self.pose_names():
                    conn.sendall(f"ERR unknown pose '{request}'. Available: {', '.join(self.pose_names())}".encode())
                    return
                if not self._exec_lock.acquire(blocking=False):
                    conn.sendall(b"ERR busy")
                    return
                try:
                    conn.sendall(b"OK\n")
                    ok, msg = self._execute_locked(request)
                finally:
                    self._exec_lock.release()
                conn.sendall((("DONE " if ok else "ERR ") + msg).encode())
            except (BrokenPipeError, ConnectionResetError):
                pass  # client left (e.g. --nowait); execution continues regardless
            except Exception as e:
                self.get_logger().error(f"Request failed: {e}")
                try:
                    conn.sendall(f"ERR {e}".encode())
                except OSError:
                    pass

    def shutdown(self):
        self.get_logger().info("Shutting down.")
        if self._srv_socket:
            self._srv_socket.close()
        if os.path.exists(SOCK_PATH):
            os.unlink(SOCK_PATH)


def main():
    rclpy.init()
    node = PosePlayerServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
