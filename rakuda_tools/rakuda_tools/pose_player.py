#!/usr/bin/env python3
"""
pose_player.py - CLI client for pose_player_server.

  ros2 run rakuda_tools pose_player                 # list poses
  ros2 run rakuda_tools pose_player home            # play, wait for completion
  ros2 run rakuda_tools pose_player home --nowait   # play, return immediately

Exit code: 0 on success, 1 on error. Falls back to standalone execution
(slower: full rclpy startup) when the server is not running.
"""
import socket
import sys
import threading

SOCK_PATH = "/tmp/pose_player.sock"
CONNECT_TIMEOUT = 0.3
WAIT_TIMEOUT = 60.0


def _via_server(request: str, nowait: bool):
    """Returns exit code, or None if the server is not reachable."""
    try:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(CONNECT_TIMEOUT)
        s.connect(SOCK_PATH)
    except OSError:
        return None

    with s:
        s.sendall(request.encode())
        s.settimeout(WAIT_TIMEOUT)
        try:
            data = s.recv(4096)
            if not data:
                print("Server closed the connection without a reply", file=sys.stderr)
                return 1
            first = data.decode().split("\n", 1)[0].strip()
            if first.startswith("ERR"):
                print(first[4:], file=sys.stderr)
                return 1
            if request == "list":
                print(f"Available poses: {first[3:]}")
                return 0
            if nowait:
                return 0
            # Wait for DONE / ERR (server closes the connection afterwards)
            buf = data
            while True:
                chunk = s.recv(4096)
                if not chunk:
                    break
                buf += chunk
        except socket.timeout:
            print(f"No completion within {WAIT_TIMEOUT:.0f}s", file=sys.stderr)
            return 1

    lines = [l for l in buf.decode().split("\n") if l.strip()]
    final = lines[-1] if lines else ""
    if final.startswith("DONE"):
        print(final[5:])
        return 0
    print(final[4:] if final.startswith("ERR") else f"Unexpected reply: {final!r}", file=sys.stderr)
    return 1


def _standalone(pose_name: str):
    try:
        from rakuda_tools.pose_player_server import PoseExecutor
    except ImportError as e:
        print(f"pose_player_server not running and cannot import PoseExecutor ({e}).\n"
              "Start it with: ros2 run rakuda_tools pose_player_server", file=sys.stderr)
        return 2

    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    print("Server not running: executing standalone (slower).")
    rclpy.init(args=sys.argv)
    node = PoseExecutor("pose_player")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        if pose_name == "list":
            print(f"Available poses: {', '.join(node.pose_names())}")
            return 0
        ok, msg = node.execute(pose_name)
        print(msg if ok else msg, file=sys.stdout if ok else sys.stderr)
        return 0 if ok else 1
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


def main():
    from rclpy.utilities import remove_ros_args

    args = remove_ros_args(sys.argv)[1:]
    nowait = "--nowait" in args
    args = [a for a in args if a != "--nowait"]

    if not args:
        rc = _via_server("list", nowait=False)
        if rc is None:
            rc = _standalone("list")
        print("Usage: ros2 run rakuda_tools pose_player <pose_name> [--nowait]")
        sys.exit(rc)

    pose_name = args[0]
    rc = _via_server(pose_name, nowait)
    if rc is None:
        rc = _standalone(pose_name)
    sys.exit(rc)


if __name__ == "__main__":
    main()
