#!/usr/bin/env python3
"""
head_gimbal_keyboard.py

Keyboard teleop for the 2-DOF head. Publishes [yaw, pitch] on /head_target
(consumed by head_motion_filter).

Keys:
  W / Up      pitch up
  S / Down    pitch down
  A / Left    yaw left
  D / Right   yaw right
  SPACE       center (0, 0)
  H           help
  X / Ctrl+C  exit (head returns to home pose)

Starts from the real head pose read from /joint_states (no jump at startup).
Do NOT run together with look_at_link_target: both publish on /head_target.
"""
import math
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


# Arrow keys arrive as ESC [ A/B/C/D
_ARROWS = {"[A": "w", "[B": "s", "[D": "a", "[C": "d"}


class HeadGimbalKeyboard(Node):

    def __init__(self):
        super().__init__("head_gimbal_keyboard")

        self.target_topic = self.declare_parameter("target_topic", "/head_target").value
        self.step = float(self.declare_parameter("step_rad", 0.03).value)  # ~1.7 deg

        # Defaults = URDF limits minus the 0.05 rad margin used by head_motion_filter
        self.yaw_min = float(self.declare_parameter("yaw_min", -0.60).value)
        self.yaw_max = float(self.declare_parameter("yaw_max", 0.60).value)
        self.pitch_min = float(self.declare_parameter("pitch_min", -0.47).value)
        self.pitch_max = float(self.declare_parameter("pitch_max", 0.47).value)

        # Flip to -1 if a key moves the head the wrong way
        self.yaw_dir = int(self.declare_parameter("yaw_dir", +1).value)
        self.pitch_dir = int(self.declare_parameter("pitch_dir", +1).value)

        self.yaw_joint = self.declare_parameter("yaw_joint", "neck_yaw_joint").value
        self.pitch_joint = self.declare_parameter("pitch_joint", "neck_pitch_joint").value
        self.init_timeout_s = float(self.declare_parameter("init_timeout_s", 1.0).value)

        # Home pose published on exit (X / Ctrl+C)
        self.home_on_exit = bool(self.declare_parameter("home_on_exit", True).value)
        self.home_yaw = float(self.declare_parameter("home_yaw", 0.0).value)
        self.home_pitch = float(self.declare_parameter("home_pitch", 0.0).value)

        self.pub = self.create_publisher(Float64MultiArray, self.target_topic, 10)
        self._js_sub = self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)

        self.yaw = 0.0
        self.pitch = 0.0
        self._initialized = False
        self._quit = False
        self._t0 = self.get_clock().now()

        self._print_help()
        self.get_logger().info("Waiting for /joint_states to read the current head pose...")

        self.timer = self.create_timer(0.02, self._tick)

    # ------------------------------------------------------------- init

    def _on_joint_states(self, msg: JointState):
        if self._initialized:
            return
        try:
            iy = msg.name.index(self.yaw_joint)
            ip = msg.name.index(self.pitch_joint)
        except ValueError:
            return
        self.yaw = clamp(float(msg.position[iy]), self.yaw_min, self.yaw_max)
        self.pitch = clamp(float(msg.position[ip]), self.pitch_min, self.pitch_max)
        self._finish_init(f"Start from current pose: yaw={self.yaw:.3f} pitch={self.pitch:.3f}")

    def _finish_init(self, message: str):
        self._initialized = True
        self.get_logger().info(message)
        self.destroy_subscription(self._js_sub)
        self._js_sub = None

    # -------------------------------------------------------------- io

    def _print_help(self):
        self.get_logger().info(
            "\n--- Head gimbal keyboard ---\n"
            "W/S o frecce su/giu:       pitch\n"
            "A/D o frecce sinistra/dx:  yaw\n"
            "SPACE: centro (0,0)   H: help   X o Ctrl+C: esci\n"
            f"step={self.step:.3f} rad  yaw=[{self.yaw_min:.2f},{self.yaw_max:.2f}]  "
            f"pitch=[{self.pitch_min:.2f},{self.pitch_max:.2f}]\n"
        )

    def _publish(self):
        msg = Float64MultiArray()
        msg.data = [float(self.yaw), float(self.pitch)]
        self.pub.publish(msg)
        self.get_logger().info(f"Target -> yaw={self.yaw:.3f} rad | pitch={self.pitch:.3f} rad")

    def go_home(self):
        """Publish the home pose once. Called from main() on exit."""
        if not self.home_on_exit:
            return
        self.yaw = clamp(self.home_yaw, self.yaw_min, self.yaw_max)
        self.pitch = clamp(self.home_pitch, self.pitch_min, self.pitch_max)
        self.get_logger().info(f"Homing head: yaw={self.yaw:.3f} pitch={self.pitch:.3f}")
        self._publish()
        time.sleep(0.3)  # let the message leave before the publisher is destroyed

    @staticmethod
    def _stdin_ready(timeout: float = 0.0) -> bool:
        return bool(select.select([sys.stdin], [], [], timeout)[0])

    def _read_key(self):
        """Non-blocking read of one logical key; arrows are translated to w/s/a/d."""
        if not self._stdin_ready():
            return None
        c = sys.stdin.read(1)
        if c != "\x1b":
            return c.lower()
        # Escape sequence: read the rest (if any) and map arrows; swallow the rest.
        seq = ""
        while len(seq) < 2 and self._stdin_ready(0.01):
            seq += sys.stdin.read(1)
        return _ARROWS.get(seq)

    # ------------------------------------------------------------ loop

    def _tick(self):
        if not self._initialized:
            elapsed = (self.get_clock().now() - self._t0).nanoseconds * 1e-9
            if elapsed >= self.init_timeout_s:
                self._finish_init(
                    f"No /joint_states within {self.init_timeout_s:.1f}s: assuming yaw=0 pitch=0 "
                    "(first key press may jump)."
                )
            else:
                self._read_key()  # discard keys typed before init
                return

        k = self._read_key()
        if not k:
            return

        changed = True
        if k == "w":
            self.pitch = clamp(self.pitch + self.step * self.pitch_dir, self.pitch_min, self.pitch_max)
        elif k == "s":
            self.pitch = clamp(self.pitch - self.step * self.pitch_dir, self.pitch_min, self.pitch_max)
        elif k == "a":
            self.yaw = clamp(self.yaw + self.step * self.yaw_dir, self.yaw_min, self.yaw_max)
        elif k == "d":
            self.yaw = clamp(self.yaw - self.step * self.yaw_dir, self.yaw_min, self.yaw_max)
        elif k == " ":
            self.yaw, self.pitch = 0.0, 0.0
        elif k == "h":
            self._print_help()
            changed = False
        elif k == "x":
            self.get_logger().info("Uscita richiesta (X).")
            self._quit = True
            changed = False
        else:
            changed = False

        if changed:
            self._publish()


def main():
    if not sys.stdin.isatty():
        print("head_gimbal_keyboard: stdin is not a terminal. Run it from an interactive shell, not from a launch file.",
              file=sys.stderr)
        sys.exit(1)

    old_tty = termios.tcgetattr(sys.stdin)
    node = None
    try:
        tty.setcbreak(sys.stdin.fileno())
        # Python owns SIGINT: Ctrl+C raises KeyboardInterrupt and the context
        # stays alive through `finally`, so go_home() can still publish.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = HeadGimbalKeyboard()
        while not node._quit:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_tty)
        if node is not None:
            node.go_home()
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
