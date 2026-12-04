#!/usr/bin/env python3
"""
look_at_link_target

Publishes [yaw, pitch] targets for the 2-DOF head so that the pivot link
"looks at" the origin of an arbitrary TF frame (target_link).

Output:
  /head_target (std_msgs/Float64MultiArray) [yaw, pitch] rad
  consumed by head_motion_filter.

target_link, offset_x/y/z can be changed at runtime with `ros2 param set`.
On shutdown (Ctrl+C / SIGTERM) a home pose is published before exiting.
"""
import math
import signal
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult

from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String as StringMsg

import tf2_ros


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def quat_rotate(qx, qy, qz, qw, vx, vy, vz):
    # Rotate vector v by quaternion q (x,y,z,w)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    vpx = vx + qw * tx + (qy * tz - qz * ty)
    vpy = vy + qw * ty + (qz * tx - qx * tz)
    vpz = vz + qw * tz + (qx * ty - qy * tx)
    return vpx, vpy, vpz


def _strip_xml_namespace(tag: str) -> str:
    return tag.split("}", 1)[1] if "}" in tag else tag


def _top_level_urdf_joints(root: ET.Element):
    """
    Return ONLY the URDF kinematic joints: direct children of <robot>.
    This avoids ros2_control joints inside <ros2_control> which don't have <limit>.
    """
    return [c for c in list(root) if _strip_xml_namespace(c.tag) == "joint"]


def parse_joint_limits_from_urdf(urdf_xml: str, joint_name: str, *, debug_log=None):
    """
    Returns (lower, upper) if found in a top-level URDF joint, else None.
    The URDF served by robot_state_publisher is already xacro-expanded,
    so <limit> values are plain floats.
    """
    root = ET.fromstring(urdf_xml)
    joints = _top_level_urdf_joints(root)

    matches = [j for j in joints if j.attrib.get("name") == joint_name]
    if not matches:
        if debug_log:
            names = [j.attrib.get("name", "") for j in joints if j.attrib.get("name", "")]
            similar = [n for n in names if joint_name in n or n in joint_name]
            debug_log(f"URDF joint '{joint_name}' not found among top-level joints. Similar: {similar[:30]}")
        return None

    for idx, j in enumerate(matches):
        if j.attrib.get("type", "") == "continuous":
            continue

        limit_el = next((c for c in list(j) if _strip_xml_namespace(c.tag) == "limit"), None)
        if limit_el is None:
            continue

        lower_s = limit_el.attrib.get("lower")
        upper_s = limit_el.attrib.get("upper")
        if lower_s is None or upper_s is None:
            continue

        try:
            lower, upper = float(lower_s), float(upper_s)
        except ValueError as e:
            if debug_log:
                debug_log(f"URDF joint '{joint_name}' limit parse failed: lower='{lower_s}' upper='{upper_s}' err={e}")
            continue

        if debug_log and len(matches) > 1:
            debug_log(f"Using URDF joint occurrence #{idx+1}/{len(matches)} with <limit>.")
        return lower, upper

    if debug_log:
        debug_log(f"URDF joint '{joint_name}' found {len(matches)} time(s) but none had a usable <limit>.")
    return None


class LookAtLinkTarget(Node):
    """
    TF tracking node that publishes yaw/pitch targets for a 2DOF head gimbal.

    Geometric assumption: yaw axis passes through the origin of pivot_link and is
    parallel to reference_frame Z; pitch axis is horizontal in reference_frame.
    """

    def __init__(self):
        super().__init__("look_at_link_target")

        # ---- Params
        self.reference_frame = self.declare_parameter("reference_frame", "torso_link").value
        self.target_link = self.declare_parameter("target_link", "r_gripper_a").value
        self.pivot_link = self.declare_parameter("pivot_link", "neck_pitch_link").value

        self.hz = self._declare_float("hz", 20.0)
        self.deadband_m = self._declare_float("deadband_m", 0.005)

        # Offset expressed in TARGET LINK frame (meters), then rotated into reference_frame
        self.offset_x = self._declare_float("offset_x", 0.0)
        self.offset_y = self._declare_float("offset_y", 0.012)
        self.offset_z = self._declare_float("offset_z", 0.0)

        # Output topic
        self.target_topic = self.declare_parameter("target_topic", "/head_target").value
        self.pub = self.create_publisher(Float64MultiArray, self.target_topic, 10)

        # Joint names for URDF limits
        self.yaw_joint = self.declare_parameter("yaw_joint", "neck_yaw_joint").value
        self.pitch_joint = self.declare_parameter("pitch_joint", "neck_pitch_joint").value

        # Flip signs if needed
        self.yaw_dir = int(self.declare_parameter("yaw_dir", +1).value)
        self.pitch_dir = int(self.declare_parameter("pitch_dir", +1).value)

        # URDF source
        self.robot_description_topic = self.declare_parameter("robot_description_topic", "/robot_description").value

        # Home pose published on shutdown (joint space, same convention as /head_target)
        self.home_on_shutdown = bool(self.declare_parameter("home_on_shutdown", True).value)
        self.home_yaw = self._declare_float("home_yaw", 0.0)
        self.home_pitch = self._declare_float("home_pitch", 0.0)
        self.home_settle_s = self._declare_float("home_settle_s", 0.3)

        # Keep the head away from URDF (= mechanical) limits when a target is out of reach
        self.limit_margin = self._declare_float("limit_margin", 0.05)

        # Re-publish the last target periodically even inside the deadband, so that
        # head_motion_filter's hold-after-homing / target_timeout logic never starves.
        self.keepalive_s = self._declare_float("keepalive_s", 0.5)

        # Limits fallback
        self.yaw_min, self.yaw_max = -math.pi, math.pi
        self.pitch_min, self.pitch_max = -math.pi / 2.0, math.pi / 2.0
        self._limits_loaded = False

        # ---- TF
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ---- URDF limits from /robot_description (TRANSIENT_LOCAL: works even if
        # robot_state_publisher started before us). Subscription is dropped once loaded.
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._urdf_sub = self.create_subscription(
            StringMsg, self.robot_description_topic, self._on_urdf_msg, qos
        )

        # ---- Runtime parameter updates (target_link, offset_*)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.get_logger().info(
            f"Tracking '{self.target_link}' from pivot '{self.pivot_link}' in '{self.reference_frame}' "
            f"@ {self.hz} Hz (deadband={self.deadband_m} m) -> publishing {self.target_topic}"
        )

        self.prev_xyz = None
        self._last_cmd = None
        self._last_pub_t = 0.0
        self.timer = self.create_timer(1.0 / max(1.0, self.hz), self.on_timer)

    # ------------------------------------------------------------------ params

    def _declare_float(self, name: str, default: float) -> float:
        # dynamic_typing so that `-p hz:=20` (int) is accepted as well as `hz:=20.0`
        desc = ParameterDescriptor(dynamic_typing=True)
        return float(self.declare_parameter(name, float(default), desc).value)

    def _on_set_parameters(self, params):
        for p in params:
            if p.name == "target_link":
                if p.type_ != Parameter.Type.STRING or not p.value:
                    return SetParametersResult(successful=False, reason="target_link must be a non-empty string")
                self.target_link = p.value
                self.prev_xyz = None  # bypass deadband on next tick
                self.get_logger().info(f"target_link -> '{p.value}'")
            elif p.name in ("offset_x", "offset_y", "offset_z"):
                try:
                    setattr(self, p.name, float(p.value))
                except (TypeError, ValueError):
                    return SetParametersResult(successful=False, reason=f"{p.name} must be numeric")
                self.prev_xyz = None
        return SetParametersResult(successful=True)

    # -------------------------------------------------------------------- urdf

    def _on_urdf_msg(self, msg: StringMsg):
        if self._limits_loaded or not msg.data.strip():
            return
        try:
            self._apply_limits_from_urdf(msg.data)
            self._limits_loaded = True
            self.get_logger().info("URDF received from topic; limits applied.")
        except Exception as e:
            self.get_logger().error(f"URDF topic parse failed: {e}")

    def _apply_limits_from_urdf(self, urdf_xml: str):
        dbg = lambda s: self.get_logger().debug("[URDF] " + s)

        yaw_lim = parse_joint_limits_from_urdf(urdf_xml, self.yaw_joint, debug_log=dbg)
        pitch_lim = parse_joint_limits_from_urdf(urdf_xml, self.pitch_joint, debug_log=dbg)

        m = self.limit_margin
        if yaw_lim is not None:
            self.yaw_min, self.yaw_max = yaw_lim[0] + m, yaw_lim[1] - m
        else:
            self.get_logger().warn(f"No URDF limits for {self.yaw_joint} (continuous/missing/parse).")

        if pitch_lim is not None:
            self.pitch_min, self.pitch_max = pitch_lim[0] + m, pitch_lim[1] - m
        else:
            self.get_logger().warn(f"No URDF limits for {self.pitch_joint} (continuous/missing/parse).")

        self.get_logger().info(
            f"URDF limits (margin {m:.3f} rad applied):\n"
            f"  {self.yaw_joint}:   [{self.yaw_min:.3f}, {self.yaw_max:.3f}]\n"
            f"  {self.pitch_joint}: [{self.pitch_min:.3f}, {self.pitch_max:.3f}]"
        )

    # ----------------------------------------------------------------- publish

    @staticmethod
    def dist(a, b):
        return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)

    def publish_target(self, yaw, pitch):
        msg = Float64MultiArray()
        msg.data = [float(yaw), float(pitch)]
        self.pub.publish(msg)
        self._last_cmd = (yaw, pitch)
        self._last_pub_t = time.monotonic()

    def go_home(self):
        """Publish the home pose once. Called from main() on shutdown."""
        if not self.home_on_shutdown:
            return
        yaw = clamp(self.home_yaw, self.yaw_min, self.yaw_max)
        pitch = clamp(self.home_pitch, self.pitch_min, self.pitch_max)
        self.get_logger().info(f"Homing head: yaw={yaw:.3f} pitch={pitch:.3f}")
        self.publish_target(yaw, pitch)
        # Give DDS time to deliver before the publisher is destroyed.
        time.sleep(self.home_settle_s)

    # ------------------------------------------------------------------- timer

    def on_timer(self):
        if self._limits_loaded and self._urdf_sub is not None:
            self.destroy_subscription(self._urdf_sub)
            self._urdf_sub = None

        if not self.tf_buffer.can_transform(self.reference_frame, self.pivot_link, Time()):
            self.get_logger().debug("Waiting for robot TF...", throttle_duration_sec=5.0)
            return

        try:
            tf_t = self.tf_buffer.lookup_transform(self.reference_frame, self.target_link, Time())
            tf_p = self.tf_buffer.lookup_transform(self.reference_frame, self.pivot_link, Time())
        except Exception as e:
            self.get_logger().warn(f"TF lookup failed: {e}", throttle_duration_sec=2.0)
            return

        # target origin in reference
        gx = tf_t.transform.translation.x
        gy = tf_t.transform.translation.y
        gz = tf_t.transform.translation.z

        # pivot origin in reference
        px = tf_p.transform.translation.x
        py = tf_p.transform.translation.y
        pz = tf_p.transform.translation.z

        # Apply offset in target_link frame, rotated into reference_frame using target quaternion
        ox, oy, oz = self.offset_x, self.offset_y, self.offset_z
        if abs(ox) > 1e-12 or abs(oy) > 1e-12 or abs(oz) > 1e-12:
            q = tf_t.transform.rotation
            rox, roy, roz = quat_rotate(q.x, q.y, q.z, q.w, ox, oy, oz)
            gx += rox
            gy += roy
            gz += roz

        # Vector from pivot -> target (reference frame)
        x = gx - px
        y = gy - py
        z = gz - pz

        xyz = (x, y, z)
        if self.prev_xyz is not None and self.dist(xyz, self.prev_xyz) < self.deadband_m:
            if self._last_cmd is not None and time.monotonic() - self._last_pub_t >= self.keepalive_s:
                self.publish_target(*self._last_cmd)
            return
        self.prev_xyz = xyz

        # --- 2DOF gimbal IK
        yaw = math.atan2(y, x) * self.yaw_dir
        horiz = math.sqrt(x * x + y * y)
        pitch = math.atan2(z, horiz) * self.pitch_dir

        # Clamp to URDF limits (or fallback)
        yaw = clamp(yaw, self.yaw_min, self.yaw_max)
        pitch = clamp(pitch, self.pitch_min, self.pitch_max)

        self.publish_target(yaw, pitch)


def _raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    # Python owns the signals: Ctrl+C (SIGINT) and SIGTERM both unwind through `finally`,
    # so go_home() always runs before the node is destroyed.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)

    node = LookAtLinkTarget()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutdown requested.")
    finally:
        node.timer.cancel()  # no more tracking targets after the home pose
        node.go_home()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
