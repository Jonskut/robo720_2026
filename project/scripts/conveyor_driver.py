#!/usr/bin/env python3
"""Drive the conveyor until the head can be patted.

The belt carries the obstacle box and, behind it, the ArUco-marked head along +y.
The arm waits at its hover spot while the box passes underneath it (the obstacle
avoidance demonstration). The belt stops once both hold:

* the box has passed the hover spot by ``box_clearance`` along the travel direction;
* the ArUco tag is detected and reachable: the hover point above the measured
  marker lies within ``min_reach``..``max_reach`` of the robot's base axis.

Then ``/conveyor/stopped`` (latched) turns true and DirectForceController starts
the pat cycle. The belt starts once the controller is active, so the arm is in
control before the box arrives.

After ``pats_per_cycle`` pats the controller returns to its start pose and bumps
``/direct_force_controller/cycles_completed``. The driver then clears
``/conveyor/stopped``, rewinds the belt to its start at ``rewind_speed`` (the box
passes under the arm again, the other way), waits ``start_delay`` and runs the
scenario again.
"""

import math

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

OBSTACLE_MARKER_ID = 2  # cube published by scene_tf_bridge.py


def _rotate(q, v):
    """Rotate vector v by quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    cx = y * v[2] - z * v[1]
    cy = z * v[0] - x * v[2]
    cz = x * v[1] - y * v[0]
    ccx = y * cz - z * cy
    ccy = z * cx - x * cz
    ccz = x * cy - y * cx
    return (
        v[0] + 2.0 * (w * cx + ccx),
        v[1] + 2.0 * (w * cy + ccy),
        v[2] + 2.0 * (w * cz + ccz),
    )


class ConveyorDriver(Node):
    def __init__(self):
        super().__init__("conveyor_driver")
        self.speed = self.declare_parameter("speed", 0.05).value  # m/s
        self.rewind_speed = self.declare_parameter("rewind_speed", 0.10).value  # m/s
        self.max_travel = self.declare_parameter("max_travel", 1.15).value  # m
        self.start_delay = self.declare_parameter("start_delay", 3.0).value  # s
        self.box_clearance = self.declare_parameter("box_clearance", 0.35).value  # m
        self.min_reach = self.declare_parameter("min_reach", 0.30).value  # m
        self.max_reach = self.declare_parameter("max_reach", 0.80).value  # m
        # Must match marker_offset_y/z of DirectForceController
        self.marker_offset_y = self.declare_parameter("marker_offset_y", -0.10).value
        self.marker_offset_z = self.declare_parameter("marker_offset_z", 0.40).value
        self.controller = self.declare_parameter(
            "controller_name", "direct_force_controller").value
        self.root_link = self.declare_parameter("root_link", "base").value
        self.tip_link = self.declare_parameter("tip_link", "fr3_link8").value
        self.camera_frame = self.declare_parameter(
            "camera_frame", "fr3_camera_link_optical").value

        self.cmd_pub = self.create_publisher(
            Float64, "/model/conveyor/joint/belt_slider/cmd_pos", 10)
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.stopped_pub = self.create_publisher(Bool, "/conveyor/stopped", latched)
        self.create_subscription(MarkerArray, "/markers", self.on_markers, 10)
        self.create_subscription(
            Int32, f"/{self.controller}/cycles_completed", self.on_cycle_completed, latched)
        self.create_subscription(Float64MultiArray, "/marker_pose", self.on_marker_pose, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.list_client = self.create_client(
            ListControllers, "/controller_manager/list_controllers")

        self.state = "waiting_for_controller"
        self.position = 0.0
        self.box_y = None
        self.hover_y = None
        self.marker_seen = None  # Time of the last detection
        self.marker_cam = None
        self.active_since = None
        self.last_time = None
        self.pending_list = None
        self.last_log = None
        self.cycles_seen = 0  # cycles_completed already handled
        self.cycles_completed = 0

        self.stopped_pub.publish(Bool(data=False))
        self.timer = self.create_timer(0.02, self.step)

    def on_markers(self, msg):
        for marker in msg.markers:
            if marker.ns == "project_scene" and marker.id == OBSTACLE_MARKER_ID:
                self.box_y = marker.pose.position.y

    def on_cycle_completed(self, msg):
        self.cycles_completed = msg.data

    def on_marker_pose(self, msg):
        if len(msg.data) == 12:
            self.marker_cam = list(msg.data)
            self.marker_seen = self.get_clock().now()

    def controller_active(self):
        """Poll the controller manager; True once the arm controller is active."""
        if self.pending_list is not None:
            if not self.pending_list.done():
                return False
            response = self.pending_list.result()
            self.pending_list = None
            if response is not None and any(
                c.name == self.controller and c.state == "active"
                for c in response.controller
            ):
                return True
        if self.list_client.service_is_ready():
            self.pending_list = self.list_client.call_async(ListControllers.Request())
        return False

    def lookup(self, frame):
        try:
            return self.tf_buffer.lookup_transform(self.root_link, frame, Time())
        except TransformException:
            return None

    def marker_reachable(self, now):
        """Hover point above the detected marker, if detected and reachable."""
        if self.marker_seen is None or self.marker_cam is None:
            return False, None
        if (now - self.marker_seen) > Duration(seconds=0.5):
            return False, None
        camera = self.lookup(self.camera_frame)
        if camera is None:
            return False, None
        t = camera.transform
        q = (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
        p = _rotate(q, self.marker_cam[9:12])
        marker = (t.translation.x + p[0], t.translation.y + p[1], t.translation.z + p[2])
        hover = (marker[0], marker[1] + self.marker_offset_y, marker[2] + self.marker_offset_z)
        radius = math.hypot(hover[0], hover[1])
        return self.min_reach <= radius <= self.max_reach, hover

    def step(self):
        now = self.get_clock().now()
        dt = 0.0 if self.last_time is None else (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if self.state == "waiting_for_controller":
            if self.controller_active():
                self.active_since = now
                self.state = "settling"
                self.get_logger().info(
                    f"{self.controller} is active; starting the belt in {self.start_delay:.1f} s")
        elif self.state == "settling":
            tip = self.lookup(self.tip_link)
            if (now - self.active_since) >= Duration(seconds=self.start_delay) and tip:
                if self.hover_y is None:
                    self.hover_y = tip.transform.translation.y
                self.last_log = None
                self.state = "moving"
                self.get_logger().info(
                    f"Belt moving at {self.speed:.3f} m/s; hover spot y {self.hover_y:.3f} m")
        elif self.state == "moving":
            self.position = min(self.position + self.speed * max(dt, 0.0), self.max_travel)
            box_passed = (
                self.box_y is not None
                and self.box_y - self.hover_y >= self.box_clearance
            )
            reachable, hover = self.marker_reachable(now)
            if self.last_log is None or (now - self.last_log) >= Duration(seconds=2.0):
                self.last_log = now
                self.get_logger().info(
                    f"belt {self.position:.3f} m, box y "
                    f"{self.box_y if self.box_y is not None else float('nan'):.3f} m "
                    f"(passed: {box_passed}), tag reachable: {reachable}")
            if box_passed and reachable:
                self.state = "stopped"
                self.stopped_pub.publish(Bool(data=True))
                self.get_logger().info(
                    f"Belt stopped at {self.position:.3f} m: box is past the hover spot "
                    f"(y {self.box_y:.3f} m) and the tag is reachable (hover point "
                    f"[{hover[0]:.3f}, {hover[1]:.3f}, {hover[2]:.3f}] m)")
            elif self.position >= self.max_travel:
                self.state = "stopped"
                self.stopped_pub.publish(Bool(data=True))
                self.get_logger().warn(
                    "Belt reached its travel limit before the tag was reachable; stopping")
        elif self.state == "stopped":
            if self.cycles_completed > self.cycles_seen:
                self.cycles_seen = self.cycles_completed
                self.state = "rewinding"
                self.stopped_pub.publish(Bool(data=False))
                self.get_logger().info(
                    f"Pat cycle {self.cycles_seen} complete; rewinding the belt from "
                    f"{self.position:.3f} m at {self.rewind_speed:.3f} m/s")
        elif self.state == "rewinding":
            self.position = max(self.position - self.rewind_speed * max(dt, 0.0), 0.0)
            if self.position <= 0.0:
                self.active_since = now
                self.state = "settling"
                self.get_logger().info(
                    f"Belt back at its start; restarting in {self.start_delay:.1f} s")
        self.cmd_pub.publish(Float64(data=self.position))


def main(args=None):
    rclpy.init(args=args)
    node = ConveyorDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
