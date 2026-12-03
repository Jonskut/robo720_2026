#!/usr/bin/env python3
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Transform, TransformStamped
from rclpy.node import Node
import rclpy
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray


def _rotate(vector, quaternion):
    qv = (quaternion.x, quaternion.y, quaternion.z)
    cross = (
        qv[1] * vector[2] - qv[2] * vector[1],
        qv[2] * vector[0] - qv[0] * vector[2],
        qv[0] * vector[1] - qv[1] * vector[0],
    )
    cross_twice = (
        qv[1] * cross[2] - qv[2] * cross[1],
        qv[2] * cross[0] - qv[0] * cross[2],
        qv[0] * cross[1] - qv[1] * cross[0],
    )
    return tuple(
        vector[i] + 2.0 * (quaternion.w * cross[i] + cross_twice[i])
        for i in range(3)
    )


def _multiply_quaternions(left, right):
    return (
        left.w * right.x + left.x * right.w + left.y * right.z - left.z * right.y,
        left.w * right.y - left.x * right.z + left.y * right.w + left.z * right.x,
        left.w * right.z + left.x * right.y - left.y * right.x + left.z * right.w,
        left.w * right.w - left.x * right.x - left.y * right.y - left.z * right.z,
    )


def _compose(left, right):
    rotated = _rotate(
        (right.translation.x, right.translation.y, right.translation.z),
        left.rotation,
    )
    result = Transform()
    result.translation.x = left.translation.x + rotated[0]
    result.translation.y = left.translation.y + rotated[1]
    result.translation.z = left.translation.z + rotated[2]
    (
        result.rotation.x,
        result.rotation.y,
        result.rotation.z,
        result.rotation.w,
    ) = _multiply_quaternions(left.rotation, right.rotation)
    return result


# Obstacle box on the belt; keep in sync with obstacle_link in world/project_world.sdf.
# DirectForceController reads it from /markers (ns "project_scene", CUBE, id 2).
OBSTACLE_MARKER_ID = 2
OBSTACLE_SIZE = (0.10, 0.10, 0.52)
# Free-standing box that can be dragged around in Gazebo (model movable_obstacle);
# keep in sync with world/project_world.sdf. Published as cube id 3.
MOVABLE_OBSTACLE_MARKER_ID = 3
MOVABLE_OBSTACLE_SIZE = (0.15, 0.15, 0.15)


class SceneTfBridge(Node):
    def __init__(self):
        super().__init__("scene_tf_bridge")
        self._tf_pub = self.create_publisher(TFMessage, "/tf", 10)
        self._markers_pub = self.create_publisher(MarkerArray, "/markers", 10)
        self.create_subscription(
            TFMessage, "/world/project_world/pose/info", self._on_scene_poses, 10
        )

    def _on_scene_poses(self, message):
        poses = {
            transform.child_frame_id: transform.transform
            for transform in message.transforms
        }
        required = ("conveyor", "belt_link", "head_0_link", "obstacle_link")
        if any(frame not in poses for frame in required):
            return

        stamp = self.get_clock().now().to_msg()
        relationships = (
            ("world", "conveyor", poses["conveyor"]),
            ("conveyor", "belt_link", poses["belt_link"]),
            # Gazebo reports link poses relative to their model, not their parent link
            ("conveyor", "head_0_link", poses["head_0_link"]),
            ("conveyor", "obstacle_link", poses["obstacle_link"]),
        )
        transforms = []
        for parent, child, transform in relationships:
            stamped = TransformStamped()
            stamped.header.stamp = stamp
            stamped.header.frame_id = parent
            stamped.child_frame_id = child
            stamped.transform = transform
            transforms.append(stamped)
        # Optional: the movable box (its link sits at the model origin)
        movable_pose = None
        if "movable_obstacle" in poses and "movable_obstacle_link" in poses:
            movable_pose = _compose(
                poses["movable_obstacle"], poses["movable_obstacle_link"])
            stamped = TransformStamped()
            stamped.header.stamp = stamp
            stamped.header.frame_id = "world"
            stamped.child_frame_id = "movable_obstacle_link"
            stamped.transform = movable_pose
            transforms.append(stamped)
        self._tf_pub.publish(TFMessage(transforms=transforms))

        head_pose = _compose(poses["conveyor"], poses["head_0_link"])
        obstacle_pose = _compose(poses["conveyor"], poses["obstacle_link"])
        markers = MarkerArray(
            markers=[
                self._marker(
                    0,
                    Marker.CYLINDER,
                    head_pose,
                    (0.4, 0.4, 0.14),
                    (0.72, 0.48, 0.34),
                ),
                self._marker(
                    OBSTACLE_MARKER_ID,
                    Marker.CUBE,
                    obstacle_pose,
                    OBSTACLE_SIZE,
                    (0.7, 0.15, 0.15),
                ),
            ]
        )
        if movable_pose is not None:
            markers.markers.append(
                self._marker(
                    MOVABLE_OBSTACLE_MARKER_ID,
                    Marker.CUBE,
                    movable_pose,
                    MOVABLE_OBSTACLE_SIZE,
                    (0.95, 0.55, 0.1),
                )
            )
        self._markers_pub.publish(markers)

    def _marker(self, marker_id, marker_type, pose, scale, color):
        marker = Marker()
        marker.header.frame_id = "world"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "project_scene"
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.position.x = pose.translation.x
        marker.pose.position.y = pose.translation.y
        marker.pose.position.z = pose.translation.z
        marker.pose.orientation = pose.rotation
        marker.scale.x, marker.scale.y, marker.scale.z = scale
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        marker.lifetime = Duration(sec=1)
        return marker


def main():
    rclpy.init()
    node = SceneTfBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
