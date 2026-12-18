"""把 TF 上的 map -> exam_base_footprint 位姿转成正规定位话题。

任务书要求：
  /exam/localization/pose   PoseStamped  >= 10 Hz
  /exam/localization/path   nav_msgs/Path >= 15 Hz
两者都由本节点从 AMCL 发布的 TF 推导，不读任何 Gazebo 真值。
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, ConnectivityException, ExtrapolationException
from tf2_ros import LookupException, TransformListener

from .ros_contract import LOC_PATH, POSE, stamped_pose


class LidarPose(Node):
    def __init__(self):
        super().__init__('student_lidar_pose')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'exam_base_footprint')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('min_step', 0.05)
        self.declare_parameter('max_points', 5000)

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        rate = float(self.get_parameter('rate').value)
        self.min_step = float(self.get_parameter('min_step').value)
        self.max_points = int(self.get_parameter('max_points').value)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        # path 用 transient_local，RViz 晚开也能一次拿到整条轨迹
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.pose_pub = self.create_publisher(PoseStamped, POSE, 10)
        self.path_pub = self.create_publisher(Path, LOC_PATH, latched)

        self.path = Path()
        self.path.header.frame_id = self.map_frame
        self.last_xy = None
        self.warned = False
        self.create_timer(1.0 / max(rate, 1.0), self.tick)

    def lookup(self):
        try:
            return self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except (LookupException, ConnectivityException, ExtrapolationException) as exc:
            if not self.warned:
                self.get_logger().warn(f'等待 {self.map_frame}->{self.base_frame} 的 TF：{exc}')
                self.warned = True
            return None

    def tick(self):
        tf = self.lookup()
        if tf is None:
            return
        self.warned = False
        transform = tf.transform
        x = transform.translation.x
        y = transform.translation.y
        q = transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        stamp = self.get_clock().now().to_msg()

        self.pose_pub.publish(stamped_pose(stamp, x, y, yaw, z=transform.translation.z,
                                          frame=self.map_frame))

        if self.last_xy is None or math.hypot(x - self.last_xy[0], y - self.last_xy[1]) >= self.min_step:
            self.last_xy = (x, y)
            self.path.header.stamp = stamp
            self.path.poses.append(stamped_pose(stamp, x, y, yaw, z=transform.translation.z,
                                                frame=self.map_frame))
            if len(self.path.poses) > self.max_points:
                self.path.poses = self.path.poses[-self.max_points:]
        self.path_pub.publish(self.path)


def main():
    rclpy.init()
    node = LidarPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
