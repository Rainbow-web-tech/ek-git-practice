#!/usr/bin/env python3
"""RViz 「2D Goal Pose」 -> /exam/mission/goal 桥接节点。

RViz 的 nav2 插件点击后发布 /goal_pose（volatile）；
而 student_lidar_mission 订阅 /exam/mission/goal（transient_local/latched）。
两者 QoS 与话题名都不同，直接点是没有反应的，必须经这里转一次。

用法：
    python3 ~/carto_stage/goal_bridge.py
然后在 RViz 工具栏点「2D Goal Pose」，在地图上单击并拖出朝向即可。
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped


class GoalBridge(Node):
    def __init__(self):
        super().__init__('goal_bridge')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PoseStamped, '/exam/mission/goal', latched)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.count = 0
        self.get_logger().info('等待 RViz 点击 2D Goal Pose ...')

    def on_goal(self, msg):
        if not msg.header.frame_id:
            msg.header.frame_id = 'map'
        self.pub.publish(msg)
        self.count += 1
        p = msg.pose.position
        self.get_logger().info(
            f'#{self.count} 目标 ({p.x:.2f}, {p.y:.2f}) frame={msg.header.frame_id} -> /exam/mission/goal')


def main():
    rclpy.init()
    node = GoalBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
