"""方向 A 任务节点：栅格 A* 全局规划 + 纯跟踪控制 + 激光安全层。

设计约束（对应任务书红线）：
  * 位姿只来自 /exam/localization/pose（AMCL 由 TF 推出），不读 Gazebo 真值；
  * 地图只来自 /map（自己建图保存的 maze.yaml），不硬编码墙线或终点坐标；
  * 障碍只来自 /exam/scan。红块不在静态地图里，所以必须靠实时安全层避让。

状态机：waiting -> planning -> tracking <-> avoid -> arrived / fault
"""
import heapq
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from .ros_contract import CMD, GOAL, LATCHED, POSE, STATUS, now, status, velocity


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Occupancy:
    """OccupancyGrid + 膨胀，只暴露 A* 需要的 free 掩膜。"""

    def __init__(self, message, inflation_radius):
        self.resolution = float(message.info.resolution)
        self.origin_x = float(message.info.origin.position.x)
        self.origin_y = float(message.info.origin.position.y)
        width = int(message.info.width)
        height = int(message.info.height)
        data = np.asarray(message.data, dtype=np.int16).reshape(height, width)
        occupied = (data < 0) | (data >= 50)
        radius = max(0, int(round(inflation_radius / self.resolution)))
        self.height, self.width = height, width
        self.free = ~self.dilate(occupied, radius)

    @staticmethod
    def dilate(occupied, radius):
        if radius <= 0:
            return occupied
        height, width = occupied.shape
        pad = radius + 1
        padded = np.zeros((height + 2 * pad, width + 2 * pad), dtype=bool)
        padded[pad:pad + height, pad:pad + width] = occupied
        out = np.zeros_like(padded)
        limit = radius * radius
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy > limit:
                    continue
                out |= np.roll(np.roll(padded, dy, axis=0), dx, axis=1)
        return out[pad:pad + height, pad:pad + width]

    def to_cell(self, x, y):
        return (int(math.floor((x - self.origin_x) / self.resolution)),
                int(math.floor((y - self.origin_y) / self.resolution)))

    def to_world(self, i, j):
        return (self.origin_x + (i + 0.5) * self.resolution,
                self.origin_y + (j + 0.5) * self.resolution)

    def nearest_free(self, cell, max_radius=25):
        i0, j0 = cell
        if self.is_free(i0, j0):
            return i0, j0
        for radius in range(1, max_radius + 1):
            best = None
            for dj in range(-radius, radius + 1):
                for di in range(-radius, radius + 1):
                    if max(abs(di), abs(dj)) != radius:
                        continue
                    i, j = i0 + di, j0 + dj
                    if self.is_free(i, j):
                        cost = di * di + dj * dj
                        if best is None or cost < best[0]:
                            best = (cost, i, j)
            if best is not None:
                return best[1], best[2]
        return None

    def is_free(self, i, j):
        return 0 <= i < self.width and 0 <= j < self.height and bool(self.free[j, i])


MOVES = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, 1.41421356), (1, -1, 1.41421356), (-1, 1, 1.41421356), (-1, -1, 1.41421356))


def astar(grid, start, goal):
    """8 邻接 A*，禁止斜穿墙角。返回世界坐标点列，失败返回 None。"""
    sx, sy = start
    gx, gy = goal
    cost = np.full((grid.height, grid.width), np.inf)
    cost[sy, sx] = 0.0
    parent = np.full((grid.height, grid.width, 2), -1, dtype=np.int32)
    closed = np.zeros((grid.height, grid.width), dtype=bool)
    heap = [(math.hypot(gx - sx, gy - sy), sx, sy)]
    while heap:
        _, x, y = heapq.heappop(heap)
        if closed[y, x]:
            continue
        closed[y, x] = True
        if x == gx and y == gy:
            break
        for dx, dy, step in MOVES:
            nx, ny = x + dx, y + dy
            if not grid.is_free(nx, ny) or closed[ny, nx]:
                continue
            if dx and dy and not (grid.is_free(x + dx, y) and grid.is_free(x, y + dy)):
                continue  # 禁止贴角斜切
            candidate = cost[y, x] + step
            if candidate < cost[ny, nx]:
                cost[ny, nx] = candidate
                parent[ny, nx] = (x, y)
                heapq.heappush(heap, (candidate + math.hypot(gx - nx, gy - ny), nx, ny))
    if not np.isfinite(cost[gy, gx]):
        return None
    cells = [(gx, gy)]
    while cells[-1] != (sx, sy):
        px, py = parent[cells[-1][1], cells[-1][0]]
        if px < 0:
            return None
        cells.append((int(px), int(py)))
    cells.reverse()
    return np.array([grid.to_world(i, j) for i, j in cells], dtype=np.float64)


class LidarMission(Node):
    def __init__(self):
        super().__init__('student_lidar_mission')

        def param(name, default):
            self.declare_parameter(name, default)
            return self.get_parameter(name).value

        self.max_linear = float(param('max_linear', 0.45))
        self.min_linear = float(param('min_linear', 0.12))
        self.max_angular = float(param('max_angular', 1.60))
        self.lookahead = float(param('lookahead', 0.45))
        self.goal_tolerance = float(param('goal_tolerance', 0.15))
        self.deviation_limit = float(param('deviation_limit', 0.45))
        self.replan_period = float(param('replan_period', 2.0))
        self.inflation_radius = float(param('inflation_radius', 0.32))
        self.front_half_angle = float(param('front_half_angle', 0.60))
        self.slow_distance = float(param('obstacle_slow_distance', 0.45))
        self.stop_distance = float(param('obstacle_stop_distance', 0.32))
        self.hard_distance = float(param('obstacle_hard_distance', 0.20))
        self.pose_timeout = float(param('pose_timeout', 0.60))
        self.mission_timeout = float(param('mission_timeout', 900.0))
        status_period = float(param('status_period', 0.10))

        self.pose = None          # (x, y, yaw)
        self.pose_time = 0.0
        self.goal = None          # (x, y)
        self.grid = None
        self.scan = None          # (ranges, angle_min, angle_increment)
        self.path = None
        self.last_plan = -1e9
        self.state = 'waiting'
        self.error = ''
        self.avoid_until = -1e9
        self.avoid_sign = 1.0
        self.arrived_sent = False
        self.start = now(self)

        self.create_subscription(PoseStamped, POSE, self.on_pose, 10)
        self.create_subscription(PoseStamped, GOAL, self.on_goal, LATCHED)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(LaserScan, '/exam/scan', self.on_scan, 10)

        self.cmd = self.create_publisher(Twist, CMD, 10)
        self.arrived = self.create_publisher(Bool, '/exam/nav/arrived', LATCHED)
        self.arrived.publish(Bool(data=False))
        self.status_pub = self.create_publisher(String, STATUS, 10)
        self.create_timer(max(status_period, 0.05), self.tick)
        self.get_logger().info('方向 A 任务节点已就绪：等待 /map 与 /exam/mission/goal')

    # ------------------------------------------------------------ 订阅回调
    def on_pose(self, message):
        pose = message.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (pose.position.x, pose.position.y, yaw)
        self.pose_time = now(self)

    def on_goal(self, message):
        self.goal = (message.pose.position.x, message.pose.position.y)
        self.path = None
        self.arrived_sent = False
        self.get_logger().info(f'收到目标 ({self.goal[0]:.2f}, {self.goal[1]:.2f})')

    def on_map(self, message):
        try:
            self.grid = Occupancy(message, self.inflation_radius)
            self.path = None
            self.get_logger().info(
                f'地图就绪 {message.info.width}x{message.info.height} '
                f'分辨率 {message.info.resolution:.3f}')
        except (ValueError, MemoryError) as exc:
            self.get_logger().error(f'地图解析失败：{exc}')

    def on_scan(self, message):
        self.scan = (np.asarray(message.ranges, dtype=np.float64),
                     float(message.angle_min), float(message.angle_increment))

    # ------------------------------------------------------------ 激光安全层
    def clearance(self, low, high):
        if self.scan is None:
            return None
        ranges, angle_min, angle_increment = self.scan
        if ranges.size == 0:
            return None
        angles = angle_min + angle_increment * np.arange(ranges.size)
        angles = np.arctan2(np.sin(angles), np.cos(angles))
        mask = (angles >= low) & (angles <= high)
        if not mask.any():
            return None
        values = ranges[mask]
        values = values[np.isfinite(values) & (values > 0.05)]
        return float(values.min()) if values.size else None

    def front_clearance(self):
        return self.clearance(-self.front_half_angle, self.front_half_angle)

    # ------------------------------------------------------------ 规划
    def plan(self, stamp):
        if self.grid is None or self.goal is None or self.pose is None:
            return False
        start = self.grid.nearest_free(self.grid.to_cell(self.pose[0], self.pose[1]))
        goal = self.grid.nearest_free(self.grid.to_cell(self.goal[0], self.goal[1]))
        self.last_plan = stamp
        if start is None or goal is None:
            self.error = '起点或终点落在障碍区'
            return False
        cells = astar(self.grid, start, goal)
        if cells is None or len(cells) == 0:
            self.error = 'A* 未找到可行路径'
            self.get_logger().warn(self.error)
            return False
        self.path = cells
        self.error = ''
        self.get_logger().info(f'规划成功：{len(cells)} 个路径点')
        return True

    def deviation(self, x, y):
        if self.path is None:
            return 0.0
        return float(np.min(np.hypot(self.path[:, 0] - x, self.path[:, 1] - y)))

    def lookahead_point(self, x, y):
        points = self.path
        index = int(np.argmin(np.hypot(points[:, 0] - x, points[:, 1] - y)))
        travelled = 0.0
        while index < len(points) - 1:
            step = math.hypot(points[index + 1, 0] - points[index, 0],
                              points[index + 1, 1] - points[index, 1])
            travelled += step
            index += 1
            if travelled >= self.lookahead:
                break
        return float(points[index, 0]), float(points[index, 1])

    # ------------------------------------------------------------ 主循环
    def tick(self):
        stamp = now(self)
        idle = velocity()

        if self.pose is None or stamp - self.pose_time > self.pose_timeout:
            self.publish(stamp, idle, 'waiting' if self.pose is None else 'fault',
                         '' if self.pose is None else '定位超时')
            return
        x, y, yaw = self.pose

        if self.goal is None:
            self.publish(stamp, idle, 'waiting', '等待目标')
            return
        if self.grid is None:
            self.publish(stamp, idle, 'waiting', '等待地图')
            return
        if stamp - self.start > self.mission_timeout:
            self.publish(stamp, idle, 'fault', '任务超时')
            return

        distance = math.hypot(self.goal[0] - x, self.goal[1] - y)
        if distance <= self.goal_tolerance:
            self.finish(stamp, idle)
            return

        if self.state == 'avoid' and stamp < self.avoid_until:
            self.publish(stamp, self.avoid_command(), 'avoid', '绕障中')
            return
        if self.state == 'avoid':
            self.path = None

        if self.path is None and stamp - self.last_plan > 0.5:
            if not self.plan(stamp):
                self.publish(stamp, idle, 'planning', self.error)
                return
        if self.path is not None and self.deviation(x, y) > self.deviation_limit \
                and stamp - self.last_plan > 1.0:
            self.plan(stamp)

        command = self.control(x, y, yaw, distance, stamp)
        state = 'avoid' if self.state == 'avoid' else 'tracking'
        self.publish(stamp, command, state, self.error)

    def control(self, x, y, yaw, distance, stamp):
        target_x, target_y = self.lookahead_point(x, y)
        alpha = wrap(math.atan2(target_y - y, target_x - x) - yaw)

        if distance < 0.45:
            linear = max(self.min_linear, 0.16)
        elif abs(alpha) > 0.90:
            linear = 0.0
        else:
            linear = self.max_linear * max(0.35, 1.0 - 1.1 * abs(alpha))

        if linear > 1e-3:
            angular = 2.0 * linear * math.sin(alpha) / max(self.lookahead, 0.2)
        else:
            angular = 1.0 * math.copysign(1.0, alpha) if abs(alpha) > 1e-3 else 0.0

        clearance = self.front_clearance()
        if clearance is not None:
            if clearance < self.stop_distance:
                self.avoid_until = stamp + 1.0
                self.state = 'avoid'
                self.path = None
                direction = 1.0 if (self.clearance(0.1, 1.2) or 0.0) >= \
                    (self.clearance(-1.2, -0.1) or 0.0) else -1.0
                self.avoid_sign = direction
                return velocity(0.0, direction * self.max_angular * 0.7)
            if clearance < self.slow_distance:
                linear *= 0.5
                if clearance < self.hard_distance:
                    linear = 0.0

        linear = max(-0.10, min(self.max_linear, linear))
        angular = max(-self.max_angular, min(self.max_angular, angular))
        return velocity(linear, angular)

    def avoid_command(self):
        sign = getattr(self, 'avoid_sign', 1.0)
        return velocity(0.0, sign * self.max_angular * 0.7)

    def finish(self, stamp, idle):
        if not self.arrived_sent:
            self.arrived_sent = True
            self.arrived.publish(Bool(data=True))
            self.get_logger().info(f'已到达目标，用时 {stamp - self.start:.1f} s')
        self.publish(stamp, idle, 'arrived', '')

    def publish(self, stamp, command, state, error=''):
        self.state = state
        self.error = error
        self.cmd.publish(command)
        pose = tuple(round(float(v), 3) for v in self.pose) if self.pose else None
        self.status_pub.publish(status('lidar', state, pose, command,
                                       stamp - self.start, error))


def main():
    rclpy.init()
    node = LidarMission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.cmd.publish(velocity())
        except Exception:  # noqa: BLE001 - 关停阶段不再抛错
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
