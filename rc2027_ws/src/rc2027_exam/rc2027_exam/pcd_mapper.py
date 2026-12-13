"""把 /exam/lidar/points 的 3D 点云累积成一张 map 系的 pcd 地图。

用法（建图阶段与 slam_toolbox 一起跑）：
  ros2 launch rc2027_exam student_lidar_slam.launch.py pcd:=true \
       pcd_output:=/home/you/ws/maps/maze.pcd
建图结束后：
  ros2 service call /student_lidar_pcd_mapper/save std_srvs/srv/Trigger

依赖 slam_toolbox 提供的 map -> exam_odom 与底盘提供的 exam_odom -> exam_base_footprint，
因此必须在建图/定位节点已经在跑的时候才有点云落进地图。
"""
import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger
from tf2_ros import Buffer, ConnectivityException, ExtrapolationException
from tf2_ros import LookupException, TransformListener


def xyz_from_cloud(msg):
    """按字段偏移解析 PointCloud2 的 x/y/z（只支持 FLOAT32，够用且不引入额外依赖）。"""
    count = msg.width * msg.height
    if count == 0 or msg.point_step == 0:
        return None
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if raw.size < count * msg.point_step:
        return None
    buf = raw[:count * msg.point_step].reshape(count, msg.point_step)
    columns = []
    for name in ('x', 'y', 'z'):
        field = next((f for f in msg.fields if f.name == name), None)
        if field is None or field.datatype != 7:
            return None
        columns.append(buf[:, field.offset:field.offset + 4].copy().view('<f4').reshape(count))
    return np.stack(columns, axis=1).astype(np.float32)


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


class PcdMapper(Node):
    def __init__(self):
        super().__init__('student_lidar_pcd_mapper')
        self.declare_parameter('cloud_topic', '/exam/lidar/points')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('output', 'maze.pcd')
        self.declare_parameter('voxel_size', 0.05)
        self.declare_parameter('z_min', 0.06)
        self.declare_parameter('z_max', 1.30)
        self.declare_parameter('min_range', 0.35)
        self.declare_parameter('max_range', 15.0)
        self.declare_parameter('max_batch_points', 2000000)
        self.declare_parameter('save_on_shutdown', False)

        self.map_frame = self.get_parameter('map_frame').value
        self.output = os.path.abspath(os.path.expanduser(str(self.get_parameter('output').value)))
        self.voxel = float(self.get_parameter('voxel_size').value)
        self.z_min = float(self.get_parameter('z_min').value)
        self.z_max = float(self.get_parameter('z_max').value)
        self.min_range = float(self.get_parameter('min_range').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.max_batch = int(self.get_parameter('max_batch_points').value)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.chunks = []
        self.buffered = 0
        self.total_voxels = 0
        self.dropped = 0

        qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value,
                                 self.on_cloud, qos)
        self.create_service(Trigger, '~/save', self.on_save)
        self.get_logger().info(f'点云累积中，保存到 {self.output}（调用 ~/save 触发）')

    # ------------------------------------------------------------------ 回调
    def on_cloud(self, msg):
        points = xyz_from_cloud(msg)
        if points is None or points.shape[0] == 0:
            return
        try:
            tf = self.buffer.lookup_transform(self.map_frame, msg.header.frame_id,
                                              Time.from_msg(msg.header.stamp))
        except (LookupException, ConnectivityException, ExtrapolationException):
            self.dropped += 1
            return
        t = tf.transform.translation
        rotation = quat_to_matrix(tf.transform.rotation)
        moved = points.astype(np.float64) @ rotation.T + np.array([t.x, t.y, t.z])

        keep = (moved[:, 2] > self.z_min) & (moved[:, 2] < self.z_max)
        distances = np.linalg.norm(moved[:, :2] - np.array([t.x, t.y]), axis=1)
        keep &= (distances > self.min_range) & (distances < self.max_range)
        if not keep.any():
            return
        self.chunks.append(moved[keep])
        self.buffered += int(keep.sum())
        if self.buffered > self.max_batch:
            self.compress()

    def compress(self):
        if not self.chunks:
            return
        points = np.concatenate(self.chunks, axis=0)
        keys = np.round(points / self.voxel).astype(np.int64)
        _, index = np.unique(keys, axis=0, return_index=True)
        self.chunks = [points[np.sort(index)]]
        self.buffered = self.chunks[0].shape[0]
        self.total_voxels = self.buffered
        self.get_logger().info(f'体素压缩后保留 {self.buffered} 个体素')

    def on_save(self, request, response):
        try:
            count = self.save()
        except OSError as exc:
            response.success = False
            response.message = f'写入失败：{exc}'
            return response
        response.success = True
        response.message = f'已保存 {count} 个点至 {self.output}'
        self.get_logger().info(response.message)
        return response

    def save(self):
        if not self.chunks:
            raise OSError('还没有任何点云落进地图，请确认 TF 链已连通')
        points = np.concatenate(self.chunks, axis=0).astype('<f4')
        os.makedirs(os.path.dirname(self.output) or '.', exist_ok=True)
        header = (
            '# .PCD v0.7 - Point Cloud Data file format\n'
            'VERSION 0.7\n'
            'FIELDS x y z\n'
            'SIZE 4 4 4\n'
            'TYPE F F F\n'
            'COUNT 1 1 1\n'
            f'WIDTH {points.shape[0]}\n'
            'HEIGHT 1\n'
            'VIEWPOINT 0 0 0 1 0 0 0\n'
            f'POINTS {points.shape[0]}\n'
            'DATA binary\n'
        )
        with open(self.output, 'wb') as handle:
            handle.write(header.encode('ascii'))
            handle.write(points.tobytes(order='C'))
        return points.shape[0]


def main():
    rclpy.init()
    node = PcdMapper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if bool(node.get_parameter('save_on_shutdown').value):
            try:
                node.save()
            except OSError as exc:
                node.get_logger().error(f'退出保存失败：{exc}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
