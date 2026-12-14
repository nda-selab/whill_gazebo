#!/usr/bin/env python3
from array import array
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


# Ouster-compatible PointCloud2 layout
FIELDS = [
    ('x',            0, PointField.FLOAT32, '<f4'),
    ('y',            4, PointField.FLOAT32, '<f4'),
    ('z',            8, PointField.FLOAT32, '<f4'),
    ('intensity',   12, PointField.FLOAT32, '<f4'),
    ('t',           16, PointField.UINT32,  '<u4'),
    ('reflectivity', 20, PointField.UINT16, '<u2'),
    ('ring',        22, PointField.UINT16,  '<u2'),
    ('ambient',     24, PointField.UINT16,  '<u2'),
    ('range',       28, PointField.UINT32,  '<u4'),
]

POINT_STEP = 32

OUSTER_DTYPE = np.dtype({
    'names': [f[0] for f in FIELDS],
    'formats': [f[3] for f in FIELDS],
    'offsets': [f[1] for f in FIELDS],
    'itemsize': POINT_STEP,
})


class OusterLidarEmulator(Node):
    def __init__(self):
        super().__init__('ouster_lidar_emulator')

        defaults = {
            'input_topic': '/sim/lidar/raw/points',
            'output_topic': '/sim/lidar/points',
            'input_frame_id': 'os_lidar_sector',
            'frame_id': 'os_lidar',
            'horizontal_samples': 512,
            'vertical_samples': 64,
            'raw_rate': 40,
            'scan_rate': 10,
            'input_queue_depth': 20,
            'input_reliable': True,
            'min_range': 0.3,
            'max_range': 50.0,
            'slam_blind_range': 0.5,
            'timing_tolerance_ms': 2.0,
            'clockwise': True,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        p = lambda name: self.get_parameter(name).value

        self.input_frame_id = p('input_frame_id')
        self.frame_id = p('frame_id')
        self.width = p('horizontal_samples')
        self.height = p('vertical_samples')
        self.raw_rate = p('raw_rate')
        self.scan_rate = p('scan_rate')
        self.min_range = p('min_range')
        self.max_range = p('max_range')
        self.slam_blind_range = p('slam_blind_range')
        self.clockwise = p('clockwise')

        if self.raw_rate <= 0 or self.scan_rate <= 0:
            raise ValueError('Invalid LiDAR update rate')

        if self.raw_rate % self.scan_rate != 0:
            raise ValueError('raw_rate must be divisible by scan_rate')

        self.sector_count = self.raw_rate // self.scan_rate
        self.period_ns = round(1e9 / self.raw_rate)
        self.tolerance_ns = round(p('timing_tolerance_ms') * 1e6)

        if not 1 <= self.sector_count <= self.width:
            raise ValueError('Invalid sector count')

        if self.width % self.sector_count != 0:
            raise ValueError('Invalid sector width')

        self.sector_width = self.width // self.sector_count
        self.angle_step = 2.0 * np.pi / self.width

        # Match the current Gazebo rotating LiDAR plugin.
        if not (
            self.width == 512
            and self.height == 64
            and self.raw_rate == 40
            and self.scan_rate == 10
            and self.sector_count == 4
            and self.clockwise
        ):
            raise ValueError('Configuration mismatch with Gazebo plugin')

        if self.height <= 0 or self.width % 2 != 0:
            raise ValueError('Invalid point cloud dimensions')

        if not 0 <= self.tolerance_ns < self.period_ns / 2:
            raise ValueError('Invalid timing tolerance')

        if not 0 < self.min_range <= self.slam_blind_range < self.max_range:
            raise ValueError('Invalid LiDAR range')

        self.fields = [
            PointField(name=name, offset=offset, datatype=datatype, count=1)
            for name, offset, datatype, _ in FIELDS
        ]

        self.chunks = []
        self.start_stamp = None
        self.start_ns = None
        self.last_stamp_ns = None
        self.measure_start = time.monotonic()
        self.receive_count = 0
        self.gap_count = 0
        self.max_gap_ns = 0
        self.publish_count = 0

        self.publisher = self.create_publisher(
            PointCloud2, p('output_topic'), qos_profile_sensor_data)

        input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=p('input_queue_depth'),
            reliability=(
                ReliabilityPolicy.RELIABLE if p('input_reliable')
                else ReliabilityPolicy.BEST_EFFORT
            ),
            durability=DurabilityPolicy.VOLATILE,
        )

        self.subscription = self.create_subscription(
            PointCloud2, p('input_topic'),
            self.on_cloud, input_qos)

        self.get_logger().info(
            f'Ouster emulator: {self.width}x{self.height}, '
            f'{self.raw_rate} Hz -> {self.scan_rate} Hz, '
            f'{self.sector_count} sectors')

    def reset_scan(self):
        self.chunks.clear()
        self.start_stamp = None
        self.start_ns = None

    @staticmethod
    def stamp_ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def cloud_view(self, msg):
        if msg.width != self.sector_width or msg.height != self.height:
            raise ValueError(
                f'Unexpected cloud shape: {msg.width}x{msg.height}')

        if msg.point_step <= 0:
            raise ValueError('Invalid point_step')

        if msg.row_step < msg.width * msg.point_step:
            raise ValueError('Invalid row_step')

        if len(msg.data) < msg.row_step * msg.height:
            raise ValueError('Incomplete point cloud data')

        fields = {f.name: f for f in msg.fields}
        endian = '>' if msg.is_bigendian else '<'

        names = ['x', 'y', 'z', 'intensity', 'ring']
        formats = ['f4', 'f4', 'f4', 'f4', 'u2']
        datatypes = [PointField.FLOAT32] * 4 + [PointField.UINT16]

        offsets = []

        for name, fmt, datatype in zip(names, formats, datatypes):
            field = fields.get(name)

            if field is None or field.datatype != datatype or field.count != 1:
                raise ValueError(f'Missing or incompatible field: {name}')

            if field.offset + np.dtype(fmt).itemsize > msg.point_step:
                raise ValueError(f'Invalid field offset: {name}')

            offsets.append(field.offset)

        dtype = np.dtype({
            'names': names,
            'formats': [endian + fmt for fmt in formats],
            'offsets': offsets,
            'itemsize': msg.point_step,
        })

        return np.ndarray(
            shape=(msg.height, msg.width),
            dtype=dtype,
            buffer=msg.data,
            strides=(msg.row_step, msg.point_step),
        )

    def extract_sector(self, cloud, sector, relative_ns):
        points = cloud[:, ::-1].reshape(-1)
        x, y, z = points['x'], points['y'], points['z']
        finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        points = points[finite]
        x, y, z = points['x'], points['y'], points['z']
        distance = np.sqrt(x * x + y * y + z * z)
        valid = (
            (distance >= self.min_range - 1e-5)
            & (distance <= self.max_range + 1e-5)
            & (points['ring'] < self.height)
        )
        points = points[valid]
        distance = distance[valid]
        yaw = -(
            sector * self.sector_width
            + (self.sector_width - 1) * 0.5
        ) * self.angle_step
        cos_yaw = np.cos(yaw)
        sin_yaw = np.sin(yaw)

        output = np.zeros(len(points), dtype=OUSTER_DTYPE)
        output['x'] = cos_yaw * points['x'] - sin_yaw * points['y']
        output['y'] = sin_yaw * points['x'] + cos_yaw * points['y']
        output['z'] = points['z']
        output['ring'] = points['ring']
        output['intensity'] = np.where(
            np.isfinite(points['intensity']),
            points['intensity'], 0.0)
        output['t'] = relative_ns
        output['range'] = np.rint(distance * 1000.0).astype(np.uint32)
        output['reflectivity'] = 0
        output['ambient'] = 0

        return output

    def on_cloud(self, msg):
        if msg.header.frame_id != self.input_frame_id:
            self.get_logger().warning(
                f'Unexpected frame: {msg.header.frame_id}',
                throttle_duration_sec=5.0)
            self.reset_scan()
            return

        stamp_ns = self.stamp_ns(msg.header.stamp)

        if stamp_ns <= 0:
            return

        self.receive_count += 1

        if self.last_stamp_ns is not None:
            delta_ns = stamp_ns - self.last_stamp_ns
            if delta_ns > self.period_ns + self.tolerance_ns:
                self.gap_count += 1
            self.max_gap_ns = max(self.max_gap_ns, delta_ns)

        now = time.monotonic()
        elapsed = now - self.measure_start
        if elapsed >= 5.0:
            self.get_logger().info(
                f'Raw LiDAR reception: '
                f'{self.receive_count/elapsed:.2f} Hz, '
                f'output={self.publish_count/elapsed:.2f} Hz, '
                f'gaps={self.gap_count}, '
                f'max_interval={self.max_gap_ns*1e-6:.3f} ms'
            )

            self.measure_start = now
            self.receive_count = 0
            self.gap_count = 0
            self.max_gap_ns = 0
            self.publish_count = 0

        if self.last_stamp_ns is not None:
            if stamp_ns == self.last_stamp_ns:
                return

            if stamp_ns < self.last_stamp_ns:
                self.get_logger().warning('Simulation clock reset')
                self.reset_scan()

        self.last_stamp_ns = stamp_ns

        # Determine the actual sector from the simulation timestamp.
        slot = (stamp_ns + self.period_ns // 2) // self.period_ns
        sector = slot % self.sector_count

        if self.start_ns is not None:
            expected_ns = (
                self.start_ns + len(self.chunks) * self.period_ns
            )

            start_slot = (
                self.start_ns + self.period_ns // 2
            ) // self.period_ns

            expected_slot = start_slot + len(self.chunks)

            if (
                slot != expected_slot
                or sector != len(self.chunks)
                or abs(stamp_ns - expected_ns) > self.tolerance_ns
            ):
                self.get_logger().warning(
                    f'Sector discontinuity: sector={sector}, '
                    f'expected_sector={len(self.chunks)}, '
                    f'error={(stamp_ns-expected_ns)*1e-6:.3f} ms',
                    throttle_duration_sec=5.0)

                self.reset_scan()

        # A new revolution must begin with sector zero.
        if self.start_ns is None:
            if sector != 0:
                return

            self.start_ns = stamp_ns
            self.start_stamp = msg.header.stamp

        relative_ns = stamp_ns - self.start_ns

        try:
            cloud = self.cloud_view(msg)
            points = self.extract_sector(
                cloud, sector, relative_ns)

        except (ValueError, TypeError, BufferError) as error:
            self.get_logger().error(
                str(error), throttle_duration_sec=5.0)
            self.reset_scan()
            return

        self.chunks.append(points)

        if len(self.chunks) == self.sector_count:
            self.publish_scan()
            self.reset_scan()

    def publish_scan(self):
        # FAST-LIO2 estimates the scan end using the last retained point.
        # Require at least one usable SLAM point in the final sector.
        tail = self.chunks[-1]

        tail_range_squared = (
            tail['x'] ** 2 + tail['y'] ** 2 + tail['z'] ** 2
        )

        if not np.any(tail_range_squared > self.slam_blind_range ** 2):
            self.get_logger().warning(
                'No valid SLAM points in final sector; discarding scan',
                throttle_duration_sec=5.0)
            return

        total_points = sum(len(chunk) for chunk in self.chunks)

        if total_points == 0:
            return

        points = np.zeros(total_points, dtype=OUSTER_DTYPE)
        np.concatenate(self.chunks, out=points)

        cloud = PointCloud2()
        cloud.header = Header(
            stamp=self.start_stamp,
            frame_id=self.frame_id,
        )

        cloud.height = 1
        cloud.width = len(points)
        cloud.fields = self.fields
        cloud.is_bigendian = False
        cloud.point_step = POINT_STEP
        cloud.row_step = POINT_STEP * len(points)
        cloud.is_dense = True
        cloud.data = array('B', points.tobytes())

        self.publisher.publish(cloud)
        self.publish_count += 1


def main(args=None):
    rclpy.init(args=args)
    node = OusterLidarEmulator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
