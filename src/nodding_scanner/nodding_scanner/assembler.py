import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from laser_geometry import LaserProjection
import tf2_ros
import tf2_sensor_msgs.tf2_sensor_msgs
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs_py import point_cloud2
import numpy as np

class NoddingAssembler(Node):
    def __init__(self):
        super().__init__('nodding_assembler')

        self.declare_parameter('accumulation_window', 5.0)
        self.declare_parameter('publish_rate', 5.0)

        self.accumulation_window = self.get_parameter('accumulation_window').value
        self.publish_rate = self.get_parameter('publish_rate').value

        self.projector = LaserProjection()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.cloud_buffer = []

        # QoS to match RPLidar (Best Effort) and RViz (Reliable)
        scan_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)
        pub_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=10)

        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, scan_qos)

        self.publisher = self.create_publisher(
            PointCloud2, '/cloud_3d', pub_qos)

        timer_period = 1.0 / self.publish_rate
        self.publish_timer = self.create_timer(timer_period, self.publish_cloud)

        self.get_logger().info("Nodding Assembler Online. Using 'Latest' TF Lookup.")

    def scan_callback(self, msg):
        msg.header.frame_id = 'laser'

        try:
            # Project to PointCloud in 'laser' frame
            cloud_in_laser = self.projector.projectLaser(msg)

            # FIX: Use rclpy.time.Time() to get the most recent IMU tilt
            trans = self.tf_buffer.lookup_transform(
                'base_link',
                'laser',
                rclpy.time.Time(), 
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

            # Transform the cloud into base_link
            cloud_in_base = tf2_sensor_msgs.do_transform_cloud(cloud_in_laser, trans)

            # Extract and buffer
            points = self._extract_xyz(cloud_in_base)
            if points is not None:
                stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                self.cloud_buffer.append((stamp_sec, points))

        except Exception as e:
            self.get_logger().debug(f"TF Wait: {e}")

    def _extract_xyz(self, cloud_msg):
        points_list = []
        for p in point_cloud2.read_points(cloud_msg, field_names=('x', 'y', 'z'), skip_nans=True):
            points_list.append([p[0], p[1], p[2]])
        return np.array(points_list, dtype=np.float32) if points_list else None

    def publish_cloud(self):
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        cutoff = now_sec - self.accumulation_window
        self.cloud_buffer = [(t, pts) for t, pts in self.cloud_buffer if t > cutoff]

        if not self.cloud_buffer:
            return

        all_points = np.vstack([pts for _, pts in self.cloud_buffer])

        header = PointCloud2().header
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'base_link'

        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        cloud_out = PointCloud2()
        cloud_out.header = header
        cloud_out.height = 1
        cloud_out.width = len(all_points)
        cloud_out.fields = fields
        cloud_out.is_bigendian = False
        cloud_out.point_step = 12
        cloud_out.row_step = 12 * len(all_points)
        cloud_out.data = all_points.tobytes()
        cloud_out.is_dense = True

        self.publisher.publish(cloud_out)

def main(args=None):
    rclpy.init(args=args)
    node = NoddingAssembler()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
