import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker # Marker için gerekli
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import tf2_ros
import tf2_geometry_msgs # Önemli: Transform işlemi için

class DepthEstimation(Node):
    def __init__(self):
        super().__init__('depth_estimation')
        self.bridge = CvBridge()
        
        # Kamera İç Parametreleri
        self.fx = 306.80584716796875
        self.fy = 306.6424560546875
        self.cx = 214.4418487548828
        self.cy = 124.9103012084961

        # TF2 Hazırlığı
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.latest_color_frame = None

        # Abonelikler
        self.color_sub = self.create_subscription(
            Image, '/D415/color/image_raw', self.color_callback, 10)
        self.depth_sub = self.create_subscription(
            Image, '/D415/aligned_depth_to_color/image_raw', self.depth_callback, 10)
        
        # Yayıncılar
        self.image_pub = self.create_publisher(Image, '/D415/processed_visual', 10)
        self.marker_pub = self.create_publisher(Marker, '/detected_object_marker', 10)

        self.get_logger().info('Marker Yayıncı ve 3D Koordinat Hesaplayıcı Başlatıldı.')

    def color_callback(self, msg):
        self.latest_color_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def depth_callback(self, msg):
        if self.latest_color_frame is None:
            return

        depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')
        h, w = depth_image.shape
        
        target_u = w // 2
        target_v = int(h * 0.75) 
        dist_mm = depth_image[target_v, target_u]
        
        if dist_mm > 0:
            z_m = float(dist_mm) / 1000.0
            x_m = (target_u - self.cx) * z_m / self.fx
            y_m = (target_v - self.cy) * z_m / self.fy

            # --- TF DÖNÜŞÜMÜ VE MARKER YAYINLAMA ---
            self.transform_and_publish_marker(x_m, y_m, z_m, msg.header.stamp)

    def transform_and_publish_marker(self, x, y, z, stamp):
        try:
            # 1. Noktayı optik frame'de tanımla
            point_in_cam = PointStamped()
            point_in_cam.header.frame_id = 'D415_depth_optical_frame'
            point_in_cam.header.stamp = stamp
            point_cam = point_in_cam.point
            point_cam.x, point_cam.y, point_cam.z = x, y, z

            # 2. base_link'e dönüştür (Senin yayınladığın statik transformu kullanır)
            transform = self.tf_buffer.lookup_transform(
                'base_link', 'D415_depth_optical_frame', rclpy.time.Time())
            
            point_in_base = tf2_geometry_msgs.do_transform_point(point_in_cam, transform)

            # 3. Marker Oluştur
            marker = Marker()
            marker.header.frame_id = "base_link"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "depth_points"
            marker.id = 0
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            
            # Marker Pozisyonu (base_link'e göre)
            marker.pose.position.x = point_in_base.point.x
            marker.pose.position.y = point_in_base.point.y
            marker.pose.position.z = point_in_base.point.z
            
            # Marker Boyutu ve Rengi
            marker.scale.x = 0.05
            marker.scale.y = 0.05
            marker.scale.z = 0.05
            marker.color.a = 1.0 # Opaklık
            marker.color.r = 1.0 # Kırmızı
            marker.color.g = 0.0
            marker.color.b = 0.0

            self.marker_pub.publish(marker)
            
            self.get_logger().info(f'Marker Base Link: X:{marker.pose.position.x:.2f} Y:{marker.pose.position.y:.2f}')

        except Exception as e:
            self.get_logger().error(f'Dönüşüm hatası: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = DepthEstimation()
    rclpy.spin(node)
    rclpy.shutdown()