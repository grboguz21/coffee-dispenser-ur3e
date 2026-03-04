#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
import std_msgs.msg
from cv_bridge import CvBridge
import numpy as np

class DepthToPclNode(Node):
    def __init__(self) -> None:
        super().__init__('depth_to_pcl_node')
        
        # 1. Kamera Parametreleri (Senin verdiğin değerler)
        self.fx, self.fy = 306.8058, 306.6424
        self.cx, self.cy = 214.4418, 124.9103
        
        self.bridge = CvBridge()
        
        # 2. Abonelik (Derinlik görüntüsü)
        self.depth_sub = self.create_subscription(
            Image, '/D415/aligned_depth_to_color/image_raw', self.depth_callback, 10)
        
        # 3. Yayıncı (Point Cloud)
        self.pcl_pub = self.create_publisher(PointCloud2, '/D415/point_cloud', 10)
        
        # Piksel koordinat matrisini bir kez oluştur (Performans için)
        self.u_grid = None
        self.v_grid = None

        self.get_logger().info('PCL node is started!.')

    def depth_callback(self, msg):
        # Derinlik görüntüsünü al (16UC1 - mm cinsinden)
        depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')
        
        # Görüntü boyutlarına göre grid oluştur (Sadece ilk karede veya boyut değişirse)
        h, w = depth_img.shape
        if self.u_grid is None or self.u_grid.shape != (h, w):
            self.u_grid, self.v_grid = np.meshgrid(np.arange(w), np.arange(h))

        # Derinliği metreye çevir (0 olanları yoksaymak için maske oluşturacağız)
        z = depth_img.astype(float) / 1000.0
        mask = z > 0  # Sadece geçerli derinlik verisi olan noktalar
        
        z = z[mask]
        u = self.u_grid[mask]
        v = self.v_grid[mask]

        # 3D Koordinatları hesapla (Vektörize)
        x = (u - self.cx) * z / self.fx
        y = (v - self.cy) * z / self.fy
        
        # Noktaları (N, 3) şeklinde birleştir
        points = np.stack((x, y, z), axis=-1)

        # PointCloud2 mesajını oluştur ve yayınla
        header = std_msgs.msg.Header()
        header.stamp = msg.header.stamp
        header.frame_id = "D415_color_optical_frame" # Genelde 'D415_depth_optical_frame'
        # header.frame_id = "D415_color_optical_frame" # Genelde 'D415_depth_optical_frame'

        pcl_msg = point_cloud2.create_cloud_xyz32(header, points)
        self.pcl_pub.publish(pcl_msg)

def main(args=None):
    rclpy.init(args=args)
    node = DepthToPclNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()