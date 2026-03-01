#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import tf2_ros
import tf2_geometry_msgs
from ultralytics import YOLO
from custom_msgs.srv import GetSurfaceCoords # Servis tanımın

class YoloHoleServiceNode(Node):
    def __init__(self) -> None:
        super().__init__('yolo_hole_service_node')
        self.bridge = CvBridge()

        # 1. YOLO Kurulumu
        # Model yolunun doğruluğundan emin olun
        self.model = YOLO('/home/user/ros2_ws/src/advanced_perception/data/best.pt') 
        
        # 2. Kamera Matris Parametreleri
        self.fx, self.fy = 306.8058, 306.6424
        self.cx, self.cy = 214.4418, 124.9103

        # 3. TF2 ve Veri Depolama
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        self.latest_color_frame = None
        self.latest_depth_frame = None

        # 4. Abonelikler (Sadece veriyi güncel tutar)
        self.img_sub = self.create_subscription(
            Image, '/D415/color/image_raw', self.color_cb, 10)
        self.depth_sub = self.create_subscription(
            Image, '/D415/aligned_depth_to_color/image_raw', self.depth_cb, 10)

        # 5. Servis Tanımı
        self.srv = self.create_service(
            GetSurfaceCoords, 'get_hole_coordinates', self.handle_get_holes)

        # 6. Yayıncılar (RViz Görselleştirme)
        self.marker_pub = self.create_publisher(MarkerArray, '/detected_hole_markers', 10)
        self.img_pub = self.create_publisher(Image, "/segmentation_result", 1)

        self.get_logger().info('YOLO Delik Tespit Servisi Başlatıldı (GetSurfaceCoords).')

    def color_cb(self, msg):
        self.latest_color_frame = msg

    def depth_cb(self, msg):
        # Derinlik verisini OpenCV formatına çevirip saklar
        self.latest_depth_frame = self.bridge.imgmsg_to_cv2(msg, '16UC1')

    def handle_get_holes(self, request, response):
        """Servis isteği geldiğinde çalışan ana fonksiyon."""
        if self.latest_color_frame is None or self.latest_depth_frame is None:
            response.success = False
            response.message = "Hata: Kamera verisi henüz alınamadı."
            return response

        # Görüntüyü işle
        cv_img = self.bridge.imgmsg_to_cv2(self.latest_color_frame, "bgr8")
        results = self.model(cv_img, verbose=False)
        result = results[0]

        hole_points = []
        marker_array = MarkerArray()

        if result.masks is not None:
            raw_holes = []
            masks_data = result.masks.data.cpu().numpy()
            
            # Maskeleri topla ve merkezlerini bul
            for i, mask in enumerate(masks_data):
                if self.model.names[int(result.boxes[i].cls)] == "hole":
                    mask_res = cv2.resize((mask * 255).astype(np.uint8), 
                                        (cv_img.shape[1], cv_img.shape[0]))
                    M = cv2.moments(mask_res)
                    if M["m00"] != 0:
                        cx, cy = int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])
                        raw_holes.append((cx, cy))

            # Y koordinatına göre sırala (üstten alta)
            sorted_holes = sorted(raw_holes, key=lambda x: x[1])

            for idx, (u, v) in enumerate(sorted_holes):
                dist_mm = self.latest_depth_frame[v, u]
                if dist_mm > 0:
                    h_id = idx + 1
                    # 1. Kamera koordinatlarını hesapla (metre cinsinden)
                    z_m = float(dist_mm) / 1000.0
                    x_m = (u - self.cx) * z_m / self.fx
                    y_m = (v - self.cy) * z_m / self.fy
                    
                    # 2. Eski metodunu kullanarak Marker oluştur ve TF dönüşümü yap
                    marker = self.create_marker(x_m, y_m, z_m, h_id, 
                                              self.latest_color_frame.header.stamp)
                    
                    if marker:
                        marker_array.markers.append(marker)
                        # Servis cevabı için koordinatı ekle
                        hole_points.append(marker.pose.position)

        # 3. Servis Yanıtını Doldur
        response.centers = hole_points
        response.success = len(hole_points) > 0
        response.message = f"{len(hole_points)} adet delik başarıyla tespit edildi."
        
        # RViz'i güncelle
        self.marker_pub.publish(marker_array)
        
        self.get_logger().info(f"Servis yanıtı gönderildi: {response.message}")
        return response

    def create_marker(self, x, y, z, h_id, stamp):
        """Eski metod: Kamera koordinatlarını alır, base_link'e çevirir ve Marker döner."""
        try:
            p_cam = PointStamped()
            p_cam.header.frame_id = 'D415_depth_optical_frame'
            p_cam.header.stamp = stamp
            p_cam.point.x, p_cam.point.y, p_cam.point.z = x, y, z

            # TF Dönüşümü: Camera -> Base_Link
            transform = self.tf_buffer.lookup_transform(
                'base_link', p_cam.header.frame_id, rclpy.time.Time())
            p_base = tf2_geometry_msgs.do_transform_point(p_cam, transform)

            # Terminale yazdır
            self.get_logger().info(
                f'Hole {h_id} -> X: {p_base.point.x:.3f}, Y: {p_base.point.y:.3f}, Z: {p_base.point.z:.3f}')

            # Marker nesnesi oluştur
            marker = Marker()
            marker.header.frame_id = "base_link"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "holes"
            marker.id = h_id
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position = p_base.point
            marker.scale.x = marker.scale.y = marker.scale.z = 0.03
            marker.color.a = 1.0
            marker.color.r, marker.color.g, marker.color.b = 0.0, 1.0, 0.0 # Yeşil
            
            return marker
        except Exception as e:
            self.get_logger().error(f'TF Dönüşüm hatası: {e}')
            return None

def main(args=None):
    rclpy.init(args=args)
    node = YoloHoleServiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()