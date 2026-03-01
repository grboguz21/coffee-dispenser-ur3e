#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray # Çoklu marker için Array ekledik
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import tf2_ros
import tf2_geometry_msgs
from ultralytics import YOLO
from custom_msgs.msg import SegmentationResult, Yolov8Segmentation
import ultralytics

bridge = CvBridge()

class YoloDepthMarkerNode(Node):
    def __init__(self) -> None:
        super().__init__('yolo_depth_marker_node')
        
        # 1. YOLO Kurulumu
        self.model = YOLO('/home/user/ros2_ws/src/advanced_perception/data/best.pt') 
        
        # 2. Kamera Parametreleri (Senin verdiğin değerler)
        self.fx, self.fy = 306.8058, 306.6424
        self.cx, self.cy = 214.4418, 124.9103

        # 3. TF2 ve Depolama
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.latest_depth_frame = None
        
        # 4. Abonelikler
        self.img_sub = self.create_subscription(
            Image, '/D415/color/image_raw', self.camera_callback, 10)
        self.depth_sub = self.create_subscription(
            Image, '/D415/aligned_depth_to_color/image_raw', self.depth_callback, 10)

        # 5. Yayıncılar
        self.yolov8_pub = self.create_publisher(Yolov8Segmentation, "/Yolov8_segmentation", 1)
        self.img_pub = self.create_publisher(Image, "/segmentation_result", 1)
        self.marker_pub = self.create_publisher(MarkerArray, '/detected_hole_markers', 10)

        self.get_logger().info('YOLO & Depth Marker Düğümü Başlatıldı.')

    def depth_callback(self, msg):
        # Derinlik verisini sürekli güncelle
        self.latest_depth_frame = bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')

    def camera_callback(self, data: Image) -> None:
        if self.latest_depth_frame is None:
            self.get_logger().warn("Derinlik görüntüsü henüz gelmedi...")
            return

        # Kameradan gelen orijinal görüntüyü alıyoruz
        raw_img = bridge.imgmsg_to_cv2(data, "bgr8")
        # Çizimleri bunun üzerine yapacağız, orijinali bozmamak isterseniz copy() alabilirsiniz
        display_img = raw_img.copy() 
        
        results = self.model(display_img)
        result = results[0] 
        
        marker_array = MarkerArray()
        
        if result.masks is not None:
            masks_data = result.masks.data.cpu().numpy()
            
            raw_holes = []
            for i, mask in enumerate(masks_data):
                class_id = int(result.boxes[i].cls)
                if self.model.names[class_id] != "hole": continue

                # Maskeyi orijinal görüntü boyutuna getir
                mask_data = cv2.resize((mask * 255).astype(np.uint8), (raw_img.shape[1], raw_img.shape[0]))
                
                M = cv2.moments(mask_data)
                if M["m00"] != 0:
                    cx, cy = int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])
                    raw_holes.append({'center': (cx, cy), 'mask': mask_data})

            # Y koordinatına göre sırala
            sorted_holes = sorted(raw_holes, key=lambda x: x['center'][1]) 

            for idx, hole in enumerate(sorted_holes):
                h_id = idx + 1
                u, v = hole['center']
                
                # --- 3D Hesaplama ve Marker Kısmı (Aynı Kalıyor) ---
                dist_mm = self.latest_depth_frame[v, u]
                if dist_mm > 0:
                    z_m = float(dist_mm) / 1000.0
                    x_m = (u - self.cx) * z_m / self.fx
                    y_m = (v - self.cy) * z_m / self.fy
                    marker = self.create_marker(x_m, y_m, z_m, h_id, data.header.stamp)
                    if marker: marker_array.markers.append(marker)

                # --- GÖRSELLEŞTİRME (Direkt Frame Üzerine) ---
                # 1. Maskeyi renklendir (Şeffaf sarı efekt)
                colored_mask = np.zeros_like(display_img)
                colored_mask[hole['mask'] > 0] = [0, 255, 255] # Sarı
                cv2.addWeighted(display_img, 1.0, colored_mask, 0.5, 0, display_img)

                # 2. Merkeze bir nokta ve ID yazısı ekle
                cv2.circle(display_img, (u, v), 5, (0, 0, 255), -1) # Kırmızı nokta
                cv2.putText(display_img, f"Hole {h_id}", (u - 20, v - 10), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

            # Sonucu yayınla (Artık kara ekran değil, kamera görüntüsü + çizimler)
            self.img_pub.publish(bridge.cv2_to_imgmsg(display_img, "bgr8"))
            self.marker_pub.publish(marker_array)
            
    def create_marker(self, x, y, z, h_id, stamp):
        try:
            # 1. Kameranın optik frame'inden noktayı tanımla
            p_cam = PointStamped()
            p_cam.header.frame_id = 'D415_depth_optical_frame'
            p_cam.header.stamp = stamp
            p_cam.point.x, p_cam.point.y, p_cam.point.z = x, y, z

            # 2. base_link'e (robot merkezine) dönüştür
            transform = self.tf_buffer.lookup_transform('base_link', p_cam.header.frame_id, rclpy.time.Time())
            p_base = tf2_geometry_msgs.do_transform_point(p_cam, transform)

            # --- LOGLAMA KISMI ---
            # Robotun merkezinden olan mesafeleri terminale yazdırır
            self.get_logger().info(
                f'Hole {h_id} -> Base_Link Koordinatları: '
                f'X: {p_base.point.x:.3f}m, '
                f'Y: {p_base.point.y:.3f}m, '
                f'Z: {p_base.point.z:.3f}m'
            )

            # 3. Marker Nesnesini Oluştur
            marker = Marker()
            marker.header.frame_id = "base_link"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "holes"
            marker.id = h_id
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            
            # Marker'ın RViz konumu
            marker.pose.position = p_base.point
            
            # Görsel ayarlar
            marker.scale.x = marker.scale.y = marker.scale.z = 0.03
            marker.color.a = 1.0
            marker.color.r, marker.color.g, marker.color.b = 0.0, 1.0, 0.0 # Yeşil
            
            return marker

        except Exception as e:
            self.get_logger().error(f'Dönüşüm hatası: {e}')
            return None
            
def main(args=None):
    rclpy.init(args=args)
    node = YoloDepthMarkerNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()