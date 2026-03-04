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
from custom_msgs.srv import GetSurfaceCoords

class YoloHoleServiceNode(Node):
    def __init__(self) -> None:
        super().__init__('yolo_hole_service_node')
        self.bridge = CvBridge()
        self.model = YOLO('/home/user/ros2_ws/src/advanced_perception/data/best.pt') 
        
        # Kamera Parametreleri (D415)
        self.fx, self.fy = 306.8058, 306.6424
        self.cx, self.cy = 214.4418, 124.9103

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        self.latest_color_frame = None
        self.latest_depth_frame = None

        # Abonelikler
        self.img_sub = self.create_subscription(Image, '/D415/color/image_raw', self.color_cb, 10)
        self.depth_sub = self.create_subscription(Image, '/D415/aligned_depth_to_color/image_raw', self.depth_cb, 10)

        # Servis ve Yayıncılar
        self.srv = self.create_service(GetSurfaceCoords, 'get_hole_coordinates', self.handle_get_holes)
        self.marker_pub = self.create_publisher(MarkerArray, '/detected_hole_markers', 10)
        self.img_pub = self.create_publisher(Image, "/segmentation_result", 1)

        self.get_logger().info('YOLO service has been started!.')

    def depth_cb(self, msg):
        self.latest_depth_frame = self.bridge.imgmsg_to_cv2(msg, '16UC1')

    def color_cb(self, msg):
        """Kamera her kare gönderdiğinde tetiklenir."""
        self.latest_color_frame = msg
        # Eski fonksiyonu çağırmak yerine yenisini çağırıyoruz
        self.process_and_publish_data(msg)

    def process_and_publish_data(self, msg):
        """Hem görüntüyü hem de MarkerArray'i SÜREKLİ yayınlar."""
        # Derinlik verisi yoksa işlem yapma
        if self.latest_depth_frame is None:
            return

        cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        # Güven eşiğini 0.8 yaptık (senin son kodundaki gibi)
        results = self.model(cv_img, verbose=False, conf=0.8)
        result = results[0]

        marker_array = MarkerArray()
        
        # --- RViz Temizliği (Opsiyonel ama önerilir) ---
        # Her karede eski markerları silmek için bir "delete" markerı ekliyoruz
        clear_marker = Marker()
        clear_marker.action = Marker.DELETEALL
        clear_marker.header.frame_id = "base_link"
        marker_array.markers.append(clear_marker)
        # -----------------------------------------------
        
        # 1. Görüntü Yayınlama (YOLO Maskeli)
        if result.masks is not None:
            annotated_frame = result.plot()
            self.img_pub.publish(self.bridge.cv2_to_imgmsg(annotated_frame, "bgr8"))
            
            # 2. Marker Hesaplama (Real-time)
            masks_data = result.masks.data.cpu().numpy()
            for i, mask in enumerate(masks_data):
                class_id = int(result.boxes[i].cls)
                if self.model.names[class_id] != "hole":
                    continue

                # Maske merkezini bul
                mask_res = cv2.resize((mask * 255).astype(np.uint8), (cv_img.shape[1], cv_img.shape[0]))
                M = cv2.moments(mask_res)
                if M["m00"] == 0: continue
                u, v = int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])

                # Akıllı Derinlik Analizi
                mask_depth_values = self.latest_depth_frame[mask_res > 0]
                valid_depths = mask_depth_values[mask_depth_values > 0]

                if len(valid_depths) > 0:
                    z_m = float(np.mean(valid_depths)) / 1000.0
                    x_m = (u - self.cx) * z_m / self.fx
                    y_m = (v - self.cy) * z_m / self.fy
                    
                    # create_marker fonksiyonunu kullanarak base_link'e çeviriyoruz
                    marker = self.create_marker(x_m, y_m, z_m, i + 1, msg.header.stamp)
                    if marker:
                        marker_array.markers.append(marker)
        else:
            # Maske yoksa orijinal görüntüyü yayınla
            self.img_pub.publish(msg)

        # MarkerArray'i yayınla (İçinde en az 1 tane delete markerı var artık)
        self.marker_pub.publish(marker_array)            
    def handle_get_holes(self, request, response):
        """Maske içi derinlik ortalaması alarak çalışır ve tüm süreci loglar."""
        self.get_logger().info('Service is called...')

        if self.latest_color_frame is None or self.latest_depth_frame is None:
            self.get_logger().error('Error!')
            response.success = False
            response.message = "Waiting for data..."
            return response

        cv_img = self.bridge.imgmsg_to_cv2(self.latest_color_frame, "bgr8")
        results = self.model(cv_img, verbose=False, conf=0.8)
        result = results[0]

        hole_points = []
        marker_array = MarkerArray()

        if result.masks is None:
            self.get_logger().warn('There is no avalable holes in the image.')
            response.success = False
            response.message = "Holes are not detected."
            return response

        raw_holes_data = []
        masks_data = result.masks.data.cpu().numpy()
        
        self.get_logger().info(f'YOLO {len(masks_data)} number of available holes detected.')

        for i, mask in enumerate(masks_data):
            class_id = int(result.boxes[i].cls)
            if self.model.names[class_id] != "hole":
                continue

            # 1. Maskeyi orijinal boyuta çek
            mask_res = cv2.resize((mask * 255).astype(np.uint8), (cv_img.shape[1], cv_img.shape[0]))
            
            # 2. Merkez (Centroid) hesabı
            M = cv2.moments(mask_res)
            if M["m00"] == 0: continue
            u_center, v_center = int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])

            # 3. Akıllı Derinlik Analizi (Ortalama)
            mask_depth_values = self.latest_depth_frame[mask_res > 0]
            valid_depths = mask_depth_values[mask_depth_values > 0]

            if len(valid_depths) > 0:
                dist_mm_avg = np.mean(valid_depths)
                z_m = float(dist_mm_avg) / 1000.0
                raw_holes_data.append((u_center, v_center, z_m, len(valid_depths)))
            else:
                self.get_logger().warn(f'There is no available depth data for {i} hole!')

        # V (yükseklik) eksenine göre sırala (görüntüde yukarıdan aşağıya)
        raw_holes_data.sort(key=lambda x: x[1])

        # 4. Koordinat Dönüşümü ve Marker Basma
        for idx, (u, v, z_m, p_count) in enumerate(raw_holes_data):
            x_m = (u - self.cx) * z_m / self.fx
            y_m = (v - self.cy) * z_m / self.fy
            
            marker = self.create_marker(x_m, y_m, z_m, idx + 1, self.latest_color_frame.header.stamp)
            
            if marker:
                marker_array.markers.append(marker)
                hole_points.append(marker.pose.position)
                self.get_logger().info(
                    f'Holes #{idx+1} : Pixsel({u},{v}), '
                    f'Depth:{z_m:.3f}m, Used Pixel:{p_count}'
                )

        response.centers = hole_points
        response.success = len(hole_points) > 0
        response.message = f"{len(hole_points)} number of holes calculated!"
        
        self.marker_pub.publish(marker_array)
        self.get_logger().info(f'Service completed. Total: {len(hole_points)} holes published.')
        
        return response


    # # def handle_get_holes(self, request, response):
    # #     """ Servis çağrıldığında 3D koordinatları hesapla """
    # #     if self.latest_color_frame is None or self.latest_depth_frame is None:
    # #         response.success = False
    # #         response.message = "Veri bekleniyor..."
    # #         return response

    # #     cv_img = self.bridge.imgmsg_to_cv2(self.latest_color_frame, "bgr8")
    # #     results = self.model(cv_img, verbose=False)
    # #     result = results[0]

    # #     hole_points = []
    # #     marker_array = MarkerArray()

    # #     if result.masks is not None:
    # #         raw_holes = []
    # #         masks_data = result.masks.data.cpu().numpy()
    # #         for i, mask in enumerate(masks_data):
    # #             if self.model.names[int(result.boxes[i].cls)] == "hole":
    # #                 mask_res = cv2.resize((mask * 255).astype(np.uint8), (cv_img.shape[1], cv_img.shape[0]))
    # #                 M = cv2.moments(mask_res)
    # #                 if M["m00"] != 0:
    # #                     cx, cy = int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])
    # #                     raw_holes.append((cx, cy))

    # #         sorted_holes = sorted(raw_holes, key=lambda x: x[1])

    # #         for idx, (u, v) in enumerate(sorted_holes):
    # #             # Derinlik kontrolü (Merkez pikselden alıyoruz)
    # #             dist_mm = self.latest_depth_frame[v, u]
    # #             if dist_mm > 0:
    # #                 z_m = float(dist_mm) / 1000.0
    # #                 x_m = (u - self.cx) * z_m / self.fx
    # #                 y_m = (v - self.cy) * z_m / self.fy
                    
    # #                 marker = self.create_marker(x_m, y_m, z_m, idx + 1, self.latest_color_frame.header.stamp)
    # #                 if marker:
    # #                     marker_array.markers.append(marker)
    # #                     hole_points.append(marker.pose.position)

    # #     response.centers = hole_points
    # #     response.success = len(hole_points) > 0
    # #     response.message = f"{len(hole_points)} delik bulundu."
    # #     self.marker_pub.publish(marker_array)
    # #     return response

    def create_marker(self, x, y, z, h_id, stamp):
            try:
                p_cam = PointStamped()
                p_cam.header.frame_id = 'D415_color_optical_frame'
                p_cam.header.stamp = stamp
                p_cam.point.x, p_cam.point.y, p_cam.point.z = x, y, z

                # 1. Önce kameradan base_link'e çeviriyoruz
                transform = self.tf_buffer.lookup_transform('base_link', p_cam.header.frame_id, rclpy.time.Time())
                p_base = tf2_geometry_msgs.do_transform_point(p_cam, transform)

                # 2. BURASI KRİTİK: Ofseti tam burada base_link ekseninde ekliyoruz!
                # Eğer markerların robotun gövdesine daha yakın (geride) olmasını istiyorsan 
                # X ekseninde çıkarma yapmalısın. (Örn: 2cm geri çekmek için -0.02)
                y_offset = -0.02 
                p_base.point.y += y_offset 

                marker = Marker()
                marker.header.frame_id = "base_link"
                marker.header.stamp = self.get_clock().now().to_msg()
                marker.id = h_id
                marker.type = Marker.SPHERE
                
                # 3. Artık hem marker hem de hole_points listesi ofsetli koordinatı kullanacak
                marker.pose.position = p_base.point
                
                marker.scale.x = marker.scale.y = marker.scale.z = 0.03
                marker.color.a, marker.color.g = 1.0, 1.0 # Yeşil
                return marker
            except Exception as e:
                self.get_logger().error(f"Marker error: {e}")
                return None


def main(args=None):
    rclpy.init(args=args)
    node = YoloHoleServiceNode()
    rclpy.spin(node)
    rclpy.shutdown()