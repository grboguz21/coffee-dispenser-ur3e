#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2 
import pcl
import numpy as np
import tf2_ros
from tf2_ros import TransformException, ConnectivityException
from custom_msgs.msg import DetectedSurfaces
from typing import List, Tuple, Union

from custom_msgs.srv import GetSurfaceCoords
from geometry_msgs.msg import Point

class SurfaceDetection(Node):
    def __init__(self) -> None:
        super().__init__('surface_detection_node')
        
        # 1. GERÇEK ROBOT TOPIC DÜZENLEMESİ
        # D415'ten gelen PointCloud verisini dinliyoruz
        self.pc_sub = self.create_subscription(
            PointCloud2,
            '/D415/point_cloud', 
            self.cloud_listener_callback,
            10)
        
        self.latest_msg = None
        
        # Servis Tanımı
        self.srv = self.create_service(
            GetSurfaceCoords, 
            'get_surface_info', 
            self.handle_get_surface_request)

        # Yayıncılar
        self.surface_pub = self.create_publisher(MarkerArray, 'barista_markers', 10)
        self.surface_detected_pub = self.create_publisher(DetectedSurfaces, 'surface_detected', 10)
        self.filtered_pc_pub = self.create_publisher(PointCloud2, '/debug/filtered_cloud', 10)

        # TF2 Dinleyicisi
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.get_logger().info("Gerçek Robot Yüzey Tespit Servisi Başlatıldı!")

    def cloud_listener_callback(self, msg: PointCloud2):
        self.latest_msg = msg

    def handle_get_surface_request(self, request, response):
        self.get_logger().info("Delik koordinatları hesaplanıyor...")

        if self.latest_msg is None:
            response.success = False
            response.message = "Hata: Kamera verisi henüz gelmedi!"
            return response

        try:
            # 2. FRAME DÖNÜŞÜMÜ (Kamera -> base_link)
            cloud = self.from_ros_msg(self.latest_msg)
            if cloud is None:
                response.success = False
                response.message = "Hata: TF Dönüşüm hatası!"
                return response

            # 3. GERÇEK ROBOT ROI FİLTRESİ (test_client verilerine göre güncellendi)
            filtered_cloud = self.filter_cloud(cloud, 
                                   min_x=-0.85, max_x=-0.15, # X: -0.19 ile -0.77 arasını kapsar
                                   min_y=-0.25, max_y=0.25, # Y: -0.02 ile -0.10 arasını kapsar
                                   min_z=-0.85, max_z=-0.65) # Z: -0.75 ile -0.78 arasını kapsar            
            if filtered_cloud is None or filtered_cloud.size == 0:
                response.success = False
                response.message = "Hata: ROI alanında nokta bulunamadı!"
                return response

            # Debug için filtrelenmiş bulutu yayınla
            self.publish_filtered_cloud(filtered_cloud)

            # Düzlem ayıklama (Masa yüzeyi)
            _, _, plane_cloud = self.extract_plane(filtered_cloud)

            # PCL üzerinden delik bulma
            hole_centers = self.find_holes_pcl(plane_cloud)

            if hole_centers:
                point_list = [Point(x=float(c[0]), y=float(c[1]), z=float(c[2])) for c in hole_centers]
                response.success = True
                response.centers = point_list
                response.message = f"Başarılı: {len(hole_centers)} delik tespit edildi."
                
                # RViz Markerları yayınla
                self.pub_hole_markers(hole_centers)
            else:
                response.success = False
                response.message = "Yüzey algılandı ancak delik bulunamadı!"

        except Exception as e:
            self.get_logger().error(f"İşlem Hatası: {e}")
            response.success = False
            response.message = f"Sistem Hatası: {str(e)}"

        return response

    def from_ros_msg(self, msg: PointCloud2) -> Union[pcl.PointCloud, None]:
        """PointCloud2 mesajını base_link koordinatlarında PCL bulutuna çevirir"""
        try:
            # Terminalde teyit ettiğimiz frame_id ile base_link dönüşümünü al
            transform = self.tf_buffer.lookup_transform('base_link',
                                                        msg.header.frame_id,
                                                        rclpy.time.Time(),
                                                        timeout=rclpy.time.Duration(seconds=1.0))
            
            translation = np.array([transform.transform.translation.x,
                                    transform.transform.translation.y,
                                    transform.transform.translation.z])
            
            q = transform.transform.rotation
            rotation_matrix = self.quaternion_to_rotation_matrix([q.x, q.y, q.z, q.w])

            points = []
            for p in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
                # Noktayı döndür ve base_link'e ötele
                rotated_pt = np.dot(rotation_matrix, np.array([p[0], p[1], p[2]]))
                points.append(rotated_pt + translation)

            cloud = pcl.PointCloud()
            cloud.from_array(np.array(points, dtype=np.float32))
            return cloud
        except Exception as e:
            self.get_logger().error(f"from_ros_msg Hatası: {e}")
            return None

    def quaternion_to_rotation_matrix(self, q: list) -> np.ndarray:
        x, y, z, w = q
        return np.array([
            [1 - 2*y**2 - 2*z**2, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
            [2*x*y + 2*z*w, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*x*w],
            [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x**2 - 2*y**2]
        ])

    def filter_cloud(self, cloud, min_x, max_x, min_y, max_y, min_z, max_z):
        pt_np = np.asarray(cloud)
        mask = (pt_np[:, 0] >= min_x) & (pt_np[:, 0] <= max_x) & \
               (pt_np[:, 1] >= min_y) & (pt_np[:, 1] <= max_y) & \
               (pt_np[:, 2] >= min_z) & (pt_np[:, 2] <= max_z)
        indices = np.where(mask)[0].astype(np.int32)
        return cloud.extract(indices)

    def extract_plane(self, cloud):
        seg = cloud.make_segmenter()
        seg.set_model_type(pcl.SACMODEL_PLANE)
        seg.set_method_type(pcl.SAC_RANSAC)
        seg.set_distance_threshold(0.02) # Hassasiyet artırıldı
        indices, coefficients = seg.segment()
        return indices, coefficients, cloud.extract(indices)

    def find_holes_pcl(self, plane_cloud):
        points = np.asarray(plane_cloud)
        if points.shape[0] < 50: return []

        centroid = np.mean(points, axis=0)
        min_x, max_x = np.min(points[:, 0]), np.max(points[:, 0])
        min_y, max_y = np.min(points[:, 1]), np.max(points[:, 1])
        
        hole_candidates = []
        # Grid tabanlı boşluk arama (basit mantık)
        for x in np.arange(min_x, max_x, 0.01):
            for y in np.arange(min_y, max_y, 0.01):
                dist_sq = np.sum((points[:, :2] - [x, y])**2, axis=1)
                if np.min(dist_sq) > 0.015**2: # 1.5cm çapında boşluk ara
                    hole_candidates.append([x, y, centroid[2]])

        if not hole_candidates: return []
        
        # Boşlukları grupla (Clustering)
        tmp_cloud = pcl.PointCloud()
        tmp_cloud.from_array(np.array(hole_candidates, dtype=np.float32))
        ec = tmp_cloud.make_EuclideanClusterExtraction()
        ec.set_ClusterTolerance(0.03)
        ec.set_MinClusterSize(5)
        cluster_indices = ec.Extract()

        centers = []
        for indices in cluster_indices:
            cluster = tmp_cloud.extract(indices)
            centers.append(np.mean(np.asarray(cluster), axis=0).tolist())
        return centers

    def publish_filtered_cloud(self, pcl_cloud):
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id='base_link')
        points = np.asarray(pcl_cloud)
        msg = point_cloud2.create_cloud_xyz32(header, points)
        self.filtered_pc_pub.publish(msg)

    def pub_hole_markers(self, centers):
        marker_array = MarkerArray()
        for idx, c in enumerate(centers):
            m = Marker()
            m.header.frame_id = "base_link"
            m.header.stamp = self.get_clock().now().to_msg()
            m.id = 2000 + idx
            m.type = Marker.SPHERE
            m.pose.position.x, m.pose.position.y, m.pose.position.z = c[0], c[1], c[2]
            m.scale.x = m.scale.y = m.scale.z = 0.04
            m.color.a, m.color.r = 1.0, 1.0 # Kırmızı
            marker_array.markers.append(m)
        self.surface_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = SurfaceDetection()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()